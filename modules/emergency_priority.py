"""Module 6 - Ambulance priority.

Turns "an ambulance is approaching intersection X on lane L" into a safe
priority request on the traffic signals:

  * One AmbulanceTracker per intersection gives, for every ambulance, its
    distance to that intersection and whether it is APPROACHING / MOVING_AWAY.
  * An ambulance CLAIMS an intersection when it is approaching, in range, on an
    approach lane within activation_distance_m behind a stop line, AND is
    actually moving ALONG that lane towards the stop line (the distance behind
    the line must shrink over the trend window). The last condition stops a
    vehicle that merely crosses a lane's extension from claiming it.
    The claim is sticky: it is kept while the ambulance passes, and ends when
    the ambulance has cleared the intersection (moving away and
    release_distance_m from the centre), is lost, leaves range, or after
    max_hold_s (then a lockout applies).
  * Per intersection exactly ONE phase is granted at a time. If several
    ambulances claim different phases, the closest wins; the granted phase is
    kept while any claimant still needs it (no flip-flopping), the others are
    DEFERRED and served afterwards.
  * Granting only calls SignalManager.request_priority(); the signal
    controller itself runs the yellow and all-red clearance, so conflicting
    greens cannot occur.

Pure logic: update() never sleeps and takes the current time.
"""

import logging
from collections import deque
from dataclasses import dataclass
from typing import Dict, Tuple

import config
from modules.ambulance_detection import APPROACHING, MOVING_AWAY, AmbulanceTracker
from modules.traffic_signal import is_queued, stop_offsets

logger = logging.getLogger(__name__)


@dataclass(frozen=True)
class PrioritySettings:
    activation_distance_m: float = config.EMERGENCY_ACTIVATION_DISTANCE_M
    release_distance_m: float = config.EMERGENCY_RELEASE_DISTANCE_M
    max_hold_s: float = config.EMERGENCY_MAX_HOLD_S
    lockout_s: float = config.EMERGENCY_LOCKOUT_S
    lateral_tol_m: float = config.SIGNAL_QUEUE_LATERAL_TOL_M
    line_slack_m: float = config.SIGNAL_QUEUE_LINE_SLACK_M
    detection_radius_m: float = config.AMBULANCE_DETECTION_RADIUS_M
    trend_window_s: float = config.AMBULANCE_TREND_WINDOW_S
    min_rate_mps: float = config.AMBULANCE_MIN_RATE_MPS


@dataclass
class Claim:
    actor_id: int
    intersection: str
    phase_index: int
    since: float
    distance_m: float
    queue_ahead: int = 0


def queue_between(intersection, phase_index, x, y, vehicles, own_id,
                  lateral_tol_m=config.SIGNAL_QUEUE_LATERAL_TOL_M,
                  line_slack_m=config.SIGNAL_QUEUE_LINE_SLACK_M):
    """Vehicles between the point (x, y) and the stop line in front of it."""
    lines = []
    for stop in intersection.phases[phase_index].stops:
        along, lateral = stop_offsets(x, y, stop)
        if along >= -line_slack_m and lateral <= lateral_tol_m:
            lines.append((along, stop))
    if not lines:
        return 0
    along, stop = min(lines)
    return sum(1 for v in vehicles
               if v.actor_id != own_id and along > 0
               and is_queued(v.x, v.y, stop, along, lateral_tol_m, line_slack_m,
                             getattr(v, "yaw", None)))


def activation_distance(queue_ahead):
    """How far before the stop line the green must be requested, in metres."""
    seconds = (config.SIGNAL_YELLOW_S + config.SIGNAL_ALL_RED_S + config.EMERGENCY_START_UP_S
               + config.SIGNAL_SECONDS_PER_QUEUED_VEHICLE * queue_ahead)
    return min(config.EMERGENCY_MAX_ACTIVATION_DISTANCE_M,
               max(config.EMERGENCY_ACTIVATION_DISTANCE_M,
                   seconds * config.EMERGENCY_APPROACH_SPEED_MPS))


def phase_for_position(intersection, x, y, radius_m, lateral_tol_m, line_slack_m):
    """Find the approach lane at (x, y): returns (phase_index, along_m) or None.

    `along_m` is the distance behind the stop line. If several stop lines
    match, the closest one wins.
    """
    best = None
    for phase in intersection.phases:
        for stop in phase.stops:
            along, lateral = stop_offsets(x, y, stop)
            if -line_slack_m <= along <= radius_m and lateral <= lateral_tol_m:
                if best is None or along < best[1]:
                    best = (phase.index, along)
    return best


class EmergencyPriorityManager:
    """Grants and releases signal priority for approaching ambulances."""

    def __init__(self, signal_manager, intersections, settings=None):
        self._signals = signal_manager
        self._s = settings or PrioritySettings()
        self._intersections = {i.name: i for i in intersections if i.phases}
        self._trackers = {
            name: AmbulanceTracker([inter], radius_m=self._s.detection_radius_m,
                                   window_s=self._s.trend_window_s,
                                   min_rate_mps=self._s.min_rate_mps)
            for name, inter in self._intersections.items()}
        self._claims: Dict[Tuple[int, str], Claim] = {}
        self._granted: Dict[str, Tuple[int, float]] = {}   # intersection -> (phase, since)
        self._deferred = set()                             # (actor, intersection) announced
        self._lockout: Dict[Tuple[int, str], float] = {}
        # (actor, intersection) -> deque of (time, phase_index, metres behind stop line)
        self._lane_history: Dict[Tuple[int, str], deque] = {}

    # -- helpers --------------------------------------------------------------
    def _phase_name(self, intersection, phase_index):
        return self._intersections[intersection].phases[phase_index].name

    def _event(self, now, name, intersection=None, phase=None, **extra):
        event = {"time": now, "event": name, "intersection": intersection, "phase": phase}
        event.update(extra)
        return event

    def _end_reason(self, claim, status, present, now):
        """Why a claim should end now, or None to keep it."""
        if claim.actor_id not in present or status is None:
            return "lost"
        if now - claim.since >= self._s.max_hold_s:
            return "timeout"
        if not status.in_range:
            return "out_of_range"
        if status.trend == MOVING_AWAY and status.distance_m >= self._s.release_distance_m:
            return "cleared"
        return None

    def _lane_closing_rate(self, key, phase_index, along, now):
        """Record the ambulance's distance behind the stop line; return the rate.

        Returns metres/second (negative = closing in on the stop line along the
        lane), or None until one full trend window of history exists.
        """
        history = self._lane_history.setdefault(key, deque())
        if history and history[-1][1] != phase_index:
            history.clear()                       # switched to another lane: start over
        history.append((now, phase_index, along))
        while len(history) > 1 and now - history[1][0] >= self._s.trend_window_s:
            history.popleft()
        ref_time, _, ref_along = history[0]
        elapsed = now - ref_time
        if elapsed < self._s.trend_window_s:
            return None
        return (along - ref_along) / elapsed

    # -- main operation ---------------------------------------------------------
    def update(self, observations, now, vehicles=()):
        """Process ambulance observations at time `now`; returns a list of events.

        vehicles: everything on the road, to see the queue in front of an ambulance.
        """
        observations = list(observations)
        present = {obs.actor_id for obs in observations}
        events = []

        relations = {}
        for name, tracker in self._trackers.items():
            statuses, _ = tracker.update(observations, now)
            for status in statuses:
                relations[(status.actor_id, name)] = status

        # Where is each ambulance relative to the approach lanes, and is it
        # moving along its lane towards the stop line?
        lanes = {}
        for key, status in relations.items():
            lane = phase_for_position(
                self._intersections[key[1]], status.x, status.y,
                self._s.detection_radius_m, self._s.lateral_tol_m, self._s.line_slack_m)
            if lane is None:
                self._lane_history.pop(key, None)
                continue
            rate = self._lane_closing_rate(key, lane[0], lane[1], now)
            lanes[key] = (lane[0], lane[1], rate)
        for key in list(self._lane_history):
            if key not in relations:
                del self._lane_history[key]

        # 1. End claims whose ambulance cleared / vanished / timed out.
        ended = {}
        for key in list(self._claims):
            claim = self._claims[key]
            status = relations.get(key)
            reason = self._end_reason(claim, status, present, now)
            if reason is None:
                claim.distance_m = status.distance_m
                continue
            del self._claims[key]
            self._deferred.discard(key)
            ended[claim.intersection] = reason
            if reason == "timeout":
                self._lockout[key] = now + self._s.lockout_s

        # 2. New claims: approaching, in range, on an approach lane close to the
        #    line and moving along that lane towards the stop line.
        for key, status in relations.items():
            if key in self._claims or self._lockout.get(key, -1.0) > now:
                continue
            if not (status.in_range and status.trend == APPROACHING):
                continue
            lane = lanes.get(key)
            if lane is None:
                continue
            phase_index, along, rate = lane
            if rate is None or rate > -self._s.min_rate_mps:
                continue
            name = key[1]
            queue = 0
            if vehicles and along <= config.EMERGENCY_MAX_ACTIVATION_DISTANCE_M:
                queue = queue_between(self._intersections[name], phase_index,
                                      status.x, status.y, vehicles, key[0],
                                      self._s.lateral_tol_m, self._s.line_slack_m)
            limit = (max(self._s.activation_distance_m, activation_distance(queue))
                     if queue else self._s.activation_distance_m)
            if along > limit:
                continue
            self._claims[key] = Claim(key[0], name, phase_index, now, status.distance_m,
                                      queue)
            events.append(self._event(
                now, "EMERGENCY_APPROACH", name, self._phase_name(name, phase_index),
                actor_id=key[0], distance_m=status.distance_m, along_m=along))
        self._lockout = {k: v for k, v in self._lockout.items() if v > now}

        # 3. Decide which phase each intersection grants.
        if not self._signals.active:
            self._granted.clear()
            return events

        for name in self._intersections:
            claimants = [c for c in self._claims.values() if c.intersection == name]
            granted = self._granted.get(name)

            if not claimants:
                if granted is not None:
                    events += self._signals.release_priority(name, now)
                    del self._granted[name]
                    events.append(self._event(
                        now, "EMERGENCY_PRIORITY_RELEASED", name,
                        self._phase_name(name, granted[0]),
                        reason=ended.get(name, "no_claimants")))
                    logger.info("Priority released at %s (%s)", name,
                                ended.get(name, "no_claimants"))
                continue

            if granted is not None and any(c.phase_index == granted[0] for c in claimants):
                phase_index = granted[0]          # still needed: keep it
            else:
                winner = min(claimants, key=lambda c: c.distance_m)
                phase_index = winner.phase_index
                events += self._signals.request_priority(name, phase_index, now)
                if granted is None:
                    kind, reason = "EMERGENCY_PRIORITY_ACTIVATED", "approaching"
                else:
                    kind, reason = "EMERGENCY_PRIORITY_SWITCHED", ended.get(name, "claim_ended")
                events.append(self._event(
                    now, kind, name, self._phase_name(name, phase_index),
                    actor_id=winner.actor_id, distance_m=winner.distance_m, reason=reason,
                    queue_ahead=winner.queue_ahead))
                self._granted[name] = (phase_index, now)
                logger.info("Priority %s at %s -> %s for ambulance %d",
                            kind, name, self._phase_name(name, phase_index), winner.actor_id)

            for claim in claimants:
                key = (claim.actor_id, name)
                if claim.phase_index == phase_index:
                    self._deferred.discard(key)
                elif key not in self._deferred:
                    self._deferred.add(key)
                    events.append(self._event(
                        now, "EMERGENCY_PRIORITY_DEFERRED", name,
                        self._phase_name(name, claim.phase_index),
                        actor_id=claim.actor_id, distance_m=claim.distance_m,
                        reason="conflicting_phase_active"))
        return events

    def release_all(self, now):
        """Withdraw every priority request (used for a clean shutdown)."""
        events = []
        for name, (phase_index, _) in list(self._granted.items()):
            events += self._signals.release_priority(name, now)
            events.append(self._event(now, "EMERGENCY_PRIORITY_RELEASED", name,
                                      self._phase_name(name, phase_index),
                                      reason="shutdown"))
        self._granted.clear()
        self._claims.clear()
        self._deferred.clear()
        self._lane_history.clear()
        return events

    def snapshot(self):
        """State for the dashboard: granted priorities and active claims."""
        return {
            "granted": [{"intersection": name,
                         "phase": self._phase_name(name, phase_index), "since": since}
                        for name, (phase_index, since) in sorted(self._granted.items())],
            "claims": [{"actor_id": c.actor_id, "intersection": c.intersection,
                        "phase": self._phase_name(c.intersection, c.phase_index),
                        "distance_m": c.distance_m, "since": c.since}
                       for c in sorted(self._claims.values(),
                                       key=lambda c: (c.intersection, c.actor_id))],
        }