"""Module 5 - Ambulance detection and tracking.

  * An AmbulanceSource reports where ambulances are (AmbulanceObservation).
    CarlaAmbulanceSource reads them from the Phase 2 VehicleDetector (CARLA
    actor data). A camera/YOLO source can be added later by implementing the
    same observe() method; nothing else in this module has to change.
  * AmbulanceTracker follows each ambulance, finds the nearest relevant
    intersection, measures the distance to it, and decides whether the
    ambulance is APPROACHING it or MOVING_AWAY from it.

Approach / away is judged from the TREND of the distance to the intersection
centre over a short time window, not from CARLA velocity vectors, so it also
works for sources that can only provide positions (such as a camera).

Pure logic: update() never sleeps and takes the current time as an argument,
so everything is unit-testable offline.
"""

import logging
import math
from collections import deque
from dataclasses import dataclass
from typing import List, Optional

import config

logger = logging.getLogger(__name__)

APPROACHING = "APPROACHING"
MOVING_AWAY = "MOVING_AWAY"
STATIONARY = "STATIONARY"
UNKNOWN = "UNKNOWN"


@dataclass(frozen=True)
class AmbulanceObservation:
    """One ambulance seen by a detection source at one moment."""
    actor_id: int
    x: float
    y: float
    type_id: str = "ambulance"
    source: str = "carla"


class AmbulanceSource:
    """Interface for anything that can report ambulances."""

    def observe(self) -> List[AmbulanceObservation]:
        raise NotImplementedError


class CarlaAmbulanceSource(AmbulanceSource):
    """Reports the ambulances currently tracked by a VehicleDetector.

    The caller updates the detector; this class only reads its result.
    """

    def __init__(self, detector, category=config.AMBULANCE_CATEGORY):
        self._detector = detector
        self._category = category

    def observe(self):
        return [AmbulanceObservation(v.actor_id, v.x, v.y, v.type_id, "carla")
                for v in self._detector.vehicles if v.category == self._category]


def intersection_center(intersection):
    """Estimated centre (x, y) of an intersection.

    Mean of its stop-line waypoints; falls back to the traffic-light poles.
    Returns None if the intersection has no lights.
    """
    points = [(stop[0], stop[1])
              for light in intersection.lights for stop in light.stops]
    if not points:
        points = [(light.x, light.y) for light in intersection.lights]
    if not points:
        return None
    return (sum(p[0] for p in points) / len(points),
            sum(p[1] for p in points) / len(points))


@dataclass(frozen=True)
class AmbulanceStatus:
    actor_id: int
    type_id: str
    x: float
    y: float
    intersection: Optional[str]    # nearest relevant intersection (None if there are none)
    distance_m: Optional[float]    # distance to that intersection's centre
    in_range: bool                 # True if within the detection radius
    trend: str                     # APPROACHING / MOVING_AWAY / STATIONARY / UNKNOWN
    rate_mps: Optional[float]      # change of distance per second (negative = closing)


class AmbulanceTracker:
    """Tracks ambulances relative to a set of intersections."""

    def __init__(self, intersections,
                 radius_m=config.AMBULANCE_DETECTION_RADIUS_M,
                 window_s=config.AMBULANCE_TREND_WINDOW_S,
                 min_rate_mps=config.AMBULANCE_MIN_RATE_MPS):
        self._radius_m = radius_m
        self._window_s = window_s
        self._min_rate_mps = min_rate_mps
        self._centres = {}
        for intersection in intersections:
            centre = intersection_center(intersection)
            if centre is not None:
                self._centres[intersection.name] = centre
        self._history = {}      # (actor_id, intersection name) -> deque of (time, distance)
        self._known = {}        # actor_id -> last AmbulanceObservation

    @property
    def centres(self):
        return dict(self._centres)

    # -- main operation --------------------------------------------------
    def update(self, observations, now):
        """Process one set of observations at time `now` (seconds).

        Returns (statuses, events): one AmbulanceStatus per ambulance currently
        seen (sorted by actor id), and detected/lost event dictionaries.
        """
        statuses = []
        events = []
        seen = set()

        for obs in observations:
            if obs.actor_id in seen:
                continue                    # same ambulance reported twice in one update
            seen.add(obs.actor_id)
            if obs.actor_id not in self._known:
                events.append(self._event(now, "AMBULANCE_DETECTED", obs))
                logger.info("Ambulance detected: id=%d at (%.1f, %.1f)",
                            obs.actor_id, obs.x, obs.y)
            self._known[obs.actor_id] = obs
            statuses.append(self._status_for(obs, now))

        for actor_id in sorted(set(self._known) - seen):
            lost = self._known.pop(actor_id)
            self._forget(actor_id)
            events.append(self._event(now, "AMBULANCE_LOST", lost))
            logger.info("Ambulance lost: id=%d", actor_id)

        statuses.sort(key=lambda status: status.actor_id)
        return statuses, events

    # -- internals ---------------------------------------------------------
    @staticmethod
    def _event(now, name, obs):
        return {"time": now, "event": name, "actor_id": obs.actor_id,
                "type_id": obs.type_id, "x": obs.x, "y": obs.y}

    def _forget(self, actor_id):
        for key in [k for k in self._history if k[0] == actor_id]:
            del self._history[key]

    def _trend(self, actor_id, name, distance, now):
        history = self._history.setdefault((actor_id, name), deque())
        history.append((now, distance))
        # Keep the newest sample that is at least one window old as the reference.
        while len(history) > 1 and now - history[1][0] >= self._window_s:
            history.popleft()
        ref_time, ref_distance = history[0]
        elapsed = now - ref_time
        if elapsed < self._window_s:
            return UNKNOWN, None
        rate = (distance - ref_distance) / elapsed
        if rate <= -self._min_rate_mps:
            return APPROACHING, rate
        if rate >= self._min_rate_mps:
            return MOVING_AWAY, rate
        return STATIONARY, rate

    def _status_for(self, obs, now):
        candidates = []
        for name, (cx, cy) in self._centres.items():
            distance = math.hypot(obs.x - cx, obs.y - cy)
            trend, rate = self._trend(obs.actor_id, name, distance, now)
            candidates.append((distance, name, trend, rate))

        if not candidates:
            return AmbulanceStatus(obs.actor_id, obs.type_id, obs.x, obs.y,
                                   None, None, False, UNKNOWN, None)

        in_range = [c for c in candidates if c[0] <= self._radius_m]
        approaching = [c for c in in_range if c[2] == APPROACHING]
        if approaching:
            chosen = min(approaching)       # nearest intersection it is heading towards
        elif in_range:
            chosen = min(in_range)          # nearest one in range
        else:
            chosen = min(candidates)        # nothing in range: report the nearest anyway
        distance, name, trend, rate = chosen
        return AmbulanceStatus(obs.actor_id, obs.type_id, obs.x, obs.y, name,
                               distance, distance <= self._radius_m, trend, rate)