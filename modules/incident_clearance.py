"""Tows away crashed vehicles that would otherwise block the road.

Pure logic, no CARLA. A vehicle is only a candidate after a real accident:
  * it drives normally again for TOW_FORGET_AFTER_S  -> it is forgotten;
  * it has not moved for TOW_AFTER_S since the crash -> its autopilot is switched
    off, and TOW_DETACH_S later it is removed (removing a vehicle that is still on
    autopilot can crash the client, see actor_cleanup).
While an ambulance is slow or standing within TOW_URGENT_RADIUS_M of the crashed
vehicle, TOW_URGENT_AFTER_S applies instead: a green light cannot help an ambulance
when the road itself is blocked.
Gridlock: two turning vehicles can stop face to face inside a junction, each waiting
for the other for ever, with no accident at all. If a vehicle stands still INSIDE a
junction for JUNCTION_BLOCKED_AFTER_S (or the urgent limit above), the one that has
stood longest is removed, one at a time with a pause to let traffic flow again.
A vehicle that merely waits at a red light is never touched. Vehicles this system
did not spawn, and ambulances, are never towed.
"""

import math

import config
from modules.traffic_signal import is_queued
from modules.speed_monitoring import NORMAL, STOPPED


def inside_junction(x, y, yaw, stops, margin_m=None):
    """True if a vehicle is past its own stop line and still between the stop lines.

    stops: [(x, y, yaw)] of every stop line of the junction. A vehicle waiting at
    its line is outside, however long the light stays red.
    """
    margin = config.JUNCTION_BOX_MARGIN_M if margin_m is None else margin_m
    if len(stops) < 2:
        return False
    xs, ys = [s[0] for s in stops], [s[1] for s in stops]
    if not (min(xs) - margin <= x <= max(xs) + margin
            and min(ys) - margin <= y <= max(ys) + margin):
        return False
    slack = config.SIGNAL_QUEUE_LINE_SLACK_M
    return not any(is_queued(x, y, stop, config.SIGNAL_QUEUE_RADIUS_M,
                             config.SIGNAL_QUEUE_LATERAL_TOL_M, slack, yaw) for stop in stops)


class IncidentClearance:
    def __init__(self, tow_after_s=None, forget_after_s=None, detach_s=None,
                 urgent_after_s=None, urgent_radius_m=None):
        self._tow_after = config.TOW_AFTER_S if tow_after_s is None else tow_after_s
        self._forget_after = (config.TOW_FORGET_AFTER_S
                              if forget_after_s is None else forget_after_s)
        self._urgent_after = (config.TOW_URGENT_AFTER_S
                              if urgent_after_s is None else urgent_after_s)
        self._urgent_radius = (config.TOW_URGENT_RADIUS_M
                               if urgent_radius_m is None else urgent_radius_m)
        self._detach = config.TOW_DETACH_S if detach_s is None else detach_s
        self._crashed = {}        # actor id -> time of its accident
        self._driving_since = {}  # actor id -> time it started driving normally again
        self._leaving = {}        # actor id -> time its autopilot was switched off
        self._pause_until = {}    # junction -> no further gridlock removal before this time
        self.reasons = {}         # actor id -> name of the junction it blocked
        self.towed_count = 0

    def note_accident(self, record, now):
        """Remember the vehicles of a newly detected accident."""
        for actor_id, type_id in ((record.vehicle_1_id, record.vehicle_1_type),
                                  (record.vehicle_2_id, record.vehicle_2_type)):
            if actor_id is not None and type_id.startswith("vehicle."):
                self._crashed[actor_id] = now
                self._driving_since.pop(actor_id, None)

    @property
    def crashed_ids(self):
        """Vehicles with an accident that are not driving normally again."""
        return set(self._crashed) - set(self.reasons)

    def _forget(self, actor_id):
        for store in (self._crashed, self._driving_since, self._leaving):
            store.pop(actor_id, None)

    def _limit_for(self, actor_id, positions, held_up):
        """How long this crashed vehicle may stand still before it is towed."""
        here = positions.get(actor_id)
        if here and any(math.dist(here, there) <= self._urgent_radius for there in held_up):
            return min(self._urgent_after, self._tow_after)
        return self._tow_after

    def _find_gridlock(self, current, now, removable_ids, positions, held_up, in_junction):
        """Pick at most one vehicle per junction; returns the ids picked."""
        picked = []
        for junction in sorted(set(in_junction.values())):
            if self._pause_until.get(junction, -1.0) > now:
                continue
            waiting = [current[i] for i, name in in_junction.items()
                       if name == junction and i in current and i in removable_ids
                       and i not in self._leaving and current[i].state == STOPPED
                       and current[i].category not in config.TOW_EXEMPT_CATEGORIES]
            if not waiting:
                continue
            worst = max(waiting, key=lambda v: (v.stopped_for_s, -v.actor_id))
            here = positions.get(worst.actor_id)
            urgent = here and any(math.dist(here, p) <= self._urgent_radius for p in held_up)
            limit = config.JUNCTION_BLOCKED_AFTER_S
            if worst.stopped_for_s >= (min(self._urgent_after, limit) if urgent else limit):
                picked.append(worst.actor_id)
                self.reasons[worst.actor_id] = junction
                self._crashed.setdefault(worst.actor_id, now)
                self._leaving[worst.actor_id] = now
                self._pause_until[junction] = now + self._detach + config.JUNCTION_CLEAR_PAUSE_S
        return picked

    def update(self, vehicle_speeds, now, removable_ids, positions=None, in_junction=None):
        """Returns (ids whose autopilot must go off now, vehicles to remove now).

        positions: {actor id: (x, y)}, needed to notice a held-up ambulance.
        in_junction: {actor id: junction name} for vehicles inside a junction.
        """
        positions = positions or {}
        current = {v.actor_id: v for v in vehicle_speeds}
        held_up = [positions[v.actor_id] for v in vehicle_speeds
                   if v.category == config.AMBULANCE_CATEGORY and v.state != NORMAL
                   and v.actor_id in positions]
        detach, remove = [], []
        for actor_id, crash_time in list(self._crashed.items()):
            vehicle = current.get(actor_id)
            if (vehicle is None or actor_id not in removable_ids
                    or vehicle.category in config.TOW_EXEMPT_CATEGORIES):
                self._forget(actor_id)
                continue
            if actor_id in self._leaving:
                if now - self._leaving[actor_id] >= self._detach:
                    remove.append(vehicle)
                continue
            if vehicle.state == NORMAL:
                since = self._driving_since.setdefault(actor_id, now)
                if now - since >= self._forget_after:
                    self._forget(actor_id)
                continue
            self._driving_since.pop(actor_id, None)
            still_for = min(vehicle.stopped_for_s, now - crash_time)
            limit = self._limit_for(actor_id, positions, held_up)
            if vehicle.state == STOPPED and still_for >= limit:
                self._leaving[actor_id] = now
                detach.append(actor_id)
        detach += self._find_gridlock(current, now, removable_ids, positions, held_up,
                                      in_junction or {})
        return detach, remove

    def removed(self, actor_id):
        """Call after a vehicle was really taken out of the simulation."""
        self._forget(actor_id)
        self.reasons.pop(actor_id, None)
        self.towed_count += 1
