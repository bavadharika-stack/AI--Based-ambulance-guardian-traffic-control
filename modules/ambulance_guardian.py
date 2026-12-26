"""Ambulance Guardian - what stands between the ambulance and its patient?

A green light does not help when the road itself is blocked. The Guardian looks
along the ambulance's own lane and names what is in the way:
    CRASH     a crashed vehicle            -> towed early (incident_clearance)
    JUNCTION  a vehicle blocking a junction -> moved away (incident_clearance)
    QUEUE     vehicles waiting in line     -> their light turns green early
    NONE      nothing
It also keeps the score of the whole run: distance, time, and what every second
of standing still was caused by. Pure logic, no CARLA.
"""

import math

import config
from modules.speed_monitoring import NORMAL, STOPPED

NONE, QUEUE, CRASH, JUNCTION = "NONE", "QUEUE", "CRASH", "JUNCTION"


def vehicles_ahead(ambulance, vehicles, look_ahead_m=None, half_width_m=None):
    """[(metres, vehicle)] in the ambulance's lane and direction, nearest first."""
    reach = config.GUARDIAN_LOOK_AHEAD_M if look_ahead_m is None else look_ahead_m
    width = config.GUARDIAN_LANE_HALF_WIDTH_M if half_width_m is None else half_width_m
    heading = math.radians(ambulance.yaw or 0.0)
    fx, fy = math.cos(heading), math.sin(heading)
    found = []
    for v in vehicles:
        if v.actor_id == ambulance.actor_id:
            continue
        dx, dy = v.x - ambulance.x, v.y - ambulance.y
        ahead, side = dx * fx + dy * fy, abs(dy * fx - dx * fy)
        same_way = math.cos(math.radians((v.yaw or 0.0)) - heading) > 0.5
        if 0 < ahead <= reach and side <= width and same_way:
            found.append((ahead, v))
    return sorted(found, key=lambda item: item[0])


class AmbulanceGuardian:
    def __init__(self):
        self._last = None
        self.seconds = 0.0
        self.metres = 0.0
        self.stopped_s = 0.0
        self.stopped_by = {}          # obstacle kind -> seconds of standing still
        self.junctions_passed = 0
        self.situations = []          # newest view, one dict per ambulance

    def update(self, vehicles, speeds, now, crashed=(), in_junction=None):
        """vehicles: tracked vehicles; speeds: [VehicleSpeed]; crashed: actor ids."""
        in_junction = in_junction or {}
        speed_of = {s.actor_id: s for s in speeds}
        step = 0.0 if self._last is None else max(0.0, now - self._last)
        self._last = now
        self.situations = []
        for ambulance in vehicles:
            own = speed_of.get(ambulance.actor_id)
            if ambulance.category != config.AMBULANCE_CATEGORY or own is None:
                continue
            slow = [(d, v) for d, v in vehicles_ahead(ambulance, vehicles)
                    if v.actor_id in speed_of and speed_of[v.actor_id].state != NORMAL]
            kind, cause = NONE, None
            if slow:
                kind, cause = QUEUE, slow[0][1]
                for _, v in slow:
                    if v.actor_id in crashed:
                        kind, cause = CRASH, v
                        break
                    if v.actor_id in in_junction and speed_of[v.actor_id].state == STOPPED:
                        kind, cause = JUNCTION, v
            stopped = own.state == STOPPED
            self.seconds += step
            self.metres += own.speed_kmh / 3.6 * step
            if stopped:
                self.stopped_s += step
                self.stopped_by[kind] = self.stopped_by.get(kind, 0.0) + step
            self.situations.append({
                "actor_id": ambulance.actor_id, "obstacle": kind, "vehicles": len(slow),
                "metres": round(slow[0][0]) if slow else None, "stopped": stopped,
                "cause_id": None if cause is None else cause.actor_id,
                "cause_type": None if cause is None else cause.type_id,
                "junction": in_junction.get(cause.actor_id) if cause else None})

    def report(self):
        """The score so far (plain numbers, for the dashboard and the run summary)."""
        return {"seconds": round(self.seconds, 1), "metres": round(self.metres),
                "average_kmh": (round(self.metres / self.seconds * 3.6, 1)
                                if self.seconds else 0.0),
                "stopped_s": round(self.stopped_s, 1),
                "stopped_by": {k: round(v, 1) for k, v in self.stopped_by.items()},
                "junctions_passed": self.junctions_passed}
