"""Module 2 - Vehicle speed monitoring.

Reads vehicle velocities from CARLA, converts them to km/h, computes the
average speed and flags stopped / slow / long-stopped vehicles.

speed_kmh() and classify_motion() are pure functions (unit-testable offline).
update() never sleeps and accepts an optional `now` for deterministic tests.
"""

import logging
import math
import time
from dataclasses import dataclass, field
from typing import Dict, List

import config

logger = logging.getLogger(__name__)

STOPPED = "STOPPED"
SLOW = "SLOW"
NORMAL = "NORMAL"


def speed_kmh(vx, vy, vz=0.0):
    """Speed in km/h from a velocity vector in m/s (CARLA's get_velocity())."""
    return 3.6 * math.sqrt(vx * vx + vy * vy + vz * vz)


def classify_motion(speed, stopped_kmh=config.STOPPED_SPEED_KMH,
                    slow_kmh=config.SLOW_SPEED_KMH):
    """Return STOPPED, SLOW or NORMAL for a speed in km/h."""
    if speed < stopped_kmh:
        return STOPPED
    if speed < slow_kmh:
        return SLOW
    return NORMAL


@dataclass
class VehicleSpeed:
    actor_id: int
    type_id: str
    category: str
    speed_kmh: float
    state: str
    stopped_for_s: float = 0.0
    long_stopped: bool = False


@dataclass
class SpeedSnapshot:
    vehicles: List[VehicleSpeed] = field(default_factory=list)
    average_kmh: float = 0.0
    stopped_count: int = 0
    slow_count: int = 0
    long_stopped_ids: List[int] = field(default_factory=list)


class SpeedMonitor:
    """Computes speeds for the vehicles supplied by a VehicleDetector."""

    def __init__(self, world,
                 stopped_kmh=config.STOPPED_SPEED_KMH,
                 slow_kmh=config.SLOW_SPEED_KMH,
                 long_stopped_after_s=config.LONG_STOPPED_AFTER_S):
        self._world = world
        self._stopped_kmh = stopped_kmh
        self._slow_kmh = slow_kmh
        self._long_stopped_after_s = long_stopped_after_s
        self._stopped_since: Dict[int, float] = {}

    def update(self, vehicles, now=None):
        """Return a SpeedSnapshot for `vehicles` (a list of TrackedVehicle)."""
        now = time.monotonic() if now is None else now
        snapshot = SpeedSnapshot()
        ids = [v.actor_id for v in vehicles]
        if not ids:
            self._stopped_since.clear()
            return snapshot

        actors = {actor.id: actor for actor in self._world.get_actors(ids)}
        seen = set()

        for tracked in vehicles:
            actor = actors.get(tracked.actor_id)
            if actor is None:
                continue                      # destroyed since the last detection
            try:
                velocity = actor.get_velocity()
            except RuntimeError:
                continue                      # actor vanished mid-query

            seen.add(tracked.actor_id)
            speed = speed_kmh(velocity.x, velocity.y, velocity.z)
            state = classify_motion(speed, self._stopped_kmh, self._slow_kmh)

            if state == STOPPED:
                since = self._stopped_since.setdefault(tracked.actor_id, now)
                stopped_for = now - since
            else:
                self._stopped_since.pop(tracked.actor_id, None)
                stopped_for = 0.0

            long_stopped = (state == STOPPED
                            and stopped_for >= self._long_stopped_after_s)
            snapshot.vehicles.append(VehicleSpeed(
                actor_id=tracked.actor_id,
                type_id=tracked.type_id,
                category=tracked.category,
                speed_kmh=speed,
                state=state,
                stopped_for_s=stopped_for,
                long_stopped=long_stopped,
            ))

        for stale_id in set(self._stopped_since) - seen:
            del self._stopped_since[stale_id]

        speeds = [v.speed_kmh for v in snapshot.vehicles]
        snapshot.average_kmh = sum(speeds) / len(speeds) if speeds else 0.0
        snapshot.stopped_count = sum(1 for v in snapshot.vehicles if v.state == STOPPED)
        snapshot.slow_count = sum(1 for v in snapshot.vehicles if v.state == SLOW)
        snapshot.long_stopped_ids = [v.actor_id for v in snapshot.vehicles
                                     if v.long_stopped]
        return snapshot