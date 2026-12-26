"""Module 1 - Vehicle detection.

Polls the CARLA world for vehicle actors, classifies them, and reports which
vehicles are new or have been removed since the previous update.

Design notes:
  * Vehicles are tracked in a dict keyed by CARLA actor id, so the same
    vehicle can never be counted twice.
  * update() never sleeps; the caller decides how often to call it.
  * classify_vehicle() and in_area() are pure functions, so they can be
    unit-tested without a running simulator.
"""

import logging
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional

import config

logger = logging.getLogger(__name__)


def classify_vehicle(type_id, number_of_wheels=None, rules=None):
    """Return a category string for a blueprint id such as 'vehicle.ford.ambulance'."""
    rules = config.VEHICLE_CLASS_RULES if rules is None else rules
    for category, keywords in rules:
        if any(keyword in type_id for keyword in keywords):
            return category
    try:
        if number_of_wheels is not None and int(number_of_wheels) == 2:
            return "two_wheeler"
    except (TypeError, ValueError):
        pass
    return "car"


def in_area(x, y, area):
    """True if (x, y) lies inside the rectangular area. area=None means everywhere."""
    if not area:
        return True
    return (area["x_min"] <= x <= area["x_max"]
            and area["y_min"] <= y <= area["y_max"])


@dataclass
class TrackedVehicle:
    actor_id: int
    type_id: str
    category: str
    first_seen: float
    last_seen: float
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    yaw: Optional[float] = None      # heading in degrees (None = unknown)
    length: float = 4.6
    width: float = 2.0


@dataclass
class DetectionResult:
    new: List[TrackedVehicle] = field(default_factory=list)
    removed: List[TrackedVehicle] = field(default_factory=list)
    total: int = 0


class VehicleDetector:
    """Tracks vehicles currently present in the monitored area."""

    def __init__(self, world, area=config.MONITOR_AREA):
        self._world = world
        self._area = area
        self._tracked: Dict[int, TrackedVehicle] = {}

    # -- queries ---------------------------------------------------------
    @property
    def count(self):
        return len(self._tracked)

    @property
    def vehicles(self):
        return list(self._tracked.values())

    def get(self, actor_id):
        return self._tracked.get(actor_id)

    def counts_by_category(self):
        counts = {}
        for vehicle in self._tracked.values():
            counts[vehicle.category] = counts.get(vehicle.category, 0) + 1
        return counts

    # -- main operation --------------------------------------------------
    def update(self):
        """Refresh the tracked set from the world and return what changed."""
        now = time.monotonic()
        result = DetectionResult()
        seen_ids = set()

        for actor in self._world.get_actors().filter(config.VEHICLE_FILTER):
            transform = actor.get_transform()
            location = transform.location
            if not in_area(location.x, location.y, self._area):
                continue

            seen_ids.add(actor.id)
            tracked = self._tracked.get(actor.id)
            if tracked is None:
                wheels = actor.attributes.get("number_of_wheels")
                tracked = TrackedVehicle(
                    actor_id=actor.id,
                    type_id=actor.type_id,
                    category=classify_vehicle(actor.type_id, wheels),
                    first_seen=now,
                    last_seen=now,
                )
                box = getattr(actor, "bounding_box", None)
                if box is not None and box.extent.x > 0 and box.extent.y > 0:
                    tracked.length, tracked.width = 2 * box.extent.x, 2 * box.extent.y
                self._tracked[actor.id] = tracked
                result.new.append(tracked)
                logger.debug("New vehicle %d (%s)", actor.id, tracked.type_id)
            tracked.last_seen = now
            tracked.x, tracked.y, tracked.z = location.x, location.y, location.z
            tracked.yaw = transform.rotation.yaw

        for actor_id in list(self._tracked):
            if actor_id not in seen_ids:
                result.removed.append(self._tracked.pop(actor_id))
                logger.debug("Vehicle %d removed", actor_id)

        result.total = len(self._tracked)
        return result

    def reset(self):
        self._tracked.clear()