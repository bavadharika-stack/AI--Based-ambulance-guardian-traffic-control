"""Module 7 - Accident detection from real CARLA collision events.

Pieces:
  * CollisionSensorManager (CARLA side): attaches a sensor.other.collision to
    every tracked vehicle, removes sensors of vehicles that disappeared, and
    collects raw collision events into a thread-safe queue. The sensor
    callbacks run on CARLA's own thread, so they only copy numbers.
  * AccidentTracker (pure logic): turns raw collision events into accidents.
      - contacts weaker than COLLISION_MIN_INTENSITY are ignored
      - both vehicles of a crash report it, and one crash fires several
        events: all events of the same pair within the merge window are ONE
        accident, finalized once the contacts stop, with the peak intensity
      - a vehicle reported as hitting ITSELF is not an accident and is ignored
      - ACCIDENT_DETECTED is emitted immediately (for alerts),
        ACCIDENT_FINALIZED when the accident is saved: once the contacts stop,
        or after ACCIDENT_MAX_OPEN_S if they do not (a vehicle stuck against a
        pole). Later contacts of a saved accident do not create a new one; its
        record holds the event count and duration up to the moment of saving.
  * AccidentLog: appends finalized accidents to a CSV file.

A stopped or slow vehicle is never reported as an accident: only real
collision events create accident records.

Note: CARLA's collision event has no contact point, so the recorded location
is the reporting vehicle's position at the moment of impact.
"""

import csv
import logging
import math
import queue
from dataclasses import asdict, dataclass, fields
from datetime import datetime
from pathlib import Path
from typing import Optional

import config
from modules.vehicle_detection import classify_vehicle

logger = logging.getLogger(__name__)

DETECTED = "ACCIDENT_DETECTED"
FINALIZED = "ACCIDENT_FINALIZED"


# --------------------------------------------------------------------------
# Data and pure helpers
# --------------------------------------------------------------------------
@dataclass(frozen=True)
class RawCollision:
    """One collision event as reported by one vehicle's sensor."""
    sim_time: float          # simulation seconds
    owner_id: int            # the vehicle carrying the sensor
    owner_type: str
    other_id: int            # whatever it hit (vehicle, pedestrian, static object)
    other_type: str
    intensity: float         # magnitude of the normal impulse (N*s)
    x: float
    y: float
    z: float


def impulse_magnitude(ix, iy, iz):
    return math.sqrt(ix * ix + iy * iy + iz * iz)


def classify_severity(intensity, thresholds=None, other_type=None):
    if other_type in config.ACCIDENT_SURFACE_TYPES:
        return "MINOR"                  # a kerb strike, however hard the jolt
    t = config.ACCIDENT_SEVERITY if thresholds is None else thresholds
    if intensity >= t["severe"]:
        return "SEVERE"
    if intensity >= t["moderate"]:
        return "MODERATE"
    return "MINOR"


def participant_category(type_id):
    if type_id.startswith("vehicle."):
        return classify_vehicle(type_id)
    if type_id.startswith("walker."):
        return "pedestrian"
    if type_id.startswith("static."):
        return "static_object"
    return "other"


def _has_actor_id(type_id):
    """Vehicles and pedestrians have their own ids; static objects do not."""
    return type_id.startswith(("vehicle.", "walker."))


@dataclass(frozen=True)
class AccidentRecord:
    accident_id: str
    detected_at: str
    sim_time_s: float
    vehicle_1_id: int
    vehicle_1_type: str
    vehicle_1_category: str
    vehicle_2_id: Optional[int]          # None when a static object was hit
    vehicle_2_type: str
    vehicle_2_category: str
    x: float
    y: float
    z: float
    intensity: float
    severity: str
    collision_events: int
    duration_s: float


ACCIDENT_FIELDS = [f.name for f in fields(AccidentRecord)]


class AccidentLog:
    """Appends finalized accidents to a CSV file (header written once)."""

    def __init__(self, path=None):
        self.path = Path(config.ACCIDENT_LOG_FILE if path is None else path)

    def append(self, record):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        write_header = not self.path.exists() or self.path.stat().st_size == 0
        with self.path.open("a", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=ACCIDENT_FIELDS)
            if write_header:
                writer.writeheader()
            writer.writerow(asdict(record))

    def read_all(self):
        if not self.path.exists():
            return []
        with self.path.open(newline="", encoding="utf-8") as handle:
            return list(csv.DictReader(handle))


# --------------------------------------------------------------------------
# Accident logic (no CARLA needed)
# --------------------------------------------------------------------------
@dataclass
class _OpenAccident:
    accident_id: str
    detected_at: str
    first_time: float
    last_time: float
    v1: tuple                    # (id, type)
    v2: tuple                    # (id or None, type)
    x: float
    y: float
    z: float
    max_intensity: float
    count: int = 1
    saved: bool = False          # already written while the contact was still going on


class AccidentTracker:
    """Groups raw collision events into accidents."""

    def __init__(self, log=None, merge_window_s=None, min_intensity=None,
                 severity_thresholds=None, wall_clock=datetime.now, max_open_s=None):
        self._log = log
        self._window = (config.ACCIDENT_MERGE_WINDOW_S
                        if merge_window_s is None else merge_window_s)
        self._min_intensity = (config.COLLISION_MIN_INTENSITY
                               if min_intensity is None else min_intensity)
        self._max_open = (config.ACCIDENT_MAX_OPEN_S
                          if max_open_s is None else max_open_s)
        self._severity = severity_thresholds
        self._wall_clock = wall_clock
        self._open = {}
        self._counter = 0
        self.accidents = []          # finalized records, in order
        self.ignored_events = 0      # too weak, or a vehicle "hitting" itself

    @property
    def open_count(self):
        return len(self._open)

    # -- helpers ---------------------------------------------------------------
    @staticmethod
    def _pair_key(raw):
        other = raw.other_id if _has_actor_id(raw.other_type) else raw.other_type
        return frozenset((raw.owner_id, other))

    def _open_new(self, raw):
        wall = self._wall_clock()
        self._counter += 1
        owner = (raw.owner_id, raw.owner_type)
        other = (raw.other_id if _has_actor_id(raw.other_type) else None, raw.other_type)
        if raw.other_type.startswith("vehicle."):
            v1, v2 = sorted([owner, (raw.other_id, raw.other_type)], key=lambda p: p[0])
        else:
            v1, v2 = owner, other
        return _OpenAccident(
            accident_id=f"ACC-{wall:%Y%m%d-%H%M%S}-{self._counter:03d}",
            detected_at=wall.isoformat(timespec="seconds"),
            first_time=raw.sim_time, last_time=raw.sim_time, v1=v1, v2=v2,
            x=raw.x, y=raw.y, z=raw.z, max_intensity=raw.intensity)

    def _snapshot(self, acc):
        return AccidentRecord(
            accident_id=acc.accident_id, detected_at=acc.detected_at,
            sim_time_s=round(acc.first_time, 3),
            vehicle_1_id=acc.v1[0], vehicle_1_type=acc.v1[1],
            vehicle_1_category=participant_category(acc.v1[1]),
            vehicle_2_id=acc.v2[0], vehicle_2_type=acc.v2[1],
            vehicle_2_category=participant_category(acc.v2[1]),
            x=round(acc.x, 2), y=round(acc.y, 2), z=round(acc.z, 2),
            intensity=round(acc.max_intensity, 2),
            severity=classify_severity(acc.max_intensity, self._severity, acc.v2[1]),
            collision_events=acc.count,
            duration_s=round(acc.last_time - acc.first_time, 3))

    def _close(self, key, when):
        """The contacts of an accident stopped; returns 0 or 1 events."""
        acc = self._open.pop(key)
        return [] if acc.saved else [self._save(acc, when)]

    def _save(self, acc, when):
        acc.saved = True
        record = self._snapshot(acc)
        self.accidents.append(record)
        if self._log is not None:
            try:
                self._log.append(record)
            except OSError as exc:      # e.g. CSV open in Excel: keep the system running
                logger.error("Could not save accident %s to the log: %s",
                             record.accident_id, exc)
        logger.info("Accident %s finalized: intensity %.0f (%s), %d contact events",
                    record.accident_id, record.intensity, record.severity,
                    record.collision_events)
        return {"event": FINALIZED, "time": when, "record": record}

    # -- main operation ----------------------------------------------------------
    def update(self, raw_events, now):
        """Process raw collisions at simulation time `now`; returns event dicts."""
        events = []
        for raw in sorted(raw_events, key=lambda r: r.sim_time):
            if raw.intensity < self._min_intensity or raw.owner_id == raw.other_id:
                self.ignored_events += 1
                continue
            key = self._pair_key(raw)
            current = self._open.get(key)
            if current is not None and raw.sim_time - current.last_time > self._window:
                events += self._close(key, raw.sim_time)   # old accident ended
                current = None
            if current is None:
                current = self._open_new(raw)
                self._open[key] = current
                record = self._snapshot(current)
                events.append({"event": DETECTED, "time": now, "record": record})
                logger.warning(
                    "ACCIDENT %s: %s (id %s) and %s (id %s) at (%.1f, %.1f), intensity %.0f",
                    record.accident_id, record.vehicle_1_type, record.vehicle_1_id,
                    record.vehicle_2_type, record.vehicle_2_id, record.x, record.y,
                    record.intensity)
            else:
                current.last_time = max(current.last_time, raw.sim_time)
                current.max_intensity = max(current.max_intensity, raw.intensity)
                current.count += 1

        stale = [k for k, acc in self._open.items() if now - acc.last_time > self._window]
        for key in stale:
            events += self._close(key, now)
        for acc in self._open.values():
            if not acc.saved and now - acc.first_time >= self._max_open:
                events.append(self._save(acc, now))
        return events

    def flush(self, now):
        """Finalize every open accident (used at shutdown)."""
        return [event for key in list(self._open) for event in self._close(key, now)]


# --------------------------------------------------------------------------
# CARLA side: collision sensors
# --------------------------------------------------------------------------
class CollisionSensorManager:
    """Attaches collision sensors to vehicles and collects their raw events."""

    def __init__(self, world, client):
        import carla
        self._carla = carla
        self._world = world
        self._client = client
        self._blueprint = world.get_blueprint_library().find(
            config.COLLISION_SENSOR_BLUEPRINT)
        self._sensors = {}                  # vehicle actor id -> carla sensor
        self._queue = queue.Queue()

    @property
    def count(self):
        return len(self._sensors)

    def attached_ids(self):
        return set(self._sensors)

    def _make_callback(self, owner_id, owner_type):
        out = self._queue

        def on_collision(event):
            # Runs on CARLA's thread: copy plain numbers into the queue and nothing else.
            try:
                other = event.other_actor
                impulse = event.normal_impulse
                location = event.transform.location
                out.put(RawCollision(
                    sim_time=float(event.timestamp),
                    owner_id=owner_id, owner_type=owner_type,
                    other_id=other.id if other is not None else 0,
                    other_type=other.type_id if other is not None else "unknown",
                    intensity=impulse_magnitude(impulse.x, impulse.y, impulse.z),
                    x=location.x, y=location.y, z=location.z))
            except Exception:
                logger.debug("collision callback error", exc_info=True)

        return on_collision

    def attach(self, actor_id, type_id):
        """Attach a collision sensor to one vehicle; returns True on success."""
        if actor_id in self._sensors:
            return True
        vehicle = self._world.get_actor(actor_id)
        if vehicle is None:
            return False
        try:
            sensor = self._world.spawn_actor(self._blueprint, self._carla.Transform(),
                                             attach_to=vehicle)
        except RuntimeError as exc:
            logger.warning("Could not attach a collision sensor to %d: %s", actor_id, exc)
            return False
        sensor.listen(self._make_callback(actor_id, type_id))
        self._sensors[actor_id] = sensor
        logger.debug("Collision sensor attached to vehicle %d (%s)", actor_id, type_id)
        return True

    def sync(self, vehicles):
        """Attach sensors to new vehicles and remove them for vehicles that left."""
        current = {v.actor_id: v for v in vehicles}
        attached = [actor_id for actor_id, v in current.items()
                    if actor_id not in self._sensors and self.attach(actor_id, v.type_id)]
        stale = [actor_id for actor_id in self._sensors if actor_id not in current]
        if stale:
            self.detach(stale)
        return attached, stale

    def detach(self, actor_ids):
        sensor_ids = []
        for actor_id in actor_ids:
            sensor = self._sensors.pop(actor_id, None)
            if sensor is None:
                continue
            try:
                sensor.stop()
            except RuntimeError:
                pass                        # already gone together with its vehicle
            sensor_ids.append(sensor.id)
        if sensor_ids:
            try:
                # Errors for sensors that vanished with their parent are expected.
                self._client.apply_batch_sync(
                    [self._carla.command.DestroyActor(i) for i in sensor_ids])
            except RuntimeError as exc:
                logger.warning("Sensor cleanup problem: %s", exc)

    def drain(self):
        """Return all raw collisions received since the last call."""
        events = []
        while True:
            try:
                events.append(self._queue.get_nowait())
            except queue.Empty:
                return events

    def close(self):
        self.detach(list(self._sensors))