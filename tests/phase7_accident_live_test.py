"""Phase 7 live test: collision sensors and accident records on the real map.

Scene: a parked VICTIM, a STRIKER 25 m behind it that drives straight into it,
and a parked BYSTANDER far away (a stopped vehicle must never be an accident).

Run (CARLA server running, no vehicles in the world):
    py -3.12 -X faulthandler -m tests.phase7_accident_live_test
"""

import logging
import math
import random
import sys

import carla

import config
from modules.accident_detection import (DETECTED, FINALIZED, AccidentLog,
                                        AccidentTracker, CollisionSensorManager)
from modules.actor_cleanup import destroy_actors
from modules.carla_connection import CarlaConnectionError, connect, ensure_map
from modules.traffic_signal import stop_offsets
from modules.utils import setup_logging
from modules.vehicle_detection import VehicleDetector

logger = logging.getLogger("phase7_test")

STEP_M = 5.0
GAP_M = 25.0
MAX_RUN_S = 40.0
AFTER_FINALIZE_S = 4.0          # keep watching this long to prove no duplicate appears
POLL_INTERVAL_S = 0.25
BYSTANDER_MIN_DISTANCE_M = 100.0
TEST_LOG = config.DATA_DIR / "accident_log_phase7_test.csv"

results = []


def check(name, condition, detail=""):
    results.append(bool(condition))
    logger.info("[%s] %s %s", "PASS" if condition else "FAIL", name, detail)


def tick(world):
    return world.wait_for_tick(10.0).timestamp.elapsed_seconds


def find_straight_spot(world):
    """A straight, junction-free lane stretch: returns (victim_wp, striker_wp) or None."""
    carla_map = world.get_map()
    points = carla_map.get_spawn_points()
    random.shuffle(points)
    for point in points:
        wp = carla_map.get_waypoint(point.location)
        if wp is None or wp.is_junction:
            continue
        stop = (wp.transform.location.x, wp.transform.location.y, wp.transform.rotation.yaw)
        current, ok = wp, True
        for _ in range(int(GAP_M / STEP_M)):
            previous = current.previous(STEP_M)
            if not previous:
                ok = False
                break
            current = previous[0]
            loc = current.transform.location
            _, lateral = stop_offsets(loc.x, loc.y, stop)
            if current.is_junction or lateral > 0.8:
                ok = False
                break
        if ok:
            return wp, current
    return None


def raised(transform, dz=0.3):
    return carla.Transform(
        carla.Location(transform.location.x, transform.location.y, transform.location.z + dz),
        transform.rotation)


def spawn_bystander(world, library, away_from):
    points = world.get_map().get_spawn_points()
    random.shuffle(points)
    blueprint = library.find("vehicle.dodge.charger_police")
    for point in points:
        if math.hypot(point.location.x - away_from.x,
                      point.location.y - away_from.y) < BYSTANDER_MIN_DISTANCE_M:
            continue
        actor = world.try_spawn_actor(blueprint, point)
        if actor is not None:
            actor.apply_control(carla.VehicleControl(hand_brake=True))
            return actor
    return None


def point_camera(world, location):
    world.get_spectator().set_transform(carla.Transform(
        carla.Location(location.x, location.y, location.z + 35.0), carla.Rotation(pitch=-80.0)))


def main():
    setup_logging()
    try:
        client, world = connect()
        world = ensure_map(client, world)
    except CarlaConnectionError as exc:
        logger.error("%s", exc)
        return 1

    detector = VehicleDetector(world, area=None)
    if detector.update().total != 0:
        logger.error("Vehicles already exist (%d). Run "
                     "'py -3.12 -m modules.actor_cleanup' and try again.", detector.count)
        return 1

    if TEST_LOG.exists():
        TEST_LOG.unlink()
    log = AccidentLog(TEST_LOG)
    tracker = AccidentTracker(log=log)
    sensors = CollisionSensorManager(world, client)
    library = world.get_blueprint_library()
    spawned = []
    now = 0.0

    try:
        # ---- scene ------------------------------------------------------------
        spot = find_straight_spot(world)
        check("found a straight lane stretch", spot is not None)
        if spot is None:
            return 1
        victim_wp, striker_wp = spot
        victim = world.try_spawn_actor(library.find("vehicle.audi.tt"),
                                       raised(victim_wp.transform))
        striker = world.try_spawn_actor(library.find("vehicle.tesla.model3"),
                                        raised(striker_wp.transform))
        if victim is None or striker is None:
            check("victim and striker spawned", False)
            for actor in (victim, striker):
                if actor is not None:
                    actor.destroy()
            return 1
        victim.apply_control(carla.VehicleControl(hand_brake=True))
        spawned += [victim, striker]
        bystander = spawn_bystander(world, library, victim.get_location())
        check("bystander spawned far from the crash site", bystander is not None)
        if bystander is not None:
            spawned.append(bystander)
        victim_loc = victim_wp.transform.location
        logger.info("Victim id=%d (Audi TT, parked) at (%.1f, %.1f); striker id=%d "
                    "(Tesla) %.0f m behind it; bystander id=%s (police, parked)",
                    victim.id, victim_loc.x, victim_loc.y, striker.id, GAP_M,
                    bystander.id if bystander else None)
        point_camera(world, victim_loc)
        tick(world)
        tick(world)

        # ---- sensors attach automatically ------------------------------------------
        detector.update()
        sensors.sync(detector.vehicles)
        check("collision sensors attached automatically to every vehicle",
              sensors.count == len(spawned) and sensors.attached_ids() == {a.id for a in spawned},
              f"({sensors.count} sensors for {len(spawned)} vehicles)")
        tick(world)

        # ---- the crash -------------------------------------------------------------------
        striker.apply_control(carla.VehicleControl(throttle=0.75))
        logger.info("Striker released: driving into the parked victim ...")
        t0 = tick(world)
        next_poll = t0
        all_raw, events = [], []
        first_contact = None
        detected_before_contact = 0
        finalized_at = None
        while True:
            now = tick(world)
            if now - t0 > MAX_RUN_S:
                logger.warning("Time limit reached.")
                break
            if now >= next_poll:
                next_poll = now + POLL_INTERVAL_S
                detector.update()
                sensors.sync(detector.vehicles)
            raws = sensors.drain()
            if raws:
                all_raw += raws
                if first_contact is None:
                    first_contact = now
                    striker.apply_control(carla.VehicleControl(brake=1.0, hand_brake=True))
                    logger.info("  t=%5.1fs first contact event -> striker braking",
                                now - t0)
            new_events = tracker.update(raws, now)
            for event in new_events:
                events.append(event)
                record = event["record"]
                if event["event"] == DETECTED and first_contact is None:
                    detected_before_contact += 1
                logger.info("  t=%5.1fs %-20s %s (%s) <-> %s (%s) at (%.1f, %.1f) "
                            "intensity=%.0f %s events=%d", now - t0, event["event"],
                            record.vehicle_1_id, record.vehicle_1_category,
                            record.vehicle_2_id, record.vehicle_2_category,
                            record.x, record.y, record.intensity, record.severity,
                            record.collision_events)
                if event["event"] == FINALIZED and finalized_at is None:
                    finalized_at = now
            if finalized_at is not None and now - finalized_at > AFTER_FINALIZE_S:
                break

        events += tracker.flush(now)

        # ---- analysis --------------------------------------------------------------------
        logger.info("=== Results: %d raw collision events, %d accident events ===",
                    len(all_raw), len(events))
        for raw in all_raw[:6]:
            logger.info("  raw: t=%.2f owner=%d %s hit %s intensity=%.0f", raw.sim_time,
                        raw.owner_id, raw.owner_type, raw.other_type, raw.intensity)
        detected = [e for e in events if e["event"] == DETECTED]
        finalized = [e for e in events if e["event"] == FINALIZED]

        check("no accident reported before the crash (parked vehicles are not accidents)",
              detected_before_contact == 0)
        check("real collision events received from the sensors", len(all_raw) >= 1,
              f"({len(all_raw)} events, reported by vehicle ids "
              f"{sorted({r.owner_id for r in all_raw})})")
        check("exactly one ACCIDENT_DETECTED alert", len(detected) == 1,
              f"({len(detected)} alerts)")
        record = finalized[0]["record"] if finalized else None
        ids = {record.vehicle_1_id, record.vehicle_2_id} if record else set()
        types = {record.vehicle_1_type, record.vehicle_2_type} if record else set()
        check("record names the striker and the victim with their types",
              ids == {striker.id, victim.id}
              and types == {"vehicle.tesla.model3", "vehicle.audi.tt"},
              f"(ids {sorted(ids)}, types {sorted(types)})" if record else "(no record)")
        distance = (math.hypot(record.x - victim_loc.x, record.y - victim_loc.y)
                    if record else math.inf)
        check("accident location is at the crash site (within 10 m of the victim)",
              distance <= 10.0, f"({distance:.1f} m away)")
        check("intensity comes from the real collision event",
              record is not None and record.intensity >= config.COLLISION_MIN_INTENSITY,
              f"(intensity {record.intensity:.0f}, severity {record.severity})"
              if record else "(no record)")
        check("one finalized record, no duplicate during the extra wait",
              len(finalized) == 1 and len(tracker.accidents) == 1,
              f"({len(finalized)} finalized, {tracker.open_count} still open)")
        check("the stopped bystander is in no accident",
              bystander is not None and all(
                  bystander.id not in (a.vehicle_1_id, a.vehicle_2_id)
                  for a in tracker.accidents) and len(tracker.accidents) == 1)
        rows = log.read_all()
        check("accident saved to CSV exactly once with matching data",
              len(rows) == 1 and record is not None
              and rows[0]["accident_id"] == record.accident_id
              and {int(rows[0]["vehicle_1_id"]), int(rows[0]["vehicle_2_id"])} == ids,
              f"({TEST_LOG})")

        # ---- sensors follow vehicles that disappear -------------------------------------------
        if bystander is not None:
            gone = [bystander]
            destroy_actors(client, world, gone)
            spawned.remove(bystander)
            detector.update()
            attached, stale = sensors.sync(detector.vehicles)
            tick(world)
            tick(world)
            sensor_actors = len(world.get_actors().filter("sensor.*"))
            check("sensor of a removed vehicle is cleaned up",
                  sensors.count == 2 and len(stale) == 1 and sensor_actors == 2,
                  f"(tracked sensors {sensors.count}, sensor actors in world {sensor_actors})")
        sensors.close()
        tick(world)
        tick(world)
        sensor_actors = len(world.get_actors().filter("sensor.*"))
        check("all sensors removed on close", sensors.count == 0 and sensor_actors == 0,
              f"(sensor actors left in world: {sensor_actors})")
    finally:
        sensors.close()
        destroy_actors(client, world, spawned)
        logger.info("Cleanup done.")

    detector.update()
    check("cleanup: back to zero vehicles", detector.count == 0,
          f"(count={detector.count})")
    passed = sum(results)
    logger.info("RESULT: %d/%d checks passed", passed, len(results))
    return 0 if passed == len(results) else 1


if __name__ == "__main__":
    sys.exit(main())