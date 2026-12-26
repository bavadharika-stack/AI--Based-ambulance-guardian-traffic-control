"""Phase 2 live test: spawn vehicles in CARLA, verify detection, counting,
removal and category classification, then clean everything up.

Run (CARLA server must be running):  py -3.12 -m tests.phase2_vehicle_test
"""

import logging
import random
import sys

from modules.carla_connection import CarlaConnectionError, connect, ensure_map
from modules.utils import setup_logging
from modules.vehicle_detection import VehicleDetector

logger = logging.getLogger("phase2_test")

BATCH_A = ["vehicle.tesla.model3", "vehicle.audi.tt",
           "vehicle.volkswagen.t2", "vehicle.carlamotors.carlacola"]
BATCH_B = ["vehicle.ford.ambulance", "vehicle.dodge.charger_police"]

results = []


def check(name, condition, detail=""):
    results.append(bool(condition))
    logger.info("[%s] %s %s", "PASS" if condition else "FAIL", name, detail)


def spawn(world, tm_port, blueprint_ids, spawn_points):
    library = world.get_blueprint_library()
    spawned = []
    for bp_id in blueprint_ids:
        matches = library.filter(bp_id)
        if not matches:
            logger.warning("Blueprint not found: %s", bp_id)
            continue
        while spawn_points:
            actor = world.try_spawn_actor(matches[0], spawn_points.pop())
            if actor is not None:
                actor.set_autopilot(True, tm_port)
                spawned.append(actor)
                break
    return spawned


def settle(world):
    """Let the server publish a couple of ticks so actor lists are up to date."""
    world.wait_for_tick(10.0)
    world.wait_for_tick(10.0)


def log_events(result):
    for v in result.new:
        logger.info("  NEW     id=%-5d %-12s %s", v.actor_id, v.category, v.type_id)
    for v in result.removed:
        logger.info("  REMOVED id=%-5d %-12s %s", v.actor_id, v.category, v.type_id)


def main():
    setup_logging()
    try:
        client, world = connect()
        world = ensure_map(client, world)
    except CarlaConnectionError as exc:
        logger.error("%s", exc)
        return 1

    tm = client.get_trafficmanager()
    spawn_points = world.get_map().get_spawn_points()
    random.shuffle(spawn_points)
    detector = VehicleDetector(world, area=None)
    spawned = []

    try:
        # 1. Baseline
        logger.info("--- Step 1: baseline ---")
        baseline = detector.update().total
        logger.info("Vehicles already present: %d", baseline)

        # 2. First spawn batch
        logger.info("--- Step 2: spawn batch A (%d vehicles) ---", len(BATCH_A))
        batch_a = spawn(world, tm.get_port(), BATCH_A, spawn_points)
        spawned += batch_a
        settle(world)
        result = detector.update()
        log_events(result)
        check("batch A all detected as new", len(result.new) == len(batch_a),
              f"(spawned {len(batch_a)}, detected {len(result.new)})")
        check("count matches", detector.count == baseline + len(batch_a),
              f"(count={detector.count})")

        # 3. No double counting
        logger.info("--- Step 3: repeat update, nothing should be new ---")
        result = detector.update()
        check("no double counting", len(result.new) == 0 and
              detector.count == baseline + len(batch_a))

        # 4. Second batch: ambulance + police
        logger.info("--- Step 4: spawn batch B (ambulance, police) ---")
        batch_b = spawn(world, tm.get_port(), BATCH_B, spawn_points)
        spawned += batch_b
        settle(world)
        result = detector.update()
        log_events(result)
        categories = detector.counts_by_category()
        logger.info("Categories: %s", categories)
        check("ambulance classified", categories.get("ambulance", 0) >= 1)
        check("police classified", categories.get("police", 0) >= 1)
        check("count after batch B", detector.count == baseline + len(spawned),
              f"(count={detector.count})")

        # 5. Remove two vehicles
        logger.info("--- Step 5: destroy two vehicles ---")
        to_remove = spawned[:2]
        removed_ids = {a.id for a in to_remove}
        for actor in to_remove:
            actor.destroy()
            spawned.remove(actor)
        settle(world)
        result = detector.update()
        log_events(result)
        check("removal detected", {v.actor_id for v in result.removed} == removed_ids)
        check("count after removal", detector.count == baseline + len(spawned),
              f"(count={detector.count})")

        # 6. Remove the rest
        logger.info("--- Step 6: destroy remaining test vehicles ---")
        for actor in spawned:
            actor.destroy()
        spawned.clear()
        settle(world)
        detector.update()
        check("back to baseline", detector.count == baseline,
              f"(count={detector.count}, baseline={baseline})")
    finally:
        for actor in spawned:
            try:
                actor.destroy()
            except RuntimeError:
                pass
        logger.info("Cleanup done.")

    passed = sum(results)
    logger.info("RESULT: %d/%d checks passed", passed, len(results))
    return 0 if passed == len(results) else 1


if __name__ == "__main__":
    sys.exit(main())