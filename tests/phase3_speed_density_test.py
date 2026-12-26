"""Phase 3 live test: speed monitoring and traffic density against real CARLA.

Spawns vehicles in four scenarios, samples speeds/density every 2 seconds,
checks the results, then destroys everything it spawned.

Run (CARLA server must be running, with no leftover vehicles):
    py -3.12 -m tests.phase3_speed_density_test
"""

import logging
import random
import sys

import carla

from modules.actor_cleanup import destroy_actors
from modules.carla_connection import CarlaConnectionError, connect, ensure_map
from modules.speed_monitoring import SpeedMonitor
from modules.traffic_density import HIGH, LOW, MEDIUM, classify_density
from modules.utils import setup_logging
from modules.vehicle_detection import VehicleDetector

logger = logging.getLogger("phase3_test")

SAMPLE_INTERVAL_S = 2.0
results = []


def check(name, condition, detail=""):
    results.append(bool(condition))
    logger.info("[%s] %s %s", "PASS" if condition else "FAIL", name, detail)


def spawn_vehicles(world, tm_port, count, autopilot):
    """Spawn up to `count` four-wheeled vehicles. Parked ones get the handbrake."""
    library = world.get_blueprint_library()
    blueprints = [bp for bp in library.filter("vehicle.*")
                  if bp.has_attribute("number_of_wheels")
                  and int(bp.get_attribute("number_of_wheels")) == 4]
    points = world.get_map().get_spawn_points()
    random.shuffle(points)

    spawned = []
    for point in points:
        if len(spawned) >= count:
            break
        actor = world.try_spawn_actor(random.choice(blueprints), point)
        if actor is None:
            continue
        if autopilot:
            actor.set_autopilot(True, tm_port)
        else:
            actor.apply_control(carla.VehicleControl(hand_brake=True))
        spawned.append(actor)
    return spawned


def destroy_all(client, world, tm_port, actors):
    """Safe cleanup: autopilot off -> tick -> one batch destroy (see actor_cleanup)."""
    destroy_actors(client, world, actors, tm_port)


def follow(world, actor):
    """Place the spectator camera above `actor` so the scenario is visible."""
    try:
        loc = actor.get_location()
        world.get_spectator().set_transform(carla.Transform(
            carla.Location(loc.x, loc.y, loc.z + 45.0), carla.Rotation(pitch=-75.0)))
    except RuntimeError:
        pass


def observe(world, detector, monitor, duration_s, follow_actor):
    """Sample detector + monitor + density for `duration_s` seconds.

    Uses world.wait_for_tick() instead of sleep(), so it never blocks longer
    than one simulator frame. Returns a list of (snapshot, density) samples.
    """
    samples = []
    start = world.wait_for_tick(10.0).timestamp.elapsed_seconds
    last_sample = None
    while True:
        elapsed = world.wait_for_tick(10.0).timestamp.elapsed_seconds - start
        if elapsed > duration_s:
            break
        if last_sample is not None and elapsed - last_sample < SAMPLE_INTERVAL_S:
            continue
        last_sample = elapsed

        detector.update()
        snapshot = monitor.update(detector.vehicles)
        density = classify_density(detector.count, snapshot.average_kmh)
        samples.append((snapshot, density))
        logger.info("  t=%4.1fs count=%-2d avg=%5.1f km/h stopped=%d slow=%d -> %s",
                    elapsed, detector.count, snapshot.average_kmh,
                    snapshot.stopped_count, snapshot.slow_count, density.level)
        if follow_actor is not None:
            follow(world, follow_actor)
    return samples


def print_vehicle_table(snapshot):
    logger.info("  Vehicle table (last sample):")
    for v in sorted(snapshot.vehicles, key=lambda item: item.actor_id)[:12]:
        logger.info("    id=%-5d %-10s %-34s %6.1f km/h  %s%s",
                    v.actor_id, v.category, v.type_id, v.speed_kmh, v.state,
                    "  LONG-STOPPED" if v.long_stopped else "")
    if len(snapshot.vehicles) > 12:
        logger.info("    ... and %d more", len(snapshot.vehicles) - 12)


def run_scenario(world, tm_port, detector, title, count, autopilot,
                 duration_s, long_stopped_after_s=30.0):
    logger.info("=== %s ===", title)
    actors = spawn_vehicles(world, tm_port, count, autopilot)
    logger.info("Spawned %d of %d requested vehicles", len(actors), count)
    world.wait_for_tick(10.0)
    monitor = SpeedMonitor(world, long_stopped_after_s=long_stopped_after_s)
    samples = observe(world, detector, monitor, duration_s,
                      actors[0] if actors else None)
    final_snapshot, final_density = samples[-1]
    print_vehicle_table(final_snapshot)
    return actors, samples, final_snapshot, final_density


def main():
    setup_logging()
    try:
        client, world = connect()
        world = ensure_map(client, world)
    except CarlaConnectionError as exc:
        logger.error("%s", exc)
        return 1

    tm = client.get_trafficmanager()
    tm_port = tm.get_port()
    detector = VehicleDetector(world, area=None)

    if detector.update().total != 0:
        logger.error("Vehicles already exist in the world (%d). Run "
                     "'py -3.12 -m modules.actor_cleanup' and try again.",
                     detector.count)
        return 1

    actors = []
    try:
        # Scenario 1: 3 moving vehicles -> LOW
        actors, samples, snap, density = run_scenario(
            world, tm_port, detector, "Scenario 1: 3 moving vehicles (expect LOW)",
            3, True, 10.0)
        check("S1 detected count == spawned", density.count == len(actors),
              f"(count={density.count})")
        check("S1 density is LOW", density.level == LOW, f"({density.reason})")
        destroy_all(client, world, tm_port, actors)
        detector.update()

        # Scenario 2: 8 moving vehicles -> MEDIUM (or HIGH if held at red lights)
        actors, samples, snap, density = run_scenario(
            world, tm_port, detector,
            "Scenario 2: 8 moving vehicles (expect MEDIUM, or HIGH if many stopped)",
            8, True, 14.0)
        check("S2 detected count == spawned", density.count == len(actors),
              f"(count={density.count})")
        check("S2 density is MEDIUM or HIGH", density.level in (MEDIUM, HIGH),
              f"({density.reason})")
        peak = max((v.speed_kmh for s, _ in samples for v in s.vehicles), default=0.0)
        check("S2 CARLA speeds read (some vehicle exceeded 5 km/h)", peak > 5.0,
              f"(peak speed {peak:.1f} km/h)")
        destroy_all(client, world, tm_port, actors)
        detector.update()

        # Scenario 3: 20 moving vehicles -> HIGH by count
        actors, samples, snap, density = run_scenario(
            world, tm_port, detector, "Scenario 3: 20 moving vehicles (expect HIGH)",
            20, True, 14.0)
        check("S3 at least 15 vehicles present", density.count >= 15,
              f"(count={density.count})")
        check("S3 density is HIGH", density.level == HIGH, f"({density.reason})")
        destroy_all(client, world, tm_port, actors)
        detector.update()

        # Scenario 4: 6 parked vehicles -> STOPPED, long-stopped, HIGH by speed
        actors, samples, snap, density = run_scenario(
            world, tm_port, detector,
            "Scenario 4: 6 parked vehicles (expect STOPPED, long-stopped, HIGH)",
            6, False, 10.0, long_stopped_after_s=5.0)
        check("S4 average speed below 1 km/h", snap.average_kmh < 1.0,
              f"(avg {snap.average_kmh:.2f} km/h)")
        check("S4 vehicles flagged long-stopped", len(snap.long_stopped_ids) >= 1,
              f"({len(snap.long_stopped_ids)} of {len(actors)})")
        check("S4 density is HIGH (low speed)", density.level == HIGH,
              f"({density.reason})")
        destroy_all(client, world, tm_port, actors)
        detector.update()

        check("cleanup: back to zero vehicles", detector.count == 0,
              f"(count={detector.count})")
    finally:
        destroy_all(client, world, tm_port, actors)
        logger.info("Cleanup done.")

    passed = sum(results)
    logger.info("RESULT: %d/%d checks passed", passed, len(results))
    return 0 if passed == len(results) else 1


if __name__ == "__main__":
    sys.exit(main())