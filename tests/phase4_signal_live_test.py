"""Phase 4 live test: adaptive traffic signals on the real Town10HD_Opt lights.

1. Discovers the intersections and checks their phases.
2. Parks a queue of vehicles behind one stop line (to test adaptive green time).
3. Takes control of all lights for RUN_S seconds, reading the REAL light states
   from CARLA every CHECK_INTERVAL_S and failing on any conflicting greens.
4. Releases control and checks CARLA's own cycle resumes.
5. Cleans up everything it spawned.

Run (CARLA server running, no vehicles in the world):
    py -3.12 -X faulthandler -m tests.phase4_signal_live_test
"""

import logging
import sys

import carla

from modules.actor_cleanup import destroy_actors
from modules.carla_connection import CarlaConnectionError, connect, ensure_map
from modules.traffic_signal import (CarlaLightDriver, SignalManager,
                                    SignalSettings, discover_intersections)
from modules.utils import setup_logging
from modules.vehicle_detection import VehicleDetector

logger = logging.getLogger("phase4_test")

RUN_S = 75.0
CHECK_INTERVAL_S = 0.2
DETECT_INTERVAL_S = 0.5
REPORT_INTERVAL_S = 20.0
RELEASE_OBSERVE_S = 35.0
QUEUE_DISTANCES_M = (6.0, 12.0, 18.0, 24.0)    # behind the stop line

results = []


def check(name, condition, detail=""):
    results.append(bool(condition))
    logger.info("[%s] %s %s", "PASS" if condition else "FAIL", name, detail)


def tick(world):
    """Wait for the next simulator frame; returns simulation time in seconds."""
    return world.wait_for_tick(10.0).timestamp.elapsed_seconds


def read_states(light_actors):
    return {light_id: str(actor.get_state()) for light_id, actor in light_actors.items()}


def conflicting_intersections(intersections, states):
    """Names of intersections where two different phases show green/yellow together."""
    bad = []
    for inter in intersections:
        active = {phase.index for phase in inter.phases
                  if any(states[lid] in ("Green", "Yellow") for lid in phase.light_ids)}
        if len(active) > 1:
            bad.append(inter.name)
    return bad


def spawn_queue(world, light_actors, light_id):
    """Park vehicles on the lane behind the first stop waypoint of `light_id`."""
    spawned = []
    stop_waypoints = light_actors[light_id].get_stop_waypoints()
    if not stop_waypoints:
        return spawned
    blueprint = world.get_blueprint_library().filter("vehicle.tesla.model3")[0]
    for distance in QUEUE_DISTANCES_M:
        behind = stop_waypoints[0].previous(distance)
        if not behind:
            continue
        transform = behind[0].transform
        transform.location.z += 0.5
        actor = world.try_spawn_actor(blueprint, transform)
        if actor is not None:
            actor.apply_control(carla.VehicleControl(hand_brake=True))
            spawned.append(actor)
    return spawned


def point_camera_at(world, intersection):
    cx = sum(l.x for l in intersection.lights) / len(intersection.lights)
    cy = sum(l.y for l in intersection.lights) / len(intersection.lights)
    world.get_spectator().set_transform(carla.Transform(
        carla.Location(cx, cy, 45.0), carla.Rotation(pitch=-70.0)))


def log_snapshot(manager, now, start):
    logger.info("  --- signal status at t=%.0fs ---", now - start)
    for snap in manager.snapshot(now):
        logger.info("    %-6s %-8s phase=%-6s left=%4.1fs queued=%s",
                    snap["intersection"], snap["state"], snap["phase"],
                    snap["seconds_left"], snap["queued"])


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

    settings = SignalSettings()
    intersections, light_actors = discover_intersections(world, settings.phase_mode)
    check("5 intersections discovered", len(intersections) == 5,
          f"(found {len(intersections)})")
    check("every intersection has 2 phases", all(len(i.phases) == 2 for i in intersections),
          f"({[len(i.phases) for i in intersections]})")
    if not intersections or any(len(i.phases) < 2 for i in intersections):
        logger.error("Unexpected phase structure; stopping before touching the lights.")
        return 1

    driver = CarlaLightDriver(light_actors)
    manager = SignalManager(intersections, driver, settings)
    target = intersections[0]
    target_phase, other_phase = target.phases[0], target.phases[1]
    spawned = []

    try:
        # ---- Park a queue at INT-1, phase 0 --------------------------------
        spawned = spawn_queue(world, light_actors, target_phase.light_ids[0])
        logger.info("Parked %d of %d queue vehicles behind light %d (%s, %s)",
                    len(spawned), len(QUEUE_DISTANCES_M), target_phase.light_ids[0],
                    target.name, target_phase.name)
        point_camera_at(world, target)
        tick(world)
        tick(world)
        detector.update()

        # ---- Take control ---------------------------------------------------
        start = tick(world)
        manager.take_control(start)
        logger.info("=== Signal control active for %.0f s ===", RUN_S)

        events = []
        samples = conflict_samples = 0
        conflict_names = set()
        frozen_checked = frozen_ok = False
        next_check = start + 0.6
        next_detect = start
        next_report = start + REPORT_INTERVAL_S

        while True:
            now = tick(world)
            if now - start > RUN_S:
                break
            if now >= next_detect:
                detector.update()
                next_detect = now + DETECT_INTERVAL_S

            for event in manager.update(now, detector.vehicles):
                events.append(event)
                if event["event"] == "GREEN":
                    logger.info("  t=%5.1fs %-6s -> GREEN %-6s for %4.1fs queued=%s",
                                event["time"] - start, event["intersection"],
                                event["phase"], event["green_s"], event["queued"])

            if now >= next_check:
                next_check = now + CHECK_INTERVAL_S
                states = read_states(light_actors)
                samples += 1
                bad = conflicting_intersections(intersections, states)
                if bad:
                    conflict_samples += 1
                    conflict_names.update(bad)
                    logger.error("CONFLICT at t=%.1fs in %s: %s", now - start, bad, states)
                if not frozen_checked and now - start > 5.0:
                    frozen_checked = True
                    frozen_ok = all(a.is_frozen() for a in light_actors.values())
            if now >= next_report:
                next_report = now + REPORT_INTERVAL_S
                log_snapshot(manager, now, start)

        # ---- Analyse the controlled period ---------------------------------
        greens = [e for e in events if e["event"] == "GREEN"]
        check("lights frozen while under our control", frozen_ok)
        check("no conflicting greens on the real lights",
              conflict_samples == 0 and samples > 100,
              f"({samples} samples, {conflict_samples} conflicts {sorted(conflict_names)})")
        missing = [f"{i.name}/{p.name}" for i in intersections for p in i.phases
                   if not any(e["intersection"] == i.name and e["phase"] == p.name
                              for e in greens)]
        check("every phase of every intersection received a green", not missing,
              f"(missing: {missing})" if missing else f"({len(greens)} green phases)")
        check("green times within min/max limits",
              greens and all(settings.min_green_s <= e["green_s"] <= settings.max_green_s
                             for e in greens))

        target_greens = [e for e in greens if e["intersection"] == target.name
                         and e["phase"] == target_phase.name]
        other_greens = [e for e in greens if e["intersection"] == target.name
                        and e["phase"] == other_phase.name]
        queued_seen = max((e["queued"][0] for e in target_greens), default=0)
        green_seen = max((e["green_s"] for e in target_greens), default=0.0)
        other_green = max((e["green_s"] for e in other_greens), default=0.0)
        check("queue geometry counts the parked vehicles",
              len(spawned) >= 2 and queued_seen >= len(spawned),
              f"(parked {len(spawned)}, controller counted {queued_seen})")
        check("green time extended for the queued approach",
              len(spawned) >= 2 and green_seen > settings.min_green_s,
              f"({target_phase.name}: {green_seen:.1f}s vs "
              f"{other_phase.name}: {other_green:.1f}s, minimum {settings.min_green_s:.0f}s)")

        # ---- Release and watch CARLA's own cycle resume ---------------------
        logger.info("=== Releasing control; watching CARLA's own cycle for %.0f s ===",
                    RELEASE_OBSERVE_S)
        manager.release()
        seen = {light_id: set() for light_id in light_actors}
        t0 = tick(world)
        next_read = t0
        while True:
            now = tick(world)
            if now - t0 > RELEASE_OBSERVE_S:
                break
            if now >= next_read:
                next_read = now + 0.5
                for light_id, state in read_states(light_actors).items():
                    seen[light_id].add(state)

        check("lights unfrozen after release",
              not any(a.is_frozen() for a in light_actors.values()))
        stuck = [i.name for i in intersections
                 if not any(len(seen[l.light_id]) >= 2 for l in i.lights)]
        check("CARLA's own cycle is running again at every intersection", not stuck,
              f"(not cycling: {stuck})" if stuck else "")
        final = read_states(light_actors)
        for inter in intersections:
            active = [l.light_id for l in inter.lights if final[l.light_id] != "Red"]
            logger.info("  after release %-6s non-red lights: %s", inter.name, active)
    finally:
        if manager.active:
            manager.release()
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