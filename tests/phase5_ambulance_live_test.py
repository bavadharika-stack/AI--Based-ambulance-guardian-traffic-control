"""Phase 5 live test: ambulance detection and tracking on the real Town10HD_Opt map.

Run (CARLA server running, no vehicles in the world):
    py -3.12 -X faulthandler -m tests.phase5_ambulance_live_test
"""

import logging
import math
import random
import sys
from collections import namedtuple

import carla

from modules.actor_cleanup import destroy_actors
from modules.ambulance_detection import (APPROACHING, MOVING_AWAY, AmbulanceTracker,
                                         CarlaAmbulanceSource, intersection_center)
from modules.carla_connection import CarlaConnectionError, connect, ensure_map
from modules.traffic_signal import discover_intersections
from modules.utils import setup_logging
from modules.vehicle_detection import VehicleDetector

logger = logging.getLogger("phase5_test")

BACK_DISTANCES_M = (70.0, 60.0, 50.0)   # how far behind the stop line to start
STEP_M = 5.0
MAX_RUN_S = 60.0
SAMPLE_INTERVAL_S = 0.25
LOG_INTERVAL_S = 1.0
AWAY_SAMPLES_TO_STOP = 6                # ~1.5 s of MOVING_AWAY ends the run
DISTRACTOR_MIN_DISTANCE_M = 80.0
DISTRACTORS = ["vehicle.tesla.model3", "vehicle.audi.tt", "vehicle.dodge.charger_police"]

Record = namedtuple("Record", "t dist_target trend_target rate_target inter_all "
                              "dist_all trend_all in_range")
results = []


def check(name, condition, detail=""):
    results.append(bool(condition))
    logger.info("[%s] %s %s", "PASS" if condition else "FAIL", name, detail)


def tick(world):
    return world.wait_for_tick(10.0).timestamp.elapsed_seconds


def candidate_approaches(intersections, light_actors, centres):
    """Yield (intersection, light_id, start_waypoint, back_m) for clean approaches.

    Clean = along the whole way from the start point to the stop line, the target
    intersection is strictly the nearest one and within 100 m, and the start is
    at least 40 m from it.
    """
    for inter in intersections:
        tx, ty = centres[inter.name]
        others = [c for name, c in centres.items() if name != inter.name]
        for light in inter.lights:
            stops = light_actors[light.light_id].get_stop_waypoints()
            if not stops:
                continue
            stop_wp = stops[0]
            for back in BACK_DISTANCES_M:
                starts = stop_wp.previous(back)
                if not starts:
                    continue
                start = starts[0]
                path, wp, travelled = [start], start, 0.0
                while travelled + STEP_M < back:
                    following = wp.next(STEP_M)
                    if not following:
                        break
                    wp = following[0]
                    travelled += STEP_M
                    path.append(wp)
                path.append(stop_wp)

                clean = True
                for point in path:
                    loc = point.transform.location
                    d_target = math.hypot(loc.x - tx, loc.y - ty)
                    d_other = min((math.hypot(loc.x - ox, loc.y - oy) for ox, oy in others),
                                  default=math.inf)
                    if d_target >= d_other or d_target > 100.0:
                        clean = False
                        break
                loc = start.transform.location
                if clean and math.hypot(loc.x - tx, loc.y - ty) >= 40.0:
                    yield inter, light.light_id, start, back


def spawn_ambulance(world, tm, tm_port, candidates):
    blueprint = world.get_blueprint_library().find("vehicle.ford.ambulance")
    for inter, light_id, start, back in candidates:
        loc = start.transform.location
        transform = carla.Transform(carla.Location(loc.x, loc.y, loc.z + 0.5),
                                    start.transform.rotation)
        actor = world.try_spawn_actor(blueprint, transform)
        if actor is None:
            continue
        actor.set_autopilot(True, tm_port)
        tm.ignore_lights_percentage(actor, 100.0)           # test only (see Phase 6)
        tm.vehicle_percentage_speed_difference(actor, -20.0)
        return actor, inter, light_id, back
    return None


def spawn_distractors(world, tm_port, centre):
    library = world.get_blueprint_library()
    points = world.get_map().get_spawn_points()
    random.shuffle(points)
    spawned = []
    for blueprint_id in DISTRACTORS:
        blueprint = library.find(blueprint_id)
        for point in points:
            loc = point.location
            if math.hypot(loc.x - centre[0], loc.y - centre[1]) < DISTRACTOR_MIN_DISTANCE_M:
                continue
            actor = world.try_spawn_actor(blueprint, point)
            if actor is not None:
                actor.set_autopilot(True, tm_port)
                spawned.append(actor)
                points.remove(point)
                break
    return spawned


def follow(world, actor):
    try:
        loc = actor.get_location()
        world.get_spectator().set_transform(carla.Transform(
            carla.Location(loc.x, loc.y, loc.z + 40.0), carla.Rotation(pitch=-75.0)))
    except RuntimeError:
        pass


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

    tm = client.get_trafficmanager()
    tm_port = tm.get_port()
    intersections, light_actors = discover_intersections(world)
    centres = {i.name: intersection_center(i) for i in intersections}
    logger.info("Intersection centres (estimated from stop lines):")
    for name, (cx, cy) in sorted(centres.items()):
        logger.info("  %-6s (%.1f, %.1f)", name, cx, cy)

    spawned = []
    ambulance = None
    try:
        found = spawn_ambulance(world, tm, tm_port,
                                candidate_approaches(intersections, light_actors, centres))
        check("ambulance spawned on a clean approach", found is not None)
        if found is None:
            return 1
        ambulance, target, light_id, back = found
        spawned.append(ambulance)
        logger.info("Ambulance id=%d spawned %.0f m behind the stop line of light %d (%s)",
                    ambulance.id, back, light_id, target.name)
        spawned += spawn_distractors(world, tm_port, centres[target.name])
        logger.info("Spawned %d distractor vehicles (car, sports car, police)",
                    len(spawned) - 1)

        tracker_all = AmbulanceTracker(intersections)
        tracker_target = AmbulanceTracker([target])
        source = CarlaAmbulanceSource(detector)

        tick(world)
        tick(world)

        records, events, obs_counts = [], [], []
        seen_approach = False
        away_run = 0
        t0 = tick(world)
        next_sample = next_log = t0
        while True:
            now = tick(world)
            if now - t0 > MAX_RUN_S:
                logger.warning("Time limit reached before the ambulance moved away.")
                break
            if now < next_sample:
                continue
            next_sample = now + SAMPLE_INTERVAL_S

            detector.update()
            observations = source.observe()
            obs_counts.append(len(observations))
            statuses_all, events_all = tracker_all.update(observations, now)
            statuses_target, _ = tracker_target.update(observations, now)
            events += events_all
            if not statuses_all or not statuses_target:
                continue

            a, b = statuses_all[0], statuses_target[0]
            records.append(Record(now - t0, b.distance_m, b.trend, b.rate_mps,
                                  a.intersection, a.distance_m, a.trend, a.in_range))
            follow(world, ambulance)
            if now >= next_log:
                next_log = now + LOG_INTERVAL_S
                logger.info("  t=%4.1fs  %s: dist=%6.1f m %-11s rate=%s | all-intersection "
                            "view: %s dist=%.1f m %s",
                            now - t0, target.name, b.distance_m, b.trend,
                            f"{b.rate_mps:+.1f} m/s" if b.rate_mps is not None else "n/a",
                            a.intersection, a.distance_m, a.trend)

            seen_approach = seen_approach or b.trend == APPROACHING
            away_run = away_run + 1 if (seen_approach and b.trend == MOVING_AWAY) else 0
            if away_run >= AWAY_SAMPLES_TO_STOP:
                break

        # ---- Analysis ---------------------------------------------------------
        logger.info("=== Results (%d samples) ===", len(records))
        check("source reported only the ambulance (not cars or police)",
              obs_counts and all(n == 1 for n in obs_counts),
              f"(observations per sample: min={min(obs_counts, default=0)}, "
              f"max={max(obs_counts, default=0)})")
        detected = [e for e in events if e["event"] == "AMBULANCE_DETECTED"]
        check("AMBULANCE_DETECTED fired exactly once for it",
              len(detected) == 1 and detected[0]["actor_id"] == ambulance.id,
              f"({len(detected)} events)")
        if records:
            first = records[0]
            check("first status: in range and nearest intersection identified",
                  first.in_range and first.inter_all == target.name,
                  f"(reported {first.inter_all} at {first.dist_all:.1f} m, expected {target.name})")
        else:
            check("first status: in range and nearest intersection identified", False,
                  "(no samples recorded)")

        approach = [r for r in records if r.trend_target == APPROACHING]
        check("APPROACHING detected", bool(approach),
              f"({len(approach)} samples)")
        check("all-intersection tracker also chose the target while approaching",
              any(r.inter_all == target.name for r in approach))
        min_dist = min((r.dist_target for r in records), default=math.inf)
        check("closest approach within 30 m of the estimated centre", min_dist < 30.0,
              f"(closest {min_dist:.1f} m)")
        first_idx = next((i for i, r in enumerate(records)
                          if r.trend_target == APPROACHING), None)
        away_after = first_idx is not None and any(
            r.trend_target == MOVING_AWAY for r in records[first_idx:])
        check("MOVING_AWAY detected after passing the intersection", away_after)

        # ---- Remove the ambulance: the LOST event must follow --------------------
        ambulance_list = [ambulance]
        destroy_actors(client, world, ambulance_list, tm_port)
        spawned.remove(ambulance)
        now = tick(world)
        detector.update()
        observations = source.observe()
        _, lost_events = tracker_all.update(observations, now)
        lost = [e for e in lost_events if e["event"] == "AMBULANCE_LOST"]
        check("AMBULANCE_LOST fired after it was removed",
              len(lost) == 1 and lost[0]["actor_id"] == ambulance.id and not observations)
    finally:
        destroy_actors(client, world, spawned, tm_port)
        logger.info("Cleanup done.")

    detector.update()
    check("cleanup: back to zero vehicles", detector.count == 0,
          f"(count={detector.count})")
    passed = sum(results)
    logger.info("RESULT: %d/%d checks passed", passed, len(results))
    return 0 if passed == len(results) else 1


if __name__ == "__main__":
    sys.exit(main())