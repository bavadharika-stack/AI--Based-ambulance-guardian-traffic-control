"""Phase 6 live test: ambulance priority on the real Town10HD_Opt traffic lights.

Sequence:
  1. Take control of all lights; wait until the chosen intersection shows the
     OTHER phase's fresh green (so the ambulance's light is red).
  2. Spawn an ambulance ~70 m behind a stop line. It OBEYS traffic lights.
  3. Run detection + priority + signals together and watch the real light states.
  4. After the ambulance passes: priority is released, the normal cycle resumes.

Run (CARLA server running, no vehicles in the world):
    py -3.12 -X faulthandler -m tests.phase6_emergency_live_test
"""

import logging
import math
import sys
from collections import namedtuple

import carla

import config
from modules.actor_cleanup import destroy_actors
from modules.ambulance_detection import CarlaAmbulanceSource, intersection_center
from modules.carla_connection import CarlaConnectionError, connect, ensure_map
from modules.emergency_priority import EmergencyPriorityManager
from modules.traffic_signal import (CarlaLightDriver, SignalManager, SignalSettings,
                                    discover_intersections, stop_offsets)
from modules.utils import setup_logging
from modules.vehicle_detection import VehicleDetector
from tests.phase4_signal_live_test import conflicting_intersections, read_states
from tests.phase5_ambulance_live_test import candidate_approaches

logger = logging.getLogger("phase6_test")

STEP_M = 5.0
MAX_RUN_S = 90.0
SETUP_TIMEOUT_S = 60.0
DETECT_INTERVAL_S = 0.25
SAMPLE_INTERVAL_S = 0.2
LOG_INTERVAL_S = 1.0

Sample = namedtuple("Sample", "t along lateral speed state")
results = []


def check(name, condition, detail=""):
    results.append(bool(condition))
    logger.info("[%s] %s %s", "PASS" if condition else "FAIL", name, detail)


def tick(world):
    return world.wait_for_tick(10.0).timestamp.elapsed_seconds


def detail(event):
    parts = []
    for key in ("actor_id", "reason", "target_phase", "green_s", "distance_m", "priority"):
        if key in event:
            value = event[key]
            parts.append(f"{key}={value:.1f}" if isinstance(value, float) else f"{key}={value}")
    return " ".join(parts)


def approach_is_straight(light_actor, start, back, max_lateral_m=3.0):
    """True if the road from `start` to the stop line stays within the lane's straight extension."""
    stops = light_actor.get_stop_waypoints()
    if not stops:
        return False
    sw = stops[0]
    stop = (sw.transform.location.x, sw.transform.location.y, sw.transform.rotation.yaw)
    wp, travelled = start, 0.0
    while True:
        loc = wp.transform.location
        _, lateral = stop_offsets(loc.x, loc.y, stop)
        if lateral > max_lateral_m:
            return False
        if travelled + STEP_M >= back:
            return True
        following = wp.next(STEP_M)
        if not following:
            return False
        wp, travelled = following[0], travelled + STEP_M


def wait_until_other_phase_is_green(world, manager, target_name, ambulance_phase):
    """Run the signals until `target_name` shows a fresh green of a different phase."""
    begin = tick(world)
    while True:
        now = tick(world)
        if now - begin > SETUP_TIMEOUT_S:
            return None
        manager.update(now, [])
        snap = next(s for s in manager.snapshot(now) if s["intersection"] == target_name)
        if (snap["state"] == "GREEN" and snap["phase"] != ambulance_phase
                and snap["seconds_left"] >= 6.0):
            return now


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
    settings = SignalSettings()
    intersections, light_actors = discover_intersections(world, settings.phase_mode)
    centres = {i.name: intersection_center(i) for i in intersections}
    driver = CarlaLightDriver(light_actors)
    manager = SignalManager(intersections, driver, settings)
    emergency = EmergencyPriorityManager(manager, intersections)
    source = CarlaAmbulanceSource(detector)

    spawned = []
    now = 0.0
    manager.take_control(tick(world))
    try:
        # ---- 1+2. choose an approach, set the scene, spawn the ambulance -----------
        blueprint = world.get_blueprint_library().find("vehicle.ford.ambulance")
        chosen = None
        for inter, light_id, start, back in candidate_approaches(
                intersections, light_actors, centres):
            if not approach_is_straight(light_actors[light_id], start, back):
                continue
            phase = next(p for p in inter.phases if light_id in p.light_ids)
            logger.info("Candidate: %s / %s (light %d, %.0f m approach). Waiting for the "
                        "other phase to show a fresh green ...", inter.name, phase.name,
                        light_id, back)
            if wait_until_other_phase_is_green(world, manager, inter.name, phase.name) is None:
                continue
            loc = start.transform.location
            transform = carla.Transform(carla.Location(loc.x, loc.y, loc.z + 0.5),
                                        start.transform.rotation)
            actor = world.try_spawn_actor(blueprint, transform)
            if actor is None:
                continue
            chosen = (actor, inter, light_id, phase, back)
            break

        check("ambulance spawned on a straight approach while the other phase was green",
              chosen is not None)
        if chosen is None:
            return 1
        ambulance, target, light_id, ambulance_phase, back = chosen
        spawned.append(ambulance)
        ambulance.set_autopilot(True, tm_port)
        tm.vehicle_percentage_speed_difference(ambulance, -20.0)   # lights are OBEYED
        info = next(l for l in target.lights if l.light_id == light_id)
        stop = info.stops[0]
        light_actor = light_actors[light_id]
        logger.info("Ambulance id=%d spawned %.0f m behind light %d (%s, %s). "
                    "Its light is currently %s.", ambulance.id, back, light_id,
                    target.name, ambulance_phase.name, light_actor.get_state())

        # ---- 3. run the full pipeline ----------------------------------------------
        t_spawn = tick(world)
        samples = []
        all_emergency, all_signal = [], []
        t_activate = state_at_activation = release_event = resumed_event = None
        activated_events = []
        checks_done = conflicts = 0
        conflict_names = set()
        next_detect = next_sample = next_log = t_spawn

        while True:
            now = tick(world)
            if now - t_spawn > MAX_RUN_S:
                logger.warning("Time limit reached before the cycle resumed.")
                break

            if now >= next_detect:
                next_detect = now + DETECT_INTERVAL_S
                detector.update()
                for e in emergency.update(source.observe(), now):
                    all_emergency.append(e)
                    if e["intersection"] == target.name or e["event"].startswith("EMERGENCY"):
                        logger.info("  t=%5.1fs %-6s %-30s phase=%-6s %s", e["time"] - t_spawn,
                                    e["intersection"], e["event"], e.get("phase"), detail(e))
                    if (e["event"] == "EMERGENCY_PRIORITY_ACTIVATED"
                            and e["intersection"] == target.name
                            and e["actor_id"] == ambulance.id):
                        activated_events.append(e)
                        if t_activate is None:
                            t_activate = e["time"]
                            state_at_activation = str(light_actor.get_state())
                    if (e["event"] == "EMERGENCY_PRIORITY_RELEASED"
                            and e["intersection"] == target.name and release_event is None):
                        release_event = e

            for e in manager.update(now, detector.vehicles):
                all_signal.append(e)
                if e["intersection"] == target.name:
                    logger.info("  t=%5.1fs %-6s %-30s phase=%-6s %s", e["time"] - t_spawn,
                                e["intersection"], e["event"], e.get("phase"), detail(e))
                if (release_event is not None and e["intersection"] == target.name
                        and e["event"] == "GREEN" and not e["priority"]
                        and e["time"] > release_event["time"] and resumed_event is None):
                    resumed_event = e

            if now >= next_sample:
                next_sample = now + SAMPLE_INTERVAL_S
                states = read_states(light_actors)
                checks_done += 1
                bad = conflicting_intersections(intersections, states)
                if bad:
                    conflicts += 1
                    conflict_names.update(bad)
                    logger.error("CONFLICT at t=%.1fs in %s", now - t_spawn, bad)
                try:
                    loc, vel = ambulance.get_location(), ambulance.get_velocity()
                except RuntimeError:
                    logger.error("Ambulance disappeared during the test.")
                    break
                along, lateral = stop_offsets(loc.x, loc.y, stop)
                speed = 3.6 * math.hypot(vel.x, vel.y, vel.z)
                samples.append(Sample(now, along, lateral, speed, states[light_id]))
                follow(world, ambulance)
                if now >= next_log:
                    next_log = now + LOG_INTERVAL_S
                    snap = next(s for s in manager.snapshot(now)
                                if s["intersection"] == target.name)
                    logger.info("  t=%5.1fs ambulance: %6.1f m before line (lateral %.1f m) "
                                "%5.1f km/h | its light: %-6s | %s: %s phase=%s priority=%s",
                                now - t_spawn, along, lateral, speed, states[light_id],
                                target.name, snap["state"], snap["phase"],
                                snap["priority_phase"])

            if resumed_event is not None:
                break

        # ---- 4. analysis ---------------------------------------------------------------
        logger.info("=== Results (%d samples over %.0f s) ===", len(samples), now - t_spawn)
        t_arrive = next((s.t for s in samples if s.along <= 0.0), None)
        t_pass = next((s.t for s in samples if s.along <= -3.0), None)
        t_green = next((s.t for s in samples
                        if t_activate is not None and s.t >= t_activate
                        and s.state == "Green"), None)

        check("priority activated once for the ambulance's own phase",
              len(activated_events) == 1 and activated_events[0]["phase"] == ambulance_phase.name,
              f"({len(activated_events)} activation(s) at {target.name})")
        check("preemption was needed: its light was not green when priority was granted",
              state_at_activation is not None and state_at_activation != "Green",
              f"(light was {state_at_activation})")
        margin = (t_arrive - t_green) if (t_arrive and t_green) else None
        check("its light turned green before the ambulance reached the stop line",
              margin is not None and margin > 0.0,
              f"(green {margin:.1f} s before arrival)" if margin is not None
              else f"(green at {t_green}, arrival at {t_arrive})")
        window = [s for s in samples if t_green and t_pass and t_green <= s.t <= t_pass]
        check("the light stayed green until the ambulance had passed",
              bool(window) and all(s.state == "Green" for s in window),
              f"({len(window)} samples)")
        approach = [s for s in samples if -3.0 <= s.along <= 40.0]
        slowest = min((s.speed for s in approach), default=0.0)
        check("the ambulance never had to stop on its way through",
              bool(approach) and slowest >= config.STOPPED_SPEED_KMH,
              f"(slowest {slowest:.1f} km/h over {len(approach)} samples)")
        check("no conflicting greens on the real lights (all 5 intersections)",
              conflicts == 0 and checks_done > 50,
              f"({checks_done} checks, {conflicts} conflicts {sorted(conflict_names)})")
        check("priority released after the ambulance cleared the intersection",
              release_event is not None and release_event["reason"] == "cleared",
              f"(reason: {release_event['reason'] if release_event else None})")
        check("normal adaptive cycle resumed after the release",
              resumed_event is not None,
              f"(next normal green: {resumed_event['phase'] if resumed_event else None})")
    finally:
        try:
            emergency.release_all(now)
        except Exception as exc:                      # shutdown must always continue
            logger.warning("release_all failed: %s", exc)
        manager.release()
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