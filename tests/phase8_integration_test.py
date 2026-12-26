"""Phase 8 live test: the integrated system on the real Town10HD_Opt map.

Run (CARLA server running, no vehicles in the world):
    py -3.12 -X faulthandler -m tests.phase8_integration_test
"""

import json
import logging
import shutil
import sys

import carla

import config
from modules.carla_connection import CarlaConnectionError, connect, ensure_map
from modules.state_publisher import read_state
from modules.system import TrafficManagementSystem
from modules.traffic_spawner import spawn_traffic
from modules.utils import setup_logging
from tests.phase4_signal_live_test import conflicting_intersections, read_states
from tests.phase7_accident_live_test import find_straight_spot, point_camera, raised

logger = logging.getLogger("phase8_test")

TEST_DIR = config.DATA_DIR / "phase8_test"
STATE_PATH = TEST_DIR / config.STATE_FILE.name
RUN_S = 60.0
RELEASE_STRIKER_S = 6.0
FALLBACK_BRAKE_S = 14.0
FIRST_STATE_READ_S = 20.0
CONSISTENCY_S = 30.0
SECOND_STATE_READ_S = 35.0
INJECT_START_S = 45.0
INJECT_END_S = 49.0
STATUS_INTERVAL_S = 10.0
CHECK_INTERVAL_S = 0.2
BACKGROUND_VEHICLES = 20

results = []


def check(name, condition, detail=""):
    results.append(bool(condition))
    logger.info("[%s] %s %s", "PASS" if condition else "FAIL", name, detail)


def tick(world):
    return world.wait_for_tick(10.0).timestamp.elapsed_seconds


def world_counts(world):
    return (len(world.get_actors().filter("vehicle.*")),
            len(world.get_actors().filter("sensor.*")))


def build_crash_scene(world, library):
    """Spawn a parked victim and a striker 25 m behind it; returns (victim, striker, wp)."""
    for _ in range(6):
        spot = find_straight_spot(world)
        if spot is None:
            continue
        victim_wp, striker_wp = spot
        victim = world.try_spawn_actor(library.find("vehicle.audi.tt"),
                                       raised(victim_wp.transform))
        if victim is None:
            continue
        striker = world.try_spawn_actor(library.find("vehicle.tesla.model3"),
                                        raised(striker_wp.transform))
        if striker is None:
            victim.destroy()
            continue
        victim.apply_control(carla.VehicleControl(hand_brake=True))
        return victim, striker, victim_wp
    return None


def main():
    setup_logging()
    try:
        client, world = connect()
        world = ensure_map(client, world)
    except CarlaConnectionError as exc:
        logger.error("%s", exc)
        return 1

    vehicles_now, sensors_now = world_counts(world)
    if vehicles_now or sensors_now:
        logger.error("World not clean (%d vehicles, %d sensors). Run "
                     "'py -3.12 -m modules.actor_cleanup' and try again.",
                     vehicles_now, sensors_now)
        return 1

    shutil.rmtree(TEST_DIR, ignore_errors=True)
    tm_port = client.get_trafficmanager().get_port()
    system = TrafficManagementSystem(client, world, tm_port, data_dir=TEST_DIR)
    library = world.get_blueprint_library()

    pair = set()
    measurements = {}
    try:
        # ---- scene: crash pair first (to reserve the spot), then background traffic ----
        scene = build_crash_scene(world, library)
        check("crash scene built (parked victim + striker on a straight lane)",
              scene is not None)
        if scene is None:
            return 1
        victim, striker, victim_wp = scene
        pair = {victim.id, striker.id}
        system.spawned += [victim, striker]
        system.spawned += spawn_traffic(world, tm_port, BACKGROUND_VEHICLES, 1, seed=7)
        logger.info("Spawned %d vehicles in total (victim id=%d, striker id=%d, "
                    "1 ambulance + %d background vehicles)", len(system.spawned),
                    victim.id, striker.id, BACKGROUND_VEHICLES)
        point_camera(world, victim_wp.transform.location)
        tick(world)
        tick(world)

        # ---- run the integrated system ----------------------------------------------------
        t0 = tick(world)
        system.start(t0)
        logger.info("=== Integrated system running for %.0f s ===", RUN_S)

        released = braked = injected = restored = False
        state1 = state2 = None
        errors_before_injection = 0
        state_at_inject = state_at_restore = None
        rows_at_restore = 0
        conflict_checks = conflicts = 0
        conflict_names = set()
        next_check = t0
        next_status = t0 + STATUS_INTERVAL_S
        original_log_sample = system.data_logger.log_sample

        def failing_log_sample(*args, **kwargs):
            raise RuntimeError("injected failure (test)")

        while True:
            now = tick(world)
            elapsed = now - t0
            if elapsed > RUN_S:
                break
            system.step(now)

            if not released and elapsed >= RELEASE_STRIKER_S:
                striker.apply_control(carla.VehicleControl(throttle=0.75))
                released = True
                logger.info("  t=%4.1fs striker released towards the parked victim", elapsed)
            if released and not braked:
                latest = system.alerts.snapshot()["latest_accident"]
                crashed = (latest is not None
                           and {latest["vehicle_1_id"], latest["vehicle_2_id"]} == pair)
                if crashed or elapsed >= FALLBACK_BRAKE_S:
                    striker.apply_control(carla.VehicleControl(brake=1.0, hand_brake=True))
                    braked = True
                    logger.info("  t=%4.1fs striker braking (%s)", elapsed,
                                "contact detected" if crashed else "fallback timer")

            if now >= next_check:
                next_check = now + CHECK_INTERVAL_S
                conflict_checks += 1
                bad = conflicting_intersections(system.intersections,
                                                read_states(system.light_actors))
                if bad:
                    conflicts += 1
                    conflict_names.update(bad)
                    logger.error("CONFLICT at t=%.1fs in %s", elapsed, bad)

            if state1 is None and elapsed >= FIRST_STATE_READ_S:
                state1 = read_state(STATE_PATH)
            if "consistency" not in measurements and elapsed >= CONSISTENCY_S:
                measurements["consistency"] = (system.detector.count, system.sensors.count,
                                               world_counts(world)[0])
            if state2 is None and elapsed >= SECOND_STATE_READ_S:
                state2 = read_state(STATE_PATH)

            if not injected and elapsed >= INJECT_START_S:
                errors_before_injection = system.guard.error_count
                state_at_inject = read_state(STATE_PATH)
                system.data_logger.log_sample = failing_log_sample
                injected = True
                logger.info("  t=%4.1fs INJECTING a data-logging failure ...", elapsed)
            if injected and not restored and elapsed >= INJECT_END_S:
                system.data_logger.log_sample = original_log_sample
                state_at_restore = read_state(STATE_PATH)
                rows_at_restore = len(system.data_logger.traffic.read_all())
                restored = True
                logger.info("  t=%4.1fs failure removed (%d errors counted meanwhile)",
                            elapsed, system.guard.error_count - errors_before_injection)

            if now >= next_status:
                next_status = now + STATUS_INTERVAL_S
                logger.info("  %s", system.status_line())

        # ---- shut down, then analyse the files ---------------------------------------------
        system.shutdown()
        system.shutdown()                       # a second call must be harmless
        tick(world)
        tick(world)

        dl = system.data_logger
        traffic_rows, speed_rows = dl.traffic.read_all(), dl.speeds.read_all()
        signal_rows, emergency_rows = dl.signals.read_all(), dl.emergency.read_all()
        accident_rows = system.accident_log.read_all()
        alert_kinds = [json.loads(line)["kind"] for line in
                       (TEST_DIR / config.ALERT_LOG_FILE.name).read_text(
                           encoding="utf-8").splitlines() if line.strip()]
        pair_records = [r for r in system.accidents.accidents
                        if {r.vehicle_1_id, r.vehicle_2_id} == pair]
        pair_rows = [r for r in accident_rows
                     if r["vehicle_2_id"] and
                     {int(r["vehicle_1_id"]), int(r["vehicle_2_id"])} == pair]
        pair_alerts = [a for a in system.alerts.snapshot()["recent"]
                       if a["kind"] == "ACCIDENT"
                       and {a["details"].get("vehicle_1_id"),
                            a["details"].get("vehicle_2_id")} == pair]
        times = sorted(system.step_times)
        p95 = times[int(0.95 * (len(times) - 1))] if times else float("inf")
        mean = sum(times) / len(times) if times else float("inf")

        logger.info("=== Results: %d steps, step time mean %.1f ms / p95 %.1f ms / "
                    "max %.1f ms ===", len(times), mean * 1000, p95 * 1000,
                    (times[-1] if times else 0) * 1000)
        logger.info("Logs: traffic=%d rows, speeds=%d, signals=%d, emergency=%d, "
                    "accidents=%d, alerts=%d", len(traffic_rows), len(speed_rows),
                    len(signal_rows), len(emergency_rows), len(accident_rows),
                    len(alert_kinds))
        logger.info("Accidents recorded in total: %d (the staged crash plus any caused "
                    "by background traffic)", len(system.accidents.accidents))

        # system.guard.error_count includes the injected errors; compare before injection
        check("no stage errors before the injected failure", errors_before_injection == 0,
              f"({errors_before_injection} errors)")
        detected, sensors, in_world = measurements.get("consistency", (None, None, None))
        check("detector, collision sensors and world agree on the vehicle count",
              detected is not None and detected == sensors == in_world,
              f"(detector {detected}, sensors {sensors}, world {in_world})")
        check("traffic, speed, signal and emergency CSV logs are being filled",
              len(traffic_rows) >= 20 and len(speed_rows) > len(traffic_rows)
              and len(signal_rows) >= 10 and len(emergency_rows) >= 1,
              f"(traffic {len(traffic_rows)}, speeds {len(speed_rows)}, "
              f"signals {len(signal_rows)}, emergency {len(emergency_rows)})")
        check("ambulance detection was logged",
              any(r["event"] == "AMBULANCE_DETECTED" for r in emergency_rows))
        check("traffic log shows a valid density level and moving vehicles",
              traffic_rows and all(r["density"] in ("LOW", "MEDIUM", "HIGH")
                                   for r in traffic_rows)
              and any(float(r["avg_speed_kmh"]) > 5.0 for r in traffic_rows))
        check("no conflicting greens on any of the 5 intersections",
              conflicts == 0 and conflict_checks > 100,
              f"({conflict_checks} checks, {conflicts} conflicts {sorted(conflict_names)})")
        check("staged crash recorded exactly once (record, CSV row and alert)",
              len(pair_records) == 1 and len(pair_rows) == 1 and len(pair_alerts) == 1
              and "ACCIDENT" in alert_kinds,
              f"(records {len(pair_records)}, csv rows {len(pair_rows)}, "
              f"alerts {len(pair_alerts)})")
        check("dashboard state file is valid and live",
              state1 is not None and state1["running"] is True
              and state1["traffic"]["vehicle_count"] >= 10
              and len(state1["signals"]) == 5 and "alerts" in state1
              and state2 is not None and state2["sim_time_s"] > state1["sim_time_s"],
              f"(sim time {state1['sim_time_s'] if state1 else None} -> "
              f"{state2['sim_time_s'] if state2 else None})")
        check("per-step processing time is low (p95 < 250 ms)", p95 < 0.25,
              f"(mean {mean * 1000:.1f} ms, p95 {p95 * 1000:.1f} ms)")
        injected_errors = system.guard.error_count - errors_before_injection
        check("injected logging failure was counted, the loop kept running, "
              "and logging recovered",
              injected and restored and injected_errors >= 1
              and state_at_inject is not None and state_at_restore is not None
              and state_at_restore["sim_time_s"] > state_at_inject["sim_time_s"]
              and len(traffic_rows) > rows_at_restore,
              f"({injected_errors} errors; traffic rows {rows_at_restore} -> "
              f"{len(traffic_rows)})")

        # ---- shutdown results ----------------------------------------------------------------
        final = read_state(STATE_PATH)
        vehicles_left, sensors_left = world_counts(world)
        frozen = [i for i, a in system.light_actors.items() if a.is_frozen()]
        check("shutdown: lights unfrozen, signal control released",
              not frozen and not system.signals.active, f"(frozen lights: {frozen})")
        check("shutdown: no vehicles or sensors left in the world",
              vehicles_left == 0 and sensors_left == 0,
              f"({vehicles_left} vehicles, {sensors_left} sensors)")
        check("shutdown: final state file says running = false",
              final is not None and final["running"] is False)
    finally:
        system.shutdown()
        logger.info("Cleanup done.")

    passed = sum(results)
    logger.info("RESULT: %d/%d checks passed", passed, len(results))
    return 0 if passed == len(results) else 1


if __name__ == "__main__":
    sys.exit(main())