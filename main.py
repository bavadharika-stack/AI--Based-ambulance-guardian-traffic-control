"""AI-Based Intelligent Traffic Management System - main entry point.

Connects to a running CARLA server (Town10HD_Opt), optionally spawns background
traffic and demo ambulances, and runs the full pipeline until Ctrl+C or until
--duration seconds of simulation time have passed.

Examples:
    py -3.12 main.py
    py -3.12 main.py --vehicles 30 --ambulances 2
    py -3.12 main.py --vehicles 20 --duration 60

The dashboard (Phase 9) reads data/live_state.json and the CSV logs; it never
talks to CARLA.
"""

import argparse
import logging
import sys

import config
from modules.carla_connection import CarlaConnectionError, connect, ensure_map
from modules.sim_clock import SimClock
from modules.system import TrafficManagementSystem
from modules.traffic_spawner import spawn_traffic
from modules.utils import setup_logging

logger = logging.getLogger("main")


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description="AI traffic management system for CARLA")
    parser.add_argument("--vehicles", type=int, default=config.DEFAULT_BACKGROUND_VEHICLES,
                        help="background vehicles to spawn (0 = none)")
    parser.add_argument("--ambulances", type=int, default=0,
                        help="demo ambulances to spawn (autopilot, they obey the lights)")
    parser.add_argument("--duration", type=float, default=0.0,
                        help="stop after this many simulation seconds (0 = until Ctrl+C)")
    parser.add_argument("--seed", type=int, default=None, help="random seed for spawning")
    parser.add_argument("--status-interval", type=float, default=10.0,
                        help="seconds between status lines")
    parser.add_argument("--no-signal-control", action="store_true",
                        help="leave the traffic lights to CARLA's own cycle (comparison runs)")
    parser.add_argument("--no-ambulance-help", action="store_true",
                        help="ambulances get no priority and no early towing "
                             "(for comparison runs)")
    parser.add_argument("--no-accident-prevention", action="store_true",
                        help="predict accidents but do not warn anybody (for comparison runs)")
    parser.add_argument("--batch", default="", help="name that groups comparison runs")
    parser.add_argument("--steady-time", action="store_true",
                        help="CARLA waits for this program at every step, so the simulation "
                             "time cannot jump on a busy computer (it may run slower)")
    return parser.parse_args(argv)

EXIT_NOBODY_DRIVES = 3


def warm_up(clock):
    """Wait until a freshly opened simulator has finished loading."""
    now = clock.wait()
    if now < config.WARM_UP_S:
        logger.info("CARLA has only just started; waiting until it is ready ...")
        while now < config.WARM_UP_S:
            now = clock.wait()


def main(argv=None):
    args = parse_args(argv)
    setup_logging(log_file="traffic_system.log")
    try:
        client, world = connect()
        world = ensure_map(client, world)
        traffic_manager = client.get_trafficmanager()
        tm_port = traffic_manager.get_port()
        system = TrafficManagementSystem(client, world, tm_port,
                                         control_signals=not args.no_signal_control,
                                         ambulance_help=not args.no_ambulance_help,
                                         run_info={"batch": args.batch, "seed": args.seed},
                                         traffic_manager=traffic_manager,
                                         accident_prevention=not args.no_accident_prevention)
    except CarlaConnectionError as exc:
        logger.error("%s", exc)
        return 1

    existing = len(world.get_actors().filter("vehicle.*"))
    if existing:
        logger.warning("%d vehicles already exist; they are monitored but not removed "
                       "at shutdown.", existing)

    exit_code = 0
    clock = None
    try:
        clock = SimClock(world, traffic_manager)     # also repairs a simulator left waiting
        warm_up(clock)
        if args.seed is not None:                    # the same seed gives the same traffic
            traffic_manager.set_random_device_seed(args.seed)
        system.spawned += spawn_traffic(world, tm_port, args.vehicles, args.ambulances,
                                        args.seed)
        logger.info("Spawned %d vehicles (%d ambulances requested)",
                    len(system.spawned), args.ambulances)
        if args.steady_time:
            clock = SimClock(world, traffic_manager, steady=True)
        t0 = clock.wait()
        system.start(t0)
        next_status = t0 + args.status_interval
        logger.info("Running. Press Ctrl+C to stop.")
        while True:
            now = clock.wait()
            if args.duration and now - t0 >= args.duration:
                logger.info("Duration reached.")
                system.completed = True
                break
            system.step(now)
            if not system.traffic_moves and now - t0 >= config.START_CHECK_AFTER_S:
                logger.error("No vehicle has started to drive, so this run is stopped and not "
                             "counted. Please start it again; if it happens twice, restart CARLA.")
                exit_code = EXIT_NOBODY_DRIVES
                break
            if now >= next_status:
                next_status = now + args.status_interval
                logger.info(system.status_line())
    except KeyboardInterrupt:
        logger.info("Ctrl+C received.")
    except RuntimeError as exc:                      # CARLA connection lost, timeout, ...
        logger.error("Lost contact with CARLA: %s", exc)
        exit_code = 1
    finally:
        if clock is not None:
            clock.close()                            # before the cleanup: it waits for ticks
        system.shutdown()
    return exit_code


if __name__ == "__main__":
    sys.exit(main())