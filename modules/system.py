"""Phase 8 - the integrated AI traffic management system.

TrafficManagementSystem wires every module together:
  detection -> speeds -> density -> ambulance tracking -> emergency priority
  -> adaptive signals -> collision sensors -> accidents -> alerts -> CSV logs
  -> dashboard state file.

step(now) is called once per simulator frame and never sleeps. Every stage runs
inside a StageGuard: an exception is counted and logged (rate limited) and the
loop carries on, so one failing module cannot stop traffic management.

shutdown() is idempotent and each of its steps is guarded, so one failure does
not prevent the rest of the cleanup.
"""

import logging
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import config
from modules import comparison
from modules.accident_detection import (DETECTED, AccidentLog, AccidentTracker,
                                        CollisionSensorManager)
from modules.actor_cleanup import destroy_actors, destroy_ids, disable_autopilot
from modules.alert_system import AlertSystem
from modules.ambulance_guardian import AmbulanceGuardian
from modules.ambulance_detection import (AmbulanceTracker, CarlaAmbulanceSource,
                                         intersection_center)
from modules.collision_predictor import CollisionPredictor, SpeedAdvisor
from modules.data_logger import DataLogger
from modules.emergency_priority import EmergencyPriorityManager
from modules.incident_clearance import IncidentClearance, inside_junction
from modules.speed_monitoring import STOPPED, SpeedMonitor, SpeedSnapshot
from modules.state_publisher import StatePublisher, build_state, write_road_map
from modules.traffic_density import classify_density
from modules.traffic_signal import (CarlaLightDriver, SignalManager, SignalSettings,
                                    discover_intersections)
from modules.vehicle_detection import VehicleDetector

logger = logging.getLogger(__name__)


class StageGuard:
    """Runs pipeline stages; an exception is counted and logged, never propagated."""

    def __init__(self, log_interval_s=None):
        self._interval = (config.STAGE_ERROR_LOG_INTERVAL_S
                          if log_interval_s is None else log_interval_s)
        self.error_count = 0
        self.last_error = None
        self._last_logged = {}

    def run(self, name, func, default=None, now=0.0):
        try:
            return func()
        except Exception as exc:       # KeyboardInterrupt is not an Exception: it still propagates
            self.error_count += 1
            self.last_error = f"{name}: {type(exc).__name__}: {exc}"
            last = self._last_logged.get(name)
            if last is None or now - last >= self._interval:
                self._last_logged[name] = now
                logger.error("Stage '%s' failed: %s", name, exc, exc_info=True)
            return default


class TrafficManagementSystem:
    def __init__(self, client, world, tm_port, data_dir=None, wall_clock=datetime.now,
                 control_signals=True, ambulance_help=True, run_info=None,
                 traffic_manager=None, accident_prevention=True):
        base = Path(config.DATA_DIR if data_dir is None else data_dir)
        self._client = client
        self._world = world
        self._tm_port = tm_port
        self._control_signals = control_signals
        self._wall_clock = wall_clock
        self.spawned = []                      # actors destroyed at shutdown
        self.guard = StageGuard()
        self.step_times = deque(maxlen=5000)   # seconds of processing per step
        self.last_step_s = 0.0

        self.settings = SignalSettings()
        self.intersections, self.light_actors = discover_intersections(
            world, self.settings.phase_mode)
        self.signals = SignalManager(self.intersections,
                                     CarlaLightDriver(self.light_actors), self.settings)
        self.emergency = EmergencyPriorityManager(self.signals, self.intersections)
        self.detector = VehicleDetector(world, area=config.MONITOR_AREA)
        self.speed_monitor = SpeedMonitor(world)
        self.ambulance_source = CarlaAmbulanceSource(self.detector)
        self.ambulance_tracker = AmbulanceTracker(self.intersections)
        self.sensors = CollisionSensorManager(world, client)
        self.accident_log = AccidentLog(base / config.ACCIDENT_LOG_FILE.name)
        self.accidents = AccidentTracker(log=self.accident_log)
        self.alerts = AlertSystem(log_path=base / config.ALERT_LOG_FILE.name)
        self.data_logger = DataLogger(directory=base)
        self._ambulance_help = ambulance_help
        # Without the help an ambulance is an ordinary road user: no urgent towing.
        self.clearance = IncidentClearance(
            urgent_after_s=None if ambulance_help else config.TOW_AFTER_S)
        self.guardian = AmbulanceGuardian()
        self._traffic_manager = traffic_manager
        self._prevention = accident_prevention and traffic_manager is not None
        self.predictor = CollisionPredictor()
        self.advisor = SpeedAdvisor(self._set_slowdown)
        self.decisions = deque(maxlen=config.DECISIONS_KEPT)
        self.traffic_moves = False             # True once any vehicle really drives
        self.completed = False                 # True once the planned duration was reached
        self._run_info = dict(run_info or {})
        self._summary_path = base / config.RUN_SUMMARY_FILE.name
        self._others = [0, 0.0, 0]             # samples, sum of km/h, samples standing still
        self.publisher = StatePublisher(base / config.STATE_FILE.name)
        self._road_map_path = base / config.ROAD_MAP_FILE.name
        centres = {i.name: intersection_center(i) for i in self.intersections}
        self._junctions = {name: (round(c[0], 1), round(c[1], 1))
                           for name, c in centres.items() if c is not None}

        # Many trackers see the same ambulance; the system logs each detection once.
        logging.getLogger("modules.ambulance_detection").setLevel(logging.WARNING)

        self._vehicles = []
        self._speeds = SpeedSnapshot()
        self._density = classify_density(0, 0.0, config.MAP_DENSITY_THRESHOLDS)
        self._ambulance_statuses = []
        self._now = 0.0
        self._next_detect = 0.0
        self._next_state = 0.0
        self._closed = False

    # -- lifecycle ----------------------------------------------------------------
    def start(self, now):
        """Take control of the traffic lights and publish the first state."""
        self._now = now
        events = self.signals.take_control(now) if self._control_signals else []
        self.guard.run("signal_log", lambda: self.data_logger.log_signal_events(events),
                       now=now)
        self.guard.run("road_map", self._save_road_map, now=now)
        self.publish_state(now)
        logger.info("Traffic management system started: %d intersections, %d signal phases",
                    len(self.intersections), sum(len(i.phases) for i in self.intersections))

    def _save_road_map(self):
        """The dashboard draws its map from this file (it never talks to CARLA)."""
        waypoints = self._world.get_map().generate_waypoints(config.ROAD_MAP_SPACING_M)
        write_road_map([(w.transform.location.x, w.transform.location.y)
                        for w in waypoints], self._road_map_path)

    def step(self, now):
        """Run one pipeline iteration at simulation time `now` (seconds)."""
        started = time.perf_counter()
        self._now = now
        if now >= self._next_detect:
            self._next_detect = now + config.DETECT_INTERVAL_S
            self._detect_cycle(now)
        self._signal_cycle(now)
        self._accident_cycle(now)
        self._log_cycle(now)
        if now >= self._next_state:
            self._next_state = now + config.STATE_WRITE_INTERVAL_S
            self.guard.run("state_publish", lambda: self.publish_state(now), now=now)
        self.last_step_s = time.perf_counter() - started
        self.step_times.append(self.last_step_s)

    def shutdown(self, now=None):
        """Stop everything cleanly; safe to call more than once."""
        if self._closed:
            return
        self._closed = True
        now = self._now if now is None else now
        logger.info("Shutting down ...")
        steps = [
            ("release_priority", lambda: self._release_priority(now)),
            ("flush_accidents",
             lambda: self.alerts.handle_accident_events(self.accidents.flush(now))),
            ("release_signals", self.signals.release),
            ("close_sensors", self.sensors.close),
            ("destroy_actors", lambda: destroy_actors(
                self._client, self._world, self.spawned, self._tm_port)),
            ("run_summary", lambda: self._save_summary(now)),
            ("final_state", lambda: self.publish_state(now, running=False,retries=10)),
        ]
        for name, action in steps:
            self.guard.run(f"shutdown:{name}", action, now=now)
        logger.info("Shutdown complete (%d stage errors during the run)",
                    self.guard.error_count)

    def _save_summary(self, now):
        """One row per finished run, so runs can be compared (see comparison.py)."""
        if not self.completed:
            return
        report = self.guardian.report()
        samples, speed_sum, stopped = self._others
        seconds = report["seconds"]
        comparison.append_summary({
            "batch": self._run_info.get("batch", ""), "seed": self._run_info.get("seed", ""),
            "finished_at": self._wall_clock().isoformat(timespec="seconds"),
            "ambulance_help": "yes" if self._ambulance_help else "no",
            "signal_control": "yes" if self._control_signals else "no",
            "accident_prevention": "yes" if self._prevention else "no",
            "warnings": self.predictor.warnings, "near_misses": self.predictor.near_misses,
            "accidents_foreseen": self.predictor.foreseen,
            "vehicles": self.detector.count, "seconds": seconds,
            "ambulance_kmh": report["average_kmh"],
            "ambulance_stopped_pct": (round(report["stopped_s"] / seconds * 100, 1)
                                      if seconds else 0.0),
            "ambulance_metres": report["metres"],
            "junctions_passed": report["junctions_passed"],
            "others_kmh": round(speed_sum / samples, 2) if samples else 0.0,
            "others_stopped_pct": round(stopped / samples * 100, 1) if samples else 0.0,
            "accidents": self.alerts.accident_count, "towed": self.clearance.towed_count,
            "stage_errors": self.guard.error_count}, self._summary_path)

    def _release_priority(self, now):
        """Withdraw all priorities and record the releases like any other."""
        events = self.emergency.release_all(now)
        for event in events:
            self.alerts.handle_emergency_event(event)
        self.data_logger.log_emergency_events(events)

    # -- pipeline stages --------------------------------------------------------------
    def _detect_cycle(self, now):
        run = self.guard.run
        run("vehicle_detection", self.detector.update, now=now)
        self._vehicles = list(self.detector.vehicles)
        vehicles = self._vehicles
        run("collision_sensors", lambda: self.sensors.sync(vehicles), now=now)
        speeds = run("speed_monitoring",
                     lambda: self.speed_monitor.update(vehicles, now=now), now=now)
        if speeds is not None:
            self._speeds = speeds
            self._density = classify_density(len(vehicles), speeds.average_kmh,
                                             config.MAP_DENSITY_THRESHOLDS)
            self.traffic_moves = self.traffic_moves or any(
                v.speed_kmh >= config.START_CHECK_MIN_KMH for v in speeds.vehicles)
            run("guardian", lambda: self._guardian_cycle(speeds, now), now=now)
            run("accident_prediction", lambda: self._prediction_cycle(speeds, now), now=now)
            run("incident_clearance", lambda: self._clearance_cycle(speeds, now), now=now)
        run("ambulance_and_priority", lambda: self._ambulance_cycle(now), now=now)

    def _prediction_cycle(self, speeds, now):
        """Look for accidents that are about to happen and warn one of the drivers."""
        risks = self.predictor.update(self._vehicles, speeds.vehicles, now)
        if self._prevention:
            self.advisor.update(risks, now, {actor.id for actor in self.spawned})

    def _set_slowdown(self, actor_id, percent):
        actor = next(a for a in self.spawned if a.id == actor_id)
        self._traffic_manager.vehicle_percentage_speed_difference(actor, percent)

    def _guardian_cycle(self, speeds, now):
        self.guardian.update(self._vehicles, speeds.vehicles, now,
                             self.clearance.crashed_ids, self._vehicles_in_junctions())
        for v in speeds.vehicles:
            if v.category != config.AMBULANCE_CATEGORY:
                self._others[0] += 1
                self._others[1] += v.speed_kmh
                self._others[2] += v.state == STOPPED

    def _vehicles_in_junctions(self):
        """{actor id: junction name} for every vehicle between the stop lines."""
        found = {}
        for junction in self.intersections:
            stops = [stop for light in junction.lights for stop in light.stops]
            for v in self._vehicles:
                if inside_junction(v.x, v.y, v.yaw, stops):
                    found[v.actor_id] = junction.name
        return found

    def _clearance_cycle(self, speeds, now):
        """Remove vehicles that crashed and cannot move, or that block a junction."""
        detach, remove = self.clearance.update(speeds.vehicles, now,
                                               {actor.id for actor in self.spawned},
                                               {v.actor_id: (v.x, v.y) for v in self._vehicles},
                                               self._vehicles_in_junctions())
        if detach:
            disable_autopilot(self._client, detach, self._tm_port)
        if not remove:
            return
        by_id = {v.actor_id: v for v in remove}
        self.sensors.detach(list(by_id))
        for actor_id in destroy_ids(self._client, list(by_id)):
            junction = self.clearance.reasons.get(actor_id)
            self.clearance.removed(actor_id)
            self.spawned[:] = [a for a in self.spawned if a.id != actor_id]
            type_id = by_id[actor_id].type_id
            why = (f"blocked {junction}" if junction
                   else "could not move after its accident")
            logger.info("Towed away: %s (id %d), it %s", type_id, actor_id, why)
            self.alerts.raise_alert(
                "VEHICLE_TOWED", "INFO",
                f"{type_id} (id {actor_id}) {why} and was towed",
                {"actor_id": actor_id, "type_id": type_id, "blocked_junction": junction})

    def _ambulance_cycle(self, now):
        observations = self.ambulance_source.observe()
        statuses, detections = self.ambulance_tracker.update(observations, now)
        self._ambulance_statuses = statuses
        for event in detections:
            logger.info("%s: ambulance %d at (%.1f, %.1f)", event["event"],
                        event["actor_id"], event["x"], event["y"])
        emergency_events = (self.emergency.update(observations, now, self._vehicles)
                            if self._ambulance_help else [])
        for event in emergency_events:
            if (event.get("event") == "EMERGENCY_PRIORITY_RELEASED"
                    and event.get("reason") == "cleared"):
                self.guardian.junctions_passed += 1
            self.alerts.handle_emergency_event(event)
        self.data_logger.log_emergency_events(detections + emergency_events)

    def _signal_cycle(self, now):
        events = self.guard.run("traffic_signals",
                                lambda: self.signals.update(now, self._vehicles),
                                default=[], now=now)
        for event in events:
            if event.get("event") == "GREEN":
                self._remember_decision(event)
        if events:
            self.guard.run("signal_log",
                           lambda: self.data_logger.log_signal_events(events), now=now)

    def _remember_decision(self, event):
        """Keep what the dashboard needs to explain why this road got its green."""
        junction = next(i for i in self.intersections if i.name == event["intersection"])
        self.decisions.append({
            "time": self._wall_clock().isoformat(timespec="seconds"),
            "junction": junction.name, "road": event["phase"],
            "green_s": round(event["green_s"]), "ambulance": bool(event["priority"]),
            "waiting": {phase.name: count
                        for phase, count in zip(junction.phases, event["queued"])}})

    def _accident_cycle(self, now):
        run = self.guard.run
        raw = run("collision_events", self.sensors.drain, default=[], now=now)
        events = run("accident_detection", lambda: self.accidents.update(raw, now),
                     default=[], now=now)
        for event in events:
            if event["event"] == DETECTED:
                self.clearance.note_accident(event["record"], now)
                lead = self.predictor.note_accident(event["record"], now)
                if lead is not None:
                    logger.info("This accident was predicted %.1f s before it happened", lead)
        if events:
            run("alerts", lambda: self.alerts.handle_accident_events(events), now=now)

    def _log_cycle(self, now):
        if not self.data_logger.sample_due(now):
            return
        granted = len(self.emergency.snapshot()["granted"])
        self.guard.run("data_logging", lambda: self.data_logger.log_sample(
            now, self.detector.count, self.detector.counts_by_category(),
            self._speeds, self._density, priority_active=granted,
            accident_count=self.alerts.accident_count), now=now)

    # -- reporting ---------------------------------------------------------------------
    def publish_state(self, now, running=True, retries=0):
        state = build_state(
            now=now, wall_time=self._wall_clock(), running=running,
            total=self.detector.count, categories=self.detector.counts_by_category(),
            speeds=self._speeds, density=self._density,
            signals=self.signals.snapshot(now), ambulances=self._ambulance_statuses,
            emergency=self.emergency.snapshot(), alerts=self.alerts.snapshot(),
            positions={v.actor_id: (round(v.x, 1), round(v.y, 1), round(v.yaw or 0.0))
                       for v in self._vehicles},
            junctions=self._junctions,
            guardian={"help": self._ambulance_help, "now": self.guardian.situations,
                      "report": self.guardian.report()},
            decisions=list(self.decisions),
            safety={"acting": self._prevention, "score": self.predictor.score(),
                    "now": [{"kind": r.kind, "slow_id": r.slow_id, "other_id": r.other_id,
                             "seconds": r.seconds} for r in self.predictor.risks],
                    "warned": sorted(self.advisor.warned_ids)},
            errors={"count": self.guard.error_count, "last": self.guard.last_error})
        return self.publisher.publish(state, retries=retries)

    def status_line(self):
        granted = [g["intersection"] for g in self.emergency.snapshot()["granted"]]
        return (f"t={self._now:.0f}s vehicles={self.detector.count} "
                f"avg={self._speeds.average_kmh:.1f} km/h density={self._density.level} "
                f"accidents={self.alerts.accident_count} priority={granted or '-'} "
                f"errors={self.guard.error_count}")