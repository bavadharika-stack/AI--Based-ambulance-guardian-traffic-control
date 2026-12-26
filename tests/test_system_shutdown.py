"""Offline tests for the shutdown sequence of the integrated system (no CARLA server).

Run:  py -3.12 -m unittest tests.test_system_shutdown -v
"""

import csv
import json
import tempfile
import unittest
from datetime import datetime
from pathlib import Path
from types import SimpleNamespace

from modules.accident_detection import AccidentTracker
from modules.alert_system import AlertSystem
from modules.ambulance_detection import AmbulanceObservation
from modules.data_logger import DataLogger
from modules.emergency_priority import EmergencyPriorityManager
from modules.system import StageGuard, TrafficManagementSystem
from modules.traffic_signal import (RED, Intersection, LightInfo, SignalManager,
                                    build_phases)


class FakeDriver:
    def read_states(self):
        return {1: RED, 2: RED}

    def freeze_all(self, frozen):
        pass

    def set_state(self, light_id, state):
        pass

    def release(self, groups):
        pass


def make_system(folder):
    """The real modules, wired without the constructor (which needs a simulator)."""
    lights = [LightInfo(1, 0.0, 0.0, ((-8.0, 0.0, 0.0),)),
              LightInfo(2, 0.0, 0.0, ((0.0, -8.0, 90.0),))]
    intersection = Intersection("INT-1", lights, build_phases(lights, "axis"))
    system = TrafficManagementSystem.__new__(TrafficManagementSystem)
    system._closed = False
    system.completed = False
    system._now = 0.0
    system._client = system._world = system._tm_port = None
    system.spawned = []
    system.guard = StageGuard()
    system.signals = SignalManager([intersection], FakeDriver())
    system.signals.take_control(0.0)
    system.emergency = EmergencyPriorityManager(system.signals, [intersection])
    system.accidents = AccidentTracker()
    system.alerts = AlertSystem(log_path=Path(folder) / "alerts.jsonl",
                                printer=lambda text: None)
    system.data_logger = DataLogger(directory=folder, wall_clock=datetime.now)
    system.sensors = SimpleNamespace(close=lambda: None)
    system.publish_state = lambda *args, **kwargs: True
    return system


class TestShutdown(unittest.TestCase):
    def test_priority_active_at_shutdown_is_logged_as_released(self):
        with tempfile.TemporaryDirectory() as folder:
            system = make_system(folder)
            for step in range(9):                         # drives towards the stop line
                now = step * 0.25
                system.emergency.update(
                    [AmbulanceObservation(7, -60.0 + 10.0 * now, 0.0)], now)
            self.assertTrue(system.emergency.snapshot()["granted"])

            system.shutdown(3.0)
            system.shutdown(4.0)                          # a second call changes nothing

            self.assertEqual(system.guard.error_count, 0)
            with system.data_logger.emergency.path.open(newline="", encoding="utf-8") as handle:
                rows = [r for r in csv.DictReader(handle)
                        if r["event"] == "EMERGENCY_PRIORITY_RELEASED"]
            self.assertEqual([(r["intersection"], r["reason"]) for r in rows],
                             [("INT-1", "shutdown")])
            alerts = [json.loads(line) for line in
                      (Path(folder) / "alerts.jsonl").read_text(encoding="utf-8").splitlines()]
            self.assertEqual(len(alerts), 1)
            self.assertIn("RELEASED at INT-1", alerts[0]["message"])

    def test_shutdown_without_priority_logs_nothing(self):
        with tempfile.TemporaryDirectory() as folder:
            system = make_system(folder)
            system.shutdown(3.0)
            self.assertEqual(system.guard.error_count, 0)
            self.assertFalse(system.data_logger.emergency.path.exists())


if __name__ == "__main__":
    unittest.main()
