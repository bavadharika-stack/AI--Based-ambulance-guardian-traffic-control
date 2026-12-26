"""Offline unit tests for CSV data logging (no CARLA needed).

Run:  py -3.12 -m unittest tests.test_data_logger -v
"""

import tempfile
import unittest
from datetime import datetime
from pathlib import Path

from modules.accident_detection import AccidentLog, AccidentTracker, RawCollision
from modules.data_logger import CsvTable, DataLogger
from modules.speed_monitoring import SpeedSnapshot, VehicleSpeed
from modules.traffic_density import classify_density


def make_speeds():
    return SpeedSnapshot(
        vehicles=[
            VehicleSpeed(actor_id=1, type_id="vehicle.tesla.model3", category="car",
                         speed_kmh=36.0, state="NORMAL"),
            VehicleSpeed(actor_id=2, type_id="vehicle.ford.ambulance", category="ambulance",
                         speed_kmh=0.0, state="STOPPED"),
        ],
        average_kmh=18.0, stopped_count=1, slow_count=0, long_stopped_ids=[])


class DataLoggerCase(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.logger = DataLogger(directory=self.folder.name, sample_interval_s=2.0,
                                 wall_clock=lambda: datetime(2026, 12, 13, 14, 0, 0))


class TestCsvTable(unittest.TestCase):
    def test_header_once_missing_blank_extra_ignored(self):
        with tempfile.TemporaryDirectory() as folder:
            table = CsvTable(Path(folder) / "sub" / "t.csv", ["a", "b"])
            self.assertEqual(table.read_all(), [])
            table.append({"a": 1, "b": 2})
            table.append({"a": 3, "extra": 9})
            table.append_many([])
            rows = table.read_all()
            self.assertEqual(rows, [{"a": "1", "b": "2"}, {"a": "3", "b": ""}])
            lines = table.path.read_text(encoding="utf-8").splitlines()
            self.assertEqual(lines[0], "a,b")
            self.assertEqual(len(lines), 3)


class TestSamples(DataLoggerCase):
    def test_log_sample_writes_traffic_and_vehicle_rows(self):
        density = classify_density(2, 18.0)
        saved = self.logger.log_sample(12.5, 2, {"car": 1, "ambulance": 1}, make_speeds(),
                                       density, priority_active=1, accident_count=3)
        self.assertTrue(saved)
        row = self.logger.traffic.read_all()[0]
        self.assertEqual(row["timestamp"], "2026-12-13T14:00:00")
        self.assertEqual(row["sim_time_s"], "12.5")
        self.assertEqual(row["vehicle_count"], "2")
        self.assertEqual((row["cars"], row["ambulances"], row["buses"]), ("1", "1", "0"))
        self.assertEqual(row["avg_speed_kmh"], "18.0")
        self.assertEqual((row["stopped_count"], row["slow_count"]), ("1", "0"))
        self.assertEqual(row["density"], "LOW")
        self.assertEqual((row["priority_active"], row["accident_count"]), ("1", "3"))
        speeds = self.logger.speeds.read_all()
        self.assertEqual([(r["actor_id"], r["category"], r["speed_kmh"], r["state"])
                          for r in speeds],
                         [("1", "car", "36.0", "NORMAL"), ("2", "ambulance", "0.0", "STOPPED")])

    def test_sample_due_follows_the_interval(self):
        self.assertTrue(self.logger.sample_due(0.0))
        self.logger.log_sample(10.0, 2, {}, make_speeds(), classify_density(2, 18.0))
        self.assertFalse(self.logger.sample_due(11.9))
        self.assertTrue(self.logger.sample_due(12.0))


class TestEvents(DataLoggerCase):
    def test_signal_events(self):
        written = self.logger.log_signal_events([
            {"time": 5.0, "intersection": "INT-1", "event": "GREEN", "phase": "axis0",
             "green_s": 16.0, "queued": [4, 0], "priority": False},
            {"time": 21.0, "intersection": "INT-1", "event": "YELLOW", "phase": "axis0"},
        ])
        self.assertEqual(written, 2)
        green, yellow = self.logger.signals.read_all()
        self.assertEqual((green["event"], green["phase"], green["green_s"]),
                         ("GREEN", "axis0", "16.0"))
        self.assertEqual((green["queued"], green["priority"]), ("4;0", "False"))
        self.assertEqual((yellow["event"], yellow["green_s"], yellow["queued"]),
                         ("YELLOW", "", ""))

    def test_emergency_events(self):
        written = self.logger.log_emergency_events([
            {"time": 5.0, "event": "AMBULANCE_DETECTED", "actor_id": 89,
             "type_id": "vehicle.ford.ambulance", "x": 27.7, "y": 24.8},
            {"time": 7.5, "event": "EMERGENCY_PRIORITY_ACTIVATED", "intersection": "INT-2",
             "phase": "axis0", "actor_id": 89, "distance_m": 67.1234, "reason": "approaching"},
            {"time": 7.5, "event": "PRIORITY_REQUESTED", "intersection": "INT-2",
             "phase": "axis1", "target_phase": "axis0"},
        ])
        self.assertEqual(written, 3)
        detected, activated, requested = self.logger.emergency.read_all()
        self.assertEqual((detected["event"], detected["actor_id"], detected["x"],
                          detected["y"], detected["intersection"]),
                         ("AMBULANCE_DETECTED", "89", "27.7", "24.8", ""))
        self.assertEqual((activated["intersection"], activated["phase"],
                          activated["distance_m"], activated["reason"]),
                         ("INT-2", "axis0", "67.12", "approaching"))
        self.assertEqual(requested["phase"], "axis0")          # the requested phase

    def test_empty_event_lists_write_nothing(self):
        self.assertEqual(self.logger.log_signal_events([]), 0)
        self.assertEqual(self.logger.log_emergency_events([]), 0)
        self.assertFalse(self.logger.signals.path.exists())
        self.assertFalse(self.logger.emergency.path.exists())


class TestFailures(DataLoggerCase):
    def test_unwritable_file_does_not_raise_and_warns_once(self):
        self.logger.traffic.path.mkdir()          # a folder where the file should be
        density = classify_density(2, 18.0)
        with self.assertLogs("modules.data_logger", level="WARNING") as captured:
            first = self.logger.log_sample(1.0, 2, {}, make_speeds(), density)
            second = self.logger.log_sample(3.0, 2, {}, make_speeds(), density)
        self.assertFalse(first)
        self.assertFalse(second)
        self.assertEqual(len(captured.records), 1)            # warned once, not every time
        self.assertEqual(len(self.logger.speeds.read_all()), 4)   # other files still work

    def test_locked_accident_log_does_not_break_the_tracker(self):
        with tempfile.TemporaryDirectory() as folder:
            tracker = AccidentTracker(log=AccidentLog(Path(folder)),   # a folder, not a file
                                      merge_window_s=3.0, min_intensity=100.0)
            raw = RawCollision(10.0, 1, "vehicle.tesla.model3", 2, "vehicle.audi.tt",
                               500.0, 1.0, 2.0, 3.0)
            tracker.update([raw], 10.0)
            with self.assertLogs("modules.accident_detection", level="ERROR"):
                events = tracker.update([], 14.0)
            self.assertEqual([e["event"] for e in events], ["ACCIDENT_FINALIZED"])
            self.assertEqual(len(tracker.accidents), 1)


if __name__ == "__main__":
    unittest.main()