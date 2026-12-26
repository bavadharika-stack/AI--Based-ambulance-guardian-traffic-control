"""Offline unit tests for the alert system (no CARLA needed).

Run:  py -3.12 -m unittest tests.test_alert_system -v
"""

import json
import tempfile
import unittest
from datetime import datetime
from pathlib import Path

from modules.accident_detection import DETECTED, FINALIZED, AccidentRecord
from modules.alert_system import (CRITICAL, INFO, WARNING, AlertSystem,
                                  format_accident_message)


def make_record(**changes):
    values = dict(accident_id="ACC-1", detected_at="2026-12-13T14:00:00", sim_time_s=10.0,
                  vehicle_1_id=1, vehicle_1_type="vehicle.tesla.model3",
                  vehicle_1_category="car", vehicle_2_id=2,
                  vehicle_2_type="vehicle.audi.tt", vehicle_2_category="car",
                  x=19.6, y=24.7, z=0.5, intensity=28961.0, severity="SEVERE",
                  collision_events=2, duration_s=0.1)
    values.update(changes)
    return AccidentRecord(**values)


def detected(record):
    return {"event": DETECTED, "time": 10.0, "record": record}


def finalized(record):
    return {"event": FINALIZED, "time": 13.0, "record": record}


class AlertTestCase(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.path = Path(self.folder.name) / "alerts.jsonl"
        self.printed = []
        self.alerts = self.make(self.path)

    def make(self, path, max_recent=50, printer=None):
        return AlertSystem(log_path=path, max_recent=max_recent,
                           printer=printer or self.printed.append,
                           wall_clock=lambda: datetime(2026, 12, 13, 14, 0, 0))


class TestAccidentAlerts(AlertTestCase):
    def test_detected_prints_banner_and_saves_alert(self):
        alert = self.alerts.handle_accident_event(detected(make_record()))
        self.assertEqual((alert.kind, alert.level), ("ACCIDENT", CRITICAL))
        self.assertEqual(self.alerts.accident_count, 1)
        self.assertEqual(len(self.printed), 1)
        banner = self.printed[0]
        for text in ("CRITICAL", "ACC-1", "(id 1)", "(id 2)", "(19.6, 24.7)", "SEVERE"):
            self.assertIn(text, banner)
        lines = self.path.read_text(encoding="utf-8").splitlines()
        self.assertEqual(len(lines), 1)
        saved = json.loads(lines[0])
        self.assertEqual((saved["kind"], saved["level"]), ("ACCIDENT", "CRITICAL"))
        self.assertEqual(saved["details"]["accident_id"], "ACC-1")
        self.assertEqual(saved["details"]["vehicle_2_id"], 2)
        self.assertEqual(self.alerts.latest_accident["status"], "DETECTED")

    def test_finalized_updates_record_without_a_new_banner(self):
        self.alerts.handle_accident_event(detected(make_record(intensity=500.0)))
        alert = self.alerts.handle_accident_event(finalized(make_record(intensity=9000.0)))
        self.assertEqual((alert.kind, alert.level), ("ACCIDENT_RECORDED", INFO))
        self.assertEqual(len(self.printed), 1)                 # still only the first banner
        self.assertEqual(self.alerts.accident_count, 1)
        self.assertEqual(self.alerts.latest_accident["status"], "RECORDED")
        self.assertEqual(self.alerts.latest_accident["intensity"], 9000.0)

    def test_older_accident_finalizing_does_not_replace_newer_one(self):
        a, b = make_record(accident_id="ACC-A"), make_record(accident_id="ACC-B")
        self.alerts.handle_accident_event(detected(a))
        self.alerts.handle_accident_event(detected(b))
        self.alerts.handle_accident_event(finalized(a))
        self.assertEqual(self.alerts.accident_count, 2)
        self.assertEqual(self.alerts.latest_accident["accident_id"], "ACC-B")
        self.assertEqual(self.alerts.latest_accident["status"], "DETECTED")

    def test_unknown_events_are_ignored(self):
        self.assertIsNone(self.alerts.handle_accident_event({"event": "SOMETHING"}))
        self.assertIsNone(self.alerts.handle_accident_event({"event": DETECTED}))
        self.assertEqual(self.alerts.accident_count, 0)
        self.assertEqual(self.printed, [])

    def test_static_object_message_has_no_missing_id(self):
        record = make_record(vehicle_2_id=None, vehicle_2_type="static.prop.fence")
        message = format_accident_message(record)
        self.assertIn("static.prop.fence", message)
        self.assertNotIn("None", message)

    def test_handle_accident_events_returns_only_real_alerts(self):
        alerts = self.alerts.handle_accident_events(
            [detected(make_record()), {"event": "OTHER"}])
        self.assertEqual(len(alerts), 1)


class TestRobustness(AlertTestCase):
    def test_recent_alerts_are_bounded(self):
        alerts = self.make(self.path, max_recent=3)
        for i in range(5):
            alerts.raise_alert("TEST", INFO, f"m{i}")
        self.assertEqual([a["message"] for a in alerts.snapshot()["recent"]],
                         ["m2", "m3", "m4"])

    def test_unwritable_log_does_not_raise(self):
        alerts = self.make(Path(self.folder.name))             # a folder, not a file
        with self.assertLogs("modules.alert_system", level="WARNING"):
            alert = alerts.raise_alert("TEST", INFO, "still works")
        self.assertEqual(len(alerts.snapshot()["recent"]), 1)
        self.assertEqual(alert.message, "still works")

    def test_failing_printer_does_not_raise(self):
        def broken(_text):
            raise RuntimeError("console broke")

        alerts = self.make(self.path, printer=broken)
        with self.assertLogs("modules.alert_system", level="WARNING"):
            alert = alerts.handle_accident_event(detected(make_record()))
        self.assertEqual(alert.level, CRITICAL)
        self.assertEqual(alerts.accident_count, 1)


class TestEmergencyAndSnapshot(AlertTestCase):
    def test_emergency_activation_and_release(self):
        activated = self.alerts.handle_emergency_event(
            {"event": "EMERGENCY_PRIORITY_ACTIVATED", "intersection": "INT-2",
             "phase": "axis0", "actor_id": 89})
        self.assertEqual(activated.level, WARNING)
        self.assertIn("INT-2", activated.message)
        self.assertIn("axis0", activated.message)
        self.assertIn("89", activated.message)
        released = self.alerts.handle_emergency_event(
            {"event": "EMERGENCY_PRIORITY_RELEASED", "intersection": "INT-2",
             "phase": "axis0", "reason": "cleared"})
        self.assertEqual(released.level, INFO)
        self.assertIn("cleared", released.message)
        self.assertEqual(self.printed, [])                     # no banner for these
        self.assertIsNone(self.alerts.handle_emergency_event({"event": "GREEN"}))

    def test_snapshot_structure(self):
        snapshot = self.alerts.snapshot()
        self.assertEqual(snapshot, {"accident_count": 0, "latest_accident": None,
                                    "recent": []})
        self.alerts.handle_accident_event(detected(make_record()))
        snapshot = self.alerts.snapshot()
        self.assertEqual(snapshot["accident_count"], 1)
        self.assertEqual(snapshot["latest_accident"]["accident_id"], "ACC-1")
        self.assertEqual(len(snapshot["recent"]), 1)
        json.dumps(snapshot)                                   # must be JSON-serializable


if __name__ == "__main__":
    unittest.main()