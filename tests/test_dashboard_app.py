"""Offline tests that run the whole dashboard page with Streamlit's own test tool.

Run:  py -3.12 -m unittest tests.test_dashboard_app -v
"""

import json
import tempfile
import unittest
from datetime import datetime, timedelta
from pathlib import Path
from unittest import mock

from streamlit.testing.v1 import AppTest

import config

APP = Path(__file__).resolve().parent.parent / "dashboard" / "app.py"
ACCIDENT = {"accident_id": "ACC-1", "status": "RECORDED", "detected_at": "2026-12-24T15:10:57",
            "vehicle_1_type": "vehicle.audi.tt", "vehicle_1_id": 1,
            "vehicle_2_type": "vehicle.seat.leon", "vehicle_2_id": 2,
            "x": 1.0, "y": 2.0, "intensity": 500.0, "severity": "MINOR"}


class TestDashboardPage(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.folder = Path(temp.name)
        for name in ("STATE_FILE", "TRAFFIC_LOG_FILE", "ACCIDENT_LOG_FILE", "ROAD_MAP_FILE"):
            patch = mock.patch.object(config, name, self.folder / getattr(config, name).name)
            patch.start()
            self.addCleanup(patch.stop)

    def write(self, samples, accident=None, priority=False):
        state = {"running": True, "updated_at": datetime.now().isoformat(timespec="seconds"),
                 "sim_time_s": 1.0, "traffic": {"vehicle_count": 5, "density": "LOW"},
                 "alerts": {"accident_count": int(bool(accident)), "latest_accident": accident,
                            "recent": []},
                 "emergency": {"granted": [{"intersection": "INT-1", "phase": "axis0"}]
                               if priority else []}}
        config.STATE_FILE.write_text(json.dumps(state), encoding="utf-8")
        start = datetime(2026, 12, 24, 15, 0, 0)
        rows = ["timestamp,vehicle_count,avg_speed_kmh,density"]
        rows += [f"{(start + timedelta(seconds=2 * i)).isoformat()},5,20.0,LOW"
                 for i in range(samples)]
        config.TRAFFIC_LOG_FILE.write_text("\n".join(rows) + "\n", encoding="utf-8")

    def assert_page(self, app, samples):
        self.assertEqual([e.value for e in app.exception], [])
        captions = [c.value for c in app.caption if "samples (" in c.value]
        self.assertEqual(len(captions), 1)
        self.assertTrue(captions[0].startswith(f"{samples} samples"), captions[0])
        self.assertEqual([h.value for h in app.subheader],
                         ["Traffic overview", "Traffic signals",
                          "Ambulances and emergency priority", "Accidents",
                          "Historical traffic statistics"])

    def test_history_line_is_right_before_and_after_the_first_accident(self):
        self.write(10)
        app = AppTest.from_file(str(APP), default_timeout=30).run()
        app.sidebar.radio[0].set_value("Technical").run()
        self.assert_page(app, 10)
        self.write(12, accident=ACCIDENT, priority=True)
        self.assert_page(app.run(), 12)
        self.write(15, accident=ACCIDENT)
        self.assert_page(app.run(), 15)

    def test_simple_view_is_the_default(self):
        self.write(10, accident=ACCIDENT)
        app = AppTest.from_file(str(APP), default_timeout=30).run()
        self.assertEqual(len(app.exception), 0)
        self.assertEqual(len(app.subheader), 0)
        self.assertEqual(app.sidebar.radio[0].value, "Simple")

    def test_no_state_file_shows_a_message_and_no_error(self):
        app = AppTest.from_file(str(APP), default_timeout=30).run()
        self.assertEqual(len(app.exception), 0)
        app.sidebar.radio[0].set_value("Technical").run()
        self.assertEqual(len(app.exception), 0)
        self.assertIn("NO DATA", app.info[0].value)


if __name__ == "__main__":
    unittest.main()
