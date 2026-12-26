"""Offline tests for the dashboard helpers (no Streamlit, no CARLA).

Run:  py -3.12 -m unittest tests.test_dashboard_helpers -v
"""

import tempfile
import unittest
from datetime import datetime, timedelta
from pathlib import Path

import pandas as pd

from dashboard import helpers

NOW = datetime(2026, 12, 13, 14, 0, 0)
ICON = helpers.LIGHT_ICON


def make_state(seconds_ago=1, running=True):
    updated = (NOW - timedelta(seconds=seconds_ago)).isoformat(timespec="seconds")
    return {
        "running": running, "updated_at": updated, "sim_time_s": 100.0,
        "traffic": {"vehicle_count": 3, "categories": {"car": 2, "ambulance": 1},
                    "average_speed_kmh": 21.456, "stopped_count": 1, "slow_count": 0,
                    "long_stopped_ids": [7], "density": "LOW",
                    "density_reason": "count=3 -> LOW"},
        "vehicles": [
            {"actor_id": 2, "category": "car", "type_id": "vehicle.audi.tt",
             "speed_kmh": 10.0, "state": "NORMAL", "long_stopped": False},
            {"actor_id": 1, "category": "ambulance", "type_id": "vehicle.ford.ambulance",
             "speed_kmh": 40.0, "state": "NORMAL", "long_stopped": False},
            {"actor_id": 3, "category": "truck", "type_id": "vehicle.carlamotors.carlacola",
             "speed_kmh": 0.0, "state": "STOPPED", "long_stopped": True},
        ],
        "signals": [
            {"intersection": "INT-1", "state": "GREEN", "phase": "axis0",
             "seconds_left": 4.26, "priority_phase": None,
             "lights": {"18": "Red", "9": "Green"}},
            {"intersection": "INT-2", "state": None, "phase": None,
             "seconds_left": None, "priority_phase": "axis1", "lights": {"5": "Yellow"}},
        ],
        "ambulances": [
            {"actor_id": 5, "intersection": "INT-1", "distance_m": 40.04,
             "trend": "APPROACHING", "in_range": True, "x": 1.0, "y": 2.0},
            {"actor_id": 6, "intersection": None, "distance_m": None,
             "trend": "UNKNOWN", "in_range": False, "x": None, "y": None},
        ],
        "emergency": {"granted": [{"intersection": "INT-2", "phase": "axis1", "since": 5.0}],
                      "claims": []},
        "alerts": {
            "accident_count": 2,
            "latest_accident": {
                "accident_id": "ACC-1", "status": "DETECTED",
                "detected_at": "2026-12-13T14:00:00",
                "vehicle_1_type": "vehicle.tesla.model3", "vehicle_1_id": 1,
                "vehicle_2_type": "static.prop.fence", "vehicle_2_id": None,
                "x": 19.64, "y": 24.7, "intensity": 28961.0, "severity": "SEVERE"},
            "recent": [
                {"timestamp": "t1", "level": "INFO", "kind": "A", "message": "first"},
                {"timestamp": "t2", "level": "CRITICAL", "kind": "B", "message": "second"},
            ]},
        "errors": {"count": 0, "last": None},
    }


class TestLiveness(unittest.TestCase):
    def check(self, state):
        return helpers.liveness(state, now=NOW, max_age_s=5.0)

    def test_live(self):
        self.assertEqual(self.check(make_state(1)), (helpers.LIVE, "Updated 1 s ago"))

    def test_running_but_old_is_stale(self):
        status, message = self.check(make_state(60))
        self.assertEqual(status, helpers.STALE)
        self.assertIn("60 s", message)

    def test_clean_shutdown_is_stopped_even_when_fresh_or_old(self):
        self.assertEqual(self.check(make_state(1, running=False))[0], helpers.STOPPED)
        self.assertEqual(self.check(make_state(3600, running=False))[0], helpers.STOPPED)

    def test_missing_state_is_no_data(self):
        self.assertEqual(self.check(None)[0], helpers.NO_DATA)
        self.assertEqual(self.check({})[0], helpers.NO_DATA)

    def test_unreadable_timestamp_is_stale(self):
        status, message = self.check({"running": True, "updated_at": "garbage"})
        self.assertEqual(status, helpers.STALE)
        self.assertIn("unknown time", message)


class TestLiveState(unittest.TestCase):
    def test_traffic_summary(self):
        summary = helpers.traffic_summary(make_state())
        self.assertEqual(summary["vehicle_count"], 3)
        self.assertAlmostEqual(summary["average_speed_kmh"], 21.456)
        self.assertEqual(summary["categories"], {"car": 2, "ambulance": 1})
        self.assertEqual(summary["long_stopped_ids"], [7])
        self.assertEqual(summary["accident_count"], 2)

    def test_traffic_summary_defaults_on_empty_state(self):
        summary = helpers.traffic_summary({})
        self.assertEqual((summary["vehicle_count"], summary["density"],
                          summary["categories"], summary["accident_count"]),
                         (0, "-", {}, 0))

    def test_vehicles_sorted_fastest_first(self):
        frame = helpers.vehicles_frame(make_state())
        self.assertEqual(list(frame["actor_id"]), [1, 2, 3])
        self.assertEqual(list(frame.columns), helpers.VEHICLE_COLUMNS)

    def test_vehicles_frame_without_vehicles(self):
        frame = helpers.vehicles_frame({})
        self.assertTrue(frame.empty)
        self.assertEqual(list(frame.columns), helpers.VEHICLE_COLUMNS)

    def test_lights_text_sorts_numerically_for_string_keys(self):
        text = helpers.lights_text({"18": "Red", "9": "Green", "10": "Weird"})
        self.assertEqual(text, f"{ICON['Green']} 9  {helpers.UNKNOWN_LIGHT_ICON} 10  "
                               f"{ICON['Red']} 18")

    def test_signal_rows(self):
        first, second = helpers.signal_rows(make_state())
        self.assertEqual(first["Intersection"], "INT-1")
        self.assertEqual(first["Cycle state"], "GREEN")
        self.assertEqual(first["Seconds left"], 4.3)
        self.assertEqual(first["Priority"], "-")
        self.assertEqual(first["Lights"], f"{ICON['Green']} 9  {ICON['Red']} 18")
        self.assertEqual((second["Cycle state"], second["Phase"], second["Seconds left"],
                          second["Priority"]), ("-", "-", 0.0, "axis1"))

    def test_ambulance_rows(self):
        first, second = helpers.ambulance_rows(make_state())
        self.assertEqual((first["Distance (m)"], first["Position"], first["Trend"]),
                         (40.0, "(1.0, 2.0)", "APPROACHING"))
        self.assertEqual((second["Nearest intersection"], second["Distance (m)"],
                          second["Position"]), ("-", None, "(0.0, 0.0)"))

    def test_priority_lines(self):
        self.assertEqual(helpers.priority_lines(make_state()),
                         ["INT-2: axis1 has priority"])
        self.assertEqual(helpers.priority_lines({}), [])


class TestAlertsAndAccidents(unittest.TestCase):
    def test_alerts_newest_first_and_limited(self):
        rows = helpers.alert_rows(make_state())
        self.assertEqual([r["Message"] for r in rows], ["second", "first"])
        self.assertEqual(len(helpers.alert_rows(make_state(), limit=1)), 1)
        self.assertEqual(helpers.alert_rows({}), [])

    def test_latest_accident_info(self):
        info = helpers.latest_accident_info(make_state())
        self.assertEqual(info["Vehicle 1"], "vehicle.tesla.model3 (id 1)")
        self.assertEqual(info["Vehicle 2"], "static.prop.fence")
        self.assertEqual(info["Location (x, y)"], "(19.6, 24.7)")
        self.assertEqual(info["Intensity"], "28961 (SEVERE)")
        self.assertEqual(info["Status"], "DETECTED")

    def test_no_accident(self):
        self.assertIsNone(helpers.latest_accident_info({}))
        self.assertIsNone(helpers.latest_accident_info(
            {"alerts": {"latest_accident": None}}))

    def test_accident_table_newest_first_and_limited(self):
        frame = pd.DataFrame({"accident_id": ["a", "b", "c"], "x": [1, 2, 3],
                              "extra_column": [0, 0, 0]})
        table = helpers.accident_table(frame, limit=2)
        self.assertEqual(list(table["accident_id"]), ["c", "b"])
        self.assertEqual(list(table.columns), ["accident_id", "x"])
        self.assertTrue(helpers.accident_table(pd.DataFrame()).empty)


class TestCsvHistory(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.path = Path(self.folder.name) / "traffic_log.csv"

    def test_read_csv_safe(self):
        self.assertTrue(helpers.read_csv_safe(self.path).empty)             # missing
        self.path.write_text("", encoding="utf-8")
        self.assertTrue(helpers.read_csv_safe(self.path).empty)             # empty file
        self.path.write_text("a,b\n1,2\n3,4\n5,6\n", encoding="utf-8")
        self.assertEqual(len(helpers.read_csv_safe(self.path)), 3)
        self.assertEqual(list(helpers.read_csv_safe(self.path, tail=2)["a"]), [3, 5])
        self.assertTrue(helpers.read_csv_safe(Path(self.folder.name)).empty)  # a folder

    def make_traffic(self):
        return pd.DataFrame({
            "timestamp": ["2026-12-13T14:00:00", "2026-12-13T14:00:02", "bad time"],
            "vehicle_count": [3, 5, 4], "avg_speed_kmh": [10.0, 20.0, 30.0],
            "density": ["LOW", "LOW", "HIGH"]})

    def test_history_frame_drops_bad_timestamps(self):
        frame = helpers.history_frame(self.make_traffic())
        self.assertEqual(len(frame), 2)
        self.assertEqual(list(frame.columns), ["vehicle_count", "avg_speed_kmh"])
        self.assertEqual(frame.index.name, "timestamp")

    def test_history_frame_missing_columns_or_empty(self):
        self.assertTrue(helpers.history_frame(pd.DataFrame()).empty)
        self.assertTrue(helpers.history_frame(pd.DataFrame({"timestamp": ["x"]})).empty)

    def test_density_counts(self):
        counts = helpers.density_counts(self.make_traffic())
        self.assertEqual(list(counts.index), ["LOW", "MEDIUM", "HIGH"])
        self.assertEqual(counts.to_dict(), {"LOW": 2, "MEDIUM": 0, "HIGH": 1})
        self.assertEqual(helpers.density_counts(pd.DataFrame()).to_dict(),
                         {"LOW": 0, "MEDIUM": 0, "HIGH": 0})

    def test_history_stats(self):
        stats = helpers.history_stats(self.make_traffic())
        self.assertEqual(stats, {"samples": 3, "mean_speed_kmh": 20.0, "peak_vehicles": 5})
        self.assertEqual(helpers.history_stats(pd.DataFrame()),
                         {"samples": 0, "mean_speed_kmh": None, "peak_vehicles": None})


if __name__ == "__main__":
    unittest.main()