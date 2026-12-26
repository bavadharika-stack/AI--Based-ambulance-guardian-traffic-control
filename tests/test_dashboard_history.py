"""Offline tests for run separation in the history charts and for the signal
rows shown after control is released.

Run:  py -3.12 -m unittest tests.test_dashboard_history -v
"""

import unittest

import pandas as pd

from dashboard import helpers


def frame(stamps):
    return pd.DataFrame({"timestamp": stamps, "vehicle_count": list(range(len(stamps)))})


class TestLatestRunRows(unittest.TestCase):
    def test_keeps_only_the_last_run(self):
        data = frame(["2026-12-13T14:00:00", "2026-12-13T14:00:02", "2026-12-13T14:00:04",
                      "2026-12-13T15:00:00", "2026-12-13T15:00:02"])
        self.assertEqual(list(helpers.latest_run_rows(data)["vehicle_count"]), [3, 4])

    def test_three_runs_returns_the_third(self):
        data = frame(["2026-12-13T10:00:00", "2026-12-13T10:00:02",
                      "2026-12-13T12:00:00", "2026-12-13T12:00:02",
                      "2026-12-13T15:00:00"])
        self.assertEqual(list(helpers.latest_run_rows(data)["vehicle_count"]), [4])

    def test_single_run_is_unchanged(self):
        data = frame(["2026-12-13T14:00:00", "2026-12-13T14:00:02", "2026-12-13T14:00:04"])
        self.assertEqual(list(helpers.latest_run_rows(data)["vehicle_count"]), [0, 1, 2])

    def test_gap_boundary(self):
        same = frame(["2026-12-13T14:00:00", "2026-12-13T14:00:08"])
        self.assertEqual(len(helpers.latest_run_rows(same)), 2)
        split = frame(["2026-12-13T14:00:00", "2026-12-13T14:00:09"])
        self.assertEqual(list(helpers.latest_run_rows(split)["vehicle_count"]), [1])

    def test_back_to_back_runs_ten_seconds_apart_are_split(self):
        data = frame(["2026-12-13T15:51:18", "2026-12-13T15:51:20",
                      "2026-12-13T15:51:30", "2026-12-13T15:51:32"])
        self.assertEqual(list(helpers.latest_run_rows(data)["vehicle_count"]), [2, 3])

    def test_short_stall_does_not_split_a_run(self):
        data = frame(["2026-12-13T14:00:00", "2026-12-13T14:00:05", "2026-12-13T14:00:07"])
        self.assertEqual(len(helpers.latest_run_rows(data)), 3)

    def test_sim_time_or_accident_count_going_back_starts_a_new_run(self):
        stamps = ["2026-12-13T14:00:00", "2026-12-13T14:00:02", "2026-12-13T14:00:06"]
        for column, values in (("sim_time_s", [90.0, 92.0, 3.0]),
                               ("accident_count", [1, 2, 0])):
            data = frame(stamps)
            data[column] = values
            self.assertEqual(list(helpers.latest_run_rows(data)["vehicle_count"]), [2])

    def test_custom_gap(self):
        data = frame(["2026-12-13T14:00:00", "2026-12-13T14:00:05"])
        self.assertEqual(len(helpers.latest_run_rows(data, gap_s=10.0)), 2)
        self.assertEqual(len(helpers.latest_run_rows(data, gap_s=3.0)), 1)

    def test_unreadable_timestamps_are_dropped(self):
        data = frame(["2026-12-13T14:00:00", "not a time", "2026-12-13T14:00:04"])
        self.assertEqual(list(helpers.latest_run_rows(data)["vehicle_count"]), [0, 2])

    def test_empty_and_missing_column(self):
        self.assertTrue(helpers.latest_run_rows(pd.DataFrame()).empty)
        no_time = pd.DataFrame({"vehicle_count": [1, 2]})
        self.assertEqual(len(helpers.latest_run_rows(no_time)), 2)

    def test_all_columns_are_kept(self):
        data = frame(["2026-12-13T14:00:00"])
        data["density"] = "LOW"
        self.assertEqual(list(helpers.latest_run_rows(data).columns),
                         ["timestamp", "vehicle_count", "density"])


class TestSignalRowsAfterRelease(unittest.TestCase):
    def test_released_intersection_shows_no_stale_values(self):
        state = {"signals": [{"intersection": "INT-1", "state": None, "phase": None,
                              "seconds_left": 0.4, "priority_phase": None,
                              "lights": {"9": "Red"}}]}
        row = helpers.signal_rows(state)[0]
        self.assertEqual(row["Seconds left"], 0.0)
        self.assertIn("CARLA", row["Lights"])
        self.assertEqual((row["Cycle state"], row["Phase"]), ("-", "-"))

    def test_active_intersection_still_shows_its_values(self):
        state = {"signals": [{"intersection": "INT-1", "state": "GREEN", "phase": "axis0",
                              "seconds_left": 4.26, "priority_phase": None,
                              "lights": {"9": "Green"}}]}
        row = helpers.signal_rows(state)[0]
        self.assertEqual(row["Seconds left"], 4.3)
        self.assertEqual(row["Lights"], f"{helpers.LIGHT_ICON['Green']} 9")


if __name__ == "__main__":
    unittest.main()