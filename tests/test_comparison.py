"""Offline tests for the with/without comparison.

Run:  py -3.12 -m unittest tests.test_comparison -v
"""

import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import run_comparison
from modules.comparison import (ACCIDENTS, FIELDS, append_summary, compare, read_summaries,
                                missing_runs, text_report)


def row(seed, helping, kmh, batch="b1"):
    data = dict.fromkeys(FIELDS, 0)
    data.update(batch=batch, seed=str(seed), ambulance_help="yes" if helping else "no",
                ambulance_kmh=kmh, ambulance_stopped_pct=5 if helping else 20, others_kmh=18)
    return data


class TestCompare(unittest.TestCase):
    def test_pairs_by_seed_and_averages(self):
        rows = [row(1, True, 24), row(1, False, 20), row(2, False, 16), row(2, True, 15),
                row(3, True, 21), row(3, False, 14), row(4, True, 99)]        # 4 has no partner
        result = compare(rows)
        self.assertEqual((result["pairs"], result["enough"], result["faster_in"]), (3, True, 2))
        self.assertEqual(result["ambulance_kmh"], {"with": 20.0, "without": 16.7})
        self.assertEqual(result["speed_gain_pct"], 20)

    def test_only_the_latest_batch_and_ordinary_runs_are_ignored(self):
        rows = [row(1, True, 50), row(1, False, 1), row(1, True, 20, "b2"),
                row(1, False, 20, "b2"), row(1, True, 90, "")]
        result = compare(rows)
        self.assertEqual((result["batch"], result["speed_gain_pct"]), ("b2", 0))
        self.assertFalse(result["enough"])
        self.assertIn("luck", text_report(result))

    def test_a_run_in_which_nobody_drove_is_left_out_whoever_it_hurts(self):
        for helping in (True, False):
            dead = dict(row(1, helping, 0), others_kmh=0.0)
            rows = [dead, row(1, not helping, 13), row(2, True, 26), row(2, False, 23)]
            result = compare(rows)
            self.assertEqual((result["pairs"], result["failed"], result["to_repeat"]), (1, 1, 1))
            self.assertEqual(result["ambulance_kmh"], {"with": 26.0, "without": 23.0})
            self.assertEqual(missing_runs(rows, "b1"), [("1", "yes" if helping else "no")])

    def test_a_blocked_ambulance_in_moving_traffic_still_counts(self):
        rows = [row(1, True, 0), row(1, False, 20)]
        self.assertEqual(compare(rows)["ambulance_kmh"], {"with": 0.0, "without": 20.0})

    def test_a_repeated_run_replaces_the_failed_one(self):
        rows = [dict(row(1, True, 0), others_kmh=0.0), row(1, False, 13), row(1, True, 25)]
        result = compare(rows)
        self.assertEqual((result["pairs"], result["to_repeat"]), (1, 0))
        self.assertEqual(result["ambulance_kmh"]["with"], 25.0)

    def test_nothing_to_compare(self):
        self.assertIsNone(compare([]))
        self.assertIsNone(compare([row(1, True, 20)]))
        self.assertIn("No complete pair", text_report(None))

    def test_accident_prevention_is_a_separate_question(self):
        def run(seed, acting, near):
            return dict(row(seed, True, 20, "acc"), near_misses=near,
                        accident_prevention="yes" if acting else "no")
        rows = [row(1, True, 24), row(1, False, 20), run(1, True, 4), run(1, False, 10)]
        self.assertEqual(compare(rows)["batch"], "b1")
        result = compare(rows, factor=ACCIDENTS)
        self.assertEqual((result["batch"], result["safer_in"]), ("acc", 1))
        self.assertEqual(result["near_misses"], {"with": 4.0, "without": 10.0})
        self.assertIn("near misses", text_report(result))

    def test_file_of_an_older_version_gets_the_new_columns(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "run_summary.csv"
            path.write_text("batch,seed,ambulance_help\nold,1,yes\n", encoding="utf-8")
            append_summary(row(2, True, 24), path)
            rows = read_summaries(path)
            self.assertEqual([(r["batch"], r["seed"], r["near_misses"]) for r in rows],
                             [("old", "1", ""), ("b1", "2", "0")])

    def test_file_round_trip(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "sub" / "run_summary.csv"
            self.assertEqual(read_summaries(path), [])
            append_summary(row(1, True, 24), path)
            append_summary(row(1, False, 20), path)
            self.assertEqual(compare(read_summaries(path))["speed_gain_pct"], 20)


class TestRunner(unittest.TestCase):
    def test_each_traffic_runs_twice_and_the_order_alternates(self):
        plan = run_comparison.commands("b", 2, 30, 180)
        without = ["--no-ambulance-help" in command for _, command in plan]
        self.assertEqual(without, [False, True, True, False])
        seeds = [command[command.index("--seed") + 1] for _, command in plan]
        self.assertEqual(seeds, ["1", "1", "2", "2"])

    def test_accident_test_switches_the_prevention(self):
        run = mock.Mock(return_value=SimpleNamespace(returncode=0))
        with mock.patch("builtins.print"), \
                mock.patch.object(run_comparison, "read_summaries", return_value=[]):
            run_comparison.main(["--test", "accidents", "--pairs", "1"], run=run)
        used = [call.args[0] for call in run.call_args_list]
        self.assertEqual(["--no-accident-prevention" in c for c in used], [False, True])
        self.assertFalse(any("--no-ambulance-help" in c for c in used))

    def test_stops_after_a_failed_run(self):
        run = mock.Mock(return_value=SimpleNamespace(returncode=1))
        with mock.patch("builtins.print"), \
                mock.patch.object(run_comparison, "read_summaries", return_value=[]):
            self.assertEqual(run_comparison.main(["--pairs", "3"], run=run), 1)
        self.assertEqual(run.call_count, run_comparison.ATTEMPTS)

    def test_repair_repeats_only_the_failed_run_in_the_same_batch(self):
        rows = [dict(row(1, True, 0, "20261226-1"), others_kmh=0.0), row(1, False, 13, "20261226-1"),
                row(2, True, 26, "20261226-1"), row(2, False, 23, "20261226-1")]
        run = mock.Mock(return_value=SimpleNamespace(returncode=0))
        with mock.patch("builtins.print"), \
                mock.patch.object(run_comparison, "read_summaries", return_value=rows):
            run_comparison.main(["--repair"], run=run)
        command, = [call.args[0] for call in run.call_args_list]
        self.assertEqual(command[command.index("--seed") + 1], "1")
        self.assertEqual(command[command.index("--batch") + 1], "20261226-1")
        self.assertNotIn("--no-ambulance-help", command)


if __name__ == "__main__":
    unittest.main()
