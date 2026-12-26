"""Offline tests for publish retries and the dashboard liveness check.

Run:  py -3.12 -m unittest tests.test_state_liveness -v
"""

import tempfile
import unittest
from datetime import datetime, timedelta
from pathlib import Path
from unittest import mock

from modules.state_publisher import (StatePublisher, is_live, read_state,
                                     state_age_s)

NOW = datetime(2026, 12, 13, 14, 0, 0)


def state_at(seconds_ago, running=True):
    return {"running": running,
            "updated_at": (NOW - timedelta(seconds=seconds_ago)).isoformat(timespec="seconds")}


class TestRetries(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.path = Path(self.folder.name) / "live_state.json"
        self.sleeps = []
        self.publisher = StatePublisher(self.path, retry_delay_s=0.2,
                                        sleep=self.sleeps.append)

    def test_no_retries_by_default(self):
        with mock.patch("modules.state_publisher.os.replace",
                        side_effect=PermissionError("locked")) as replace:
            with self.assertLogs("modules.state_publisher", level="WARNING"):
                self.assertFalse(self.publisher.publish({"running": False}))
        self.assertEqual(replace.call_count, 1)
        self.assertEqual(self.sleeps, [])

    def test_retry_succeeds_after_transient_lock(self):
        real_replace = __import__("os").replace
        attempts = {"n": 0}

        def flaky(src, dst):
            attempts["n"] += 1
            if attempts["n"] < 3:
                raise PermissionError("locked")
            return real_replace(src, dst)

        with mock.patch("modules.state_publisher.os.replace", side_effect=flaky):
            self.assertTrue(self.publisher.publish({"running": False}, retries=5))
        self.assertEqual(attempts["n"], 3)
        self.assertEqual(self.sleeps, [0.2, 0.2])
        self.assertEqual(read_state(self.path), {"running": False})
        self.assertEqual([p.name for p in self.path.parent.iterdir()], ["live_state.json"])

    def test_gives_up_after_the_retries_and_warns_once(self):
        with mock.patch("modules.state_publisher.os.replace",
                        side_effect=PermissionError("locked")) as replace:
            with self.assertLogs("modules.state_publisher", level="WARNING") as captured:
                self.assertFalse(self.publisher.publish({"x": 1}, retries=3))
        self.assertEqual(replace.call_count, 4)
        self.assertEqual(len(self.sleeps), 3)
        self.assertEqual(len(captured.records), 1)
        self.assertEqual(list(self.path.parent.iterdir()), [])        # no temp file left


class TestLiveness(unittest.TestCase):
    def test_age(self):
        self.assertEqual(state_age_s(state_at(3), now=NOW), 3.0)
        self.assertIsNone(state_age_s({"updated_at": "garbage"}, now=NOW))
        self.assertIsNone(state_age_s({}, now=NOW))
        self.assertIsNone(state_age_s(None, now=NOW))

    def test_fresh_and_running_is_live(self):
        self.assertTrue(is_live(state_at(1), max_age_s=5.0, now=NOW))
        self.assertTrue(is_live(state_at(5), max_age_s=5.0, now=NOW))

    def test_old_running_state_is_not_live(self):
        self.assertFalse(is_live(state_at(6), max_age_s=5.0, now=NOW))
        self.assertFalse(is_live(state_at(3600), max_age_s=5.0, now=NOW))

    def test_stopped_state_is_not_live_even_if_fresh(self):
        self.assertFalse(is_live(state_at(1, running=False), max_age_s=5.0, now=NOW))

    def test_missing_or_broken_state_is_not_live(self):
        self.assertFalse(is_live(None, now=NOW))
        self.assertFalse(is_live({}, now=NOW))
        self.assertFalse(is_live({"running": True}, now=NOW))
        self.assertFalse(is_live({"running": True, "updated_at": "nope"}, now=NOW))


if __name__ == "__main__":
    unittest.main()