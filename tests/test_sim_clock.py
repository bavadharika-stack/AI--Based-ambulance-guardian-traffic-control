"""Offline tests for the steady-time option.

Run:  py -3.12 -m unittest tests.test_sim_clock -v
"""

import unittest
from types import SimpleNamespace

from modules.sim_clock import SimClock


class FakeWorld:
    """Behaves like CARLA: waiting for a tick in synchronous mode never returns."""

    def __init__(self, synchronous=False):
        self.settings = SimpleNamespace(synchronous_mode=synchronous, fixed_delta_seconds=None)
        self.time = 100.0

    def get_settings(self):
        return SimpleNamespace(**vars(self.settings))

    def apply_settings(self, settings):
        self.settings = settings

    def tick(self, timeout):
        assert self.settings.synchronous_mode
        self.time += self.settings.fixed_delta_seconds

    def get_snapshot(self):
        return SimpleNamespace(timestamp=SimpleNamespace(elapsed_seconds=self.time))

    def wait_for_tick(self, timeout):
        if self.settings.synchronous_mode:
            raise RuntimeError("time-out")
        self.time += 0.3
        return self.get_snapshot()


class FakeManager:
    synchronous = None

    def set_synchronous_mode(self, value):
        self.synchronous = value


class TestSimClock(unittest.TestCase):
    def setUp(self):
        self.world, self.manager = FakeWorld(), FakeManager()

    def test_normal_mode_changes_nothing(self):
        clock = SimClock(self.world, self.manager)
        self.assertAlmostEqual(clock.wait(), 100.3)
        clock.close()
        self.assertIsNone(self.manager.synchronous)

    def test_steady_steps_are_equal_and_not_faster_than_real_time(self):
        naps = []
        clock = SimClock(self.world, self.manager, steady=True, step_s=0.05,
                         wall=lambda: 7.0, sleep=naps.append)
        times = [clock.wait() for _ in range(3)]
        self.assertAlmostEqual(times[2] - times[1], 0.05)
        self.assertAlmostEqual(naps[0], 0.05)
        self.assertTrue(self.manager.synchronous)

    def test_close_gives_the_clock_back(self):
        clock = SimClock(self.world, self.manager, steady=True)
        clock.close()
        clock.close()
        self.assertFalse(self.world.settings.synchronous_mode)
        self.assertIsNone(self.world.settings.fixed_delta_seconds)
        self.assertFalse(self.manager.synchronous)
        self.world.wait_for_tick(1.0)

    def test_simulator_left_waiting_by_a_killed_run_is_repaired(self):
        world = FakeWorld(synchronous=True)
        with self.assertLogs("modules.sim_clock", level="WARNING"):
            clock = SimClock(world, self.manager)
        clock.wait()


if __name__ == "__main__":
    unittest.main()
