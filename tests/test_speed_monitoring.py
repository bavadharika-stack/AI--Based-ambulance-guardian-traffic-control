"""Offline unit tests for speed monitoring (no CARLA server needed).

Run:  py -3.12 -m unittest tests.test_speed_monitoring -v
"""

import unittest
from types import SimpleNamespace

from modules.speed_monitoring import (NORMAL, SLOW, STOPPED, SpeedMonitor,
                                      classify_motion, speed_kmh)
from modules.vehicle_detection import TrackedVehicle


class FakeActor:
    def __init__(self, actor_id, vx=0.0, vy=0.0, vz=0.0):
        self.id = actor_id
        self.velocity = SimpleNamespace(x=vx, y=vy, z=vz)

    def get_velocity(self):
        return self.velocity


class FakeWorld:
    def __init__(self):
        self.actors = {}

    def add(self, actor):
        self.actors[actor.id] = actor
        return actor

    def get_actors(self, ids):
        return [self.actors[i] for i in ids if i in self.actors]


def tracked(actor_id):
    return TrackedVehicle(actor_id, "vehicle.tesla.model3", "car", 0.0, 0.0)


class TestSpeedMath(unittest.TestCase):
    def test_axis_speed(self):
        self.assertAlmostEqual(speed_kmh(10, 0, 0), 36.0)

    def test_3d_speed(self):
        self.assertAlmostEqual(speed_kmh(3, 4, 0), 18.0)

    def test_zero(self):
        self.assertEqual(speed_kmh(0, 0, 0), 0.0)


class TestMotionClass(unittest.TestCase):
    def test_stopped(self):
        self.assertEqual(classify_motion(0.5), STOPPED)

    def test_stopped_boundary_is_slow(self):
        self.assertEqual(classify_motion(1.0), SLOW)

    def test_slow(self):
        self.assertEqual(classify_motion(5.0), SLOW)

    def test_slow_boundary_is_normal(self):
        self.assertEqual(classify_motion(10.0), NORMAL)

    def test_normal(self):
        self.assertEqual(classify_motion(30.0), NORMAL)


class TestMonitor(unittest.TestCase):
    def setUp(self):
        self.world = FakeWorld()
        self.monitor = SpeedMonitor(self.world, stopped_kmh=1.0, slow_kmh=10.0,
                                    long_stopped_after_s=10.0)

    def test_average_speed(self):
        self.world.add(FakeActor(1, vx=10.0))   # 36 km/h
        self.world.add(FakeActor(2))            # 0 km/h
        snap = self.monitor.update([tracked(1), tracked(2)], now=0.0)
        self.assertAlmostEqual(snap.average_kmh, 18.0)
        self.assertEqual(len(snap.vehicles), 2)

    def test_empty_input(self):
        snap = self.monitor.update([], now=0.0)
        self.assertEqual(snap.average_kmh, 0.0)
        self.assertEqual(snap.vehicles, [])

    def test_counts_stopped_and_slow(self):
        self.world.add(FakeActor(1))                # stopped
        self.world.add(FakeActor(2, vx=1.0))        # 3.6 km/h -> slow
        self.world.add(FakeActor(3, vx=10.0))       # 36 km/h -> normal
        snap = self.monitor.update([tracked(1), tracked(2), tracked(3)], now=0.0)
        self.assertEqual(snap.stopped_count, 1)
        self.assertEqual(snap.slow_count, 1)

    def test_long_stopped_after_threshold(self):
        self.world.add(FakeActor(1))
        self.assertEqual(self.monitor.update([tracked(1)], now=0.0).long_stopped_ids, [])
        self.assertEqual(self.monitor.update([tracked(1)], now=9.0).long_stopped_ids, [])
        self.assertEqual(self.monitor.update([tracked(1)], now=10.0).long_stopped_ids, [1])

    def test_moving_resets_stopped_timer(self):
        actor = self.world.add(FakeActor(1))
        self.monitor.update([tracked(1)], now=0.0)
        actor.velocity = SimpleNamespace(x=10.0, y=0.0, z=0.0)
        self.monitor.update([tracked(1)], now=5.0)
        actor.velocity = SimpleNamespace(x=0.0, y=0.0, z=0.0)
        self.monitor.update([tracked(1)], now=6.0)
        snap = self.monitor.update([tracked(1)], now=12.0)   # stopped for 6 s only
        self.assertEqual(snap.long_stopped_ids, [])

    def test_missing_actor_is_skipped(self):
        self.world.add(FakeActor(1, vx=10.0))
        snap = self.monitor.update([tracked(1), tracked(99)], now=0.0)
        self.assertEqual([v.actor_id for v in snap.vehicles], [1])


if __name__ == "__main__":
    unittest.main()