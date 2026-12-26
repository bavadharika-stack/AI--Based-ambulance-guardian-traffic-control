"""Offline unit tests for ambulance detection and tracking (no CARLA needed).

Run:  py -3.12 -m unittest tests.test_ambulance -v
"""

import unittest
from types import SimpleNamespace

from modules.ambulance_detection import (APPROACHING, MOVING_AWAY, STATIONARY,
                                         UNKNOWN, AmbulanceObservation,
                                         AmbulanceTracker, CarlaAmbulanceSource,
                                         intersection_center)
from modules.traffic_signal import Intersection, LightInfo
from modules.vehicle_detection import TrackedVehicle


def make_intersection(name, cx, cy):
    """Four stop lines 8 m from the centre, so the centre is exactly (cx, cy)."""
    stops = [(cx - 8.0, cy, 0.0), (cx + 8.0, cy, 180.0),
             (cx, cy - 8.0, 90.0), (cx, cy + 8.0, -90.0)]
    lights = [LightInfo(i, sx, sy, ((sx, sy, yaw),))
              for i, (sx, sy, yaw) in enumerate(stops, start=1)]
    return Intersection(name, lights, [])


def make_tracker(radius=120.0):
    return AmbulanceTracker(
        [make_intersection("A", 0.0, 0.0), make_intersection("B", 200.0, 0.0)],
        radius_m=radius, window_s=1.5, min_rate_mps=0.5)


def line(x0, y0, vx, vy, n, step=0.5):
    """n positions of a vehicle moving at (vx, vy) m/s, sampled every `step` s."""
    return [(x0 + vx * i * step, y0 + vy * i * step) for i in range(n)]


def drive(tracker, points, actor_id=1, step=0.5, start=0.0):
    """Feed one observation per step; returns the list of resulting statuses."""
    statuses = []
    for i, (x, y) in enumerate(points):
        result, _ = tracker.update([AmbulanceObservation(actor_id, x, y)],
                                   start + i * step)
        statuses.append(result[0])
    return statuses


class TestCenter(unittest.TestCase):
    def test_center_from_stop_waypoints(self):
        cx, cy = intersection_center(make_intersection("A", 10.0, 20.0))
        self.assertAlmostEqual(cx, 10.0)
        self.assertAlmostEqual(cy, 20.0)

    def test_fallback_to_light_positions(self):
        inter = Intersection("X", [LightInfo(1, 4.0, 6.0), LightInfo(2, 8.0, 10.0)], [])
        self.assertEqual(intersection_center(inter), (6.0, 8.0))

    def test_no_lights_gives_none(self):
        self.assertIsNone(intersection_center(Intersection("E", [], [])))


class TestSource(unittest.TestCase):
    def test_only_ambulances_are_reported(self):
        vehicles = [
            TrackedVehicle(1, "vehicle.tesla.model3", "car", 0.0, 0.0, x=1.0, y=2.0),
            TrackedVehicle(2, "vehicle.ford.ambulance", "ambulance", 0.0, 0.0, x=5.0, y=6.0),
            TrackedVehicle(3, "vehicle.dodge.charger_police", "police", 0.0, 0.0, x=9.0, y=9.0),
        ]
        source = CarlaAmbulanceSource(SimpleNamespace(vehicles=vehicles))
        observed = source.observe()
        self.assertEqual(len(observed), 1)
        self.assertEqual((observed[0].actor_id, observed[0].x, observed[0].y), (2, 5.0, 6.0))
        self.assertEqual(observed[0].source, "carla")


class TestTrend(unittest.TestCase):
    def test_first_sample_is_unknown(self):
        status = drive(make_tracker(), line(-100.0, 0.0, 10.0, 0.0, 1))[0]
        self.assertEqual(status.trend, UNKNOWN)
        self.assertIsNone(status.rate_mps)
        self.assertEqual(status.intersection, "A")
        self.assertAlmostEqual(status.distance_m, 100.0)
        self.assertTrue(status.in_range)

    def test_approaching(self):
        statuses = drive(make_tracker(), line(-100.0, 0.0, 10.0, 0.0, 7))
        self.assertEqual(statuses[2].trend, UNKNOWN)      # t = 1.0 s, window not full
        self.assertEqual(statuses[3].trend, APPROACHING)  # t = 1.5 s
        last = statuses[-1]
        self.assertEqual(last.trend, APPROACHING)
        self.assertEqual(last.intersection, "A")
        self.assertAlmostEqual(last.distance_m, 70.0)
        self.assertAlmostEqual(last.rate_mps, -10.0)

    def test_moving_away_ignores_intersection_out_of_range(self):
        # At x=50, B (200 m) is 150 m away: approaching but outside the 120 m radius.
        last = drive(make_tracker(), line(20.0, 0.0, 10.0, 0.0, 7))[-1]
        self.assertEqual(last.trend, MOVING_AWAY)
        self.assertEqual(last.intersection, "A")
        self.assertAlmostEqual(last.distance_m, 50.0)
        self.assertAlmostEqual(last.rate_mps, 10.0)

    def test_prefers_approaching_intersection_over_nearer_receding_one(self):
        last = drive(make_tracker(radius=200.0), line(20.0, 0.0, 10.0, 0.0, 7))[-1]
        self.assertEqual(last.intersection, "B")
        self.assertEqual(last.trend, APPROACHING)
        self.assertAlmostEqual(last.distance_m, 150.0)

    def test_stationary(self):
        last = drive(make_tracker(), [(-50.0, 0.0)] * 7)[-1]
        self.assertEqual(last.trend, STATIONARY)
        self.assertAlmostEqual(last.rate_mps, 0.0)

    def test_slow_creep_counts_as_stationary(self):
        last = drive(make_tracker(), line(-50.0, 0.0, 0.3, 0.0, 7))[-1]
        self.assertEqual(last.trend, STATIONARY)

    def test_trend_flips_after_passing_the_centre(self):
        statuses = drive(make_tracker(), line(-30.0, 0.0, 10.0, 0.0, 13))
        trends = [s.trend for s in statuses]
        self.assertIn(APPROACHING, trends)
        self.assertEqual(trends[-1], MOVING_AWAY)
        self.assertLess(trends.index(APPROACHING), trends.index(MOVING_AWAY))

    def test_out_of_range_reports_nearest_but_not_in_range(self):
        status = drive(make_tracker(), [(1000.0, 1000.0)])[0]
        self.assertEqual(status.intersection, "B")
        self.assertFalse(status.in_range)

    def test_no_intersections(self):
        tracker = AmbulanceTracker([], radius_m=120.0, window_s=1.5, min_rate_mps=0.5)
        status = drive(tracker, [(0.0, 0.0)])[0]
        self.assertIsNone(status.intersection)
        self.assertIsNone(status.distance_m)
        self.assertFalse(status.in_range)
        self.assertEqual(status.trend, UNKNOWN)


class TestEvents(unittest.TestCase):
    def test_detected_once_then_lost_then_redetected_with_fresh_history(self):
        tracker = make_tracker()
        obs = AmbulanceObservation(7, -50.0, 0.0)

        _, events = tracker.update([obs], 0.0)
        self.assertEqual([(e["event"], e["actor_id"]) for e in events],
                         [("AMBULANCE_DETECTED", 7)])
        _, events = tracker.update([obs], 0.5)
        self.assertEqual(events, [])

        statuses, events = tracker.update([], 1.0)
        self.assertEqual([(e["event"], e["actor_id"]) for e in events],
                         [("AMBULANCE_LOST", 7)])
        self.assertEqual(statuses, [])

        statuses, events = tracker.update([obs], 1.5)
        self.assertEqual(events[0]["event"], "AMBULANCE_DETECTED")
        self.assertEqual(statuses[0].trend, UNKNOWN)      # old history was discarded

    def test_duplicate_observation_in_one_update_counts_once(self):
        tracker = make_tracker()
        obs = AmbulanceObservation(3, -50.0, 0.0)
        statuses, events = tracker.update([obs, obs], 0.0)
        self.assertEqual(len(statuses), 1)
        self.assertEqual(len(events), 1)

    def test_multiple_ambulances_are_tracked_independently(self):
        tracker = make_tracker()
        for i in range(7):
            t = i * 0.5
            statuses, _ = tracker.update(
                [AmbulanceObservation(5, 20.0 + 10.0 * t, 0.0),     # leaving A
                 AmbulanceObservation(2, -100.0 + 10.0 * t, 0.0)],  # heading for A
                t)
        self.assertEqual([s.actor_id for s in statuses], [2, 5])
        self.assertEqual([s.trend for s in statuses], [APPROACHING, MOVING_AWAY])


if __name__ == "__main__":
    unittest.main()