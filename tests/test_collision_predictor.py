"""Offline tests for accident prediction, warnings and danger spots.

Run:  py -3.12 -m unittest tests.test_collision_predictor -v
"""

import math
import unittest
from types import SimpleNamespace

import config
from modules.collision_predictor import (BEHIND, CROSSING, CollisionPredictor, SpeedAdvisor,
                                         danger_spots)


def car(actor_id, x, y=0.0, yaw=0.0, kmh=0.0, category="car"):
    return (SimpleNamespace(actor_id=actor_id, x=x, y=y, yaw=yaw, length=4.6, width=2.0,
                            category=category),
            SimpleNamespace(actor_id=actor_id, speed_kmh=kmh))


def look(predictor, now, *cars):
    return predictor.update([c[0] for c in cars], [c[1] for c in cars], now)


def crash(first, second, other="vehicle.audi.tt"):
    return SimpleNamespace(vehicle_1_id=first, vehicle_2_id=second, vehicle_2_type=other)


class TestRearEnd(unittest.TestCase):
    def risks(self, *cars):
        return look(CollisionPredictor(), 0.0, *cars)

    def test_too_fast_behind_a_standing_car(self):
        risk, = self.risks(car(1, 0.0, kmh=30.0), car(2, 15.0))
        self.assertEqual((risk.kind, risk.slow_id, risk.other_id), (BEHIND, 1, 2))
        self.assertAlmostEqual(risk.seconds, 1.25, places=2)          # 10.4 m at 8.3 m/s
        self.assertFalse(risk.near_miss)

    def test_last_moment_is_a_near_miss(self):
        self.assertTrue(self.risks(car(1, 0.0, kmh=30.0), car(2, 10.0))[0].near_miss)

    def test_safe_situations(self):
        standing = car(2, 15.0)
        for name, first, second in (
                ("far away", car(1, -20.0, kmh=30.0), standing),
                ("same speed", car(1, 0.0, kmh=30.0), car(2, 9.0, kmh=30.0)),
                ("next lane", car(1, 0.0, 3.5, kmh=30.0), standing),
                ("rolling up in a queue", car(1, 9.0, kmh=12.0), standing),
                ("oncoming traffic", car(1, 0.0, kmh=30.0), car(2, 15.0, 3.5, 180.0, 30.0)),
                ("both standing", car(1, 9.0), standing)):
            with self.subTest(name):
                self.assertEqual(self.risks(first, second), [])


class TestCrossing(unittest.TestCase):
    EAST = car(1, -12.0, 0.0, 0.0, 30.0)
    SOUTH = car(2, 0.0, -12.0, 90.0, 28.0)

    def test_needs_two_looks_and_slows_the_faster_one(self):
        predictor = CollisionPredictor()
        self.assertEqual(look(predictor, 0.0, self.EAST, self.SOUTH), [])
        risk, = look(predictor, 0.25, self.EAST, self.SOUTH)
        self.assertEqual((risk.kind, risk.slow_id), (CROSSING, 1))

    def test_the_other_vehicle_makes_way_for_the_ambulance(self):
        predictor = CollisionPredictor()
        ambulance = car(1, -12.0, 0.0, 0.0, 30.0, "ambulance")
        look(predictor, 0.0, ambulance, self.SOUTH)
        self.assertEqual(look(predictor, 0.25, ambulance, self.SOUTH)[0].slow_id, 2)

    def test_oncoming_cars_in_a_bend_are_fine(self):
        """Two lanes of one bend, 25 and 28.5 m from its centre, driven both ways."""
        def on_bend(actor_id, radius, degrees, way):
            angle = math.radians(degrees)
            return car(actor_id, radius * math.cos(angle), radius * math.sin(angle),
                       degrees + 90.0 * way, 29.0)
        predictor = CollisionPredictor()
        for step in range(9):
            t = step * 0.25
            swept = math.degrees(29.0 / 3.6 * t / 27.0)
            self.assertEqual(look(predictor, t, on_bend(1, 25.0, swept, 1),
                                  on_bend(2, 28.5, 70.0 - swept, -1)), [], t)

    def test_oncoming_cars_at_the_start_of_a_bend_are_fine(self):
        """Modelled on a false alarm seen in CARLA: one car had not begun to turn."""
        predictor = CollisionPredictor()
        for now in (0.0, 0.25):
            self.assertEqual(look(predictor, now, car(1, -78.1, 129.9, 0.0, 29.0),
                                  car(2, -52.0, 134.0, -139.0, 27.5)), [])

    def test_turning_into_the_path_of_another_car_is_seen(self):
        predictor, found = CollisionPredictor(), []
        radius, rate = 9.0, 20.0 / 3.6 / 9.0                 # 20 km/h on a 9 m curve
        for step in range(5):
            angle = rate * step * 0.25
            found += look(predictor, step * 0.25,
                          car(1, radius * math.sin(angle), radius * (1 - math.cos(angle)),
                              math.degrees(angle), 20.0),
                          car(2, 9.0, 9.0, -90.0, 0.0))
        self.assertTrue(any(r.kind == CROSSING for r in found))
        self.assertEqual(found[0].slow_id, 1)

    def test_passing_one_after_the_other_is_fine(self):
        predictor = CollisionPredictor()
        late = car(2, 0.0, -45.0, 90.0, 28.0)
        for now in (0.0, 0.25, 0.5):
            self.assertEqual(look(predictor, now, self.EAST, late), [])


class TestScore(unittest.TestCase):
    def test_foreseen_accident_with_lead_time(self):
        predictor = CollisionPredictor()
        look(predictor, 10.0, car(1, 0.0, kmh=30.0), car(2, 15.0))
        look(predictor, 10.5, car(1, 5.0, kmh=30.0), car(2, 15.0))
        self.assertEqual(predictor.note_accident(crash(2, 1), 11.5), 1.5)
        self.assertIsNone(predictor.note_accident(crash(7, 8), 11.5))          # a surprise
        self.assertIsNone(predictor.note_accident(crash(1, None, "static.pole"), 12.0))
        self.assertEqual(predictor.score(), {"warnings": 1, "near_misses": 1, "accidents": 2,
                                             "foreseen": 1, "lead_s": 1.5})

    def test_an_old_warning_does_not_count(self):
        predictor = CollisionPredictor()
        look(predictor, 10.0, car(1, 0.0, kmh=30.0), car(2, 15.0))
        self.assertIsNone(predictor.note_accident(crash(1, 2), 30.0))


class TestAdvisor(unittest.TestCase):
    def test_slow_down_once_and_back_to_normal(self):
        calls = []
        advisor = SpeedAdvisor(lambda *args: calls.append(args))
        risk = SimpleNamespace(slow_id=1)
        advisor.update([risk], 0.0, {1, 2})
        advisor.update([risk], 1.0, {1, 2})
        advisor.update([], 2.0, {1, 2})
        self.assertEqual((calls, advisor.warned_ids), ([(1, config.WARNING_SLOWDOWN_PCT)], {1}))
        advisor.update([], 2.6, {1, 2})
        self.assertEqual((calls[-1], advisor.warned_ids), ((1, 0.0), set()))

    def test_vehicles_that_are_gone_or_not_ours_are_left_alone(self):
        calls = []
        advisor = SpeedAdvisor(lambda *args: calls.append(args))
        advisor.update([SimpleNamespace(slow_id=9)], 0.0, {1})
        advisor.update([SimpleNamespace(slow_id=1)], 0.0, {1})
        advisor.update([], 5.0, set())                       # vehicle 1 was towed away
        self.assertEqual(len(calls), 1)


class TestDangerSpots(unittest.TestCase):
    def test_clusters_worst_first(self):
        places = [(0, 0), (4, 0), (0, 5), (100, 0), (101, 3), (99, 1), (102, 0), (300, 300)]
        self.assertEqual([(x, count) for x, _, count in danger_spots(places)],
                         [(100.5, 4), (1.3, 3)])
        self.assertEqual(danger_spots([]), [])


if __name__ == "__main__":
    unittest.main()
