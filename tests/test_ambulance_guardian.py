"""Offline tests for the Ambulance Guardian and the early green for queues.

Run:  py -3.12 -m unittest tests.test_ambulance_guardian -v
"""

import unittest
from types import SimpleNamespace

from modules.ambulance_detection import AmbulanceObservation
from modules.ambulance_guardian import AmbulanceGuardian, vehicles_ahead
from modules.emergency_priority import (EmergencyPriorityManager, activation_distance,
                                        queue_between)
from modules.traffic_signal import (RED, Intersection, LightInfo, SignalManager,
                                    build_phases)


def tracked(actor_id, x, y=0.0, yaw=0.0, category="car"):
    return SimpleNamespace(actor_id=actor_id, x=x, y=y, yaw=yaw, category=category,
                           type_id="vehicle.audi.tt")


def speed(actor_id, kmh):
    state = "STOPPED" if kmh < 1 else "SLOW" if kmh < 10 else "NORMAL"
    return SimpleNamespace(actor_id=actor_id, speed_kmh=kmh, state=state)


AMBULANCE = tracked(9, 0.0, category="ambulance")


class TestAhead(unittest.TestCase):
    def test_only_the_own_lane_and_direction_counts(self):
        others = [tracked(1, 20.0), tracked(2, 10.0), tracked(3, -10.0), tracked(4, 10.0, 3.5),
                  tracked(5, 15.0, 0.0, 180.0), tracked(6, 80.0)]
        self.assertEqual([v.actor_id for _, v in vehicles_ahead(AMBULANCE, others)], [2, 1])

    def test_works_in_any_direction(self):
        ambulance = tracked(9, 0.0, 0.0, -90.0, "ambulance")
        self.assertEqual(len(vehicles_ahead(ambulance, [tracked(1, 0.0, -20.0, -90.0)])), 1)


class TestGuardian(unittest.TestCase):
    def see(self, kmh_ahead, **more):
        guardian = AmbulanceGuardian()
        guardian.update([AMBULANCE, tracked(1, 12.0), tracked(2, 20.0)],
                        [speed(9, 0.0), speed(1, kmh_ahead), speed(2, kmh_ahead)], 1.0, **more)
        return guardian.situations[0]

    def test_kinds_of_obstacle(self):
        self.assertEqual(self.see(30.0)["obstacle"], "NONE")
        queue = self.see(0.0)
        self.assertEqual((queue["obstacle"], queue["vehicles"], queue["metres"]), ("QUEUE", 2, 12))
        crash = self.see(0.0, crashed={2})
        self.assertEqual((crash["obstacle"], crash["cause_id"]), ("CRASH", 2))
        blocked = self.see(0.0, in_junction={2: "INT-4"})
        self.assertEqual((blocked["obstacle"], blocked["junction"]), ("JUNCTION", "INT-4"))

    def test_score_of_the_run(self):
        guardian = AmbulanceGuardian()
        for t in range(11):                              # 10 s at 36 km/h
            guardian.update([AMBULANCE], [speed(9, 36.0)], float(t))
        for t in range(11, 16):                          # 5 s behind a queue
            guardian.update([AMBULANCE, tracked(1, 8.0)], [speed(9, 0.0), speed(1, 0.0)], float(t))
        report = guardian.report()
        self.assertEqual((report["seconds"], report["metres"]), (15.0, 100))
        self.assertEqual((report["stopped_s"], report["stopped_by"]), (5.0, {"QUEUE": 5.0}))
        self.assertEqual(report["average_kmh"], 24.0)

    def test_nothing_happens_without_an_ambulance(self):
        guardian = AmbulanceGuardian()
        guardian.update([tracked(1, 0.0)], [speed(1, 30.0)], 1.0)
        self.assertEqual((guardian.situations, guardian.report()["average_kmh"]), ([], 0.0))


class TestEarlyGreen(unittest.TestCase):
    def setUp(self):
        lights = [LightInfo(1, 0.0, 0.0, ((-8.0, 0.0, 0.0),)),
                  LightInfo(2, 0.0, 0.0, ((0.0, -8.0, 90.0),))]
        self.junction = Intersection("INT-1", lights, build_phases(lights, "axis"))

    def test_longer_queue_means_earlier_request_within_limits(self):
        self.assertEqual(activation_distance(0), 80.0)
        self.assertEqual(activation_distance(3), 104.0)
        self.assertEqual(activation_distance(50), 115.0)

    def test_only_vehicles_between_ambulance_and_line_are_the_queue(self):
        cars = [tracked(1, -12.0), tracked(2, -30.0), tracked(3, -90.0), tracked(4, 5.0),
                tracked(5, -20.0, 3.0, 180.0), tracked(9, -60.0)]
        self.assertEqual(queue_between(self.junction, 0, -60.0, 0.0, cars, 9), 2)

    def first_request(self, vehicles):
        """Distance to the stop line when the ambulance (10 m/s) gets its priority."""
        driver = SimpleNamespace(read_states=lambda: {1: RED, 2: RED}, freeze_all=lambda f: None,
                                 set_state=lambda i, s: None)
        signals = SignalManager([self.junction], driver)
        signals.take_control(0.0)
        manager = EmergencyPriorityManager(signals, [self.junction])
        for step in range(80):
            now, x = step * 0.25, -125.0 + step * 2.5
            events = manager.update([AmbulanceObservation(9, x, 0.0)], now, vehicles)
            for event in events:
                if event["event"] == "EMERGENCY_PRIORITY_ACTIVATED":
                    return -8.0 - x, event["queue_ahead"]
        return None

    def test_priority_is_requested_earlier_when_a_queue_waits(self):
        free, _ = self.first_request([])
        early, queue = self.first_request([tracked(i, -10.0 - 6 * i) for i in range(1, 4)])
        self.assertLessEqual(free, 80.0)
        self.assertEqual(queue, 3)
        self.assertGreater(early, free + 5)


if __name__ == "__main__":
    unittest.main()
