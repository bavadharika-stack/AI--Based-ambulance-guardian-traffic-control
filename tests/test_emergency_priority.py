"""Offline unit tests for emergency (ambulance) priority — no CARLA needed.

The fake driver from test_traffic_signal checks, after EVERY light change, that
two phases of one intersection are never non-red together, so every scenario
below is also a safety test.

Run:  py -3.12 -m unittest tests.test_emergency_priority -v
"""

import unittest

from modules.ambulance_detection import AmbulanceObservation
from modules.emergency_priority import (EmergencyPriorityManager, PrioritySettings,
                                        phase_for_position)
from modules.traffic_signal import GREEN
from tests.test_traffic_signal import make_intersection, make_manager, plus_lights, run


def make_system(priority_settings=None):
    inter = make_intersection("PLUS", plus_lights())
    manager, driver = make_manager([inter], initial={1: GREEN})
    manager.take_control(0.0)
    emergency = EmergencyPriorityManager(manager, [inter], priority_settings)
    return inter, manager, driver, emergency


def north(actor_id, t0, t1, y0=-100.0, speed=10.0):
    """Ambulance driving north on x=2 (the axis1 approach)."""
    return {"id": actor_id, "t0": t0, "t1": t1,
            "pos": lambda t: (2.0, y0 + speed * (t - t0))}


def east(actor_id, t0, t1, x0=-100.0, speed=10.0):
    """Ambulance driving east on y=-2 (the axis0 approach)."""
    return {"id": actor_id, "t0": t0, "t1": t1,
            "pos": lambda t: (x0 + speed * (t - t0), -2.0)}


def simulate(manager, driver, emergency, ambulances, end, step=0.5):
    """Run priority + signals together; returns (signal_events, emergency_events, timeline)."""
    signal_events, emergency_events, timeline = [], [], []
    t = step
    while t <= end + 1e-9:
        observations = [AmbulanceObservation(a["id"], *a["pos"](t))
                        for a in ambulances if a["t0"] <= t <= a["t1"]]
        emergency_events += emergency.update(observations, t)
        signal_events += manager.update(t, [])
        timeline.append((t, dict(driver.states)))
        t += step
    return signal_events, emergency_events, timeline


def named(events, name):
    return [e for e in events if e["event"] == name]


class TestPhaseForPosition(unittest.TestCase):
    def setUp(self):
        self.inter = make_intersection("PLUS", plus_lights())

    def look(self, x, y, radius=80.0):
        return phase_for_position(self.inter, x, y, radius, 6.0, 2.0)

    def test_west_approach_is_axis0(self):
        index, along = self.look(-50.0, -2.0)
        self.assertEqual(index, 0)
        self.assertAlmostEqual(along, 42.0)

    def test_east_approach_is_axis0(self):
        self.assertEqual(self.look(50.0, 2.0)[0], 0)

    def test_south_approach_is_axis1(self):
        index, along = self.look(2.0, -50.0)
        self.assertEqual(index, 1)
        self.assertAlmostEqual(along, 42.0)

    def test_north_approach_is_axis1(self):
        self.assertEqual(self.look(-2.0, 50.0)[0], 1)

    def test_off_lane_position_has_no_phase(self):
        self.assertIsNone(self.look(30.0, 30.0))

    def test_beyond_radius_has_no_phase(self):
        self.assertIsNone(self.look(-50.0, -2.0, radius=40.0))


class TestControllerPriority(unittest.TestCase):
    def setUp(self):
        self.manager, self.driver = make_manager(
            [make_intersection("PLUS", plus_lights())], initial={1: GREEN})
        self.manager.take_control(0.0)

    def test_cut_waits_for_minimum_green(self):
        run(self.manager, [], 5.5)                          # axis0 green since 5.0
        self.manager.request_priority("PLUS", 1, 5.5)
        events = run(self.manager, [], 14.0, start=5.5)
        yellow = named(events, "YELLOW")
        self.assertEqual(yellow[0]["time"], 8.0)            # 5.0 + 3.0 minimum green
        green = named(events, "GREEN")
        self.assertEqual((green[0]["time"], green[0]["phase"], green[0]["priority"]),
                         (13.0, "axis1", True))
        self.assertEqual(green[0]["green_s"], 4.0)

    def test_late_request_cuts_immediately(self):
        run(self.manager, [], 9.0)
        self.manager.request_priority("PLUS", 1, 9.0)
        events = run(self.manager, [], 10.0, start=9.0)
        self.assertEqual(named(events, "YELLOW")[0]["time"], 9.0)

    def test_priority_for_current_phase_holds_green_until_release(self):
        run(self.manager, [], 6.0)
        self.manager.request_priority("PLUS", 0, 6.0)
        events = run(self.manager, [], 18.0, start=6.0)
        self.assertEqual([e["time"] for e in named(events, "PRIORITY_HOLD")], [13.0, 17.0])
        self.assertEqual(named(events, "YELLOW"), [])
        self.manager.release_priority("PLUS", 18.0)
        later = run(self.manager, [], 22.0, start=18.0)
        self.assertEqual(named(later, "YELLOW")[0]["time"], 21.0)

    def test_release_without_request_does_nothing(self):
        self.assertEqual(self.manager.release_priority("PLUS", 1.0), [])

    def test_invalid_requests(self):
        with self.assertRaises(ValueError):
            self.manager.request_priority("PLUS", 5, 1.0)
        self.assertEqual(self.manager.request_priority("NOPE", 0, 1.0), [])

    def test_request_before_takeover_is_ignored(self):
        manager, _ = make_manager([make_intersection("PLUS", plus_lights())])
        self.assertEqual(manager.request_priority("PLUS", 0, 1.0), [])


class TestEmergencyScenarios(unittest.TestCase):
    def test_preempts_holds_while_passing_then_restores_normal_cycle(self):
        _, manager, driver, emergency = make_system()
        signal_events, emergency_events, _ = simulate(
            manager, driver, emergency, [north(1, 6.0, 40.0)], 30.0)

        activated = named(emergency_events, "EMERGENCY_PRIORITY_ACTIVATED")
        self.assertEqual(len(activated), 1)
        self.assertEqual((activated[0]["time"], activated[0]["phase"], activated[0]["actor_id"]),
                         (7.5, "axis1", 1))

        # Current axis0 green is cut at its minimum green (5.0 + 3.0), not at 13.0.
        self.assertEqual(named(signal_events, "YELLOW")[0]["time"], 8.0)

        greens = [(e["time"], e["phase"], e["priority"]) for e in named(signal_events, "GREEN")]
        self.assertEqual(greens[:3], [(5.0, "axis0", False), (13.0, "axis1", True),
                                      (26.0, "axis0", False)])
        green_s = [e["green_s"] for e in named(signal_events, "GREEN")]
        self.assertEqual(green_s[1:3], [4.0, 8.0])           # priority block, then normal

        # Held while the ambulance approaches and passes (renewals), released after.
        self.assertEqual([e["time"] for e in named(signal_events, "PRIORITY_HOLD")], [17.0])
        released = named(emergency_events, "EMERGENCY_PRIORITY_RELEASED")
        self.assertEqual((released[0]["time"], released[0]["reason"]), (18.0, "cleared"))
        self.assertEqual(manager.snapshot(30.0)[0]["priority_phase"], None)

    def test_priority_for_already_green_phase_extends_it(self):
        _, manager, driver, emergency = make_system()
        signal_events, emergency_events, timeline = simulate(
            manager, driver, emergency, [east(1, 8.0, 40.0)], 24.0)

        activated = named(emergency_events, "EMERGENCY_PRIORITY_ACTIVATED")
        self.assertEqual((activated[0]["time"], activated[0]["phase"]), (9.5, "axis0"))
        # The green that started at 5.0 is held: first yellow only after the release.
        self.assertEqual(named(signal_events, "YELLOW")[0]["time"], 21.0)
        self.assertEqual([e["time"] for e in named(signal_events, "PRIORITY_HOLD")], [13.0, 17.0])
        for t, states in timeline:
            if 5.0 <= t < 21.0:
                self.assertEqual((states[1], states[2]), (GREEN, GREEN), f"t={t}")

    def test_two_ambulances_on_conflicting_phases_are_served_in_turn(self):
        _, manager, driver, emergency = make_system()
        ambulances = [north(1, 6.0, 40.0), east(2, 6.0, 90.0, x0=-96.5, speed=2.0)]
        signal_events, emergency_events, _ = simulate(
            manager, driver, emergency, ambulances, 75.0)

        activated = named(emergency_events, "EMERGENCY_PRIORITY_ACTIVATED")
        self.assertEqual((activated[0]["time"], activated[0]["phase"], activated[0]["actor_id"]),
                         (7.5, "axis1", 1))
        deferred = named(emergency_events, "EMERGENCY_PRIORITY_DEFERRED")
        self.assertEqual((deferred[0]["time"], deferred[0]["actor_id"]), (10.5, 2))
        switched = named(emergency_events, "EMERGENCY_PRIORITY_SWITCHED")
        self.assertEqual((switched[0]["time"], switched[0]["phase"], switched[0]["actor_id"]),
                         (18.0, "axis0", 2))

        priority_greens = [(e["time"], e["phase"]) for e in named(signal_events, "GREEN")
                           if e["priority"]]
        self.assertEqual(priority_greens, [(13.0, "axis1"), (23.0, "axis0")])

        released = named(emergency_events, "EMERGENCY_PRIORITY_RELEASED")
        self.assertEqual((released[-1]["time"], released[-1]["reason"]), (64.5, "cleared"))
        last_green = named(signal_events, "GREEN")[-1]
        self.assertEqual((last_green["time"], last_green["phase"], last_green["priority"],
                          last_green["green_s"]), (72.0, "axis1", False, 8.0))

    def test_ambulance_disappearing_releases_priority(self):
        _, manager, driver, emergency = make_system()
        signal_events, emergency_events, _ = simulate(
            manager, driver, emergency, [north(1, 6.0, 9.0)], 20.0)
        released = named(emergency_events, "EMERGENCY_PRIORITY_RELEASED")
        self.assertEqual((released[0]["time"], released[0]["reason"]), (9.5, "lost"))
        self.assertEqual(manager.snapshot(20.0)[0]["priority_phase"], None)
        self.assertEqual(emergency.snapshot()["granted"], [])
        green_after = [e for e in named(signal_events, "GREEN") if e["time"] > 12.0][0]
        self.assertFalse(green_after["priority"])

    def test_timeout_releases_and_lockout_prevents_reclaim(self):
        settings = PrioritySettings(max_hold_s=5.0, lockout_s=30.0)
        _, manager, driver, emergency = make_system(settings)
        _, emergency_events, _ = simulate(
            manager, driver, emergency,
            [north(1, 6.0, 60.0, y0=-94.5, speed=2.0)], 40.0)
        activated = named(emergency_events, "EMERGENCY_PRIORITY_ACTIVATED")
        self.assertEqual([e["time"] for e in activated], [9.5])
        released = named(emergency_events, "EMERGENCY_PRIORITY_RELEASED")
        self.assertEqual((released[0]["time"], released[0]["reason"]), (14.5, "timeout"))
        self.assertEqual(len(activated), 1)                 # no re-claim during the lockout

    def test_no_priority_when_moving_away_stationary_or_off_lane(self):
        cases = {
            "moving away": {"id": 1, "t0": 6.0, "t1": 40.0,
                            "pos": lambda t: (-20.0 - 10.0 * (t - 6.0), -2.0)},
            "stationary": {"id": 1, "t0": 6.0, "t1": 40.0, "pos": lambda t: (-50.0, -2.0)},
            "off lane": {"id": 1, "t0": 6.0, "t1": 40.0,
                         "pos": lambda t: (30.0, -100.0 + 10.0 * (t - 6.0))},
        }
        for label, ambulance in cases.items():
            with self.subTest(label):
                _, manager, driver, emergency = make_system()
                signal_events, emergency_events, _ = simulate(
                    manager, driver, emergency, [ambulance], 25.0)
                self.assertEqual(named(emergency_events, "EMERGENCY_PRIORITY_ACTIVATED"), [])
                self.assertFalse([e for e in named(signal_events, "GREEN") if e["priority"]])

    def test_release_all_withdraws_priority(self):
        _, manager, driver, emergency = make_system()
        simulate(manager, driver, emergency, [north(1, 6.0, 40.0)], 9.0)
        self.assertEqual(len(emergency.snapshot()["granted"]), 1)
        events = emergency.release_all(9.0)
        released = named(events, "EMERGENCY_PRIORITY_RELEASED")
        self.assertEqual(released[0]["reason"], "shutdown")
        self.assertEqual(manager.snapshot(9.0)[0]["priority_phase"], None)
        self.assertEqual(emergency.snapshot(), {"granted": [], "claims": []})


if __name__ == "__main__":
    unittest.main()