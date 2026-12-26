"""Offline unit tests for adaptive traffic signal control (no CARLA needed).

The safety checker runs after EVERY single light change and fails the test if
two different phases of one intersection are ever non-red at the same time.

Run:  py -3.12 -m unittest tests.test_traffic_signal -v
"""

import unittest
from types import SimpleNamespace

from modules.traffic_signal import (GREEN, RED, YELLOW, Intersection, LightInfo,
                                    Phase, SignalManager, SignalSettings,
                                    axis_from_yaw, build_phases, green_time,
                                    is_queued, queued_count)

SETTINGS = SignalSettings(phase_mode="axis", yellow_s=3.0, all_red_s=2.0,
                          min_green_s=8.0, max_green_s=25.0, seconds_per_vehicle=2.0,
                          queue_radius_m=40.0, queue_lateral_tol_m=6.0,
                          queue_line_slack_m=2.0)

# Real light data from the Phase 4 survey of Town10HD_Opt: (id, x, y, stop yaw)
SURVEY = {
    "INT-1": [(9, -119.2, 5.1, 180), (18, -94.9, 20.3, -89), (20, -119.2, 19.0, 91)],
    "INT-2": [(10, 115.4, 35.0, 0), (13, 114.5, 21.2, -90), (14, 89.8, 20.9, 90)],
    "INT-3": [(11, -46.2, -73.6, 181), (12, -34.4, -51.0, 270), (19, -59.2, -51.5, 1)],
    "INT-4": [(15, -31.9, 20.3, -90), (16, -64.3, 7.1, 180), (17, -62.4, 20.2, 90),
              (23, -31.6, 33.6, 0)],
    "INT-5": [(21, -58.7, 145.8, 90), (22, -62.1, 123.8, -180)],
}
EXPECTED_AXIS_PHASES = {
    "INT-1": ((9,), (18, 20)),
    "INT-2": ((10,), (13, 14)),
    "INT-3": ((11, 19), (12,)),
    "INT-4": ((16, 23), (15, 17)),
    "INT-5": ((22,), (21,)),
}


def survey_lights(name):
    return [LightInfo(i, x, y, ((x, y, yaw),)) for i, x, y, yaw in SURVEY[name]]


def plus_lights(base=1, x_off=0.0):
    """Synthetic 4-way intersection. Axis 0 = east/west, axis 1 = north/south."""
    return [
        LightInfo(base, x_off - 9, -3, ((x_off - 8.0, -2.0, 0.0),)),
        LightInfo(base + 1, x_off + 9, 3, ((x_off + 8.0, 2.0, 180.0),)),
        LightInfo(base + 2, x_off + 3, -9, ((x_off + 2.0, -8.0, 90.0),)),
        LightInfo(base + 3, x_off - 3, 9, ((x_off - 2.0, 8.0, -90.0),)),
    ]


def make_intersection(name, lights, mode="axis"):
    return Intersection(name, lights, build_phases(lights, mode))


def make_checker(intersections):
    def check(states):
        for inter in intersections:
            active = {phase.index for phase in inter.phases
                      if any(states[lid] != RED for lid in phase.light_ids)}
            assert len(active) <= 1, (
                f"CONFLICT in {inter.name}: phases {sorted(active)} not red: {states}")
    return check


class FakeDriver:
    def __init__(self, states, check=None):
        self.states = dict(states)
        self.frozen = False
        self.released_groups = None
        self.check = check

    def read_states(self):
        return dict(self.states)

    def freeze_all(self, frozen):
        self.frozen = frozen

    def set_state(self, light_id, state):
        assert self.frozen, "set_state called before the lights were frozen"
        self.states[light_id] = state
        if self.check:
            self.check(self.states)

    def release(self, groups):
        self.frozen = False
        self.released_groups = groups


def make_manager(intersections, initial=None):
    states = {l.light_id: RED for i in intersections for l in i.lights}
    if initial:
        states.update(initial)
    driver = FakeDriver(states, check=make_checker(intersections))
    return SignalManager(intersections, driver, SETTINGS), driver


def run(manager, vehicles, end, step=0.5, start=0.0):
    events = []
    t = start + step
    while t <= end + 1e-9:
        events += manager.update(t, vehicles)
        t += step
    return events


class TestAxis(unittest.TestCase):
    def test_axis_table(self):
        table = {180: 0, -89: 1, 91: 1, 0: 0, -90: 1, 90: 1, 181: 0,
                 270: 1, 1: 0, -180: 0}
        for yaw, expected in table.items():
            self.assertEqual(axis_from_yaw(yaw), expected, f"yaw={yaw}")


class TestPhases(unittest.TestCase):
    def test_axis_phases_match_survey(self):
        for name, expected in EXPECTED_AXIS_PHASES.items():
            phases = build_phases(survey_lights(name), "axis")
            self.assertEqual(tuple(p.light_ids for p in phases), expected, name)

    def test_every_light_in_exactly_one_phase(self):
        for name in SURVEY:
            ids = [lid for p in build_phases(survey_lights(name), "axis")
                   for lid in p.light_ids]
            self.assertEqual(sorted(ids), sorted(i for i, *_ in SURVEY[name]), name)

    def test_approach_mode_one_light_per_phase(self):
        phases = build_phases(survey_lights("INT-4"), "approach")
        self.assertEqual(len(phases), 4)
        self.assertTrue(all(len(p.light_ids) == 1 for p in phases))

    def test_missing_stop_waypoints_fall_back_to_approach(self):
        lights = [LightInfo(1, 0, 0), LightInfo(2, 5, 5)]
        with self.assertLogs("modules.traffic_signal", level="WARNING"):
            phases = build_phases(lights, "axis")
        self.assertEqual([p.light_ids for p in phases], [(1,), (2,)])

    def test_plus_intersection_phases(self):
        phases = build_phases(plus_lights(), "axis")
        self.assertEqual([p.light_ids for p in phases], [(1, 2), (3, 4)])
        self.assertEqual([p.name for p in phases], ["axis0", "axis1"])


class TestQueue(unittest.TestCase):
    STOP = (0.0, 0.0, 0.0)      # stop line at origin, vehicles travel towards +x

    def q(self, x, y, stop=None):
        return is_queued(x, y, stop or self.STOP, 40.0, 6.0, 2.0)

    def test_heading_decides_between_waiting_and_leaving(self):
        stop = (0.0, 0.0, 0.0)
        def queued(yaw, stop=stop):
            return is_queued(-15.0, 3.5, stop, 40.0, 6.0, 2.0, yaw)
        self.assertTrue(queued(0.0))
        self.assertTrue(queued(30.0))
        self.assertTrue(queued(360.0))
        self.assertTrue(queued(None))                # unknown heading: position only
        self.assertFalse(queued(180.0))              # leaving in the opposite lane
        self.assertFalse(queued(90.0))               # crossing traffic

    def test_leaving_vehicle_does_not_count_for_the_queue(self):
        phase = Phase(0, "axis0", (1,), ((0.0, 0.0, 0.0),))
        vehicles = [SimpleNamespace(x=-10.0, y=0.0, yaw=1.0),
                    SimpleNamespace(x=-10.0, y=-3.5, yaw=-179.0)]
        self.assertEqual(queued_count(phase, vehicles, SETTINGS), 1)

    def test_vehicle_behind_line_is_queued(self):
        self.assertTrue(self.q(-10.0, 0.0))

    def test_vehicle_past_line_is_not_queued(self):
        self.assertFalse(self.q(10.0, 0.0))

    def test_vehicle_slightly_past_line_within_slack(self):
        self.assertTrue(self.q(1.0, 0.0))
        self.assertFalse(self.q(3.0, 0.0))

    def test_vehicle_too_far_back_is_not_queued(self):
        self.assertFalse(self.q(-50.0, 0.0))

    def test_vehicle_in_other_street_is_not_queued(self):
        self.assertFalse(self.q(-10.0, 20.0))

    def test_stop_facing_north(self):
        self.assertTrue(self.q(0.0, -15.0, stop=(0.0, 0.0, 90.0)))

    def test_vehicle_counted_once_for_multi_stop_phase(self):
        phase = Phase(0, "p", (1, 2), ((0.0, 0.0, 0.0), (0.0, 3.0, 0.0)))
        vehicles = [SimpleNamespace(x=-10.0, y=1.5)]
        self.assertEqual(queued_count(phase, vehicles, SETTINGS), 1)


class TestGreenTime(unittest.TestCase):
    def test_minimum_with_no_queue(self):
        self.assertEqual(green_time(0, SETTINGS), 8.0)

    def test_grows_with_queue(self):
        self.assertEqual(green_time(5, SETTINGS), 18.0)

    def test_capped_at_maximum(self):
        self.assertEqual(green_time(100, SETTINGS), 25.0)


class TestStateMachine(unittest.TestCase):
    def test_cycle_sequence_and_timing(self):
        manager, _ = make_manager([make_intersection("PLUS", plus_lights())],
                                  initial={1: GREEN})
        manager.take_control(0.0)
        events = run(manager, [], 32.0)
        got = [(e["event"], round(e["time"], 3), e["phase"]) for e in events]
        self.assertEqual(got, [
            ("ALL_RED", 3.0, None),
            ("GREEN", 5.0, "axis0"),
            ("YELLOW", 13.0, "axis0"),
            ("ALL_RED", 16.0, "axis0"),
            ("GREEN", 18.0, "axis1"),
            ("YELLOW", 26.0, "axis1"),
            ("ALL_RED", 29.0, "axis1"),
            ("GREEN", 31.0, "axis0"),
        ])

    def test_light_states_and_snapshot_during_green(self):
        manager, driver = make_manager([make_intersection("PLUS", plus_lights())],
                                       initial={1: GREEN})
        manager.take_control(0.0)
        run(manager, [], 6.0)
        self.assertEqual(driver.states, {1: GREEN, 2: GREEN, 3: RED, 4: RED})
        snap = manager.snapshot(6.0)[0]
        self.assertEqual(snap["state"], "GREEN")
        self.assertEqual(snap["phase"], "axis0")
        self.assertAlmostEqual(snap["seconds_left"], 7.0)

    def test_green_time_adapts_to_queue(self):
        manager, _ = make_manager([make_intersection("PLUS", plus_lights())])
        manager.take_control(0.0)       # all red -> ALL_RED until t=2
        vehicles = [SimpleNamespace(x=-12.0 - 4 * i, y=-2.0) for i in range(5)]
        events = run(manager, vehicles, 30.0)
        greens = [e for e in events if e["event"] == "GREEN"]
        self.assertEqual(greens[0]["phase"], "axis0")
        self.assertEqual(greens[0]["green_s"], 18.0)
        self.assertEqual(greens[0]["queued"], [5, 0])
        self.assertEqual(greens[1]["phase"], "axis1")
        self.assertEqual(greens[1]["green_s"], 8.0)

    def test_green_time_is_capped(self):
        manager, _ = make_manager([make_intersection("PLUS", plus_lights())])
        manager.take_control(0.0)
        vehicles = [SimpleNamespace(x=-9.0 - i, y=-2.0) for i in range(30)]
        events = run(manager, vehicles, 5.0)
        greens = [e for e in events if e["event"] == "GREEN"]
        self.assertEqual(greens[0]["queued"][0], 30)
        self.assertEqual(greens[0]["green_s"], 25.0)

    def test_multiple_intersections_are_independent_and_safe(self):
        a = make_intersection("A", plus_lights(base=1, x_off=0.0))
        b = make_intersection("B", plus_lights(base=11, x_off=1000.0))
        manager, _ = make_manager([a, b], initial={1: GREEN, 13: GREEN})
        manager.take_control(0.0)
        vehicles = [SimpleNamespace(x=-12.0 - 4 * i, y=-2.0) for i in range(5)]
        events = run(manager, vehicles, 40.0)
        a_green = [e for e in events if e["intersection"] == "A" and e["event"] == "GREEN"]
        b_green = [e for e in events if e["intersection"] == "B" and e["event"] == "GREEN"]
        self.assertTrue(a_green and b_green)
        self.assertEqual(a_green[0]["green_s"], 18.0)
        self.assertEqual(b_green[0]["green_s"], 8.0)

    def test_single_phase_intersection_keeps_cycling(self):
        lights = [LightInfo(1, 0, 0, ((0.0, 0.0, 0.0),)),
                  LightInfo(2, 0, 0, ((0.0, 0.0, 180.0),))]
        inter = make_intersection("ONE", lights)
        self.assertEqual(len(inter.phases), 1)
        manager, _ = make_manager([inter])
        manager.take_control(0.0)
        events = run(manager, [], 40.0)
        greens = [e for e in events if e["event"] == "GREEN"]
        self.assertGreaterEqual(len(greens), 2)
        self.assertTrue(all(e["phase"] == "axis0" for e in greens))

    def test_release_unfreezes_and_stops_control(self):
        manager, driver = make_manager([make_intersection("PLUS", plus_lights())])
        manager.take_control(0.0)
        self.assertTrue(driver.frozen)
        manager.release()
        self.assertFalse(driver.frozen)
        self.assertEqual(driver.released_groups, [[1, 2, 3, 4]])
        self.assertFalse(manager.active)
        self.assertEqual(manager.update(50.0, []), [])

    def test_update_before_take_control_does_nothing(self):
        manager, driver = make_manager([make_intersection("PLUS", plus_lights())])
        self.assertEqual(manager.update(10.0, []), [])
        self.assertFalse(driver.frozen)

    def test_long_stall_does_not_replay_missed_cycles(self):
        manager, _ = make_manager([make_intersection("PLUS", plus_lights())],
                                  initial={1: GREEN})
        manager.take_control(0.0)
        events = manager.update(1000.0, [])
        self.assertEqual(len(events), 1)
        self.assertEqual(events[0]["event"], "ALL_RED")
        self.assertAlmostEqual(events[0]["time"], 1000.0)


if __name__ == "__main__":
    unittest.main()