"""Offline tests for towing crashed vehicles.

Run:  py -3.12 -m unittest tests.test_incident_clearance -v
"""

import unittest
from types import SimpleNamespace
from unittest import mock

from modules import system as system_module
from modules.incident_clearance import IncidentClearance, inside_junction
from modules.speed_monitoring import SpeedSnapshot, VehicleSpeed
from modules.system import TrafficManagementSystem


def car(state="STOPPED", still=0.0, actor_id=1, category="car"):
    return VehicleSpeed(actor_id, "vehicle.audi.tt", category, 0.0, state, still)


def crash(first=1, second=None, other="static.pole"):
    return SimpleNamespace(vehicle_1_id=first, vehicle_1_type="vehicle.audi.tt",
                           vehicle_2_id=second, vehicle_2_type=other)


def drive(clearance, seconds, make, ids=frozenset({1}), start=1):
    """One update per second; returns [(time, detached ids, removed ids)] when not empty."""
    log = []
    for t in range(start, start + seconds):
        detach, remove = clearance.update([make(t)], float(t), ids)
        if detach or remove:
            log.append((t, detach, [v.actor_id for v in remove]))
            for v in remove:
                clearance.removed(v.actor_id)
    return log


class TestClearance(unittest.TestCase):
    def setUp(self):
        self.clearance = IncidentClearance(45.0, 10.0, 1.0)

    def test_stuck_vehicle_is_detached_first_and_removed_later(self):
        self.clearance.note_accident(crash(), 0.0)
        self.assertEqual(drive(self.clearance, 60, lambda t: car(still=t)),
                         [(45, [1], []), (46, [], [1])])
        self.assertEqual(self.clearance.towed_count, 1)

    def test_waiting_without_an_accident_is_never_towed(self):
        self.assertEqual(drive(self.clearance, 300, lambda t: car(still=t)), [])

    def test_time_stopped_before_the_crash_does_not_count(self):
        self.clearance.note_accident(crash(), 0.0)
        self.assertEqual(drive(self.clearance, 40, lambda t: car(still=100 + t)), [])

    def test_vehicle_that_drives_on_is_forgotten(self):
        self.clearance.note_accident(crash(), 0.0)
        drive(self.clearance, 12, lambda t: car("NORMAL"))
        self.assertEqual(drive(self.clearance, 100, lambda t: car(still=t), start=13), [])

    def tow_time(self, ambulance_state, distance):
        """Seconds until the crashed car's autopilot goes off, ambulance at `distance` m."""
        clearance = IncidentClearance(45.0, 10.0, 1.0, 15.0, 80.0)
        clearance.note_accident(crash(), 0.0)
        for t in range(1, 60):
            vehicles = [car(still=t), car(ambulance_state, t, 9, "ambulance")]
            detach, _ = clearance.update(vehicles, float(t), {1, 9},
                                         {1: (0.0, 0.0), 9: (distance, 0.0)})
            if detach:
                self.assertEqual(detach, [1])
                return t
        return None

    def test_held_up_ambulance_nearby_makes_towing_urgent(self):
        self.assertEqual(self.tow_time("STOPPED", 50.0), 15)
        self.assertEqual(self.tow_time("SLOW", 80.0), 15)

    def test_not_urgent_when_the_ambulance_moves_or_is_far_away(self):
        self.assertEqual(self.tow_time("NORMAL", 50.0), 45)
        self.assertEqual(self.tow_time("STOPPED", 81.0), 45)

    def test_ambulance_and_foreign_vehicles_are_left_alone(self):
        self.clearance.note_accident(crash(), 0.0)
        self.assertEqual(drive(self.clearance, 60, lambda t: car(still=t, category="ambulance")), [])
        self.clearance.note_accident(crash(), 0.0)
        self.assertEqual(drive(self.clearance, 60, lambda t: car(still=t), ids=frozenset()), [])


class TestGridlock(unittest.TestCase):
    # Four stop lines around (0, 0); traffic drives on the right (CARLA: y grows southwards).
    STOPS = [(-12.0, 2.0, 0.0), (12.0, -2.0, 180.0), (-2.0, -12.0, 90.0), (2.0, 12.0, -90.0)]

    def test_inside_means_past_the_own_stop_line(self):
        self.assertTrue(inside_junction(0.0, 2.0, 0.0, self.STOPS))
        self.assertTrue(inside_junction(-1.0, 0.0, 45.0, self.STOPS))      # turning
        self.assertFalse(inside_junction(-12.0, 2.0, 0.0, self.STOPS))     # waiting at the line
        self.assertFalse(inside_junction(-30.0, 2.0, 0.0, self.STOPS))
        self.assertFalse(inside_junction(40.0, 2.0, 0.0, self.STOPS))      # already gone
        self.assertFalse(inside_junction(0.0, 0.0, 0.0, []))

    def run_gridlock(self, seconds, inside, ambulance=False):
        clearance = IncidentClearance(45.0, 10.0, 1.0, 15.0, 80.0)
        gone, log = set(), []
        for t in range(1, seconds):
            vehicles = [car(still=t, actor_id=i) for i in (1, 2) if i not in gone]
            if ambulance:
                vehicles.append(car(still=t, actor_id=9, category="ambulance"))
            detach, remove = clearance.update(
                vehicles, float(t), {1, 2, 9}, {1: (0, 0), 2: (5, 0), 9: (40, 0)},
                {i: "INT-1" for i in inside if i not in gone})
            for v in remove:
                log.append((t, v.actor_id, clearance.reasons[v.actor_id]))
                clearance.removed(v.actor_id)
                gone.add(v.actor_id)
        return log

    def test_one_vehicle_at_a_time_with_a_pause(self):
        self.assertEqual(self.run_gridlock(60, (1, 2)), [(31, 1, "INT-1"), (42, 2, "INT-1")])

    def test_quicker_when_an_ambulance_is_held_up(self):
        self.assertEqual(self.run_gridlock(20, (1, 2), ambulance=True), [(16, 1, "INT-1")])

    def test_waiting_outside_the_junction_and_ambulances_are_left_alone(self):
        self.assertEqual(self.run_gridlock(300, ()), [])
        self.assertEqual(self.run_gridlock(300, (9,), ambulance=True), [])


class TestSystemTowing(unittest.TestCase):
    def test_removed_vehicle_leaves_the_books_and_raises_an_alert(self):
        system = TrafficManagementSystem.__new__(TrafficManagementSystem)
        system._client, system._tm_port = "client", 8000
        system.spawned = [SimpleNamespace(id=1), SimpleNamespace(id=2)]
        system._vehicles = [SimpleNamespace(actor_id=1, x=0.0, y=0.0, yaw=0.0)]
        system.intersections = []
        system.clearance = IncidentClearance(45.0, 10.0, 1.0)
        system.clearance.note_accident(crash(), 0.0)
        system.sensors, system.alerts = mock.Mock(), mock.Mock()
        with mock.patch.object(system_module, "disable_autopilot") as off, \
                mock.patch.object(system_module, "destroy_ids", return_value=[1]) as destroy:
            system._clearance_cycle(SpeedSnapshot(vehicles=[car(still=50)]), 50.0)
            off.assert_called_once_with("client", [1], 8000)
            destroy.assert_not_called()
            system._clearance_cycle(SpeedSnapshot(vehicles=[car(still=52)]), 52.0)
            destroy.assert_called_once_with("client", [1])
        system.sensors.detach.assert_called_once_with([1])
        self.assertEqual([a.id for a in system.spawned], [2])
        self.assertEqual(system.alerts.raise_alert.call_args.args[0], "VEHICLE_TOWED")


if __name__ == "__main__":
    unittest.main()
