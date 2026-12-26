"""Offline unit tests for the integration support code (no CARLA server needed):
StageGuard, StatePublisher and build_state.

Run:  py -3.12 -m unittest tests.test_system_support -v
"""

import json
import tempfile
import unittest
from datetime import datetime
from pathlib import Path

from dashboard.friendly import read_roads
from modules.ambulance_detection import AmbulanceStatus
from modules.speed_monitoring import SpeedSnapshot, VehicleSpeed
from modules.state_publisher import (StatePublisher, build_state, read_state,
                                     write_road_map)
from modules.system import StageGuard
from modules.traffic_density import classify_density


def boom():
    raise RuntimeError("boom")


class TestStageGuard(unittest.TestCase):
    def test_returns_the_result_and_counts_nothing(self):
        guard = StageGuard()
        self.assertEqual(guard.run("stage", lambda: 5), 5)
        self.assertEqual(guard.error_count, 0)
        self.assertIsNone(guard.last_error)

    def test_failure_returns_default_and_is_recorded(self):
        guard = StageGuard()
        with self.assertLogs("modules.system", level="ERROR"):
            result = guard.run("stage", boom, default="fallback")
        self.assertEqual(result, "fallback")
        self.assertEqual(guard.error_count, 1)
        self.assertIn("stage", guard.last_error)
        self.assertIn("boom", guard.last_error)

    def test_repeated_errors_are_logged_once_per_interval(self):
        guard = StageGuard(log_interval_s=10.0)
        with self.assertLogs("modules.system", level="ERROR") as captured:
            for t in (0.0, 1.0, 2.0, 11.0):
                guard.run("stage", boom, now=t)
        self.assertEqual(len(captured.records), 2)           # at t=0 and t=11
        self.assertEqual(guard.error_count, 4)

    def test_each_stage_is_logged_separately(self):
        guard = StageGuard(log_interval_s=10.0)
        with self.assertLogs("modules.system", level="ERROR") as captured:
            guard.run("a", boom, now=0.0)
            guard.run("b", boom, now=0.5)
        self.assertEqual(len(captured.records), 2)

    def test_keyboard_interrupt_is_not_swallowed(self):
        def interrupted():
            raise KeyboardInterrupt

        with self.assertRaises(KeyboardInterrupt):
            StageGuard().run("stage", interrupted)


def make_state(vehicle_count=2, **overrides):
    vehicles = [VehicleSpeed(actor_id=i, type_id="vehicle.tesla.model3", category="car",
                             speed_kmh=36.04, state="NORMAL")
                for i in range(vehicle_count, 0, -1)]
    speeds = SpeedSnapshot(vehicles=vehicles, average_kmh=36.04, stopped_count=0,
                           slow_count=0, long_stopped_ids=[])
    arguments = dict(
        now=12.5, wall_time=datetime(2026, 12, 13, 14, 0, 0), running=True,
        total=vehicle_count, categories={"car": vehicle_count}, speeds=speeds,
        density=classify_density(vehicle_count, 36.04),
        signals=[{"intersection": "INT-1", "state": "GREEN",
                  "lights": {9: "Green", 18: "Red"}}],
        ambulances=[AmbulanceStatus(5, "vehicle.ford.ambulance", 1.0, 2.0, "INT-1",
                                    40.0, True, "APPROACHING", -8.0)],
        emergency={"granted": [], "claims": []},
        alerts={"accident_count": 0, "latest_accident": None, "recent": []},
        errors={"count": 0, "last": None})
    arguments.update(overrides)
    return build_state(**arguments)


class TestBuildState(unittest.TestCase):
    def test_structure_and_rounding(self):
        state = make_state()
        self.assertTrue(state["running"])
        self.assertEqual(state["updated_at"], "2026-12-13T14:00:00")
        self.assertEqual(state["sim_time_s"], 12.5)
        traffic = state["traffic"]
        self.assertEqual(traffic["vehicle_count"], 2)
        self.assertEqual(traffic["categories"], {"car": 2})
        self.assertEqual(traffic["average_speed_kmh"], 36.04)
        self.assertEqual(traffic["density"], "LOW")
        self.assertTrue(traffic["density_reason"])
        self.assertEqual([v["actor_id"] for v in state["vehicles"]], [1, 2])
        self.assertEqual(state["vehicles"][0]["speed_kmh"], 36.0)
        self.assertEqual(state["ambulances"][0]["trend"], "APPROACHING")
        self.assertEqual(state["ambulances"][0]["intersection"], "INT-1")
        self.assertEqual(state["errors"], {"count": 0, "last": None})

    def test_positions_and_junctions_for_the_map(self):
        state = make_state(positions={1: (3.0, 4.0)}, junctions={"INT-1": (0.0, 1.0)})
        self.assertEqual([(v["x"], v["y"]) for v in state["vehicles"]], [(3.0, 4.0), (None, None)])
        turned = make_state(positions={1: (3.0, 4.0, -90)})["vehicles"][0]
        self.assertEqual(turned["yaw"], -90)
        self.assertEqual(state["junctions"], {"INT-1": (0.0, 1.0)})

    def test_road_map_round_trip(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "road_map.json"
            write_road_map([(1.04, 2.0), (1.01, 2.0), (5.0, 6.0)], path)
            self.assertEqual(read_roads(path), [(1.0, 2.0), (5.0, 6.0)])
            self.assertEqual(read_roads(Path(folder) / "missing.json"), [])

    def test_vehicle_list_is_capped(self):
        state = make_state(vehicle_count=5, max_vehicles=3)
        self.assertEqual([v["actor_id"] for v in state["vehicles"]], [1, 2, 3])
        self.assertEqual(state["traffic"]["vehicle_count"], 5)

    def test_state_is_json_serializable(self):
        loaded = json.loads(json.dumps(make_state()))
        self.assertEqual(loaded["signals"][0]["lights"], {"9": "Green", "18": "Red"})


class TestPublisher(unittest.TestCase):
    def test_publish_and_read_round_trip_leaves_no_temp_file(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "sub" / "live_state.json"
            publisher = StatePublisher(path)
            self.assertIsNone(read_state(path))
            self.assertTrue(publisher.publish(make_state()))
            self.assertEqual(read_state(path)["traffic"]["vehicle_count"], 2)
            self.assertTrue(publisher.publish(make_state(vehicle_count=4)))
            self.assertEqual(read_state(path)["traffic"]["vehicle_count"], 4)
            self.assertEqual(sorted(p.name for p in path.parent.iterdir()),
                             ["live_state.json"])

    def test_corrupt_file_reads_as_none(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "live_state.json"
            path.write_text("{ not json", encoding="utf-8")
            self.assertIsNone(read_state(path))

    def test_unwritable_target_does_not_raise_and_warns_once(self):
        with tempfile.TemporaryDirectory() as folder:
            target = Path(folder) / "taken"
            target.mkdir()                                   # a folder where the file should be
            publisher = StatePublisher(target)
            with self.assertLogs("modules.state_publisher", level="WARNING") as captured:
                self.assertFalse(publisher.publish(make_state()))
                self.assertFalse(publisher.publish(make_state()))
            self.assertEqual(len(captured.records), 1)
            self.assertEqual([p.name for p in Path(folder).iterdir()], ["taken"])


if __name__ == "__main__":
    unittest.main()