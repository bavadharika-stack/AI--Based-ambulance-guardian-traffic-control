"""Offline unit tests for accident detection (no CARLA needed).

Run:  py -3.12 -m unittest tests.test_accident_detection -v
"""

import tempfile
import unittest
from datetime import datetime
from pathlib import Path

from modules.accident_detection import (DETECTED, FINALIZED, AccidentLog,
                                        AccidentTracker, RawCollision,
                                        classify_severity, impulse_magnitude)

TESLA = (1, "vehicle.tesla.model3")
AUDI = (2, "vehicle.audi.tt")
AMBULANCE = (3, "vehicle.ford.ambulance")
WALL = (0, "static.prop.streetbarrier")
FENCE = (0, "static.prop.fence")
PERSON = (9, "walker.pedestrian.0001")
THRESHOLDS = {"moderate": 3000.0, "severe": 10000.0}


def raw(t, owner, other, intensity=500.0, x=10.0, y=20.0, z=0.5):
    return RawCollision(t, owner[0], owner[1], other[0], other[1], intensity, x, y, z)


def make_tracker(log=None):
    return AccidentTracker(log=log, merge_window_s=3.0, min_intensity=100.0,
                           severity_thresholds=THRESHOLDS,
                           wall_clock=lambda: datetime(2026, 12, 13, 14, 0, 0))


def kinds(events):
    return [e["event"] for e in events]


class TestHelpers(unittest.TestCase):
    def test_impulse_magnitude(self):
        self.assertAlmostEqual(impulse_magnitude(3.0, 4.0, 0.0), 5.0)
        self.assertAlmostEqual(impulse_magnitude(1.0, 2.0, 2.0), 3.0)

    def test_severity(self):
        self.assertEqual(classify_severity(50.0, THRESHOLDS), "MINOR")
        self.assertEqual(classify_severity(3000.0, THRESHOLDS), "MODERATE")
        self.assertEqual(classify_severity(9999.9, THRESHOLDS), "MODERATE")
        self.assertEqual(classify_severity(10000.0, THRESHOLDS), "SEVERE")


    def test_kerb_strike_is_never_serious(self):
        self.assertEqual(classify_severity(12741.9, THRESHOLDS, "static.sidewalk"), "MINOR")
        self.assertEqual(classify_severity(12741.9, THRESHOLDS, "static.pole"), "SEVERE")
        kerb = (0, "static.sidewalk")
        record = make_tracker().update([raw(10.0, TESLA, kerb, 12741.9)], 10.0)[0]["record"]
        self.assertEqual(record.severity, "MINOR")


class TestTracker(unittest.TestCase):
    def test_no_events_no_accidents(self):
        tracker = make_tracker()
        self.assertEqual(tracker.update([], 5.0), [])
        self.assertEqual(tracker.accidents, [])
        self.assertEqual(tracker.open_count, 0)

    def test_two_sided_report_is_one_accident(self):
        tracker = make_tracker()
        events = tracker.update([raw(10.0, TESLA, AUDI, 4000.0),
                                 raw(10.0, AUDI, TESLA, 3500.0)], 10.0)
        self.assertEqual(kinds(events), [DETECTED])
        self.assertEqual(tracker.update([], 12.9), [])           # still inside the window
        events = tracker.update([], 13.1)
        self.assertEqual(kinds(events), [FINALIZED])
        record = events[0]["record"]
        self.assertEqual((record.vehicle_1_id, record.vehicle_2_id), (1, 2))
        self.assertEqual((record.vehicle_1_type, record.vehicle_2_type),
                         (TESLA[1], AUDI[1]))
        self.assertEqual((record.vehicle_1_category, record.vehicle_2_category),
                         ("car", "car"))
        self.assertEqual(record.intensity, 4000.0)
        self.assertEqual(record.severity, "MODERATE")
        self.assertEqual(record.collision_events, 2)
        self.assertEqual(record.detected_at, "2026-12-13T14:00:00")
        self.assertEqual((record.x, record.y, record.z), (10.0, 20.0, 0.5))
        self.assertEqual(len(tracker.accidents), 1)

    def test_vehicle_order_does_not_depend_on_reporter(self):
        tracker = make_tracker()
        events = tracker.update([raw(10.0, AUDI, TESLA)], 10.0)
        record = events[0]["record"]
        self.assertEqual((record.vehicle_1_id, record.vehicle_2_id), (1, 2))

    def test_repeated_contacts_merge_and_keep_peak_intensity(self):
        tracker = make_tracker()
        first = tracker.update([raw(10.0, TESLA, AUDI, 500.0)], 10.0)
        self.assertEqual(kinds(first), [DETECTED])
        self.assertEqual(tracker.update([raw(10.4, TESLA, AUDI, 9000.0)], 10.4), [])
        self.assertEqual(tracker.update([raw(10.8, AUDI, TESLA, 800.0)], 10.8), [])
        events = tracker.update([], 14.0)
        record = events[0]["record"]
        self.assertEqual(kinds(events), [FINALIZED])
        self.assertEqual(record.intensity, 9000.0)
        self.assertEqual(record.collision_events, 3)
        self.assertAlmostEqual(record.duration_s, 0.8)
        self.assertEqual(record.severity, "MODERATE")

    def test_contacts_below_threshold_are_ignored(self):
        tracker = make_tracker()
        self.assertEqual(tracker.update([raw(10.0, TESLA, AUDI, 50.0)], 10.0), [])
        self.assertEqual(tracker.ignored_events, 1)
        self.assertEqual(tracker.open_count, 0)

    def test_same_pair_after_the_window_is_a_new_accident(self):
        tracker = make_tracker()
        tracker.update([raw(10.0, TESLA, AUDI)], 10.0)
        self.assertEqual(kinds(tracker.update([], 14.0)), [FINALIZED])
        events = tracker.update([raw(20.0, TESLA, AUDI)], 20.0)
        self.assertEqual(kinds(events), [DETECTED])
        tracker.flush(20.0)
        ids = [r.accident_id for r in tracker.accidents]
        self.assertEqual(len(ids), 2)
        self.assertEqual(len(set(ids)), 2)

    def test_delayed_batch_is_split_into_two_accidents(self):
        tracker = make_tracker()
        events = tracker.update([raw(10.0, TESLA, AUDI), raw(20.0, TESLA, AUDI)], 20.0)
        self.assertEqual(kinds(events), [DETECTED, FINALIZED, DETECTED])
        self.assertEqual(tracker.open_count, 1)

    def test_static_object_collision(self):
        tracker = make_tracker()
        record = tracker.update([raw(10.0, TESLA, WALL, 6000.0)], 10.0)[0]["record"]
        self.assertEqual(record.vehicle_1_id, 1)
        self.assertIsNone(record.vehicle_2_id)
        self.assertEqual(record.vehicle_2_type, WALL[1])
        self.assertEqual(record.vehicle_2_category, "static_object")

    def test_different_static_objects_are_different_accidents(self):
        tracker = make_tracker()
        events = tracker.update([raw(10.0, TESLA, WALL), raw(10.0, TESLA, FENCE)], 10.0)
        self.assertEqual(kinds(events), [DETECTED, DETECTED])

    def test_pedestrian_collision(self):
        tracker = make_tracker()
        record = tracker.update([raw(10.0, TESLA, PERSON, 800.0)], 10.0)[0]["record"]
        self.assertEqual(record.vehicle_2_id, 9)
        self.assertEqual(record.vehicle_2_category, "pedestrian")

    def test_concurrent_accidents_are_separate(self):
        tracker = make_tracker()
        events = tracker.update([raw(10.0, TESLA, AUDI), raw(10.0, AMBULANCE, WALL)], 10.0)
        self.assertEqual(kinds(events), [DETECTED, DETECTED])
        self.assertEqual(tracker.open_count, 2)
        categories = {e["record"].vehicle_1_category for e in events}
        self.assertEqual(categories, {"car", "ambulance"})

    def test_vehicle_hitting_itself_is_ignored(self):
        tracker = make_tracker()
        self.assertEqual(tracker.update([raw(10.0, AMBULANCE, AMBULANCE, 1662.0)], 10.0), [])
        self.assertEqual((tracker.open_count, tracker.ignored_events), (0, 1))
        self.assertEqual(tracker.flush(20.0), [])

    def test_two_ambulances_colliding_is_still_an_accident(self):
        other = (4, AMBULANCE[1])
        events = make_tracker().update([raw(10.0, AMBULANCE, other)], 10.0)
        self.assertEqual(kinds(events), [DETECTED])

    def test_endless_contact_is_saved_once_without_waiting_for_shutdown(self):
        with tempfile.TemporaryDirectory() as folder:
            log = AccidentLog(Path(folder) / "log.csv")
            tracker = make_tracker(log)
            seen = []
            for t in range(10, 80):                       # stuck against a wall for 69 s
                new = tracker.update([raw(float(t), TESLA, WALL, 40000.0)], float(t))
                seen += [(t, kind) for kind in kinds(new)]
            self.assertEqual(seen, [(10, DETECTED), (20, FINALIZED)])
            self.assertEqual(len(log.read_all()), 1)
            self.assertEqual(tracker.flush(80.0), [])     # not saved a second time
            self.assertEqual(len(log.read_all()), 1)

    def test_new_crash_after_a_long_contact_ended_is_a_new_accident(self):
        tracker = make_tracker()
        for t in range(10, 25):
            tracker.update([raw(float(t), TESLA, WALL)], float(t))
        self.assertEqual(tracker.update([], 30.0), [])
        self.assertEqual(tracker.open_count, 0)
        self.assertEqual(kinds(tracker.update([raw(40.0, TESLA, WALL)], 40.0)), [DETECTED])

    def test_flush_finalizes_open_accidents(self):
        tracker = make_tracker()
        tracker.update([raw(10.0, TESLA, AUDI)], 10.0)
        events = tracker.flush(10.5)
        self.assertEqual(kinds(events), [FINALIZED])
        self.assertEqual(tracker.open_count, 0)
        self.assertEqual(len(tracker.accidents), 1)


class TestLog(unittest.TestCase):
    def test_csv_has_one_header_and_one_row_per_accident(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "nested" / "accident_log.csv"
            log = AccidentLog(path)
            self.assertEqual(log.read_all(), [])

            tracker = make_tracker(log)
            tracker.update([raw(10.0, TESLA, AUDI, 4000.0)], 10.0)
            tracker.update([], 14.0)
            rows = log.read_all()
            self.assertEqual(len(rows), 1)
            self.assertEqual(rows[0]["vehicle_1_id"], "1")
            self.assertEqual(rows[0]["vehicle_2_id"], "2")
            self.assertEqual(rows[0]["accident_id"], tracker.accidents[0].accident_id)
            self.assertEqual(float(rows[0]["intensity"]), 4000.0)

            second = make_tracker(AccidentLog(path))          # a later run appends
            second.update([raw(30.0, AMBULANCE, WALL, 7000.0)], 30.0)
            second.update([], 34.0)
            lines = path.read_text(encoding="utf-8").splitlines()
            self.assertEqual(len(lines), 3)
            self.assertEqual(sum(1 for l in lines if l.startswith("accident_id")), 1)
            self.assertEqual(len(AccidentLog(path).read_all()), 2)

    def test_static_accident_is_saved_with_empty_second_id(self):
        with tempfile.TemporaryDirectory() as folder:
            log = AccidentLog(Path(folder) / "log.csv")
            tracker = make_tracker(log)
            tracker.update([raw(10.0, TESLA, WALL)], 10.0)
            tracker.flush(10.5)
            row = log.read_all()[0]
            self.assertEqual(row["vehicle_2_id"], "")
            self.assertEqual(row["vehicle_2_category"], "static_object")


if __name__ == "__main__":
    unittest.main()