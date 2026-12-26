"""Offline unit tests for vehicle detection (no CARLA server needed).

Run:  py -3.12 -m unittest tests.test_vehicle_detection -v
"""

import unittest
from types import SimpleNamespace

from modules.vehicle_detection import VehicleDetector, classify_vehicle, in_area


class FakeActor:
    def __init__(self, actor_id, type_id, x=0.0, y=0.0, wheels="4", yaw=0.0):
        self.id = actor_id
        self.type_id = type_id
        self.attributes = {"number_of_wheels": wheels}
        self._transform = SimpleNamespace(location=SimpleNamespace(x=x, y=y, z=0.0),
                                          rotation=SimpleNamespace(yaw=yaw))

    def get_transform(self):
        return self._transform


class FakeActorList(list):
    def filter(self, pattern):
        return self


class FakeWorld:
    def __init__(self):
        self.actors = FakeActorList()

    def get_actors(self):
        return self.actors


class TestClassification(unittest.TestCase):
    def test_ambulance(self):
        self.assertEqual(classify_vehicle("vehicle.ford.ambulance"), "ambulance")

    def test_police(self):
        self.assertEqual(classify_vehicle("vehicle.dodge.charger_police"), "police")

    def test_bus(self):
        self.assertEqual(classify_vehicle("vehicle.volkswagen.t2"), "bus")

    def test_truck(self):
        self.assertEqual(classify_vehicle("vehicle.carlamotors.carlacola"), "truck")

    def test_two_wheeler(self):
        self.assertEqual(classify_vehicle("vehicle.yamaha.yzf", "2"), "two_wheeler")

    def test_default_car(self):
        self.assertEqual(classify_vehicle("vehicle.tesla.model3", "4"), "car")


class TestArea(unittest.TestCase):
    AREA = {"x_min": 0, "x_max": 10, "y_min": 0, "y_max": 10}

    def test_none_area_accepts_everything(self):
        self.assertTrue(in_area(999, -999, None))

    def test_inside(self):
        self.assertTrue(in_area(5, 5, self.AREA))

    def test_outside(self):
        self.assertFalse(in_area(11, 5, self.AREA))


class TestDetector(unittest.TestCase):
    def setUp(self):
        self.world = FakeWorld()
        self.detector = VehicleDetector(self.world, area=None)

    def test_new_vehicles_detected(self):
        self.world.actors.extend([FakeActor(1, "vehicle.tesla.model3"),
                                  FakeActor(2, "vehicle.ford.ambulance")])
        result = self.detector.update()
        self.assertEqual(len(result.new), 2)
        self.assertEqual(self.detector.count, 2)

    def test_no_double_count(self):
        self.world.actors.append(FakeActor(1, "vehicle.tesla.model3"))
        self.detector.update()
        result = self.detector.update()
        self.assertEqual(result.new, [])
        self.assertEqual(self.detector.count, 1)

    def test_removed_detected(self):
        a, b = FakeActor(1, "vehicle.tesla.model3"), FakeActor(2, "vehicle.audi.tt")
        self.world.actors.extend([a, b])
        self.detector.update()
        self.world.actors.remove(a)
        result = self.detector.update()
        self.assertEqual([v.actor_id for v in result.removed], [1])
        self.assertEqual(self.detector.count, 1)

    def test_category_counts(self):
        self.world.actors.extend([FakeActor(1, "vehicle.tesla.model3"),
                                  FakeActor(2, "vehicle.audi.tt"),
                                  FakeActor(3, "vehicle.ford.ambulance")])
        self.detector.update()
        self.assertEqual(self.detector.counts_by_category(), {"car": 2, "ambulance": 1})

    def test_position_and_heading_are_recorded(self):
        self.world.actors.append(FakeActor(1, "vehicle.audi.tt", x=3.0, y=4.0, yaw=-90.0))
        self.detector.update()
        vehicle = self.detector.get(1)
        self.assertEqual((vehicle.x, vehicle.y, vehicle.yaw), (3.0, 4.0, -90.0))

    def test_size_comes_from_the_simulator_when_known(self):
        big = FakeActor(1, "vehicle.carlamotors.firetruck")
        big.bounding_box = SimpleNamespace(extent=SimpleNamespace(x=4.2, y=1.4, z=1.9))
        self.world.actors.extend([big, FakeActor(2, "vehicle.audi.tt")])
        self.detector.update()
        self.assertEqual((self.detector.get(1).length, self.detector.get(1).width), (8.4, 2.8))
        self.assertEqual(self.detector.get(2).length, 4.6)

    def test_area_filter(self):
        area = {"x_min": 0, "x_max": 10, "y_min": 0, "y_max": 10}
        detector = VehicleDetector(self.world, area=area)
        self.world.actors.extend([FakeActor(1, "vehicle.tesla.model3", x=5, y=5),
                                  FakeActor(2, "vehicle.audi.tt", x=50, y=50)])
        detector.update()
        self.assertEqual(detector.count, 1)


if __name__ == "__main__":
    unittest.main()