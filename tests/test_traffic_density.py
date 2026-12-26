"""Offline unit tests for traffic density classification.

Run:  py -3.12 -m unittest tests.test_traffic_density -v
"""

import unittest

import config
from modules.traffic_density import HIGH, LOW, MEDIUM, classify_density


class TestClassifyDensity(unittest.TestCase):
    def test_empty_is_low(self):
        self.assertEqual(classify_density(0, 0.0).level, LOW)

    def test_few_stopped_vehicles_still_low(self):
        # Fewer than 5 vehicles: speed must be ignored.
        self.assertEqual(classify_density(3, 0.0).level, LOW)

    def test_count_below_medium(self):
        self.assertEqual(classify_density(5, 50.0).level, LOW)

    def test_medium_by_count(self):
        self.assertEqual(classify_density(6, 50.0).level, MEDIUM)

    def test_upper_medium(self):
        self.assertEqual(classify_density(14, 50.0).level, MEDIUM)

    def test_high_by_count(self):
        self.assertEqual(classify_density(15, 50.0).level, HIGH)

    def test_speed_raises_to_medium(self):
        self.assertEqual(classify_density(5, 20.0).level, MEDIUM)

    def test_speed_raises_to_high(self):
        self.assertEqual(classify_density(5, 8.0).level, HIGH)

    def test_speed_boundaries(self):
        self.assertEqual(classify_density(5, 25.0).level, MEDIUM)
        self.assertEqual(classify_density(5, 10.0).level, HIGH)
        self.assertEqual(classify_density(5, 25.1).level, LOW)

    def test_takes_the_higher_of_count_and_speed(self):
        self.assertEqual(classify_density(10, 8.0).level, HIGH)

    def test_many_fast_vehicles_still_high(self):
        self.assertEqual(classify_density(20, 60.0).level, HIGH)

    def test_custom_thresholds(self):
        t = {"medium_count": 2, "high_count": 4, "medium_speed_kmh": 25.0,
             "high_speed_kmh": 10.0, "min_vehicles_for_speed": 3}
        self.assertEqual(classify_density(2, 50.0, t).level, MEDIUM)
        self.assertEqual(classify_density(4, 50.0, t).level, HIGH)
        self.assertEqual(classify_density(1, 0.0, t).level, LOW)

    def test_whole_map_limits(self):
        t = config.MAP_DENSITY_THRESHOLDS
        self.assertEqual(classify_density(10, 40.0, t).level, LOW)
        self.assertEqual(classify_density(26, 18.0, t).level, MEDIUM)
        self.assertEqual(classify_density(26, 12.0, t).level, HIGH)
        self.assertEqual(classify_density(40, 40.0, t).level, HIGH)

    def test_result_fields(self):
        result = classify_density(10, 18.5)
        self.assertEqual(result.count, 10)
        self.assertAlmostEqual(result.average_speed_kmh, 18.5)
        self.assertTrue(result.reason)


if __name__ == "__main__":
    unittest.main()