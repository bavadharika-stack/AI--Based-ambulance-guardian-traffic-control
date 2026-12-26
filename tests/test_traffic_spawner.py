"""Offline tests for spawning traffic.

Run:  py -3.12 -m unittest tests.test_traffic_spawner -v
"""

import unittest
from types import SimpleNamespace
from unittest import mock

from modules.traffic_spawner import spawn_traffic


def blueprint(type_id):
    return SimpleNamespace(id=type_id, has_attribute=lambda name: True,
                           get_attribute=lambda name: 4)


class TestSpawner(unittest.TestCase):
    def test_excluded_models_never_appear(self):
        models = [blueprint(i) for i in ("vehicle.micro.microlino", "vehicle.audi.tt",
                                         "vehicle.ford.ambulance", "vehicle.nissan.micra")]
        world = mock.Mock()
        world.get_blueprint_library.return_value = SimpleNamespace(
            filter=lambda pattern: models, find=blueprint)
        world.get_map.return_value.get_spawn_points.return_value = list(range(100))
        world.try_spawn_actor.side_effect = lambda bp, point: mock.Mock(type_id=bp.id)
        types = [a.type_id for a in spawn_traffic(world, 8000, 60, 1, seed=1)]
        self.assertEqual(len(types), 61)
        self.assertEqual(types[0], "vehicle.ford.ambulance")
        self.assertEqual(set(types[1:]), {"vehicle.audi.tt", "vehicle.nissan.micra"})


if __name__ == "__main__":
    unittest.main()
