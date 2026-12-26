"""Minimal connection test: connects, checks the map, counts lights/vehicles.

Run from the project root:  py -3.12 -m tests.connection_smoke_test
Requires a running CARLA server.
"""

import logging
import sys

from modules.carla_connection import CarlaConnectionError, connect, ensure_map
from modules.utils import setup_logging

logger = logging.getLogger("connection_test")


def main():
    setup_logging()
    try:
        client, world = connect()
        world = ensure_map(client, world)
    except CarlaConnectionError as exc:
        logger.error("%s", exc)
        return 1

    lights = world.get_actors().filter("traffic.traffic_light*")
    vehicles = world.get_actors().filter("vehicle.*")
    logger.info("Map            : %s", world.get_map().name)
    logger.info("Traffic lights : %d", len(lights))
    logger.info("Vehicles now   : %d", len(vehicles))
    logger.info("RESULT: connection test PASSED")
    return 0


if __name__ == "__main__":
    sys.exit(main())