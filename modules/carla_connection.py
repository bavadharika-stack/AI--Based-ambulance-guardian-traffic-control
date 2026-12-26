"""Shared CARLA connection helpers used by every module and by main.py."""

import logging

import carla

import config

logger = logging.getLogger(__name__)


class CarlaConnectionError(RuntimeError):
    """Raised when the CARLA server cannot be reached."""


def connect(host=config.CARLA_HOST, port=config.CARLA_PORT,
            timeout=config.CARLA_TIMEOUT_S):
    """Connect to the CARLA server and return (client, world).

    Warns if client and server versions differ.
    """
    try:
        client = carla.Client(host, port)
        client.set_timeout(timeout)
        server_version = client.get_server_version()
        world = client.get_world()
    except RuntimeError as exc:
        raise CarlaConnectionError(
            f"Could not connect to CARLA at {host}:{port}: {exc}"
        ) from exc

    client_version = client.get_client_version()
    if client_version != server_version:
        logger.warning("Version mismatch: client %s, server %s",
                       client_version, server_version)
    else:
        logger.info("Connected to CARLA %s at %s:%s", server_version, host, port)
    return client, world


def ensure_map(client, world, expected=config.EXPECTED_MAP):
    """Return a world running the expected map, loading it only if needed."""
    current = world.get_map().name.split("/")[-1]
    if current == expected:
        logger.info("Map already loaded: %s", current)
        return world
    logger.info("Loading map %s (current: %s) ...", expected, current)
    return client.load_world(expected)