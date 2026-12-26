"""Safe actor cleanup shared by tests and (later) main.py.

Order matters when destroying autopilot vehicles:
  1. detach vehicles from the Traffic Manager (autopilot off)
  2. let the simulator tick so the detach is processed
  3. stop sensors
  4. destroy everything in ONE batch
Destroying autopilot vehicles one by one crashed the client once (Phase 3).

Can also be run directly to wipe leftover vehicles/sensors:
    py -3.12 -m modules.actor_cleanup
"""

import logging

import carla

from modules.carla_connection import CarlaConnectionError, connect
from modules.utils import setup_logging

logger = logging.getLogger(__name__)


def _settle(world, ticks):
    for _ in range(ticks):
        world.wait_for_tick(10.0)


def destroy_actors(client, world, actors, tm_port=None, settle_ticks=2):
    """Safely destroy `actors` (a list; it is emptied). Never raises on a dead actor."""
    if not actors:
        return
    live = list(actors)
    actors.clear()

    vehicles = [a for a in live if a.type_id.startswith("vehicle.")]
    if vehicles and tm_port is not None:
        try:
            client.apply_batch_sync(
                [carla.command.SetAutopilot(a.id, False, tm_port) for a in vehicles])
        except RuntimeError as exc:
            logger.warning("Could not disable autopilot: %s", exc)
        _settle(world, settle_ticks)

    for actor in live:
        if actor.type_id.startswith("sensor."):
            try:
                actor.stop()
            except RuntimeError:
                pass

    try:
        responses = client.apply_batch_sync(
            [carla.command.DestroyActor(a.id) for a in live])
        failed = [r for r in responses if r.has_error()]
        if failed:
            logger.warning("%d actor(s) could not be destroyed: %s",
                           len(failed), failed[0].error)
    except RuntimeError as exc:
        logger.warning("Batch destroy failed: %s", exc)
    _settle(world, settle_ticks)


def disable_autopilot(client, actor_ids, tm_port):
    """First half of removing vehicles DURING a run (never waits for a tick)."""
    client.apply_batch_sync(
        [carla.command.SetAutopilot(i, False, tm_port) for i in actor_ids])


def destroy_ids(client, actor_ids):
    """Second half, at least a few ticks later. Returns the ids really destroyed."""
    responses = client.apply_batch_sync([carla.command.DestroyActor(i) for i in actor_ids])
    return [i for i, response in zip(actor_ids, responses) if not response.has_error()]


def destroy_all_vehicles_and_sensors(client, world, tm_port=None):
    """Remove every vehicle and sensor from the world (leftovers from crashed runs)."""
    actors = list(world.get_actors().filter("vehicle.*")) + \
        list(world.get_actors().filter("sensor.*"))
    logger.info("Found %d leftover vehicle/sensor actors", len(actors))
    destroy_actors(client, world, actors, tm_port)
    return len(actors)


if __name__ == "__main__":
    setup_logging()
    try:
        client, world = connect()
    except CarlaConnectionError as exc:
        logger.error("%s", exc)
        raise SystemExit(1)
    port = client.get_trafficmanager().get_port()
    removed = destroy_all_vehicles_and_sensors(client, world, port)
    logger.info("Cleanup finished (%d actors removed).", removed)