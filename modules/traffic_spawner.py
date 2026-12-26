"""Spawns background traffic and demo ambulances (autopilot, obeying traffic lights)."""

import logging
import random

import config

logger = logging.getLogger(__name__)


def spawn_traffic(world, tm_port, vehicles=25, ambulances=0, seed=None):
    """Spawn `ambulances` ambulances and `vehicles` ordinary four-wheeled vehicles.

    Returns the list of spawned actors (autopilot on). Spawn points that are
    occupied are skipped; a warning is logged if fewer vehicles could be placed.
    """
    rng = random.Random(seed)
    library = world.get_blueprint_library()
    ordinary = [bp for bp in library.filter("vehicle.*")
                if bp.has_attribute("number_of_wheels")
                and int(bp.get_attribute("number_of_wheels")) == 4
                and "ambulance" not in bp.id
                and not bp.id.startswith(config.SPAWN_EXCLUDED)]
    ambulance_bp = library.find("vehicle.ford.ambulance")
    plan = [ambulance_bp] * ambulances + [None] * vehicles

    points = world.get_map().get_spawn_points()
    rng.shuffle(points)
    spawned = []
    for point in points:
        if len(spawned) >= len(plan):
            break
        blueprint = plan[len(spawned)] or rng.choice(ordinary)
        actor = world.try_spawn_actor(blueprint, point)
        if actor is None:
            continue
        actor.set_autopilot(True, tm_port)
        spawned.append(actor)
    if len(spawned) < len(plan):
        logger.warning("Only %d of %d vehicles could be spawned", len(spawned), len(plan))
    return spawned