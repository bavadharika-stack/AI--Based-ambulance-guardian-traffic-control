"""Phase 4 survey (READ-ONLY): how CARLA groups and times the traffic lights.

Prints, for each intersection group: every light's id, pole index, position,
current state, timings, stop-line heading, and a derived "axis" (0 or 1).
Lights on the same axis point in roughly parallel/opposite directions, so they
can be green together; lights on different axes conflict.

Nothing is changed in the simulation.
Run:  py -3.12 -m tests.phase4_signal_survey
"""

import logging
import sys

from modules.carla_connection import CarlaConnectionError, connect, ensure_map
from modules.utils import setup_logging

logger = logging.getLogger("signal_survey")


def safe(call, default="n/a"):
    """Call a CARLA getter, returning `default` if the API is unavailable."""
    try:
        return call()
    except (RuntimeError, AttributeError) as exc:
        return f"{default}({type(exc).__name__})"


def axis_from_yaw(yaw_deg):
    """0 for roughly east-west headings, 1 for roughly north-south (CARLA yaw)."""
    return int(round((yaw_deg % 180.0) / 90.0)) % 2


def main():
    setup_logging()
    try:
        client, world = connect()
        world = ensure_map(client, world)
    except CarlaConnectionError as exc:
        logger.error("%s", exc)
        return 1

    lights = {l.id: l for l in world.get_actors().filter("traffic.traffic_light*")}
    groups = {}
    for light in lights.values():
        ids = tuple(sorted(t.id for t in light.get_group_traffic_lights()))
        groups[ids] = True

    print(f"\nTraffic lights: {len(lights)}   Groups: {len(groups)}\n")

    for number, ids in enumerate(sorted(groups, key=lambda g: g[0]), start=1):
        members = [lights[i] for i in ids if i in lights]
        cx = sum(m.get_location().x for m in members) / len(members)
        cy = sum(m.get_location().y for m in members) / len(members)
        print("=" * 78)
        print(f"GROUP {number}: {len(members)} lights   centre=({cx:.1f}, {cy:.1f})")
        print("=" * 78)

        axes = {0: [], 1: []}
        for light in members:
            loc = light.get_location()
            stops = safe(light.get_stop_waypoints, default=[])
            yaw = stops[0].transform.rotation.yaw if isinstance(stops, list) and stops else None
            axis = axis_from_yaw(yaw) if yaw is not None else None
            if axis is not None:
                axes[axis].append(light.id)

            print(f"  id={light.id:<5} pole={safe(light.get_pole_index)!s:<4} "
                  f"pos=({loc.x:7.1f},{loc.y:7.1f}) state={light.get_state()!s:<7} "
                  f"G/Y/R={safe(light.get_green_time)}/{safe(light.get_yellow_time)}/"
                  f"{safe(light.get_red_time)}s "
                  f"frozen={safe(light.is_frozen)} "
                  f"stop_wps={len(stops) if isinstance(stops, list) else 'n/a'} "
                  f"stop_yaw={'%.0f' % yaw if yaw is not None else 'n/a'} "
                  f"axis={axis}")
        print(f"  -> axis 0 lights: {axes[0]}")
        print(f"  -> axis 1 lights: {axes[1]}\n")

    print("Survey finished. Nothing was changed in the simulation.")
    return 0


if __name__ == "__main__":
    sys.exit(main())