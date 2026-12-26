"""
Phase 1 - Environment verification for the AI Traffic Management project.

This script is READ-ONLY. It connects to a running CARLA server and prints:
  - client / server versions
  - available maps and the currently loaded map
  - vehicle blueprints (including ambulance and police)
  - sensor blueprints we plan to use (collision, RGB camera)
  - traffic lights and how CARLA groups them
  - vehicles already present in the world

It does not spawn, move or modify anything.
"""

import argparse
import sys

try:
    import carla
except ImportError:
    print("[FAIL] Cannot import carla. Install the wheel from PythonAPI\\carla\\dist.")
    sys.exit(1)


def section(title):
    print()
    print("=" * 60)
    print(title)
    print("=" * 60)


def main():
    parser = argparse.ArgumentParser(description="CARLA environment check")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--timeout", type=float, default=10.0)
    args = parser.parse_args()

    # ---- Connection -------------------------------------------------
    section("1. CONNECTION")
    try:
        client = carla.Client(args.host, args.port)
        client.set_timeout(args.timeout)
        world = client.get_world()
    except Exception as exc:
        print(f"[FAIL] Could not connect to {args.host}:{args.port}")
        print(f"       {exc}")
        print("       Is the CARLA server running and fully loaded?")
        sys.exit(1)

    client_ver = client.get_client_version()
    server_ver = client.get_server_version()
    print(f"Host           : {args.host}:{args.port}")
    print(f"Client version : {client_ver}")
    print(f"Server version : {server_ver}")
    print("[OK] Versions match" if client_ver == server_ver
          else "[WARN] Client and server versions differ")

    # ---- Maps -------------------------------------------------------
    section("2. MAPS")
    carla_map = world.get_map()
    available = sorted(client.get_available_maps())
    print(f"Current map    : {carla_map.name}")
    print(f"Available maps : {len(available)}")
    for name in available:
        marker = "  <-- needed for this project" if name.endswith("Town10HD_Opt") else ""
        print(f"  {name}{marker}")
    if any(m.endswith("Town10HD_Opt") for m in available):
        print("[OK] Town10HD_Opt is available")
    else:
        print("[WARN] Town10HD_Opt not found in available maps")

    spawn_points = carla_map.get_spawn_points()
    print(f"Spawn points   : {len(spawn_points)}")

    # ---- World settings --------------------------------------------
    section("3. WORLD SETTINGS")
    settings = world.get_settings()
    print(f"Synchronous mode : {settings.synchronous_mode}")
    print(f"Fixed delta secs : {settings.fixed_delta_seconds}")
    print(f"No rendering mode: {settings.no_rendering_mode}")

    # ---- Blueprints -------------------------------------------------
    section("4. VEHICLE BLUEPRINTS")
    library = world.get_blueprint_library()
    vehicles = library.filter("vehicle.*")
    print(f"Total vehicle blueprints: {len(vehicles)}")

    four_wheel = [bp for bp in vehicles
                  if bp.has_attribute("number_of_wheels")
                  and int(bp.get_attribute("number_of_wheels")) == 4]
    print(f"Four-wheeled blueprints : {len(four_wheel)}")

    ambulances = [bp.id for bp in vehicles if "ambulance" in bp.id]
    police = [bp.id for bp in vehicles if "police" in bp.id]
    buses = [bp.id for bp in vehicles if "bus" in bp.id or "volkswagen.t2" in bp.id]
    trucks = [bp.id for bp in vehicles if "truck" in bp.id or "carlacola" in bp.id]
    print(f"Ambulance blueprints    : {ambulances if ambulances else 'NONE FOUND'}")
    print(f"Police blueprints       : {police if police else 'NONE FOUND'}")
    print(f"Bus-like blueprints     : {buses if buses else 'NONE FOUND'}")
    print(f"Truck-like blueprints   : {trucks if trucks else 'NONE FOUND'}")

    # ---- Sensors ----------------------------------------------------
    section("5. SENSOR BLUEPRINTS")
    for sensor_id in ("sensor.other.collision", "sensor.camera.rgb"):
        try:
            bp = library.find(sensor_id)
            print(f"[OK] {bp.id}")
        except Exception:
            print(f"[MISSING] {sensor_id}")

    # ---- Traffic lights --------------------------------------------
    section("6. TRAFFIC LIGHTS")
    lights = list(world.get_actors().filter("traffic.traffic_light*"))
    print(f"Traffic light actors: {len(lights)}")

    groups = {}
    for light in lights:
        try:
            group_ids = tuple(sorted(tl.id for tl in light.get_group_traffic_lights()))
        except Exception:
            group_ids = (light.id,)
        groups[group_ids] = True
    print(f"Traffic light groups (intersections): {len(groups)}")

    states = {}
    for light in lights:
        state = str(light.get_state())
        states[state] = states.get(state, 0) + 1
    print(f"Current states: {states}")

    print("First 5 lights (id, x, y, state):")
    for light in lights[:5]:
        loc = light.get_location()
        print(f"  id={light.id:<6} x={loc.x:8.1f} y={loc.y:8.1f} state={light.get_state()}")

    # ---- Existing vehicles -----------------------------------------
    section("7. VEHICLES CURRENTLY IN THE WORLD")
    existing = list(world.get_actors().filter("vehicle.*"))
    print(f"Vehicles present now: {len(existing)}")
    for v in existing[:10]:
        print(f"  id={v.id:<6} type={v.type_id}")

    section("DONE")
    print("Environment check finished. Nothing was spawned or modified.")


if __name__ == "__main__":
    main()