#!/usr/bin/env python3
"""
carla_scene.py -- load a trimmed-down CARLA scene for the speed-gantry work.

Two independent levers to lighten the 8 GB GPU / simplify the scene:

  1. Map layers (--drop): unload whole categories at once -- foliage, props,
     parked vehicles, decals, particles, street lights, walls, buildings.
     Cheap and global.

  2. Selective culling (--keep-radius): keep individual buildings / vegetation
     only within N metres of the gantry and switch every other one off, so you
     end up with just the street the gantry looks at. Uses
     world.get_environment_objects() + world.enable_environment_objects().

Also optionally spawns traffic near the gantry and parks the spectator there.

WARNING: avoid dropping the 'streetlights' layer (and therefore 'all', which
includes it). Unloading it destroys the light actors but leaves dangling
UCarlaLight entries in UCarlaLightSubsystem's registry -- any later "get all
lights" RPC (manual_control.py's HUD triggers this, and so does CARLA's own
day/night cycle after enough sim-time passes) walks the stale registry and
segfaults the server. Traced via gdb backtrace; this was the actual cause of
the recurring CARLA crashes in this project, not GPU/driver instability.

Examples
--------
    # strip most layers, nothing selective (streetlights excluded, see above)
    python3 carla_scene.py --map Town10HD_Opt \
        --drop buildings,decals,foliage,parkedvehicles,particles,props,walls

    # keep buildings as a layer, but only those within 90 m of the gantry;
    # drop foliage/props; spawn 15 cars; sit at the gantry
    python3 carla_scene.py --map Town10HD_Opt \
        --drop foliage,props,parkedvehicles,decals \
        --gantry 2.007405,135.373657,7.848005,-34.5,179.94 \
        --keep-radius 90 --traffic 15
"""
import argparse
import random
import sys
import time

import carla

LAYERS = {
    "buildings": carla.MapLayer.Buildings,
    "decals": carla.MapLayer.Decals,
    "foliage": carla.MapLayer.Foliage,
    "ground": carla.MapLayer.Ground,
    "parkedvehicles": carla.MapLayer.ParkedVehicles,
    "particles": carla.MapLayer.Particles,
    "props": carla.MapLayer.Props,
    "streetlights": carla.MapLayer.StreetLights,
    "walls": carla.MapLayer.Walls,
}
CULL_LABELS = {
    "buildings": carla.CityObjectLabel.Buildings,
    "vegetation": carla.CityObjectLabel.Vegetation,
    "fences": carla.CityObjectLabel.Fences,
    "walls": carla.CityObjectLabel.Walls,
    "poles": carla.CityObjectLabel.Poles,
    "trafficsigns": carla.CityObjectLabel.TrafficSigns,
}


def parse_args():
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="localhost")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--map", default="Town10HD_Opt")
    ap.add_argument("--drop", default="",
                    help="'all', or comma list of layers to unload: "
                         + ", ".join(LAYERS))
    ap.add_argument("--gantry", default=None,
                    help="x,y,z,pitch,yaw -- spectator pose, cull centre, "
                         "traffic centre")
    ap.add_argument("--keep-radius", type=float, default=0.0,
                    help="keep only cull-category objects within this many "
                         "metres of the gantry; 0 disables selective culling")
    ap.add_argument("--cull", default="buildings,vegetation",
                    help="categories the radius filter applies to: "
                         + ", ".join(CULL_LABELS))
    ap.add_argument("--traffic", type=int, default=0)
    ap.add_argument("--radius", type=float, default=150.0,
                    help="spawn vehicles within this many metres of the gantry")
    ap.add_argument("--keep-alive", action="store_true",
                    help="stay running (hold traffic / culled state) until C-c")
    return ap.parse_args()


def gantry_from(spec):
    v = [float(s) for s in spec.split(",")]
    if len(v) != 5:
        sys.exit("--gantry needs x,y,z,pitch,yaw")
    return carla.Transform(carla.Location(v[0], v[1], v[2]),
                           carla.Rotation(pitch=v[3], yaw=v[4], roll=0.0))


def apply_drop(world, spec):
    spec = spec.strip().lower()
    if not spec:
        return
    names = list(LAYERS) if spec == "all" else [s.strip() for s in spec.split(",")]
    for n in names:
        if n not in LAYERS:
            sys.exit(f"unknown layer '{n}'. known: {', '.join(LAYERS)}")
    if "streetlights" in names:
        print("WARNING: dropping 'streetlights' leaves dangling UCarlaLight "
              "entries that segfault the server on the next 'get lights' RPC "
              "(manual_control.py's HUD, or CARLA's own day/night cycle). "
              "See the module docstring. Proceeding anyway since you asked.")
    for n in names:
        world.unload_map_layer(LAYERS[n])
    print(f"dropped layers: {', '.join(names)}")


def cull_beyond(world, centre, radius, categories):
    labels = []
    for c in categories.split(","):
        c = c.strip().lower()
        if c not in CULL_LABELS:
            sys.exit(f"unknown cull category '{c}'. known: {', '.join(CULL_LABELS)}")
        labels.append((c, CULL_LABELS[c]))
    hide = set()
    for name, label in labels:
        objs = world.get_environment_objects(label)
        far = {o.id for o in objs if o.transform.location.distance(centre) > radius}
        hide |= far
        print(f"  {name}: {len(objs)} objects, hiding {len(far)} beyond {radius:.0f} m")
    if hide:
        world.enable_environment_objects(hide, False)
    print(f"culled {len(hide)} objects total")


def spawn_traffic(client, world, n, centre, radius):
    tm = client.get_trafficmanager()
    port = tm.get_port()
    bps = [b for b in world.get_blueprint_library().filter("vehicle.*")
           if int(b.get_attribute("number_of_wheels")) == 4]
    spawns = world.get_map().get_spawn_points()
    if centre is not None:
        spawns = [s for s in spawns if s.location.distance(centre) <= radius]
    random.shuffle(spawns)
    if len(spawns) < n:
        print(f"only {len(spawns)} spawn points available in range")
    vehicles = []
    for tr in spawns[:n]:
        v = world.try_spawn_actor(random.choice(bps), tr)
        if v:
            v.set_autopilot(True, port)
            vehicles.append(v)
    print(f"spawned {len(vehicles)} vehicles")
    return vehicles


def main():
    args = parse_args()
    client = carla.Client(args.host, args.port)
    client.set_timeout(60.0)

    gantry = gantry_from(args.gantry) if args.gantry else None

    cur = client.get_world().get_map().name.split("/")[-1]
    if cur != args.map:
        print(f"loading {args.map} ...")
        client.load_world(args.map, True, carla.MapLayer.All)
        time.sleep(2.0)
    world = client.get_world()
    print(f"map: {world.get_map().name}")

    apply_drop(world, args.drop)

    if args.keep_radius > 0:
        if gantry is None:
            sys.exit("--keep-radius needs --gantry as the centre")
        print(f"selective cull, keep < {args.keep_radius:.0f} m of gantry:")
        cull_beyond(world, gantry.location, args.keep_radius, args.cull)

    spectator = world.get_spectator()
    if gantry is not None:
        spectator.set_transform(gantry)
        print(f"spectator -> {gantry.location}")
    else:
        sp = world.get_map().get_spawn_points()
        if sp:
            t = sp[0]
            t.location.z += 8.0
            t.rotation.pitch = -35.0
            spectator.set_transform(t)

    vehicles = []
    if args.traffic > 0:
        centre = gantry.location if gantry else None
        vehicles = spawn_traffic(client, world, args.traffic, centre, args.radius)

    if not (args.keep_alive or vehicles):
        print("done. (layer/cull state persists on the server)")
        return

    print("holding. Ctrl+C to exit"
          + (" and remove spawned traffic" if vehicles else "") + ".")
    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    finally:
        if vehicles:
            client.apply_batch([carla.command.DestroyActor(v) for v in vehicles])
            print(f"\nremoved {len(vehicles)} vehicles")


if __name__ == "__main__":
    main()
