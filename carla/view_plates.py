#!/usr/bin/env python3
"""Look at the licence plates in the CARLA window: spawns some traffic on autopilot and moves the
spectator (the CARLA window's camera) behind one car at plate height, following it.
Ctrl+C removes everything it spawned.

    python view_plates.py                 # follow a Lincoln, 15 other cars around
    python view_plates.py --bp vehicle.audi.a2 --dist 6 --cars 30
    python view_plates.py --next 10       # switch to another car every 10 s
"""
import argparse
import math
import random
import time

import carla


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--bp", default="vehicle.lincoln.mkz_2020", help="car to follow")
    ap.add_argument("--cars", type=int, default=15, help="extra traffic")
    ap.add_argument("--dist", type=float, default=5.0, help="metres behind the car")
    ap.add_argument("--height", type=float, default=1.0, help="camera height above the car origin")
    ap.add_argument("--next", type=float, default=0, help="switch followed car every N s (0 = never)")
    args = ap.parse_args()

    client = carla.Client(args.host, 2000)
    client.set_timeout(20)
    world = client.get_world()
    tm = client.get_trafficmanager()
    lib = world.get_blueprint_library()
    spawns = world.get_map().get_spawn_points()
    random.shuffle(spawns)

    four_wheel = [b for b in lib.filter("vehicle.*") if int(b.get_attribute("number_of_wheels")) == 4]
    actors = []
    hero = world.try_spawn_actor(lib.find(args.bp), spawns[0])
    if hero:
        actors.append(hero)
    for sp in spawns[1:1 + args.cars]:
        a = world.try_spawn_actor(random.choice(four_wheel), sp)
        if a:
            actors.append(a)
    for a in actors:
        a.set_autopilot(True, tm.get_port())
    print(f"spawned {len(actors)} cars; following {actors[0].type_id}. Ctrl+C to stop.")

    spectator = world.get_spectator()
    idx, t_switch = 0, time.time()
    try:
        while True:
            world.wait_for_tick()
            if args.next and time.time() - t_switch > args.next:
                idx, t_switch = (idx + 1) % len(actors), time.time()
                print("following", actors[idx].type_id)
            tf = actors[idx].get_transform()
            yaw = math.radians(tf.rotation.yaw)
            loc = tf.location - carla.Location(math.cos(yaw), math.sin(yaw), 0) * args.dist
            loc.z += args.height
            spectator.set_transform(carla.Transform(loc, carla.Rotation(pitch=-6, yaw=tf.rotation.yaw)))
    except KeyboardInterrupt:
        pass
    finally:
        client.apply_batch([carla.command.DestroyActor(a) for a in actors])
        print("removed the spawned cars")


if __name__ == "__main__":
    main()
