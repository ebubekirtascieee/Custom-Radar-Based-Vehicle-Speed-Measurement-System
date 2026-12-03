#!/usr/bin/env python3
"""Can CARLA 0.9.16 put a Turkish plate on a car at runtime? (texture streaming API, 0.9.13+)

Spawns one car in front of the spectator, lists the scene objects that belong to it, looks
for a separate license-plate part, and applies a generated Turkish plate texture to it.
Then saves a close-up camera image (plate_test.png) so we can see what happened.

    carla-server -quality-level=Low &          # needs ~3-4 GB of free GPU memory
    python test_plate_texture.py               # default car: vehicle.lincoln.mkz_2020
    python test_plate_texture.py --bp vehicle.tesla.model3 --text "34 ABC 123"
    python test_plate_texture.py --all-bps     # just list which blueprints expose a plate part
"""
import argparse
import queue
import time

import carla
import numpy as np
from PIL import Image, ImageDraw, ImageFont

FONT = "/usr/share/fonts/TTF/DejaVuSans-Bold.ttf"


def turkish_plate(text, w=520, h=112):
    """520 x 110 mm plate: blue TR strip on the left, black characters on white."""
    img = Image.new("RGB", (w, h), "white")
    d = ImageDraw.Draw(img)
    d.rectangle([0, 0, w - 1, h - 1], outline="black", width=4)
    d.rectangle([4, 4, 52, h - 5], fill=(0, 51, 153))
    d.text((28, h - 26), "TR", fill="white", anchor="mm", font=ImageFont.truetype(FONT, 26))
    size = 78
    while size > 20 and d.textlength(text, font=ImageFont.truetype(FONT, size)) > w - 52 - 30:
        size -= 2
    d.text((52 + (w - 52) / 2, h / 2), text, fill="black", anchor="mm", font=ImageFont.truetype(FONT, size))
    return img


def to_texture(img):
    a = np.asarray(img.convert("RGBA"))
    h, w = a.shape[:2]
    tex = carla.TextureColor(w, h)
    for y in range(h):
        for x in range(w):
            r, g, b, al = (int(v) for v in a[h - 1 - y, x])   # UE textures are bottom-up
            tex.set(x, y, carla.Color(r, g, b, al))
    return tex


def new_names(world, before):
    return sorted(set(world.get_names_of_all_objects()) - before)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--bp", default="vehicle.lincoln.mkz_2020")
    ap.add_argument("--text", default="34 ABC 123")
    ap.add_argument("--all-bps", action="store_true")
    ap.add_argument("--force", action="store_true", help="apply to the whole car object anyway (experiment)")
    args = ap.parse_args()

    client = carla.Client(args.host, 2000)
    client.set_timeout(20)
    world = client.get_world()
    lib = world.get_blueprint_library()
    spawn = world.get_map().get_spawn_points()[0]

    bps = [b.id for b in lib.filter("vehicle.*")] if args.all_bps else [args.bp]
    found = {}
    for bp_id in bps:
        before = set(world.get_names_of_all_objects())
        car = world.try_spawn_actor(lib.find(bp_id), spawn)
        if car is None:
            print(f"{bp_id}: could not spawn"); continue
        world.wait_for_tick()
        names = new_names(world, before)
        plates = [n for n in names if "plate" in n.lower() or "licen" in n.lower()]
        found[bp_id] = plates
        print(f"{bp_id}: {len(names)} new objects; plate-like: {plates or 'none'}")
        if not args.all_bps:
            for n in names:
                print("   ", n)
            break
        car.destroy()
    if args.all_bps:
        return

    target = (found.get(args.bp) or [None])[0]
    if target is None and args.force:
        target = names[0]
    tex = to_texture(turkish_plate(args.text))
    turkish_plate(args.text).save("plate_texture.png")
    if target:
        print(f"applying plate texture to {target}")
        world.apply_color_texture_to_object(target, carla.MaterialParameter.Diffuse, tex)
    else:
        print("no separate plate object; texture not applied (would repaint the whole car)")

    photo(world, lib, car, "plate_test.png" if target else "plate_test_original.png")
    car.destroy()


def photo(world, lib, car, path):
    """close-up of the rear bumper (after the car has dropped onto the road)"""
    time.sleep(2.0)
    tf = car.get_transform()
    back = tf.get_forward_vector() * -4.0
    cam_tf = carla.Transform(tf.location + back + carla.Location(z=0.7),
                             carla.Rotation(pitch=-5, yaw=tf.rotation.yaw))
    cbp = lib.find("sensor.camera.rgb")
    cbp.set_attribute("image_size_x", "1280"); cbp.set_attribute("image_size_y", "720")
    cbp.set_attribute("fov", "50")
    cam = world.spawn_actor(cbp, cam_tf)
    q = queue.Queue()
    cam.listen(q.put)
    time.sleep(1.5)
    img = None
    while not q.empty():
        img = q.get()
    if img is not None:
        img.save_to_disk(path)
        print("saved", path)
    cam.destroy()


if __name__ == "__main__":
    main()
