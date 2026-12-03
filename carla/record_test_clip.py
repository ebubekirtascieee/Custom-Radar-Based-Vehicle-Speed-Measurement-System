#!/usr/bin/env python3
"""
record_test_clip.py -- fully automated test-clip recorder.

Drives the test car kinematically (physics disabled, position set directly
each tick from a commanded speed ramp) rather than via CARLA's autopilot.
Three rounds of autopilot fighting -- Traffic Manager taking random turns at
junctions ("circling"), a bus's steering PID oscillating ("swivelling"),
opportunistic lane changes and traffic-light stops even with a forced route
("random brakes/lefts/rights"), then losing sync with its own routing graph
and stopping dead -- made clear the driving AI is the wrong tool for this:
we don't need realistic traffic behaviour, we need a car at a *known* speed
so we have real ground truth. Kinematic control makes every one of those
failure modes structurally impossible, and ground truth becomes the exact
commanded speed instead of something queried from noisy AI behaviour.

Clears all traffic, drives one car along the actual road the gantry looks
down (from a real waypoint upstream, walked forward, not just "near the
gantry"), watches via a camera sensor attached directly at the gantry pose
(bypassing /dev/video2 -- no tearing, and frames get exact sim timestamps),
and once YOLO first detects the car, records:

  <out>.mp4     raw frames of the pass (no annotations -- this is the
                input speed_simple's own YOLO+tracker will run on)
  <out>.json    per-frame [t, ground_truth_kmh] -- the exact commanded
                speed at that instant, for scoring against afterwards

Usage:
    python3 record_test_clip.py [--out clip] [--start-kmh 5]
        [--end-kmh 45] [--ramp-s 15]
"""
import argparse
import json
import sys
import time
from queue import Queue, Empty

import carla
import cv2
import numpy as np
from ultralytics import YOLO

WIDTH, HEIGHT, FOV = 1280, 720, 90.0
GANTRY = carla.Transform(
    carla.Location(x=2.007405, y=135.373657, z=7.848005),
    carla.Rotation(pitch=-34.503220, yaw=179.944504, roll=0.0))

VEHICLE_CLASSES = [2, 3, 5, 7]
GRACE_FRAMES = 20         # consecutive missed detections before stopping
MAX_RECORD_S = 20.0


def parse_args():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default="clip")
    ap.add_argument("--search-timeout", type=float, default=30.0,
                    help="seconds to wait for the car to enter frame")
    ap.add_argument("--map", default="Town10HD_Opt")
    ap.add_argument("--start-x", type=int, default=-90,
                    help="spawn point: metres upstream (more negative = farther)")
    ap.add_argument("--start-kmh", type=float, default=5.0)
    ap.add_argument("--end-kmh", type=float, default=45.0)
    ap.add_argument("--ramp-s", type=float, default=15.0,
                    help="seconds to ramp from --start-kmh to --end-kmh, "
                         "then hold at --end-kmh")
    ap.add_argument("--path-length", type=float, default=200.0)
    return ap.parse_args()


def build_path(start_wp, length_m, step_m=2.0):
    """Walk .next() along this lane -> (locations, yaws, cumulative arc length)."""
    locs = [start_wp.transform.location]
    yaws = [start_wp.transform.rotation.yaw]
    wp = start_wp
    for _ in range(int(length_m / step_m)):
        nxts = wp.next(step_m)
        if not nxts:
            break
        wp = nxts[0]
        locs.append(wp.transform.location)
        yaws.append(wp.transform.rotation.yaw)
    dist = [0.0]
    for i in range(1, len(locs)):
        dist.append(dist[-1] + locs[i].distance(locs[i - 1]))
    return locs, yaws, dist


def sample_path(locs, yaws, dist, s):
    """Location + yaw at arc-length distance s along the path (clamped)."""
    s = max(0.0, min(s, dist[-1]))
    for i in range(1, len(dist)):
        if dist[i] >= s:
            seg = dist[i] - dist[i - 1]
            f = 0.0 if seg == 0 else (s - dist[i - 1]) / seg
            a, b = locs[i - 1], locs[i]
            loc = carla.Location(x=a.x + f * (b.x - a.x), y=a.y + f * (b.y - a.y),
                                 z=a.z + f * (b.z - a.z))
            yaw = yaws[i - 1] + f * (yaws[i] - yaws[i - 1])
            return loc, yaw
    return locs[-1], yaws[-1]


def main():
    args = parse_args()
    client = carla.Client("localhost", 2000)
    client.set_timeout(20.0)
    world = client.get_world()
    if world.get_map().name.split("/")[-1] != args.map:
        world = client.load_world(args.map)
        time.sleep(2.0)

    print("clearing existing traffic...")
    for v in world.get_actors().filter("vehicle.*"):
        v.destroy()
    # ParkedVehicles are static map-layer decorations, not actors -- the
    # destroy loop above never touches them, and YOLO can't tell they're
    # not real, so they falsely trigger the "car detected" check instantly.
    world.unload_map_layer(carla.MapLayer.ParkedVehicles)
    time.sleep(0.5)

    bp_lib = world.get_blueprint_library()
    vehicle_bps = [b for b in bp_lib.filter("vehicle.*")
                   if b.has_attribute("base_type")
                   and b.get_attribute("base_type").as_str() == "car"]

    carla_map = world.get_map()
    start_wp = carla_map.get_waypoint(carla.Location(x=args.start_x, y=135.5, z=0.0),
                                      project_to_road=True,
                                      lane_type=carla.LaneType.Driving)
    if start_wp is None:
        sys.exit(f"no drivable waypoint near x={args.start_x} -- gantry pose or map changed")
    if start_wp.transform.get_forward_vector().x <= 0.5:
        sys.exit(f"lane at x={args.start_x} doesn't drive back toward the gantry; "
                 f"try a different --start-x")
    locs, yaws, dist = build_path(start_wp, args.path_length)
    print(f"path: {dist[-1]:.0f} m from x={args.start_x} toward the gantry")

    spawn_tf = carla.Transform(locs[0], carla.Rotation(yaw=yaws[0]))
    spawn_tf.location.z += 0.4
    vehicle = world.try_spawn_actor(vehicle_bps[0], spawn_tf)
    if vehicle is None:
        sys.exit("spawn point occupied -- rerun, or try a different --start-x")
    vehicle.set_simulate_physics(False)   # kinematic control: see module docstring

    cam_bp = bp_lib.find("sensor.camera.rgb")
    cam_bp.set_attribute("image_size_x", str(WIDTH))
    cam_bp.set_attribute("image_size_y", str(HEIGHT))
    cam_bp.set_attribute("fov", str(FOV))
    camera = world.spawn_actor(cam_bp, GANTRY)
    frame_q = Queue(maxsize=4)
    camera.listen(lambda img: (frame_q.full() and frame_q.get_nowait(),
                                frame_q.put(img)))

    print("loading yolo11n.pt for detection-trigger...")
    model = YOLO("yolo11n.pt")

    start_mps, end_mps = args.start_kmh / 3.6, args.end_kmh / 3.6
    accel = (end_mps - start_mps) / args.ramp_s if args.ramp_s > 0 else 0.0
    speed_mps = start_mps
    traveled = 0.0

    def drive(dt):
        nonlocal speed_mps, traveled
        if accel > 0:
            speed_mps = min(end_mps, speed_mps + accel * dt)
        elif accel < 0:
            speed_mps = max(end_mps, speed_mps + accel * dt)
        traveled += speed_mps * dt
        loc, yaw = sample_path(locs, yaws, dist, traveled)
        loc.z += 0.4
        vehicle.set_transform(carla.Transform(loc, carla.Rotation(yaw=yaw)))
        return speed_mps * 3.6

    writer = None
    truth_log = []

    try:
        print(f"driving {args.start_kmh:.0f} -> {args.end_kmh:.0f} km/h over "
              f"{args.ramp_s:.0f}s, waiting up to {args.search_timeout:.0f}s "
              f"for it to enter frame...")
        last_t = time.time()
        t0 = last_t
        found = False
        while time.time() - t0 < args.search_timeout:
            now = time.time()
            drive(now - last_t)
            last_t = now
            try:
                img = frame_q.get(timeout=0.5)
            except Empty:
                continue
            arr = np.frombuffer(img.raw_data, np.uint8).reshape(HEIGHT, WIDTH, 4)[:, :, :3]
            res = model(arr, classes=VEHICLE_CLASSES, conf=0.3, verbose=False)[0]
            if res.boxes is not None and len(res.boxes) > 0:
                found = True
                break
        if not found:
            sys.exit("car never entered frame within --search-timeout -- "
                     "check --start-x is upstream on the visible road")

        print("car detected -- recording...")
        fourcc = cv2.VideoWriter_fourcc(*"mp4v")
        writer = cv2.VideoWriter(f"{args.out}.mp4", fourcc, 20.0, (WIDTH, HEIGHT))
        record_start = time.time()
        misses = 0

        while True:
            now = time.time()
            gt_kmh = drive(now - last_t)
            last_t = now
            try:
                img = frame_q.get(timeout=0.5)
            except Empty:
                misses += GRACE_FRAMES
                if misses >= GRACE_FRAMES:
                    break
                continue
            arr = np.frombuffer(img.raw_data, np.uint8).reshape(HEIGHT, WIDTH, 4)[:, :, :3]

            res = model(arr, classes=VEHICLE_CLASSES, conf=0.3, verbose=False)[0]
            seen = res.boxes is not None and len(res.boxes) > 0
            misses = 0 if seen else misses + 1

            truth_log.append([now - record_start, gt_kmh])
            writer.write(arr)

            if misses >= GRACE_FRAMES or now - record_start > MAX_RECORD_S:
                break

        writer.release()
        writer = None
        with open(f"{args.out}.json", "w") as f:
            json.dump(truth_log, f)
        n = len(truth_log)
        dur = truth_log[-1][0] if truth_log else 0.0
        print(f"saved {args.out}.mp4 ({n} frames, {dur:.1f}s) "
              f"and {args.out}.json (ground truth)")

    finally:
        if writer is not None:
            writer.release()
        vehicle.destroy()
        camera.stop()
        camera.destroy()


if __name__ == "__main__":
    main()
