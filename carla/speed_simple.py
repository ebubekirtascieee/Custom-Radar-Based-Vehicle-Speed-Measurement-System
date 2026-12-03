#!/usr/bin/env python3
"""
speed_simple.py -- minimal, single-pass vehicle speed estimate from the
CARLA gantry feed. Started as a deliberately dumb baseline (flat
pixels-per-metre constant, the classic tutorial approach at
github.com/noorkhokhar99/vehicle-speed-detection-using-opencv-python) and
has now had the one part that was KNOWN WRONG replaced: speed is computed
by back-projecting each vehicle's ground-contact pixel onto the world road
plane (using the gantry's actual pinhole intrinsics + CARLA extrinsics) and
fitting a velocity over a short window of world positions, instead of a
flat pixels-per-metre constant on a single-frame pixel delta. That constant
only holds at one fixed distance/angle from the camera; our gantry looks
down across a wide range of distances, so it was never going to be right.

Still deliberately simple otherwise, unlike camera_speed.py:
  - detector:  YOLO (a Haar cascade won't reliably see CARLA's cars)
  - tracker:   nearest-centroid matching between consecutive frames, no
               ByteTrack / no threaded frame grabber -- one blocking read,
               one YOLO call, one match step, per loop iteration.
"""
import time

import cv2
import numpy as np
from ultralytics import YOLO

SOURCE = "/dev/video2"           # raw BGR device written by test_radar.py
WIDTH, HEIGHT = 1280, 720
FRAME_BYTES = WIDTH * HEIGHT * 3

# Gantry pose -- must match test_radar.py's camera transform.
CAM = dict(x=2.007405, y=135.373657, z=7.848005,
           pitch=-34.503220, yaw=179.944504, roll=0.0, fov=90.0)
ROAD_Z = 0.0                     # world z of the road surface, metres

VEHICLE_CLASSES = [2, 3, 5, 7]   # COCO: car, motorcycle, bus, truck
MAX_MATCH_DIST = 80              # px, nearest-centroid gate between frames
SPEED_WINDOW_S = 1.0             # world-position history used for velocity
MIN_POINTS = 4                   # least-squares fit needs at least this many

model = YOLO("yolo11n.pt")


def rotation_matrix(pitch, yaw, roll):
    """CARLA/UE4 local (x fwd, y right, z up) -> world rotation, degrees in."""
    p, y, r = np.radians([pitch, yaw, roll])
    cp, sp, cy, sy, cr, sr = np.cos(p), np.sin(p), np.cos(y), np.sin(y), np.cos(r), np.sin(r)
    return np.array([
        [cp * cy, cy * sp * sr - sy * cr, -cy * sp * cr - sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, -sy * sp * cr + cy * sr],
        [sp,      -cp * sr,                cp * cr],
    ])


F = WIDTH / (2.0 * np.tan(np.radians(CAM["fov"]) / 2.0))
CX, CY = WIDTH / 2.0, HEIGHT / 2.0
R = rotation_matrix(CAM["pitch"], CAM["yaw"], CAM["roll"])
CAM_POS = np.array([CAM["x"], CAM["y"], CAM["z"]])


def pixel_to_ground(u, v):
    """Back-project image pixel (u, v) onto the world road plane z=ROAD_Z."""
    sx, sy = (u - CX) / F, (v - CY) / F           # standard cam ray (right,down,fwd)
    d_local = np.array([1.0, sx, -sy])            # -> CARLA local (fwd,right,up)
    d_world = R @ d_local
    if abs(d_world[2]) < 1e-9:
        return None
    t = (ROAD_Z - CAM_POS[2]) / d_world[2]
    if t <= 0:
        return None
    return (CAM_POS + t * d_world)[:2]


def read_raw_frame(fh):
    """Block for one fixed-size raw BGR frame (mirrors the tutorial's
    blocking video.read(), just off a device instead of a file)."""
    buf = bytearray(FRAME_BYTES)
    mv = memoryview(buf)
    got = 0
    while got < FRAME_BYTES:
        chunk = fh.readinto(mv[got:])
        if not chunk:
            return None
        got += chunk
    return np.frombuffer(buf, np.uint8).reshape(HEIGHT, WIDTH, 3)


def fit_speed_kmh(history):
    """Least-squares velocity over a track's (t, world_x, world_y) history."""
    if len(history) < MIN_POINTS:
        return None
    ts = np.array([p[0] for p in history])
    ts = ts - ts[0]
    if ts[-1] < 0.3:
        return None
    xs = np.array([p[1] for p in history])
    ys = np.array([p[2] for p in history])
    vx = np.polyfit(ts, xs, 1)[0]
    vy = np.polyfit(ts, ys, 1)[0]
    return float(np.hypot(vx, vy)) * 3.6


TRACK_GRACE_S = 0.5   # keep a track alive this long across missed detections


def main():
    fh = open(SOURCE, "rb", buffering=0)
    tracks = {}       # id -> (px, py, last_seen_t)  persists across misses
    history = {}      # id -> list of (t, world_x, world_y), for the speed fit
    next_id = 0

    print("running -- press ESC in the window to stop")
    while True:
        frame = read_raw_frame(fh)
        if frame is None:
            print("no more frames")
            break
        now = time.time()

        result = model(frame, classes=VEHICLE_CLASSES, conf=0.3, verbose=False)[0]
        boxes = result.boxes.xyxy.cpu().numpy() if result.boxes is not None else []

        # tracks persists across frames (not rebuilt from scratch each time)
        # so a track survives a few consecutive missed detections instead of
        # being wiped and restarted -- YOLO occasionally drops a frame on a
        # small/distant/motion-blurred box, and restarting the history on
        # every such miss was throwing away the speed fit's window right
        # when it mattered (measured: this was the dominant error source in
        # test_from_video.py runs, more than the window-lag itself).
        claimed = set()
        for x1, y1, x2, y2 in boxes:
            # anchor = bottom-centre of the box: where the vehicle meets the
            # road, and the point pixel_to_ground()'s flat-road assumption
            # actually applies to (the box centroid is mid-air on the vehicle).
            ax, ay = (x1 + x2) / 2, y2

            best_id, best_dist = None, MAX_MATCH_DIST
            for tid, (px, py, _pt) in tracks.items():
                if tid in claimed:
                    continue
                dist = np.hypot(ax - px, ay - py)
                if dist < best_dist:
                    best_id, best_dist = tid, dist
            if best_id is None:
                best_id = next_id
                next_id += 1
            claimed.add(best_id)

            tracks[best_id] = (ax, ay, now)

            speed = None
            ground = pixel_to_ground(ax, ay)
            if ground is not None:
                h = history.setdefault(best_id, [])
                h.append((now, ground[0], ground[1]))
                while h and now - h[0][0] > SPEED_WINDOW_S:
                    h.pop(0)
                speed = fit_speed_kmh(h)

            color = (0, 255, 255)
            cv2.rectangle(frame, (int(x1), int(y1)), (int(x2), int(y2)), color, 2)
            label = f"#{best_id} {speed:.0f} km/h" if speed is not None else f"#{best_id}"
            cv2.putText(frame, label, (int(x1), int(y1) - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)

        stale = [tid for tid, (_, _, t) in tracks.items() if now - t > TRACK_GRACE_S]
        for tid in stale:
            tracks.pop(tid, None)
            history.pop(tid, None)

        cv2.imshow("speed_simple", frame)
        if cv2.waitKey(1) & 0xFF == 27:
            break

    fh.close()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
