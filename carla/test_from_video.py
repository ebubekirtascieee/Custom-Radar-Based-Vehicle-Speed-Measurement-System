#!/usr/bin/env python3
"""
test_from_video.py -- score speed_simple.py's estimator against ground
truth, offline, no CARLA needed. Consumes the <out>.mp4 / <out>.json pair
produced by record_test_clip.py.

Runs the exact same detection -> ground-plane back-projection -> windowed
velocity fit as speed_simple.py (duplicated here rather than imported, to
keep both scripts standalone and readable), against the recorded frames,
and reports estimated vs. ground-truth speed with error stats.

Usage:
    python3 test_from_video.py [--clip clip] [--save clip_annotated.mp4]
"""
import argparse
import json

import cv2
import numpy as np
from ultralytics import YOLO

WIDTH, HEIGHT = 1280, 720
CAM = dict(x=2.007405, y=135.373657, z=7.848005,
           pitch=-34.503220, yaw=179.944504, roll=0.0, fov=90.0)
ROAD_Z = 0.0
VEHICLE_CLASSES = [2, 3, 5, 7]
MAX_MATCH_DIST = 80
SPEED_WINDOW_S = 1.0
MIN_POINTS = 4
TRACK_GRACE_S = 0.5


def rotation_matrix(pitch, yaw, roll):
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
    sx, sy = (u - CX) / F, (v - CY) / F
    d_local = np.array([1.0, sx, -sy])
    d_world = R @ d_local
    if abs(d_world[2]) < 1e-9:
        return None
    t = (ROAD_Z - CAM_POS[2]) / d_world[2]
    if t <= 0:
        return None
    return (CAM_POS + t * d_world)[:2]


def fit_speed_kmh(history):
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


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--clip", default="clip", help="basename: reads <clip>.mp4/.json")
    ap.add_argument("--save", default=None, help="optional annotated output video")
    args = ap.parse_args()

    with open(f"{args.clip}.json") as f:
        truth = json.load(f)

    cap = cv2.VideoCapture(f"{args.clip}.mp4")
    fps = cap.get(cv2.CAP_PROP_FPS) or 20.0
    model = YOLO("yolo11n.pt")

    # video frames and truth[] entries were written in the same loop
    # iteration during recording, so they're paired 1:1 by index -- use
    # truth's own timestamps rather than reconstructing time from the
    # container's declared fps (which doesn't match the actual capture
    # rate: recording is bottlenecked by per-frame YOLO inference, not 20fps).

    tracks = {}
    history = {}
    next_id = 0
    writer = None
    rows = []   # (t, track_id, estimate_kmh, ground_truth_kmh)

    frame_idx = 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        if frame_idx >= len(truth):
            break
        t, gt_here = truth[frame_idx]
        frame_idx += 1

        res = model(frame, classes=VEHICLE_CLASSES, conf=0.3, verbose=False)[0]
        boxes = res.boxes.xyxy.cpu().numpy() if res.boxes is not None else []

        # tracks persists across frames -- see speed_simple.py's comment on
        # this same logic: a track surviving a brief missed-detection frame
        # (instead of being wiped and restarted) turned out to be the
        # dominant source of measured error, more than the window lag.
        claimed = set()
        for x1, y1, x2, y2 in boxes:
            ax, ay = (x1 + x2) / 2, y2
            best_id, best_dist = None, MAX_MATCH_DIST
            for tid, (px, py, _pt) in tracks.items():
                if tid in claimed:
                    continue
                d = np.hypot(ax - px, ay - py)
                if d < best_dist:
                    best_id, best_dist = tid, d
            if best_id is None:
                best_id = next_id
                next_id += 1
            claimed.add(best_id)
            tracks[best_id] = (ax, ay, t)

            est = None
            ground = pixel_to_ground(ax, ay)
            if ground is not None:
                h = history.setdefault(best_id, [])
                h.append((t, ground[0], ground[1]))
                while h and t - h[0][0] > SPEED_WINDOW_S:
                    h.pop(0)
                est = fit_speed_kmh(h)

            gt = gt_here
            if est is not None:
                rows.append((t, best_id, est, gt))

            color = (0, 255, 255)
            cv2.rectangle(frame, (int(x1), int(y1)), (int(x2), int(y2)), color, 2)
            label = f"#{best_id} est {est:.0f}" if est is not None else f"#{best_id}"
            if gt is not None:
                label += f" | gt {gt:.0f} km/h"
            cv2.putText(frame, label, (int(x1), int(y1) - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)

        stale = [tid for tid, (_, _, tt) in tracks.items() if t - tt > TRACK_GRACE_S]
        for tid in stale:
            tracks.pop(tid, None)
            history.pop(tid, None)

        if args.save:
            if writer is None:
                fourcc = cv2.VideoWriter_fourcc(*"mp4v")
                writer = cv2.VideoWriter(args.save, fourcc, fps, (WIDTH, HEIGHT))
            writer.write(frame)

    cap.release()
    if writer is not None:
        writer.release()

    if not rows:
        print("no speed estimates produced -- detector never locked on with enough history")
        return

    errs = [abs(e - g) for _, _, e, g in rows if g is not None]
    print(f"{len(rows)} estimate points across {len(set(r[1] for r in rows))} track id(s)")
    print(f"{'t':>6}  {'id':>3}  {'est km/h':>9}  {'truth km/h':>10}  {'abs err':>7}")
    for t, tid, est, gt in rows:
        err = abs(est - gt) if gt is not None else float("nan")
        print(f"{t:6.2f}  {tid:3d}  {est:9.1f}  {gt if gt is not None else float('nan'):10.1f}  {err:7.1f}")
    if errs:
        print(f"\nmean abs error: {np.mean(errs):.1f} km/h   "
              f"max abs error: {np.max(errs):.1f} km/h   "
              f"median: {np.median(errs):.1f} km/h")


if __name__ == "__main__":
    main()
