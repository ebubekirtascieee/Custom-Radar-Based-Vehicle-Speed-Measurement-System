#!/usr/bin/env python3
"""
camera_speed.py -- estimate vehicle speeds from the CARLA gantry camera feed.

Pipeline:
  /dev/video2 (raw BGR, written by test_radar.py)
    -> pretrained YOLO detection + ByteTrack tracking (ultralytics)
    -> back-project each vehicle's ground-contact pixel onto the road plane
       using the known gantry camera calibration (pinhole + CARLA extrinsics)
    -> differentiate world position over a short time window -> speed
    -> flag anything over the limit

This is a monocular estimate: it assumes the bottom-centre of each detection
box sits on a flat road at z = --road-z, and that CARLA runs at ~real time
(non-synchronous default) so wall-clock dt matches simulation dt.

Requires: ultralytics, opencv-python, numpy   (torch pulled in by ultralytics)
"""
import argparse
import os
import signal
import stat
import sys
import threading
import time
from collections import defaultdict, deque

import numpy as np

# ---------------------------------------------------------------- calibration --
# Defaults = the gantry pose used in test_radar.py.
DEFAULTS = dict(
    x=2.007405, y=135.373657, z=7.848005,
    pitch=-34.503220, yaw=179.944504, roll=0.0,
    width=1280, height=720, fov=90.0,
)

# COCO class ids that count as vehicles: car, motorcycle, bus, truck.
VEHICLE_CLASSES = [2, 3, 5, 7]


def rotation_matrix(pitch, yaw, roll):
    """CARLA/UE4 local->world rotation matrix.

    Local axes follow CARLA's convention: x forward, y right, z up.
    Angles are given in degrees (as CARLA reports them).
    """
    p, y, r = np.radians([pitch, yaw, roll])
    cp, sp = np.cos(p), np.sin(p)
    cy, sy = np.cos(y), np.sin(y)
    cr, sr = np.cos(r), np.sin(r)
    return np.array([
        [cp * cy, cy * sp * sr - sy * cr, -cy * sp * cr - sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, -sy * sp * cr + cy * sr],
        [sp,      -cp * sr,                cp * cr],
    ])


class GroundProjector:
    """Maps an image pixel to a point on the world road plane (z = road_z)."""

    def __init__(self, cfg):
        fov_rad = np.radians(cfg["fov"])
        self.f = cfg["width"] / (2.0 * np.tan(fov_rad / 2.0))
        self.cx = cfg["width"] / 2.0
        self.cy = cfg["height"] / 2.0
        self.R = rotation_matrix(cfg["pitch"], cfg["yaw"], cfg["roll"])
        self.cam = np.array([cfg["x"], cfg["y"], cfg["z"]], dtype=float)
        self.road_z = cfg["road_z"]

    def to_ground(self, u, v):
        """Return world (x, y) in metres for pixel (u, v), or None if the ray
        does not hit the road plane in front of the camera."""
        # Pixel -> ray in "standard" camera frame (x right, y down, z forward).
        sx = (u - self.cx) / self.f
        sy = (v - self.cy) / self.f
        # Standard frame -> CARLA local frame (x forward, y right, z up).
        d_local = np.array([1.0, sx, -sy])
        d_world = self.R @ d_local
        if abs(d_world[2]) < 1e-9:
            return None
        t = (self.road_z - self.cam[2]) / d_world[2]
        if t <= 0:
            return None
        hit = self.cam + t * d_world
        return hit[:2]


class SpeedEstimator:
    """Per-track ring buffer of (t, x, y); speed via least-squares velocity."""

    def __init__(self, window_s=1.2, min_points=5, min_span_s=0.4,
                 drop_after_s=1.5, ema=0.4):
        self.window_s = window_s
        self.min_points = min_points
        self.min_span_s = min_span_s
        self.drop_after_s = drop_after_s
        self.ema = ema
        self.hist = defaultdict(deque)
        self.last_seen = {}
        self.smoothed = {}

    def update(self, tid, t, x, y):
        h = self.hist[tid]
        h.append((t, x, y))
        while h and t - h[0][0] > self.window_s:
            h.popleft()
        self.last_seen[tid] = t

    def speed_ms(self, tid):
        h = self.hist[tid]
        if len(h) < self.min_points:
            return None
        ts = np.array([p[0] for p in h])
        ts -= ts[0]
        if ts[-1] < self.min_span_s:
            return None
        xs = np.array([p[1] for p in h])
        ys = np.array([p[2] for p in h])
        vx = np.polyfit(ts, xs, 1)[0]
        vy = np.polyfit(ts, ys, 1)[0]
        raw = float(np.hypot(vx, vy))
        prev = self.smoothed.get(tid)
        val = raw if prev is None else (1 - self.ema) * prev + self.ema * raw
        self.smoothed[tid] = val
        return val

    def gc(self, now):
        stale = [k for k, v in self.last_seen.items()
                 if now - v > self.drop_after_s]
        for k in stale:
            self.hist.pop(k, None)
            self.last_seen.pop(k, None)
            self.smoothed.pop(k, None)


# ------------------------------------------------------------------- sources ---
class RawReader:
    """Reads fixed-size raw BGR frames straight from the device byte stream --
    matches how test_radar.py writes and how the ffplay command reads."""

    def __init__(self, path, w, h):
        self.fh = open(path, "rb", buffering=0)
        self.w, self.h = w, h
        self.nbytes = w * h * 3
        self._buf = bytearray(self.nbytes)

    def read(self):
        mv = memoryview(self._buf)
        got = 0
        while got < self.nbytes:
            chunk = self.fh.readinto(mv[got:])
            if not chunk:  # EOF / writer gone
                return False, None
            got += chunk
        arr = np.frombuffer(self._buf, np.uint8).reshape(self.h, self.w, 3)
        return True, arr

    def release(self):
        self.fh.close()


class CapReader:
    def __init__(self, cap):
        self.cap = cap

    def read(self):
        return self.cap.read()

    def release(self):
        self.cap.release()


def open_source(src, w, h, cv2, force_raw=False):
    raw = force_raw or src.startswith("/dev/video")
    if not raw and os.path.exists(src):
        mode = os.stat(src).st_mode
        raw = stat.S_ISCHR(mode) or stat.S_ISFIFO(mode)
    if raw:
        try:
            return RawReader(src, w, h)
        except Exception as exc:  # noqa: BLE001
            print(f"raw open failed ({exc}); falling back to VideoCapture",
                  file=sys.stderr)
    cap = cv2.VideoCapture(src)
    if not cap.isOpened():
        sys.exit(f"cannot open source: {src}")
    return CapReader(cap)


class LatestFrame(threading.Thread):
    """Continuously drains the reader, keeping only the newest frame + its
    capture timestamp. Decouples speed measurement from inference throughput."""

    def __init__(self, reader):
        super().__init__(daemon=True)
        self.reader = reader
        self.lock = threading.Lock()
        self.frame = None
        self.ts = None
        self.running = True
        self.fail = 0

    def run(self):
        while self.running:
            ok, fr = self.reader.read()
            if not ok:
                self.fail += 1
                if self.fail > 300:
                    self.running = False
                time.sleep(0.01)
                continue
            self.fail = 0
            with self.lock:
                self.frame = np.ascontiguousarray(fr)
                self.ts = time.perf_counter()

    def get(self):
        with self.lock:
            return self.frame, self.ts

    def stop(self):
        self.running = False


# ---------------------------------------------------------------------- main ---
def parse_args():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--source", default="/dev/video2",
                    help="device / video file / camera index (default /dev/video2)")
    ap.add_argument("--model", default="yolo11s.pt",
                    help="ultralytics weights (auto-downloaded); e.g. yolo11n.pt")
    ap.add_argument("--road-z", type=float, default=0.0,
                    help="world z of the road surface in metres (default 0)")
    ap.add_argument("--limit", type=float, default=50.0,
                    help="speed limit in km/h for flagging (default 50)")
    ap.add_argument("--conf", type=float, default=0.3, help="detection confidence")
    ap.add_argument("--imgsz", type=int, default=960, help="inference size")
    ap.add_argument("--device", default="0", help="'0', 'cpu', ...")
    ap.add_argument("--raw", action="store_true",
                    help="force raw fixed-size BGR reads on --source")
    ap.add_argument("--view", action="store_true", help="show an OpenCV window")
    ap.add_argument("--save", default=None, help="write annotated mp4 to this path")
    ap.add_argument("--width", type=int, default=DEFAULTS["width"])
    ap.add_argument("--height", type=int, default=DEFAULTS["height"])
    ap.add_argument("--fov", type=float, default=DEFAULTS["fov"])
    ap.add_argument("--cam", default=None,
                    help="override extrinsics: x,y,z,pitch,yaw,roll")
    return ap.parse_args()


def main():
    args = parse_args()

    def _term(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, _term)

    import cv2
    from ultralytics import YOLO

    cfg = dict(DEFAULTS)
    cfg["road_z"] = args.road_z
    cfg["width"], cfg["height"], cfg["fov"] = args.width, args.height, args.fov
    if args.cam:
        v = [float(s) for s in args.cam.split(",")]
        if len(v) != 6:
            sys.exit("--cam needs 6 comma-separated numbers: x,y,z,pitch,yaw,roll")
        cfg["x"], cfg["y"], cfg["z"], cfg["pitch"], cfg["yaw"], cfg["roll"] = v

    proj = GroundProjector(cfg)
    est = SpeedEstimator()
    device = int(args.device) if str(args.device).isdigit() else args.device

    reader = open_source(args.source, args.width, args.height, cv2,
                         force_raw=args.raw)
    grab = LatestFrame(reader)
    grab.start()

    print(f"loading {args.model} ...")
    model = YOLO(args.model)

    writer = None
    last_ts = None
    last_report = 0.0
    got_any = False
    print("running -- Ctrl+C to stop")
    try:
        while True:
            if not grab.running and grab.frame is None:
                if not got_any:
                    sys.exit("source produced no frames (is test_radar.py "
                             "streaming, and is the resolution correct?)")
                print("source stopped")
                break
            frame, ts = grab.get()
            if frame is None or ts == last_ts:
                time.sleep(0.003)
                continue
            last_ts = ts
            got_any = True

            res = model.track(frame, persist=True, classes=VEHICLE_CLASSES,
                              conf=args.conf, imgsz=args.imgsz, device=device,
                              tracker="bytetrack.yaml", verbose=False)[0]

            rows = []
            if res.boxes is not None and res.boxes.id is not None:
                xyxy = res.boxes.xyxy.cpu().numpy()
                ids = res.boxes.id.cpu().numpy().astype(int)
                for (x1, y1, x2, y2), tid in zip(xyxy, ids):
                    anchor_u = 0.5 * (x1 + x2)
                    anchor_v = y2  # bottom of box ~ tyre contact
                    g = proj.to_ground(anchor_u, anchor_v)
                    if g is None:
                        continue
                    if np.hypot(*(g - proj.cam[:2])) > 250.0:
                        continue
                    est.update(tid, ts, g[0], g[1])
                    rows.append((tid, (x1, y1, x2, y2), g, est.speed_ms(tid)))
            est.gc(ts)

            want_vis = args.view or args.save
            if want_vis:
                vis = frame.copy()
                for tid, (x1, y1, x2, y2), _g, sp in rows:
                    kmh = sp * 3.6 if sp is not None else None
                    over = kmh is not None and kmh > args.limit
                    color = (0, 0, 255) if over else (0, 200, 0)
                    cv2.rectangle(vis, (int(x1), int(y1)), (int(x2), int(y2)),
                                  color, 2)
                    label = f"#{tid} " + (
                        f"{kmh:.1f} km/h" if kmh is not None else "measuring")
                    cv2.putText(vis, label, (int(x1), int(y1) - 6),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
                cv2.putText(vis, time.strftime("%H:%M:%S"), (10, 24),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
                if args.save:
                    if writer is None:
                        fourcc = cv2.VideoWriter_fourcc(*"mp4v")
                        writer = cv2.VideoWriter(args.save, fourcc, 20.0,
                                                 (vis.shape[1], vis.shape[0]))
                    writer.write(vis)
                if args.view:
                    cv2.imshow("camera_speed", vis)
                    if cv2.waitKey(1) & 0xFF == 27:
                        break

            if ts - last_report > 1.0:
                last_report = ts
                measured = sorted(
                    ((tid, sp * 3.6) for tid, _, _, sp in rows if sp is not None),
                    key=lambda a: -a[1])
                stamp = time.strftime("%H:%M:%S")
                if measured:
                    txt = "  ".join(
                        f"#{t}:{k:5.1f}{'  OVER' if k > args.limit else ''}"
                        for t, k in measured)
                    print(f"[{stamp}] {len(rows):2d} veh | {txt}")
                else:
                    print(f"[{stamp}] {len(rows):2d} veh | measuring...")
    except KeyboardInterrupt:
        pass
    finally:
        grab.stop()
        reader.release()
        if writer is not None:
            writer.release()
        if args.view:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
