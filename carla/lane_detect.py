#!/usr/bin/env python3
"""Find the lanes in the fixed gantry camera view with plain OpenCV (no map, no learning).

The camera never moves, so the lanes are found once and saved (lanes.json); camera_speed.py then
only has to look up which lane each tracked car is in.

  1. empty road: per-pixel median of frames sampled from one or more clips (cars vanish)
  2. bird's-eye view: warp the road plane to a metric top view with the known camera calibration,
     so lane lines become straight, parallel and (nearly) vertical
  3. paint mask: white (bright, unsaturated) and yellow paint, kept only if narrower than ~0.6 m
     (top-hat filter), which drops the bright sidewalk and kerb and ignores dark crack sealant
  4. contours of the mask -> keep elongated ones running along the road -> group by lateral
     offset into lines -> one straight-line fit per group (dashed / solid, white / yellow)
  5. lanes = gaps of 2.5-4.5 m between neighbouring lines; driving direction from the yellow
     centre line (right-hand traffic: right of it = moving away from the camera)

    python lane_detect.py clip5.mp4 clip6.mp4          # -> lanes.json + lane_detect_debug.jpg
    python lane_detect.py camera_speed_frame.jpg       # a single frame also works if roads are clear
"""
import argparse
import json
import math
from pathlib import Path

import cv2
import numpy as np

from camera_speed import DEFAULTS, GroundProjector

LAT = 12.0              # m either side of the camera's ground track
FWD = (5.0, 40.0)       # m ahead of the camera foot point
RES = 0.05              # m per bird's-eye pixel


class RoadFrame:
    """World road plane <-> (forward, lateral) metres in the camera-heading frame <-> image pixels."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.proj = GroundProjector(cfg)
        yaw = math.radians(cfg["yaw"])
        self.fwd = np.array([math.cos(yaw), math.sin(yaw)])
        self.right = np.array([-math.sin(yaw), math.cos(yaw)])       # CARLA: y is to the right
        self.origin = self.proj.cam[:2]

    def to_fl(self, xy):
        d = np.asarray(xy) - self.origin
        return float(d @ self.fwd), float(d @ self.right)

    def from_fl(self, f, l):
        return self.origin + f * self.fwd + l * self.right

    def to_pixel(self, xy):
        """World road point -> image (u, v) (inverse of GroundProjector.to_ground)."""
        p = np.array([xy[0], xy[1], self.cfg["road_z"]]) - self.proj.cam
        x, y, z = self.proj.R.T @ p                                   # CARLA local: x fwd, y right, z up
        if x <= 0.1:
            return None
        return self.proj.cx + self.proj.f * y / x, self.proj.cy - self.proj.f * z / x

    def birdseye_maps(self):
        """cv2.remap maps: bird's-eye row r = forward (far at top), column c = lateral (left to right)."""
        rows = int((FWD[1] - FWD[0]) / RES)
        cols = int(2 * LAT / RES)
        f = FWD[1] - (np.arange(rows) + 0.5) * RES
        l = -LAT + (np.arange(cols) + 0.5) * RES
        F, L = np.meshgrid(f, l, indexing="ij")
        X = self.origin[0] + F * self.fwd[0] + L * self.right[0]
        Y = self.origin[1] + F * self.fwd[1] + L * self.right[1]
        P = np.stack([X - self.proj.cam[0], Y - self.proj.cam[1],
                      np.full_like(X, self.cfg["road_z"] - self.proj.cam[2])], -1)
        loc = P @ self.proj.R                                         # = R.T @ p for every pixel
        u = self.proj.cx + self.proj.f * loc[..., 1] / loc[..., 0]
        v = self.proj.cy - self.proj.f * loc[..., 2] / loc[..., 0]
        return u.astype(np.float32), v.astype(np.float32)


def median_background(paths, n=40):
    frames = []
    for p in paths:
        if Path(p).suffix.lower() in (".jpg", ".jpeg", ".png"):
            frames.append(cv2.imread(p))
            continue
        cap = cv2.VideoCapture(p)
        total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
        for i in np.linspace(0, total - 1, min(n, total)).astype(int):
            cap.set(cv2.CAP_PROP_POS_FRAMES, i)
            ok, fr = cap.read()
            if ok:
                frames.append(fr)
    return np.median(np.stack(frames), axis=0).astype(np.uint8), len(frames)


def paint_mask(bev):
    """White + yellow road paint narrower than ~0.6 m."""
    hsv = cv2.cvtColor(bev, cv2.COLOR_BGR2HSV)
    gray = cv2.cvtColor(bev, cv2.COLOR_BGR2GRAY)
    k = cv2.getStructuringElement(cv2.MORPH_RECT, (int(0.6 / RES) | 1, 1))   # horizontal: lines are vertical
    tophat = cv2.morphologyEx(gray, cv2.MORPH_TOPHAT, k)
    white = (tophat > 25) & (hsv[..., 1] < 60)
    sat_top = cv2.morphologyEx(hsv[..., 1], cv2.MORPH_TOPHAT, k)
    yellow = (hsv[..., 0] >= 15) & (hsv[..., 0] <= 40) & (sat_top > 50) & (hsv[..., 2] > 90)
    clean = lambda m: cv2.morphologyEx(m.astype(np.uint8) * 255, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    return clean(white), clean(yellow)


def find_lines(white, yellow, min_len=0.8, max_angle=12.0, gap=0.5):
    """Contours -> elongated along-road segments -> grouped lane lines (lateral = a + b * forward)."""
    segs = []
    for colour, mask in (("white", white), ("yellow", yellow)):
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        for c in cnts:
            (cx, cy), (w, h), ang = cv2.minAreaRect(c)
            length, width = max(w, h) * RES, min(w, h) * RES
            if length < min_len or width > 0.45 or length < 3 * width:
                continue
            pts = c.reshape(-1, 2).astype(np.float32)
            vx, vy, x0, y0 = cv2.fitLine(pts, cv2.DIST_L2, 0, 0.01, 0.01).ravel()
            if math.degrees(math.atan2(abs(vx), abs(vy))) > max_angle:     # must run along the road
                continue
            f = FWD[1] - (pts[:, 1] + 0.5) * RES
            l = -LAT + (pts[:, 0] + 0.5) * RES
            segs.append(dict(colour=colour, f=f, l=l, length=length, l_mid=float(np.median(l))))
    segs.sort(key=lambda s: s["l_mid"])
    groups = []
    for s in segs:
        if groups and s["l_mid"] - groups[-1][-1]["l_mid"] < gap:
            groups[-1].append(s)
        else:
            groups.append([s])
    lines = []
    for g in groups:
        f = np.concatenate([s["f"] for s in g])
        l = np.concatenate([s["l"] for s in g])
        b, a = np.polyfit(f, l, 1)                                     # lateral = a + b * forward
        painted = sum(s["length"] for s in g)
        span = float(f.max() - f.min())
        if painted < 3.0:                                             # a lone mark is not a lane line
            continue
        yel = sum(s["length"] for s in g if s["colour"] == "yellow")
        lines.append(dict(a=float(a), b=float(b), colour="yellow" if yel > painted / 2 else "white",
                          style="solid" if painted > 0.75 * span and len(g) <= 3 else "dashed",
                          f_min=float(f.min()), f_max=float(f.max()), segments=len(g),
                          painted_m=round(painted, 1)))
    return lines


def make_lanes(lines, f_ref=20.0):
    lat = lambda ln: ln["a"] + ln["b"] * f_ref
    centre = next((lat(ln) for ln in lines if ln["colour"] == "yellow"), None)
    lanes = []
    for i in range(len(lines) - 1):
        w = lat(lines[i + 1]) - lat(lines[i])
        if not 2.5 <= w <= 4.5:
            continue
        mid = (lat(lines[i]) + lat(lines[i + 1])) / 2
        direction = None if centre is None else ("away" if mid > centre else "toward")
        lanes.append(dict(left=i, right=i + 1, width_m=round(w, 2), direction=direction))
    # names: A = approaching the gantry (front plates), R = receding (rear plates); 1 = next to the centre
    for d, pre in (("toward", "A"), ("away", "R")):
        side = [ln for ln in lanes if ln["direction"] == d]
        side.sort(key=lambda ln: abs((lat(lines[ln["left"]]) + lat(lines[ln["right"]])) / 2 - (centre or 0)))
        for k, ln in enumerate(side, 1):
            ln["name"] = f"{pre}{k}"
    for k, ln in enumerate(lanes, 1):
        ln.setdefault("name", f"L{k}")
    return lanes


class LaneMap:
    """Runtime lookup used by camera_speed.py: world (x, y) on the road -> lane name or None."""

    def __init__(self, path):
        d = json.loads(Path(path).read_text())
        self.cfg, self.lines, self.lanes = d["camera"], d["lines"], d["lanes"]
        self.frame = RoadFrame(self.cfg)

    def lane_of(self, xy):
        f, l = self.frame.to_fl(xy)
        for ln in self.lanes:
            a, b = self.lines[ln["left"]], self.lines[ln["right"]]
            if a["a"] + a["b"] * f <= l < b["a"] + b["b"] * f:
                return ln["name"]
        return None

    def draw(self, img, alpha=0.35):
        """Lane lines and names on a camera frame."""
        over = img.copy()
        for ln in self.lines:
            pts = []
            for f in np.linspace(max(FWD[0], 3.0), FWD[1] + 20, 30):
                p = self.frame.to_pixel(self.frame.from_fl(f, ln["a"] + ln["b"] * f))
                if p is not None:
                    pts.append((int(p[0]), int(p[1])))
            col = (0, 200, 255) if ln["colour"] == "yellow" else (255, 255, 255)
            cv2.polylines(over, [np.array(pts)], False, col, 3, cv2.LINE_AA)
        for ln in self.lanes:
            f = 12.0
            l = sum(self.lines[ln[k]]["a"] + self.lines[ln[k]]["b"] * f for k in ("left", "right")) / 2
            p = self.frame.to_pixel(self.frame.from_fl(f, l))
            if p is not None:
                arrow = "v" if ln["direction"] == "toward" else "^" if ln["direction"] == "away" else ""
                cv2.putText(over, f"{ln['name']} {arrow}", (int(p[0]) - 30, int(p[1])), cv2.FONT_HERSHEY_SIMPLEX,
                            0.9, (255, 255, 0), 2, cv2.LINE_AA)
        return cv2.addWeighted(over, alpha + 0.4, img, 0.6 - alpha, 0)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("inputs", nargs="+", help="clips and/or frames from the gantry camera")
    ap.add_argument("--out", default="lanes.json")
    ap.add_argument("--debug", default="lane_detect_debug.jpg")
    ap.add_argument("--road-z", type=float, default=0.0)
    ap.add_argument("--cam", default=None, help="x,y,z,pitch,yaw,roll (default: CARLA gantry)")
    args = ap.parse_args()

    cfg = dict(DEFAULTS, road_z=args.road_z)
    if args.cam:
        cfg.update(zip(("x", "y", "z", "pitch", "yaw", "roll"), map(float, args.cam.split(","))))
    bg, n = median_background(args.inputs)
    cfg["width"], cfg["height"] = bg.shape[1], bg.shape[0]
    rf = RoadFrame(cfg)
    mu, mv = rf.birdseye_maps()
    bev = cv2.remap(bg, mu, mv, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)
    white, yellow = paint_mask(bev)
    lines = find_lines(white, yellow)
    lanes = make_lanes(lines)

    Path(args.out).write_text(json.dumps(dict(camera=cfg, lines=lines, lanes=lanes), indent=1))
    print(f"background from {n} frames; {len(lines)} lines, {len(lanes)} lanes -> {args.out}")
    for i, ln in enumerate(lines):
        print(f"  line {i}: {ln['colour']:6s} {ln['style']:6s} lateral {ln['a'] + ln['b'] * 20:+6.2f} m at 20 m "
              f"({ln['segments']} pieces, {ln['painted_m']} m painted)")
    for ln in lanes:
        print(f"  lane {ln['name']}: between lines {ln['left']} and {ln['right']}, {ln['width_m']} m, "
              f"traffic {ln['direction']}")

    # debug sheet: camera view with lanes | bird's-eye | paint mask with fitted lines
    lm = LaneMap(args.out)
    cam = lm.draw(bg)
    mask_vis = cv2.max(cv2.cvtColor(white, cv2.COLOR_GRAY2BGR), cv2.merge([np.zeros_like(yellow), yellow, yellow]))
    for ln in lines:
        p1 = (int((ln["a"] + ln["b"] * FWD[1] + LAT) / RES), 0)
        p2 = (int((ln["a"] + ln["b"] * FWD[0] + LAT) / RES), mask_vis.shape[0] - 1)
        cv2.line(mask_vis, p1, p2, (0, 0, 255), 2)
    h = cam.shape[0]
    side = [cv2.resize(x, (int(x.shape[1] * h / x.shape[0]), h)) for x in (bev, mask_vis)]
    cv2.imwrite(args.debug, np.hstack([cam] + side))
    print(f"debug image -> {args.debug}")


if __name__ == "__main__":
    main()
