#!/usr/bin/env python3
"""Can FastALPR read the plates from where the radar sits? (CARLA gantry, Town10HD_Opt)

Places a car on the road in front of the gantry at a series of distances, facing the gantry
(front plate, approaching traffic) and facing away (rear plate, receding traffic). For every
position it grabs one frame from
  * the existing wide gantry camera (1280x720, 90 deg, pitch -34.5 deg; test_radar.py), and
  * a narrow ALPR camera at the same spot (default 1920x1080, 20 deg, aimed --aim m down the road),
runs FastALPR (YOLOv9 plate detector + fast-plate-ocr CCT global OCR) and checks the reading
against the Turkish plate format and against the plate installed with carla_plate_mod.py.

    python alpr_gantry_test.py                         # plate "34 OZU 401", 6..40 m
    python alpr_gantry_test.py --truth "06ABC1234" --alpr-fov 15 --aim 25
Writes alpr_gantry_results.csv and alpr_gantry_montage.jpg (plate crops per distance).
"""
import argparse
import csv
import math
import queue
import re

import carla
import cv2
import numpy as np
from fast_alpr import ALPR

GANTRY = carla.Transform(carla.Location(x=2.007405, y=135.373657, z=7.848005),
                         carla.Rotation(pitch=-34.503220, yaw=179.944504, roll=0.0))
PROV = ["CUDAExecutionProvider", "CPUExecutionProvider"]

# Turkish plate: province 01-81, 1-3 letters (no Q W X and no Turkish-specific letters), 2-4 digits
TR_RE = re.compile(r"^(0[1-9]|[1-7]\d|8[01])([A-PR-VYZ]{1,3})(\d{2,4})$")
TO_DIGIT = str.maketrans("OQDIlLZSBGT", "00011125867")
TO_LETTER = str.maketrans("0182564Q", "OIBZSGAO")


def turkish_normalise(raw):
    """Fix the usual OCR confusions using the plate structure: 2 digits, 1-3 letters, 2-4 digits.
    Tries every split into province/letters/number and keeps the valid one that needs the fewest
    character substitutions. Returns the plate string or None."""
    s = re.sub(r"[^A-Z0-9]", "", raw.upper())
    best = None
    for b in range(1, 4):
        prov, let, num = s[:2], s[2:2 + b], s[2 + b:]
        # Turkish rule: 1 letter -> 4 digits, 2 letters -> 3-4 digits, 3 letters -> 2-3 digits
        if not ((b == 1 and len(num) == 4) or (b == 2 and len(num) in (3, 4)) or (b == 3 and len(num) in (2, 3))):
            continue
        cand = prov.translate(TO_DIGIT) + let.translate(TO_LETTER) + num.translate(TO_DIGIT)
        if TR_RE.match(cand):
            changes = sum(x != y for x, y in zip(s, cand))
            if best is None or changes < best[0]:
                best = (changes, cand)
    return best[1] if best else None


def look_at(src, dst):
    v = dst - src
    return carla.Rotation(pitch=math.degrees(math.atan2(v.z, math.hypot(v.x, v.y))),
                          yaw=math.degrees(math.atan2(v.y, v.x)))


def project(cam_tf, w, h, fov, loc):
    """World point -> pixel (u, v) for a CARLA pinhole camera, or None if behind it."""
    m = np.array(cam_tf.get_inverse_matrix())
    x, y, z = (m @ np.array([loc.x, loc.y, loc.z, 1.0]))[:3]        # UE camera frame: x fwd, y right, z up
    if x <= 0.1:
        return None
    f = w / (2 * math.tan(math.radians(fov) / 2))
    return w / 2 + f * y / x, h / 2 - f * z / x


def lane_at(cmap, loc, toward_gantry, gantry_yaw):
    """Driving lane at loc whose traffic moves towards the gantry (front plates) or away (rear plates)."""
    wp = cmap.get_waypoint(loc, project_to_road=True)
    for _ in range(6):
        heading = (wp.transform.rotation.yaw - gantry_yaw + 180) % 360 - 180
        if (abs(heading) > 90) == toward_gantry:
            return wp
        nxt = wp.get_left_lane() if wp.get_left_lane() and wp.get_left_lane().lane_type == carla.LaneType.Driving else None
        if nxt is None:
            break
        wp = nxt
    return None


def make_camera(world, lib, tf, w, h, fov):
    bp = lib.find("sensor.camera.rgb")
    bp.set_attribute("image_size_x", str(w))
    bp.set_attribute("image_size_y", str(h))
    bp.set_attribute("fov", str(fov))
    cam = world.spawn_actor(bp, tf)
    q = queue.Queue()
    cam.listen(q.put)
    return cam, q


def grab(world, qs, settle=6):
    """Tick a few times so the car is rendered at its new place, return the last frame of each camera."""
    for _ in range(settle):
        frame = world.tick()
    out = []
    for q in qs:
        img = None
        while True:
            img = q.get(timeout=5)
            if img.frame >= frame:
                break
        a = np.frombuffer(img.raw_data, np.uint8).reshape(img.height, img.width, 4)[:, :, :3].copy()
        out.append(a)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--truth", default="34OZU401")
    ap.add_argument("--bp", default="vehicle.lincoln.mkz_2020")
    ap.add_argument("--dists", default="6,8,10,12,15,18,21,25,30,35,40", help="horizontal m from the gantry")
    ap.add_argument("--alpr-w", type=int, default=1920)
    ap.add_argument("--alpr-h", type=int, default=1080)
    ap.add_argument("--alpr-fov", type=float, default=20.0)
    ap.add_argument("--aim", type=float, default=18.0, help="ALPR camera aims at the road this far ahead (m)")
    ap.add_argument("--ocr", default="cct-s-v2-global-model")
    ap.add_argument("--crop", type=int, default=0, help="run ALPR on an NxN window around the car (stands in for "
                    "the vehicle-detector crop of a two-stage pipeline); 0 = whole frame")
    ap.add_argument("--track", action="store_true", help="aim the ALPR camera at the plate at every distance "
                    "(measures maximum reading range instead of a fixed trigger zone)")
    args = ap.parse_args()
    truth = re.sub(r"[^A-Z0-9]", "", args.truth.upper())

    client = carla.Client(args.host, 2000)
    client.set_timeout(30)
    world = client.get_world()
    if "Town10HD" not in world.get_map().name:
        world = client.load_world("Town10HD_Opt")
    cmap = world.get_map()
    lib = world.get_blueprint_library()

    original = world.get_settings()
    s = world.get_settings()
    s.synchronous_mode, s.fixed_delta_seconds = True, 0.05
    world.apply_settings(s)

    g = GANTRY.location
    yaw = math.radians(GANTRY.rotation.yaw)
    fwd = carla.Location(math.cos(yaw), math.sin(yaw), 0)
    alpr_tf = carla.Transform(g, carla.Rotation(pitch=-25, yaw=GANTRY.rotation.yaw))   # re-aimed per lane below

    actors = []
    try:
        wide, qw = make_camera(world, lib, GANTRY, 1280, 720, 90)
        narrow, qn = make_camera(world, lib, alpr_tf, args.alpr_w, args.alpr_h, args.alpr_fov)
        actors += [wide, narrow]
        car = world.spawn_actor(lib.find(args.bp), carla.Transform(g + fwd * 15 + carla.Location(z=2)))
        actors.append(car)
        car.set_simulate_physics(False)

        alpr = ALPR(detector_model="yolo-v9-s-608-license-plate-end2end", ocr_model=args.ocr,
                    detector_providers=PROV, ocr_providers=PROV)
        rows, crops = [], []
        print(f"ALPR camera: {args.alpr_w}x{args.alpr_h}, {args.alpr_fov} deg, aimed at the lane {args.aim} m ahead; "
              f"wide camera: 1280x720, 90 deg, pitch -34.5 deg")
        print(f"{'side':6s} {'dist':>5s}  {'camera':6s} {'plate px':>8s}  {'raw OCR':12s} {'conf':>5s}  {'TR-normalised':14s} ok")
        for side in ("front", "rear"):
            # approaching traffic shows its front plate, receding traffic its rear plate
            aim_wp = lane_at(cmap, g + fwd * args.aim, side == "front", GANTRY.rotation.yaw)
            if aim_wp is None:
                print(f"no {side} lane found"); continue
            aim_pt = aim_wp.transform.location + carla.Location(z=0.5)
            narrow.set_transform(carla.Transform(g, look_at(g, aim_pt)))
            print(f"-- {side} plates: lane {aim_wp.lane_id}, ALPR camera rot {narrow.get_transform().rotation}")
            for d in [float(x) for x in args.dists.split(",")]:
                wp = lane_at(cmap, g + fwd * d, side == "front", GANTRY.rotation.yaw)
                if wp is None:
                    continue
                loc = wp.transform.location
                car.set_transform(carla.Transform(loc + carla.Location(z=0.05), wp.transform.rotation))
                # where the plate should be: car centre +-2.3 m along its axis, 0.5 m up
                fv = wp.transform.get_forward_vector()
                plate_pt = loc + fv * (2.3 if side == "front" else -2.3) + carla.Location(z=0.5)
                if args.track:                       # point the ALPR camera at this car's plate
                    narrow.set_transform(carla.Transform(g, look_at(g, plate_pt)))
                frames = grab(world, [qw, qn])
                dist3d = loc.distance(g)
                if d in (12.0, 18.0, 30.0):
                    cv2.imwrite(f"alpr_gantry_{side}_{d:.0f}m_alpr.jpg", frames[1])
                for cam_name, img, cam, (cw, ch, cf) in zip(
                        ("wide", "alpr"), frames, (wide, narrow),
                        ((1280, 720, 90), (args.alpr_w, args.alpr_h, args.alpr_fov))):
                    uv = project(cam.get_transform(), cw, ch, cf, plate_pt)
                    ox = oy = 0
                    view = img
                    if args.crop and uv is not None:
                        n = args.crop
                        ox = int(min(max(uv[0] - n / 2, 0), cw - n))
                        oy = int(min(max(uv[1] - n * 0.6, 0), ch - n))
                        view = np.ascontiguousarray(img[oy:oy + n, ox:ox + n])
                    res = [r for r in alpr.predict(view) if r.ocr]
                    if uv is not None:       # keep detections near our car's plate only
                        tol = 0.08 * cw
                        res = [r for r in res if abs(ox + (r.detection.bounding_box.x1 + r.detection.bounding_box.x2) / 2 - uv[0]) < tol
                               and abs(oy + (r.detection.bounding_box.y1 + r.detection.bounding_box.y2) / 2 - uv[1]) < tol]
                    if res:
                        best = max(res, key=lambda r: r.detection.confidence)
                        bb = best.detection.bounding_box
                        raw = best.ocr.text
                        conf = float(np.mean(best.ocr.confidence))
                        px = bb.x2 - bb.x1
                        crop = view[max(0, bb.y1 - 4):bb.y2 + 4, max(0, bb.x1 - 4):bb.x2 + 4]
                    else:
                        raw, conf, px, crop = "", 0.0, 0, None
                    tr = turkish_normalise(raw) if raw else None
                    ok = tr == truth
                    rows.append(dict(side=side, dist_m=d, dist3d_m=round(dist3d, 1), camera=cam_name,
                                     plate_px=px, raw=raw, conf=round(conf, 3), tr=tr or "", correct=ok))
                    print(f"{side:6s} {d:5.0f}  {cam_name:6s} {px:8d}  {raw or '-':12s} {conf:5.2f}  {tr or '-':14s} "
                          f"{'yes' if ok else ''}")
                    crops.append((f"{side} {d:.0f}m {cam_name}: {tr or raw or 'no plate'}", crop))
                if d == 15:
                    cv2.imwrite(f"alpr_gantry_{side}_15m_wide.jpg", frames[0])

        with open("alpr_gantry_results.csv", "w", newline="") as f:
            wcsv = csv.DictWriter(f, fieldnames=list(rows[0]))
            wcsv.writeheader()
            wcsv.writerows(rows)
        tiles = []
        for label, crop in crops:
            tile = np.full((70, 330, 3), 255, np.uint8)
            if crop is not None and crop.size:
                c = cv2.resize(crop, (200, max(8, int(200 * crop.shape[0] / max(1, crop.shape[1])))),
                               interpolation=cv2.INTER_NEAREST)[:50]
                tile[2:2 + c.shape[0], 2:202] = c
            cv2.putText(tile, label, (4, 66), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (0, 0, 0), 1, cv2.LINE_AA)
            tiles.append(tile)
        cols = 4
        while len(tiles) % cols:
            tiles.append(np.full_like(tiles[0], 255))
        grid = np.vstack([np.hstack(tiles[i:i + cols]) for i in range(0, len(tiles), cols)])
        cv2.imwrite("alpr_gantry_montage.jpg", grid)
        for cam_name in ("wide", "alpr"):
            for side in ("front", "rear"):
                sub = [r for r in rows if r["camera"] == cam_name and r["side"] == side]
                good = [r["dist_m"] for r in sub if r["correct"]]
                print(f"{cam_name:5s} {side:5s}: {len(good)}/{len(sub)} correct; read at {good} m")
    finally:
        client.apply_batch([carla.command.DestroyActor(a) for a in actors])
        world.apply_settings(original)


if __name__ == "__main__":
    main()
