#!/usr/bin/env python3
"""Video of a car driving away under the gantry, seen by the narrow ALPR camera, with real
shutter motion blur. Several exposure times side by side, each with a plate zoom and the
Turkish-constrained OCR reading of every frame.

Blur is made the physical way: every output frame averages K renders of the car spread over the
exposure time (the background stays sharp, only the car smears). Exposure for each panel is chosen
so that the plate smears by the given number of pixels when the car is --ref m from the gantry.

    python blur_video.py                          # 0.5 / 5 / 8 px at 100 km/h
    python blur_video.py --blur 0.5 --kmh 160     # just one panel
Writes blur_video.mp4 (slow motion, --slow) in the current folder.
"""
import argparse
import math
import queue

import carla
import cv2
import numpy as np

from alpr_gantry_test import GANTRY, lane_at, look_at, project
from deblur import motion_psf, wiener
from tr_plate_decode import TurkishPlateReader


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--bp", default="vehicle.lincoln.mkz_2020")
    ap.add_argument("--kmh", type=float, default=100.0)
    ap.add_argument("--blur", default="0.5,5,8", help="plate blur in px at --ref m, one panel each")
    ap.add_argument("--ref", type=float, default=18.0, help="distance where the blur is measured (m)")
    ap.add_argument("--start", type=float, default=11.0)
    ap.add_argument("--end", type=float, default=27.0)
    ap.add_argument("--fps", type=float, default=30.0, help="camera frame rate")
    ap.add_argument("--slow", type=float, default=5.0, help="slow-motion factor of the video")
    ap.add_argument("--w", type=int, default=1920)
    ap.add_argument("--h", type=int, default=1080)
    ap.add_argument("--fov", type=float, default=20.0)
    ap.add_argument("--panel", type=int, default=600, help="crop size around the plate per panel")
    ap.add_argument("--out", default="blur_video.mp4")
    ap.add_argument("--truth", default="34OZU401")
    ap.add_argument("--deblur", action="store_true", help="add a Wiener-deblurred row using the known smear")
    ap.add_argument("--nsr", type=float, default=0.01, help="Wiener noise-to-signal ratio")
    ap.add_argument("--save-crops", action="store_true")
    ap.add_argument("--noise", type=float, default=0.0, help="Gaussian sensor noise, grey levels (sigma)")
    args = ap.parse_args()
    blurs = [float(b) for b in args.blur.split(",")]
    v = args.kmh / 3.6

    client = carla.Client(args.host, 2000)
    client.set_timeout(60)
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

    def pose(d):
        """Car transform and rear-plate point when the car is d m (along the road) from the gantry."""
        wp = lane_at(cmap, g + fwd * d, False, GANTRY.rotation.yaw)
        loc = wp.transform.location
        fv = wp.transform.get_forward_vector()
        return (carla.Transform(loc + carla.Location(z=0.05), wp.transform.rotation),
                loc - fv * 2.3 + carla.Location(z=0.5), wp.transform.get_right_vector())

    actors = []
    try:
        aim = pose(args.ref)[1]
        cam_tf = carla.Transform(g, look_at(g, aim))
        bp = lib.find("sensor.camera.rgb")
        for k, val in (("image_size_x", args.w), ("image_size_y", args.h), ("fov", args.fov),
                       ("motion_blur_intensity", 0)):      # UE's own motion blur would smear every teleport
            bp.set_attribute(k, str(val))
        cam = world.spawn_actor(bp, cam_tf)
        q = queue.Queue()
        cam.listen(q.put)
        actors.append(cam)
        car = world.spawn_actor(lib.find(args.bp), pose(args.start)[0])
        actors.append(car)
        car.set_simulate_physics(False)

        def render(d, settle=3):
            car.set_transform(pose(d)[0])
            for _ in range(settle):            # let temporal AA converge on the new position
                frame = world.tick()
            while True:
                img = q.get(timeout=10)
                if img.frame >= frame:
                    return np.frombuffer(img.raw_data, np.uint8).reshape(img.height, img.width, 4)[:, :, :3]

        for _ in range(20):                    # let textures/LODs stream in
            render(args.start)
        cam_tf = cam.get_transform()           # valid only after a tick

        # plate image speed at --ref -> exposure time per panel
        p0 = np.array(project(cam_tf, args.w, args.h, args.fov, pose(args.ref)[1]))
        p1 = np.array(project(cam_tf, args.w, args.h, args.fov, pose(args.ref + v * 1e-3)[1]))
        speed_px = np.linalg.norm(p1 - p0) / 1e-3
        expos = [b / speed_px for b in blurs]
        print(f"plate moves {speed_px:.0f} px/s at {args.ref:.0f} m, {args.kmh:.0f} km/h")
        for b, t in zip(blurs, expos):
            print(f"  {b:g} px blur -> exposure 1/{1 / t:.0f} s")

        reader = TurkishPlateReader()
        n = args.panel
        zh = n // 3
        frames = []
        t_frame = 1 / args.fps
        d = args.start

        def ocr(view, ox, uv):
            res = reader.read(view)
            near = [r for r in res if abs((r["box"][0] + r["box"][2]) / 2 + ox - uv[0]) < 0.08 * args.w]
            if not near:
                return "no plate", False, None
            r = max(near, key=lambda r: r["p_turkish"])
            ok = r["turkish"] == args.truth and r["p_turkish"] > 0.5
            return f'{r["turkish"]}  p={r["p_turkish"]:.2f}', ok, r["box"]

        def zoom_of(view, box):
            zoom = np.full((zh, n, 3), 40, np.uint8)
            x1, y1, x2, y2 = max(box[0], 0), max(box[1], 0), min(box[2], n), min(box[3], n)
            if x2 > x1 and y2 > y1:
                pc = view[y1:y2, x1:x2]
                sc = min(n / pc.shape[1], zh / pc.shape[0])
                z = cv2.resize(pc, (int(pc.shape[1] * sc), int(pc.shape[0] * sc)), interpolation=cv2.INTER_NEAREST)
                zx = (n - z.shape[1]) // 2
                zoom[:z.shape[0], zx:zx + z.shape[1]] = z
            return zoom

        def header(title, txt, ok):
            head = np.full((70, n, 3), 255, np.uint8)
            cv2.putText(head, title, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (20, 20, 20), 2, cv2.LINE_AA)
            cv2.putText(head, f"OCR: {txt}", (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                        (0, 150, 0) if ok else (0, 0, 200), 2, cv2.LINE_AA)
            return head

        stats = {}
        rng = np.random.default_rng(0)
        while d <= args.end:
            _, plate, right = pose(d)
            uv = project(cam_tf, args.w, args.h, args.fov, plate)
            cols = []
            for b, t in zip(blurs, expos):
                k = max(3, math.ceil(2 * b) + 1)             # sub-renders: < 0.5 px apart
                acc = np.zeros((args.h, args.w, 3), np.float32)
                for i in range(k):
                    acc += render(d + v * t * i / (k - 1))
                acc /= k
                if args.noise:                                # sensor noise (short exposure = high gain)
                    acc += rng.normal(0, args.noise, acc.shape)
                img = np.clip(acc + 0.5, 0, 255).astype(np.uint8)
                if uv is None:
                    continue
                ox = int(min(max(uv[0] - n / 2, 0), args.w - n))
                oy = int(min(max(uv[1] - n * 0.6, 0), args.h - n))
                view = np.ascontiguousarray(img[oy:oy + n, ox:ox + n])
                # plate zoom box (view coordinates)
                corners = [project(cam_tf, args.w, args.h, args.fov, plate + right * sx + carla.Location(z=sz))
                           for sx in (-0.24, 0.24) for sz in (-0.07, 0.10)]
                zbox = (int(min(c[0] for c in corners)) - ox, int(min(c[1] for c in corners)) - oy,
                        int(math.ceil(max(c[0] for c in corners))) - ox, int(math.ceil(max(c[1] for c in corners))) - oy)
                pl = [project(cam_tf, args.w, args.h, args.fov, plate + right * sx) for sx in (-0.165, 0.165)]
                plate_w_px = round(abs(pl[1][0] - pl[0][0]))      # CARLA plate is ~0.33 m wide
                cells = []
                txt, ok, bx = ocr(view, ox, uv)
                stats.setdefault(f"{b:g} px", []).append(ok)
                zoom = zoom_of(view, zbox)
                if bx is not None:
                    view = view.copy()
                    cv2.rectangle(view, bx[:2], bx[2:], (0, 200, 0) if ok else (0, 0, 230), 2)
                cells += [header(f"{b:g} px blur  (1/{1 / t:.0f} s)", txt, ok), view, zoom]
                if args.deblur:
                    # the blur is known: radar speed x shutter time, projected through the camera
                    pb = project(cam_tf, args.w, args.h, args.fov, pose(d + v * t)[1])
                    dx, dy = pb[0] - uv[0], pb[1] - uv[1]
                    sharp = wiener(img[oy:oy + n, ox:ox + n], motion_psf(dx, dy), args.nsr)
                    txt2, ok2, _ = ocr(sharp, ox, uv)
                    stats.setdefault(f"{b:g} px deblurred", []).append(ok2)
                    cells += [header(f"deblurred (known {math.hypot(dx, dy):.1f} px smear)", txt2, ok2),
                              zoom_of(sharp, zbox)]
                    if args.save_crops:
                        cv2.imwrite(f"deblur_{d:.1f}m_{b:g}px.png", np.vstack([zoom, zoom_of(sharp, zbox)]))
                cols.append(np.vstack(cells))
            if cols:
                body = np.hstack([np.pad(c, ((0, 0), (4, 4), (0, 0)), constant_values=255) for c in cols])
                foot = np.full((36, body.shape[1], 3), 255, np.uint8)
                cv2.putText(foot, f"{args.kmh:.0f} km/h, {d:.1f} m from gantry, plate {plate_w_px} px wide, "
                            f"{args.fps:.0f} fps camera shown {args.slow:g}x slower", (10, 25),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (60, 60, 60), 1, cv2.LINE_AA)
                frames.append(np.vstack([body, foot]))
                print(f"{d:5.1f} m  plate {plate_w_px:3d} px", flush=True)
            d += v * t_frame

        h, w = frames[0].shape[:2]
        vw = cv2.VideoWriter(args.out, cv2.VideoWriter_fourcc(*"mp4v"), args.fps / args.slow, (w, h))
        for f in frames:
            vw.write(f)
        vw.release()
        print(f"\n{len(frames)} frames -> {args.out} ({w}x{h})")
        for name, oks in stats.items():
            print(f"  {name:20s} read correctly in {sum(oks)}/{len(oks)} frames")
    finally:
        client.apply_batch([carla.command.DestroyActor(a) for a in actors])
        world.apply_settings(original)


if __name__ == "__main__":
    main()
