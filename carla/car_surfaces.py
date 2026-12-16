#!/usr/bin/env python3
"""Radar surface models of CARLA vehicles, scanned from the real meshes.

CARLA's API gives no mesh geometry, so each vehicle blueprint is scanned once: the car is parked
in the sky above the map (nothing around it), painted white, and photographed with depth +
semantic-segmentation + RGB cameras from 13 directions (6 axes + 8 diagonals, no underside).
Every car pixel is back-projected to a 3D point in the car frame; the surface normal comes from
the neighbouring pixels, the patch area from the pixel footprint. All views are merged on a 5 cm
voxel grid (area: best single view, normal: area-weighted mean).

Material per patch (amplitude reflection coefficient |Gamma| at 2.45 GHz):
  painted metal  1.00   bright pixels (the car is painted white for the scan)
  glass          0.42   dark, above the belt line          (eps_r ~ 6 -> |Gamma|^2 ~ 0.18)
  plastic/trim   0.50   dark, below the belt line (bumpers, grille: metal behind them)
  tyre           0.40   within the wheel radius of a wheel centre (from the physics control)
The wheels themselves (centre, radius, axle side) are stored too, for rotating-wheel scatterers.

The same views are also meshed (organised depth-grid triangulation + vertex clustering on a 3 cm
grid, see carla_geometry.ViewMerger) into a triangle mesh in the car frame, with the material of
the nearest patch per face, for ray tracing the car in Sionna RT (sionna_cw_frame.py --carla-scene).

    python car_surfaces.py --all                       # scan every 4-wheel blueprint (cached)
    python car_surfaces.py --bp vehicle.audi.tt --show # one car + a picture of its patches
    python car_surfaces.py --bp vehicle.lincoln.mkz_2020 --force   # rescan (adds the mesh)
Cache: car_surfaces/<blueprint>.npz   (pts, nrm, area, gamma, kind, wheels; mesh_v, mesh_f, mesh_kind)
"""
import argparse
import math
import queue
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
CACHE = HERE / "car_surfaces"
VOXEL = 0.05
MESH_CELL = 0.03
VEHICLE_TAGS = (14, 15, 16, 17, 18, 19)      # Car, Truck, Bus, Train, Motorcycle, Bicycle
GAMMA = {"metal": 1.0, "glass": 0.42, "plastic": 0.5, "tyre": 0.4}
KINDS = list(GAMMA)


def cache_path(bp_id):
    return CACHE / f"{bp_id}.npz"


def load(bp_id):
    """Surface model dict or None if this blueprint has not been scanned."""
    p = cache_path(bp_id)
    if not p.exists():
        return None
    d = np.load(p)
    return {k: d[k] for k in d.files}


def _views(n_diag=True):
    dirs = [(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1)]
    if n_diag:
        dirs += [(sx, sy, 0.8) for sx in (1, -1) for sy in (1, -1)]       # upper corners
        dirs += [(sx, sy, 0.15) for sx in (1, -1) for sy in (1, -1)]      # low corners
    return [np.array(d, float) / np.linalg.norm(d) for d in dirs]


def _shoot(world, lib, bp_id, color, res, fov):
    """Spawn the car in the sky with the given paint, photograph it from every view.
    Returns (car meta, [(camera transform, depth, semantic, rgb) per view])."""
    import carla
    bp = lib.find(bp_id)
    if color and bp.has_attribute("color"):
        bp.set_attribute("color", color)
    base = carla.Transform(carla.Location(x=0, y=0, z=250), carla.Rotation())
    actors, shots = [], []
    try:
        car = world.spawn_actor(bp, base)
        actors.append(car)
        car.set_simulate_physics(False)
        for _ in range(3):
            world.tick()
        car_M = np.array(car.get_transform().get_matrix())
        car_inv = np.linalg.inv(car_M)
        bb = car.bounding_box
        ext = np.array([bb.extent.x, bb.extent.y, bb.extent.z])
        centre = np.array([bb.location.x, bb.location.y, bb.location.z])
        wheels = []
        try:
            for w in car.get_physics_control().wheels:
                pw = np.array([w.position.x, w.position.y, w.position.z]) / 100.0   # cm -> m, world
                wheels.append([*(car_inv @ np.append(pw, 1.0))[:3], w.radius / 100.0])
        except Exception:
            pass
        meta = dict(car_M=car_M, car_inv=car_inv, ext=ext, centre=centre,
                    wheels=np.array(wheels) if wheels else np.zeros((0, 4)))
        dist = 1.25 * np.linalg.norm(ext) / math.tan(math.radians(fov) / 2)
        cams = []
        for kind in ("depth", "semantic_segmentation", "rgb"):
            cbp = lib.find(f"sensor.camera.{kind}")
            cbp.set_attribute("image_size_x", str(res))
            cbp.set_attribute("image_size_y", str(res))
            cbp.set_attribute("fov", str(fov))
            cam = world.spawn_actor(cbp, base)
            q = queue.Queue()
            cam.listen(q.put)
            cams.append((cam, q))
            actors.append(cam)
        for d in _views():
            c_world = (car_M @ np.append(centre + d * dist, 1.0))[:3]
            look = car_M[:3, :3] @ -d
            tf = carla.Transform(carla.Location(*c_world), carla.Rotation(
                pitch=math.degrees(math.atan2(look[2], math.hypot(look[0], look[1]))),
                yaw=math.degrees(math.atan2(look[1], look[0]))))
            for cam, _ in cams:
                cam.set_transform(tf)
            for _ in range(3):
                frame = world.tick()
            imgs = []
            for cam, q in cams:
                while True:
                    im = q.get(timeout=10)
                    if im.frame >= frame:
                        break
                imgs.append(np.frombuffer(im.raw_data, np.uint8).reshape(res, res, 4).astype(np.float64))
            shots.append((np.array(tf.get_matrix()), *imgs))
    finally:
        for a in actors[::-1]:
            try:
                if hasattr(a, "stop"):
                    a.stop()
                a.destroy()
            except Exception:
                pass
    return meta, shots


def scan(client, bp_id, res=640, fov=50.0, verbose=True):
    world = client.get_world()
    lib = world.get_blueprint_library()
    paintable = lib.find(bp_id).has_attribute("color")
    original = world.get_settings()
    s = world.get_settings()
    s.synchronous_mode, s.fixed_delta_seconds = True, 0.05
    world.apply_settings(s)
    try:
        meta, white = _shoot(world, lib, bp_id, "255,255,255", res, fov)
        black = _shoot(world, lib, bp_id, "0,0,0", res, fov)[1] if paintable else None
    finally:
        world.apply_settings(original)
    car_inv, ext, centre, wheels = meta["car_inv"], meta["ext"], meta["centre"], meta["wheels"]

    from carla_geometry import ViewMerger, triangles
    tag_car = np.full(256, -1, int)
    tag_car[list(VEHICLE_TAGS)] = 0
    merger = ViewMerger(centre - ext - 0.3, centre + ext + 0.3, MESH_CELL, 3 * MESH_CELL, 1)
    f = res / (2 * math.tan(math.radians(fov) / 2))
    vox_area, vox_nrm, vox_lum = {}, {}, {}
    u, v = np.meshgrid(np.arange(res), np.arange(res))
    ray = np.stack([np.ones_like(u, float), (u - res / 2) / f, -(v - res / 2) / f], -1)   # UE camera frame
    lum_of = lambda im: (0.299 * im[..., 2] + 0.587 * im[..., 1] + 0.114 * im[..., 0]) / 255.0
    for i, (cam_M, dep, sem, rgb) in enumerate(white):
        depth = 1000.0 * (dep[..., 2] + dep[..., 1] * 256 + dep[..., 0] * 65536) / (256 ** 3 - 1)
        mask = np.isin(sem[..., 2].astype(int), VEHICLE_TAGS)
        P = ray * depth[..., None]                                  # camera frame points
        dx = np.zeros_like(P)
        dy = np.zeros_like(P)
        dx[:, 1:-1] = P[:, 2:] - P[:, :-2]
        dy[1:-1, :] = P[2:, :] - P[:-2, :]
        n = np.cross(dx, dy)
        nn = np.linalg.norm(n, axis=-1)
        ok = mask.copy()
        ok[:, 1:-1] &= mask[:, 2:] & mask[:, :-2]
        ok[1:-1, :] &= mask[2:, :] & mask[:-2, :]
        ok[[0, -1], :] = ok[:, [0, -1]] = False
        pix = depth / f
        ok &= (nn > 1e-12) & (np.linalg.norm(dx, axis=-1) < 6 * pix) & (np.linalg.norm(dy, axis=-1) < 6 * pix)
        n = n / np.maximum(nn, 1e-12)[..., None]
        view = -P / np.linalg.norm(P, axis=-1, keepdims=True)
        cosv = np.sum(n * view, -1)
        n[cosv < 0] *= -1
        cosv = np.abs(cosv)
        area = pix ** 2 / np.maximum(cosv, 0.25)
        # "metalness" of each pixel: paint changes between the white and the black car; bright
        # trim (chrome) stays bright; fixed-livery vehicles: bright or colourful = painted panel
        lw = lum_of(rgb)
        if black is not None:
            bk = black[i][3]
            lb = lum_of(bk)
            mxb, mnb = bk[..., :3].max(-1), bk[..., :3].min(-1)
            sat_b = (mxb - mnb) / np.maximum(mxb, 1.0)
            # paint changed | bright trim (chrome) | printed livery (colourful even on the black car)
            metal_px = ((lw - lb) > 0.15) | (lb > 0.55) | ((sat_b > 0.4) & (lb > 0.15))
        else:
            mx, mn = rgb[..., :3].max(-1), rgb[..., :3].min(-1)
            sat = (mx - mn) / np.maximum(mx, 1.0)
            metal_px = (lw > 0.35) | (sat > 0.35)
        to_car = car_inv @ cam_M
        T, _ = triangles(dep.astype(np.uint8), sem.astype(np.uint8), to_car, fov, tag_car, 0.05)
        T = T[np.all(np.abs(T.mean(1) - centre) <= ext + 0.15, axis=1)]
        merger.add(T, np.zeros(len(T), int), to_car[:3, 3])
        pts = P[ok] @ to_car[:3, :3].T + to_car[:3, 3]
        nrm = n[ok] @ to_car[:3, :3].T
        inside = np.all(np.abs(pts - centre) <= ext + 0.15, axis=1)  # the map's parked cars are "Car" too
        pts, nrm = pts[inside], nrm[inside]
        a_, m_, w_ = area[ok][inside], metal_px[ok][inside].astype(float), cosv[ok][inside]
        keys = np.floor(pts / VOXEL).astype(np.int64)
        uk, inv = np.unique(keys, axis=0, return_inverse=True)
        inv = inv.ravel()
        A = np.bincount(inv, a_)
        Nsum = np.stack([np.bincount(inv, nrm[:, j] * a_) for j in range(3)], -1)
        Msum = np.bincount(inv, m_ * w_)
        W = np.bincount(inv, w_)
        for k, a1, n1, m1, w1 in zip(map(tuple, uk), A, Nsum, Msum, W):
            vox_area[k] = max(vox_area.get(k, 0.0), a1)
            vox_nrm[k] = vox_nrm.get(k, 0.0) + n1
            mw = vox_lum.get(k, (0.0, 0.0))
            vox_lum[k] = (mw[0] + m1, mw[1] + w1)
        if verbose:
            print(f"  view {i}: {int(inside.sum())} px", flush=True)

    keys = list(vox_area)
    pts = (np.array(keys, float) + 0.5) * VOXEL
    nrm = np.array([vox_nrm[k] for k in keys])
    nrm /= np.maximum(np.linalg.norm(nrm, axis=1, keepdims=True), 1e-12)
    area = np.array([vox_area[k] for k in keys])
    lum = np.array([vox_lum[k][0] / max(vox_lum[k][1], 1e-9) for k in keys])    # metal fraction

    # materials
    z_lo, z_hi = centre[2] - ext[2], centre[2] + ext[2]
    belt = z_lo + 0.55 * (z_hi - z_lo)
    kind = np.where(lum > 0.5, 0, np.where(pts[:, 2] > belt, 1, 2))   # metal / glass / plastic
    # windscreens and side windows are tilted or vertical; a dark FLAT top surface is a
    # contrasting painted roof (Mini, Lincoln), not glass
    kind[(kind == 1) & (nrm[:, 2] > 0.92)] = 0
    for wx, wy, wz, wr in wheels:
        near = (np.hypot(pts[:, 0] - wx, pts[:, 2] - wz) < 1.05 * wr) & (np.abs(pts[:, 1] - wy) < 0.25)
        kind[near] = 3
    gamma = np.array([GAMMA[KINDS[k]] for k in kind])
    from scipy.spatial import cKDTree
    mv, mf, _ = merger.result(verbose=verbose)
    mkind = kind[cKDTree(pts).query(mv[mf].mean(1))[1]]      # material of the nearest patch
    return dict(pts=pts, nrm=nrm, area=area, gamma=gamma, kind=kind, lum=lum, wheels=wheels,
                extent=ext, centre=centre, mesh_v=mv.astype(np.float32), mesh_f=mf.astype(np.int32),
                mesh_kind=mkind.astype(np.int8))


def show(model, path, title=""):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    cols = np.array(["#9aa4b1", "#4c9be8", "#e0a030", "#2b2b2b"])
    fig = plt.figure(figsize=(12, 4.2), dpi=130)
    P = model["pts"]
    for i, (el, az, name) in enumerate(((20, -60, "front-left"), (20, 120, "rear-right"), (89, -90, "top"))):
        ax = fig.add_subplot(1, 3, i + 1, projection="3d")
        ax.scatter(P[:, 0], P[:, 1], P[:, 2], s=1.2, c=cols[model["kind"]], depthshade=False)
        ax.view_init(el, az)
        ax.set_box_aspect(np.ptp(P, axis=0) + 1e-3)
        ax.set_axis_off()
        ax.set_title(name, fontsize=9)
    labels = [f"{k} ({(model['kind'] == i).sum()})" for i, k in enumerate(KINDS)]
    fig.legend([plt.Line2D([], [], ls="", marker="o", color=c) for c in cols], labels, loc="lower center", ncol=4)
    fig.suptitle(title, fontsize=10)
    fig.savefig(path, bbox_inches="tight")
    plt.close(fig)


def main():
    import carla
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--bp", nargs="*", default=[], help="blueprint ids to scan")
    ap.add_argument("--all", action="store_true", help="every 4-wheel vehicle blueprint")
    ap.add_argument("--force", action="store_true", help="rescan even if cached")
    ap.add_argument("--show", action="store_true", help="also save car_surfaces/<bp>.png")
    args = ap.parse_args()
    client = carla.Client(args.host, 2000)
    client.set_timeout(60)
    lib = client.get_world().get_blueprint_library()
    bps = list(args.bp)
    if args.all:
        bps += sorted(b.id for b in lib.filter("vehicle.*") if int(b.get_attribute("number_of_wheels")) == 4)
    CACHE.mkdir(exist_ok=True)
    for bp_id in bps:
        if cache_path(bp_id).exists() and not args.force:
            print(f"{bp_id}: cached")
            continue
        m = scan(client, bp_id, verbose=False)
        np.savez_compressed(cache_path(bp_id), **m)
        counts = ", ".join(f"{k} {(m['kind'] == i).sum()}" for i, k in enumerate(KINDS))
        print(f"{bp_id}: {len(m['mesh_f'])} mesh triangles, {len(m['pts'])} patches, {m['area'].sum():.1f} m^2 surface; {counts}; "
              f"{len(m['wheels'])} wheels", flush=True)
        if args.show:
            show(m, CACHE / f"{bp_id}.png", bp_id)


if __name__ == "__main__":
    main()
