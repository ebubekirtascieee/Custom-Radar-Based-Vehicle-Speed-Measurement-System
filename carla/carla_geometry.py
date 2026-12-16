#!/usr/bin/env python3
"""Static CARLA geometry around the speed gantry -> Sionna RT scene (Mitsuba XML + PLY meshes).

CARLA's Python API gives no map meshes, so the world is photographed instead (as car_surfaces.py
does for the cars): depth + semantic-segmentation cameras from ~30 poses around the gantry (the
radar's own view, nadir views, street-level facade views, oblique views). Every depth image is an
organised point grid; neighbouring pixels with the same semantic class and no depth jump become
two triangles, wound so that the normal faces the camera. All views are then merged by vertex
clustering on a --cell grid (default 10 cm, ~lambda/1.2 at 2.45 GHz): vertices in one cell are
averaged, collapsed triangles are dropped and a surface seen from several views is kept once.

Each semantic class gets an ITU-R P.2040 radio material (asphalt is close to "concrete" at 2.45 GHz):
  road, sidewalk, road lines, bridge -> concrete     buildings, walls, static props -> concrete
  terrain, ground                    -> medium_dry_ground     water -> wet_ground
  elevated rail track                -> concrete
  poles, fences, guard rails, signs, traffic lights, parked vehicles -> metal
  vegetation -> dropped (default) or wood (--foliage wood)
Moving actors are not part of the scan (only the map's own meshes are).

Coordinates: CARLA is left-handed (x forward, y right, z up); Sionna/Mitsuba is right-handed. The
scene is written in CARLA world coordinates with y negated, (x, y, z) -> (x, -y, z); yaw becomes
-yaw. scene.json holds the gantry pose, the road height and the lane centre lines in that frame.

    python carla_geometry.py                         # -> sionna_scene/ (scene.xml, meshes/, scene.json)
    python carla_geometry.py --cell 0.08 --foliage wood --out sionna_scene_fine
    python carla_geometry.py --preview               # also sionna_scene/preview.png (top view)
"""
import argparse
import json
import math
import queue
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
GANTRY_LOC = (2.007405, 135.373657, 7.848005)     # same pose as hil_drive.py
GANTRY_YAW = 179.944504

# material key -> (bsdf type, properties)
MATERIALS = {
    "road":     ("itu-radio-material", {"type": "concrete", "thickness": 0.3, "scattering_coefficient": 0.1}),
    "building": ("itu-radio-material", {"type": "concrete", "thickness": 0.3, "scattering_coefficient": 0.3}),
    "ground":   ("itu-radio-material", {"type": "medium_dry_ground", "thickness": 1.0, "scattering_coefficient": 0.4}),
    "water":    ("itu-radio-material", {"type": "wet_ground", "thickness": 1.0, "scattering_coefficient": 0.0}),
    "metal":    ("itu-radio-material", {"type": "metal", "thickness": 0.01, "scattering_coefficient": 0.1}),
    "vehicle":  ("itu-radio-material", {"type": "metal", "thickness": 0.01, "scattering_coefficient": 0.3}),
    "foliage":  ("itu-radio-material", {"type": "wood", "thickness": 0.05, "scattering_coefficient": 0.6}),
}
# CARLA CityObjectLabel name -> material key
LABEL_KEY = {
    "Roads": "road", "RoadLines": "road", "Sidewalks": "road", "Bridge": "road",
    "Buildings": "building", "Walls": "building", "Static": "building", "Dynamic": "building",
    "Other": "building",
    "Ground": "ground", "Terrain": "ground", "Water": "water",
    "Poles": "metal", "Fences": "metal", "GuardRail": "metal", "TrafficSigns": "metal",
    "TrafficLight": "metal",
    "RailTrack": "building",          # Town10's elevated railway behind the gantry: a concrete deck
    "Car": "vehicle", "Truck": "vehicle", "Bus": "vehicle", "Train": "vehicle",
    "Motorcycle": "vehicle", "Bicycle": "vehicle",
    "Vegetation": "foliage",
}
KEYS = list(MATERIALS)


def to_sionna(p):
    p = np.array(p, float)
    p[..., 1] *= -1
    return p


def gantry_frame(road_z):
    yaw = math.radians(GANTRY_YAW)
    ex = np.array([math.cos(yaw), math.sin(yaw), 0.0])      # radar boresight direction (horizontal)
    ey = np.array([-math.sin(yaw), math.cos(yaw), 0.0])
    ez = np.array([0.0, 0.0, 1.0])
    origin = np.array([GANTRY_LOC[0], GANTRY_LOC[1], road_z])
    return origin, np.stack([ex, ey, ez], 1)                 # world = origin + R @ g


def views(height):
    """(x, y, z, yaw, pitch, fov, w, h) in the gantry frame; yaw relative to the boresight."""
    v = [(0, 0, height, 0, -35, 100, 1280, 960),             # what the radar sees
         (0, 0, height, 0, -12, 100, 1280, 720),
         (0, 0, height, 180, -35, 100, 1280, 960)]
    v += [(x, 0, 50, 0, -90, 90, 1200, 1200) for x in (-10, 30, 70)]              # nadir
    v += [(x, 0, 2.5, s * 90, 5, 90, 1024, 768) for x in range(-20, 101, 20) for s in (1, -1)]
    v += [(x, 0, 20, s * 90, -25, 90, 1024, 768) for x in (0, 40, 80) for s in (1, -1)]
    v += [(-30, 0, 1.5, 0, 0, 90, 1280, 640), (100, 0, 1.5, 180, 0, 90, 1280, 640),
          (35, 0, 1.5, 0, 0, 90, 1280, 640), (35, 0, 1.5, 180, 0, 90, 1280, 640)]
    return v


def shoot(world, lib, tf, fov, w, h):
    import carla
    cams, out = [], []
    try:
        for kind in ("depth", "semantic_segmentation"):
            bp = lib.find(f"sensor.camera.{kind}")
            bp.set_attribute("image_size_x", str(w))
            bp.set_attribute("image_size_y", str(h))
            bp.set_attribute("fov", str(fov))
            cam = world.spawn_actor(bp, tf)
            q = queue.Queue()
            cam.listen(q.put)
            cams.append((cam, q))
        for _ in range(4):
            frame = world.tick()
        for cam, q in cams:
            while True:
                im = q.get(timeout=20)
                if im.frame >= frame:
                    break
            out.append(np.frombuffer(im.raw_data, np.uint8).reshape(h, w, 4).copy())   # buffer dies with the sensor
    finally:
        for cam, _ in cams:
            cam.stop()
            cam.destroy()
    return out


def triangles(dep, sem, cam_M, fov, tag_mat, jump):
    """Triangles (Nx3x3, CARLA world) + material index of one depth/semantic image pair."""
    h, w = dep.shape[:2]
    d = dep.astype(np.float64)
    depth = 1000.0 * (d[..., 2] + d[..., 1] * 256 + d[..., 0] * 65536) / (256 ** 3 - 1)
    mat = tag_mat[sem[..., 2]]                               # -1 = not exported
    mat[depth > 900] = -1
    f = w / (2 * math.tan(math.radians(fov) / 2))
    u, v = np.meshgrid(np.arange(w), np.arange(h))
    P = np.stack([np.ones_like(u, float), (u - w / 2) / f, -(v - h / 2) / f], -1) * depth[..., None]
    P = P @ cam_M[:3, :3].T + cam_M[:3, 3]
    out_t, out_m = [], []
    i00 = (slice(0, -1), slice(0, -1))
    i01 = (slice(0, -1), slice(1, None))
    i10 = (slice(1, None), slice(0, -1))
    i11 = (slice(1, None), slice(1, None))
    for a, b, c in ((i00, i01, i10), (i01, i11, i10)):
        ma, mb, mc = mat[a], mat[b], mat[c]
        da, db, dc = depth[a], depth[b], depth[c]
        dmin = np.minimum(np.minimum(da, db), dc)
        dmax = np.maximum(np.maximum(da, db), dc)
        ok = (ma >= 0) & (ma == mb) & (ma == mc) & (dmax < dmin * (1 + jump))
        out_t.append(np.stack([P[a][ok], P[b][ok], P[c][ok]], 1))
        out_m.append(ma[ok])
    return np.concatenate(out_t), np.concatenate(out_m)


class ViewMerger:
    """Merge triangle soups from several camera views into one mesh.

    Vertex clustering on a `cell` grid (vertices in one cell are averaged; collapsed and repeated
    triangles are dropped), then one owner view per surface patch = (`own` cell, dominant signed
    normal axis, material), the owner being the view with the most triangles there (finest
    sampling): different views triangulate the same surface differently, so without this the
    overlapping copies would survive. Triangles are wound so that their normal faces the camera
    in the y-mirrored (Sionna) frame. Coordinates: any right- or left-handed local frame that maps
    to Sionna by a proper rotation followed by y -> -y; lo/hi bound the vertices."""

    def __init__(self, lo, hi, cell, own, n_mat):
        self.lo, self.cell, self.own, self.n_mat = np.asarray(lo, float), cell, own, n_mat
        self.n = np.ceil((np.asarray(hi, float) - self.lo) / cell).astype(np.int64) + 1
        self.vkeys, self.vsum, self.vcnt, self.tris, self.tmat, self.tview = [], [], [], [], [], []

    def add(self, T, M, cam):
        """T: (N,3,3) triangles, M: (N,) material index, cam: camera position, same frame."""
        T = T.copy()
        mir = np.array([1.0, -1.0, 1.0])
        S = T * mir
        nrm = np.cross(S[:, 1] - S[:, 0], S[:, 2] - S[:, 0])
        flip = np.einsum("ij,ij->i", nrm, (np.asarray(cam) * mir)[None] - S.mean(1)) < 0
        T[flip] = T[flip][:, ::-1]
        nx, ny, nz = self.n
        idx = np.floor((T.reshape(-1, 3) - self.lo) / self.cell).astype(np.int64)
        idx = np.clip(idx, 0, self.n - 1)                    # vertices just outside the box
        key = idx[:, 0] + nx * (idx[:, 1] + ny * idx[:, 2])
        uk, inv = np.unique(key, return_inverse=True)
        self.vkeys.append(uk)
        self.vsum.append(np.stack([np.bincount(inv, T.reshape(-1, 3)[:, j]) for j in range(3)], 1))
        self.vcnt.append(np.bincount(inv))
        self.tris.append(key.reshape(-1, 3))
        self.tmat.append(np.asarray(M))
        self.tview.append(np.full(len(M), len(self.tview)))

    def result(self, verbose=True):
        """(V, F, M): vertices (local frame), faces, material per face."""
        uk, inv = np.unique(np.concatenate(self.vkeys), return_inverse=True)
        S = np.stack([np.bincount(inv, np.concatenate(self.vsum)[:, j]) for j in range(3)], 1)
        V = S / np.bincount(inv, np.concatenate(self.vcnt))[:, None]
        F = np.searchsorted(uk, np.concatenate(self.tris))
        M, VW = np.concatenate(self.tmat), np.concatenate(self.tview)
        keep = (F[:, 0] != F[:, 1]) & (F[:, 1] != F[:, 2]) & (F[:, 0] != F[:, 2])
        F, M, VW = F[keep], M[keep], VW[keep]
        _, first = np.unique(np.sort(F, 1), axis=0, return_index=True)
        first.sort()
        F, M, VW = F[first], M[first], VW[first]
        tri = V[F]
        cen = tri.mean(1)
        nrm = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        ax_ = np.abs(nrm).argmax(1)
        axis = 2 * ax_ + (nrm[np.arange(len(nrm)), ax_] < 0)
        cidx = np.floor((cen - self.lo) / self.own).astype(np.int64)
        cidx -= cidx.min(0)
        cn = cidx.max(0) + 1
        patch = ((cidx[:, 0] + cn[0] * (cidx[:, 1] + cn[1] * cidx[:, 2])) * 6 + axis) * self.n_mat + M
        pv = patch * 256 + VW
        upv, cnt = np.unique(pv, return_counts=True)
        upv = upv[np.lexsort((upv % 256, -cnt, upv // 256))]
        owner = upv[np.r_[True, np.diff(upv // 256) != 0]]
        keep = np.isin(pv, owner)
        if verbose:
            print(f"merge: {len(F)} -> {int(keep.sum())} triangles after one-owner-per-patch")
        F, M = F[keep], M[keep]
        used, Fc = np.unique(F, return_inverse=True)
        return V[used], Fc.reshape(-1, 3), M


def write_ply(path, V, F):
    with open(path, "wb") as fh:
        fh.write((f"ply\nformat binary_little_endian 1.0\nelement vertex {len(V)}\n"
                  "property float x\nproperty float y\nproperty float z\n"
                  f"element face {len(F)}\nproperty list uchar int vertex_indices\nend_header\n").encode())
        fh.write(V.astype("<f4").tobytes())
        rec = np.empty(len(F), dtype=[("n", "u1"), ("i", "<i4", (3,))])
        rec["n"], rec["i"] = 3, F
        fh.write(rec.tobytes())


def lane_lines(cmap, origin, R, roi):
    """Centre line of every driving lane crossing the boresight, sampled every 1 m inside the ROI."""
    import carla
    gx = lambda loc: R.T @ (np.array([loc.x, loc.y, loc.z]) - origin)
    inside = lambda g: roi[0][0] <= g[0] <= roi[0][1] and roi[1][0] <= g[1] <= roi[1][1]
    probe = origin + R @ np.array([20.0, 0, 0])
    wp0 = cmap.get_waypoint(carla.Location(*probe), project_to_road=True, lane_type=carla.LaneType.Driving)
    seeds, seen = [wp0], set()
    for step in ("get_left_lane", "get_right_lane"):
        wp = wp0
        for _ in range(8):
            wp = getattr(wp, step)()
            if wp is None or wp.lane_type != carla.LaneType.Driving:
                break
            seeds.append(wp)
    lanes = []
    for s in seeds:
        key = (s.road_id, s.lane_id)
        if key in seen:
            continue
        seen.add(key)
        pts = [s]
        for nxt in ("next", "previous"):
            wp = s
            for _ in range(400):
                cand = getattr(wp, nxt)(1.0)
                if not cand:
                    break
                wp = cand[0]
                if not inside(gx(wp.transform.location)):
                    break
                (pts.append if nxt == "next" else lambda x: pts.insert(0, x))(wp)
        P = np.array([[p.transform.location.x, p.transform.location.y, p.transform.location.z] for p in pts])
        heading = (s.transform.rotation.yaw - GANTRY_YAW + 180) % 360 - 180
        toward = abs(heading) > 90                           # traffic drives towards the radar
        # points run along the driving direction (previous ... seed ... next)
        lanes.append(dict(road_id=s.road_id, lane_id=s.lane_id, toward_radar=bool(toward),
                          width=float(s.lane_width), points=to_sionna(P).round(3).tolist()))
    return lanes


def main():
    import carla
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--out", default=str(HERE / "sionna_scene"))
    ap.add_argument("--cell", type=float, default=0.10, help="vertex clustering cell, m")
    ap.add_argument("--roi", type=float, nargs=6, default=[-30, 100, -35, 35, -3, 30],
                    metavar=("X0", "X1", "Y0", "Y1", "Z0", "Z1"),
                    help="box in the gantry frame (x along the boresight, z above the road), m")
    ap.add_argument("--foliage", choices=["drop", "wood"], default="drop")
    ap.add_argument("--own", type=float, default=0.3, help="patch size for removing overlapping copies, m")
    ap.add_argument("--jump", type=float, default=0.12, help="max relative depth jump inside a triangle")
    ap.add_argument("--preview", action="store_true")
    args = ap.parse_args()

    client = carla.Client(args.host, 2000)
    client.set_timeout(60)
    world = client.get_world()
    if "Town10HD" not in world.get_map().name:
        world = client.load_world("Town10HD_Opt")
    cmap, lib = world.get_map(), world.get_blueprint_library()
    moving = [a for a in world.get_actors().filter("vehicle.*")] + list(world.get_actors().filter("walker.*"))
    if moving:
        print(f"warning: {len(moving)} vehicle/walker actors in the world; they will be scanned as static "
              f"geometry if they are inside the box")

    tag_mat = np.full(256, -1, int)
    for name, key in LABEL_KEY.items():
        if key == "foliage" and args.foliage == "drop":
            continue
        lab = getattr(carla.CityObjectLabel, name, None)
        if lab is not None:
            tag_mat[int(lab)] = KEYS.index(key)

    yaw = math.radians(GANTRY_YAW)
    g = carla.Location(*GANTRY_LOC)
    road_z = cmap.get_waypoint(g + carla.Location(15 * math.cos(yaw), 15 * math.sin(yaw), 0)).transform.location.z
    origin, R = gantry_frame(road_z)
    height = GANTRY_LOC[2] - road_z
    roi = np.array(args.roi).reshape(3, 2)

    original = world.get_settings()
    s = world.get_settings()
    s.synchronous_mode, s.fixed_delta_seconds = True, 0.05
    world.apply_settings(s)
    merger = ViewMerger(roi[:, 0], roi[:, 1], args.cell, args.own, len(KEYS))
    t0 = time.time()
    try:
        for i, (x, y, z, yr, pitch, fov, w, h) in enumerate(views(height)):
            loc = origin + R @ np.array([x, y, z], float)
            tf = carla.Transform(carla.Location(*loc), carla.Rotation(pitch=pitch, yaw=GANTRY_YAW + yr))
            dep, sem = shoot(world, lib, tf, fov, w, h)
            T, M = triangles(dep, sem, np.array(tf.get_matrix()), fov, tag_mat, args.jump)
            Tg = (T - origin) @ R                            # gantry frame
            ok = np.all((Tg.mean(1) >= roi[:, 0]) & (Tg.mean(1) <= roi[:, 1]), axis=1)
            merger.add(Tg[ok], M[ok], R.T @ (loc - origin))
            hist = np.bincount(M[ok], minlength=len(KEYS))
            print(f"view {i:2d} ({x:5.0f},{y:4.0f},{z:5.1f}) yaw {yr:+4.0f} pitch {pitch:+4.0f}: "
                  f"{int(ok.sum()):8d} tris  " + " ".join(f"{k}:{n}" for k, n in zip(KEYS, hist) if n), flush=True)
    finally:
        world.apply_settings(original)
    V, F, M = merger.result()
    Vs = to_sionna(V @ R.T + origin)                          # Sionna frame

    out = Path(args.out)
    (out / "meshes").mkdir(parents=True, exist_ok=True)
    xml = ['<scene version="2.1.0">', ""]
    shapes, stats = [], {}
    for mi, mkey in enumerate(KEYS):
        sel = M == mi
        if not sel.any():
            continue
        Fm = F[sel]
        used, Fc = np.unique(Fm, return_inverse=True)
        write_ply(out / "meshes" / f"{mkey}.ply", Vs[used], Fc.reshape(-1, 3))
        tri = Vs[Fm]
        area = 0.5 * np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1).sum()
        stats[mkey] = dict(triangles=int(sel.sum()), area_m2=round(float(area), 1))
        bsdf, props = MATERIALS[mkey]
        xml.append(f'\t<bsdf type="{bsdf}" id="rm_{mkey}">')
        for k, v in props.items():
            xml.append(f'\t\t<string name="{k}" value="{v}"/>' if isinstance(v, str)
                       else f'\t\t<float name="{k}" value="{v}"/>')
        xml.append("\t</bsdf>")
        shapes += [f'\t<shape type="ply" id="mesh-{mkey}">',
                   f'\t\t<string name="filename" value="meshes/{mkey}.ply"/>',
                   '\t\t<boolean name="face_normals" value="true"/>',
                   f'\t\t<ref id="rm_{mkey}" name="bsdf"/>', "\t</shape>"]
    (out / "scene.xml").write_text("\n".join(xml + [""] + shapes + ["</scene>", ""]))

    meta = dict(
        source=f"CARLA {world.get_map().name}, carla_geometry.py, {time.strftime('%Y-%m-%d %H:%M')}",
        frame="Sionna = CARLA world with y negated: (x, y, z) -> (x, -y, z), yaw -> -yaw",
        gantry_position=to_sionna(GANTRY_LOC).round(4).tolist(),
        gantry_yaw_deg=-GANTRY_YAW, road_z=round(float(road_z), 4), radar_height=round(float(height), 4),
        boresight=to_sionna(R[:, 0]).round(6).tolist(),
        roi_gantry_frame=roi.tolist(), cell=args.cell, foliage=args.foliage,
        materials={k: dict(bsdf=MATERIALS[k][0], **MATERIALS[k][1], **stats[k]) for k in stats},
        lanes=lane_lines(cmap, origin, R, roi))
    (out / "scene.json").write_text(json.dumps(meta, indent=1))
    print(f"\n{len(F)} triangles, {len(np.unique(F))} vertices in {time.time() - t0:.0f} s -> {out}/scene.xml")
    for k, v in stats.items():
        print(f"  {k:9s} {v['triangles']:9d} tris  {v['area_m2']:9.1f} m^2")
    print(f"  lanes: " + ", ".join(f"{l['road_id']}/{l['lane_id']}{'*' if l['toward_radar'] else ''} "
                                   f"({len(l['points'])} pts)" for l in meta["lanes"]) + "   (* = towards radar)")

    if args.preview:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        cols = {"road": "#9a9a9a", "building": "#c8a27a", "ground": "#8fae6b", "water": "#4c9be8",
                "metal": "#d0342c", "vehicle": "#2b6cb0", "foliage": "#2f7d32"}
        fig, ax = plt.subplots(figsize=(9, 6), dpi=150)
        for mi, mkey in enumerate(KEYS):
            sel = np.flatnonzero(M == mi)
            if len(sel):
                sel = sel[:: max(1, len(sel) // 150000)]
                c = Vs[F[sel]].mean(1)
                ax.scatter(c[:, 0], c[:, 1], s=0.2, c=cols[mkey], rasterized=True)
                ax.plot([], [], "s", color=cols[mkey], label=mkey)
        gp = meta["gantry_position"]
        ax.plot(gp[0], gp[1], "k^", ms=8, label="radar")
        for l in meta["lanes"]:
            p = np.array(l["points"])
            ax.plot(p[:, 0], p[:, 1], "-", lw=0.8, color="k" if l["toward_radar"] else "#777")
        ax.set_aspect("equal")
        ax.set_xlabel("x (m, Sionna frame)")
        ax.set_ylabel("y (m)")
        ax.legend(fontsize=7, loc="upper right")
        fig.tight_layout()
        fig.savefig(out / "preview.png")
        print(f"saved {out / 'preview.png'}")


if __name__ == "__main__":
    main()
