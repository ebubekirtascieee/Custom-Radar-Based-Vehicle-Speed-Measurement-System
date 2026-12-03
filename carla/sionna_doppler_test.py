"""Sionna RT 2.x smoke test: monostatic 2.45 GHz radar looking down at a moving car.

Radar (TX + RX 0.2 m apart) sits H above the road, horizontally H/tan(theta) behind the car,
so the line of sight to the car has depression angle theta. The car drives toward the radar
at V_KMH. For every propagation path we print delay, power and Sionna's Doppler, and compare
the single-bounce car reflections with the textbook 2*v*cos(angle)/lambda.

    python sionna_doppler_test.py [--kmh 100] [--height 6] [--theta 30]
"""
import argparse
import math

import numpy as np
import sionna.rt as rt

ap = argparse.ArgumentParser()
ap.add_argument("--kmh", type=float, default=100.0)
ap.add_argument("--height", type=float, default=6.0, help="radar height above road, m")
ap.add_argument("--theta", type=float, default=30.0, help="depression angle to car, deg")
ap.add_argument("--fc", type=float, default=2.45e9)
ap.add_argument("--depth", type=int, default=2, help="max bounces")
ap.add_argument("--scatter", type=float, default=0.3,
                help="scattering coefficient of the car's metal (0 = mirror only, no backscatter)")
ap.add_argument("--save", help="write all valid paths to this .npz (range, power, doppler, kind)")
args = ap.parse_args()

C = 299792458.0
lam = C / args.fc
v = args.kmh / 3.6

scene = rt.load_scene(rt.scene.simple_street_canyon)   # street without cars
scene.frequency = args.fc
# one car: flat panels mirror the wave away from a monostatic radar, so the backscatter
# comes from diffuse scattering -> give the car's metal a scattering coefficient
car_metal = rt.ITURadioMaterial("car-metal", "metal", thickness=0.01,
                                scattering_coefficient=args.scatter)
car = rt.SceneObject(fname=rt.scene.low_poly_car, name="car", radio_material=car_metal)
scene.edit(add=car)
car = scene.objects["car"]
car.position = [5.0, 0.0, 0.0]
car.velocity = [-v, 0.0, 0.0]                         # toward the radar (-x)
cx, cy, cz = (float(c[0]) for c in car.position)
cz = 0.8                                              # aim at roughly mid-height of the body

back = args.height / math.tan(math.radians(args.theta))
radar = [cx - back, cy, args.height]
aim = [cx, cy, cz]
scene.tx_array = rt.PlanarArray(num_rows=1, num_cols=1, pattern="iso", polarization="V")
scene.rx_array = scene.tx_array
scene.add(rt.Transmitter("tx", position=radar, look_at=aim))
scene.add(rt.Receiver("rx", position=[radar[0], radar[1] + 0.2, radar[2]], look_at=aim))

paths = rt.PathSolver()(scene, max_depth=args.depth, los=True,
                        specular_reflection=True, diffuse_reflection=args.scatter > 0,
                        refraction=False)

a_re, a_im = paths.a
a = np.asarray(a_re) + 1j * np.asarray(a_im)          # [rx, rx_ant, tx, tx_ant, path]
tau = np.asarray(paths.tau).reshape(-1)
dop = np.asarray(paths.doppler).reshape(-1)
valid = np.asarray(paths.valid).reshape(-1)
p_db = 10 * np.log10(np.abs(a.reshape(-1)) ** 2 + 1e-30)
objs = np.asarray(paths.objects)                      # [depth, rx, tx, path] object id per bounce
objs = objs.reshape(objs.shape[0], -1)
verts = np.asarray(paths.vertices)                    # [depth, rx, tx, path, 3]
verts = verts.reshape(verts.shape[0], -1, 3)
id2name = {o.object_id: n for n, o in scene.objects.items()}

print(f"fc={args.fc/1e9:.3f} GHz  lambda={lam:.4f} m  v={args.kmh:.0f} km/h  "
      f"radar={np.round(radar, 2).tolist()}  car={round(cx, 1), round(cy, 1), round(cz, 1)}")
print(f"expected for a point on the car at theta={args.theta}: "
      f"{2 * v * math.cos(math.radians(args.theta)) / lam:.1f} Hz  (no cos: {2 * v / lam:.1f} Hz)")
rows, car_rows = [], []
for i in np.flatnonzero(valid):
    hits = [id2name.get(int(o), "?") for o in objs[:, i] if int(o) != 0xFFFFFFFF and int(o) >= 0]
    theory = np.nan
    if hits == ["car"]:                               # single bounce off the car
        p = verts[0, i]
        u_in = (p - np.array(radar)) / np.linalg.norm(p - np.array(radar))
        theory = 2 * v * u_in[0] / lam                # closing speed = v * (unit radar->point).x
        car_rows.append((p_db[i], dop[i], theory))
    rows.append((i, tau[i] * C / 2, p_db[i], dop[i], theory, " > ".join(hits) or "LOS (TX->RX leakage)"))

if args.save:
    kind = np.array(["leakage" if h.startswith("LOS") else "car" if "car" in h.split(" > ")
                     else "static" for *_, h in rows])
    np.savez(args.save, range_m=np.array([r[1] for r in rows]), p_db=np.array([r[2] for r in rows]),
             doppler=np.array([r[3] for r in rows]), kind=kind, kmh=args.kmh, theta=args.theta,
             fc=args.fc, height=args.height)
    print("saved", args.save)

print(f"{len(rows)} valid paths; strongest 15:")
print(f"{'#':>5} {'range_m':>8} {'P_dB':>7} {'doppler_Hz':>11} {'theory_Hz':>10}  bounces")
for i, r, p, d, t, h in sorted(rows, key=lambda x: -x[2])[:15]:
    print(f"{i:5d} {r:8.2f} {p:7.1f} {d:11.1f} {'' if np.isnan(t) else f'{t:10.1f}':>10}  {h}")

if car_rows:
    pc, dc, tc = (np.array(x) for x in zip(*car_rows))
    w = 10 ** (pc / 10)
    print(f"\ncar single-bounce paths: {len(car_rows)}  total P={10*np.log10(w.sum()):.1f} dB")
    print(f"  doppler {dc.min():.1f}..{dc.max():.1f} Hz, power-weighted mean {np.average(dc, weights=w):.1f} Hz")
    print(f"  max |sionna - theory| = {np.max(np.abs(dc - tc)):.2f} Hz")
    print(f"  -> speed from weighted Doppler with cos({args.theta}) correction: "
          f"{np.average(dc, weights=w) * lam / 2 / math.cos(math.radians(args.theta)) * 3.6:.1f} km/h")
else:
    print("\nno single-bounce car paths found")
