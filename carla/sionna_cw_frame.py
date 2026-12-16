"""CW radar baseband frames from Sionna RT, ready for the UART HIL link to the FPGA.

One Sionna solve per frame gives the scattering points on the car and their amplitudes. During the
frame (102.4 ms) those points move rigidly with the car and the exact round-trip path length gives
every sample's phase, so Doppler, its drift as the viewing angle changes and the speckle all come
from geometry. (Re-solving Sionna every few ms does NOT work: diffuse rays leave the radar in fixed
directions, so when the car moves they hit different spots of the body instead of following it.)

Each frame is then digitised like the real receiver (real-only homodyne I channel, thermal noise,
AGC, N-bit ADC) and run through the FPGA reference chain (DC removal, Hann, 1024-pt FFT, parabolic
peak interpolation, 1/cos(theta)) to check that the speed comes back.

    python sionna_cw_frame.py                       # 40/100/160 km/h, 5 frames each
    python sionna_cw_frame.py --kmh 120 --frames 3 --coupling dc --plot spectrum.png
    python sionna_cw_frame.py --save frame.bin      # last frame as a RADAR_HIL_V1 packet
    python sionna_cw_frame.py --kmh 100 --pass 30 -3 --save-seq pass_100.bin
        # continuous car pass from x=30 m to x=-3 m (radar at x=-5.4 m), one frame per 102.4 ms,
        # all frames concatenated as RADAR_HIL_V1 packets + pass_100.csv ground truth -> hil_stream.py

CARLA geometry (carla_geometry.py -> sionna_scene/, car mesh from car_surfaces.py):
    python sionna_cw_frame.py --carla-scene sionna_scene --car-bp vehicle.lincoln.mkz_2020
    python sionna_cw_frame.py --carla-scene sionna_scene --kmh 100 --pass 40 -5 --save-seq pass_100.bin
        # radar on the gantry, the scanned car driving along the real lane centre line; --pass
        # values are metres along the lane before (+) / after (-) the boresight aim point
"""
import argparse
import importlib.util
import json
import math
import sys
import tempfile
from pathlib import Path

import numpy as np
import sionna.rt as rt

C = 299792458.0
K_BOLTZ = 1.380649e-23

ap = argparse.ArgumentParser()
ap.add_argument("--kmh", type=float, nargs="+", default=[40.0, 100.0, 160.0], help="car ground speeds")
ap.add_argument("--frames", type=int, default=5, help="frames per speed (new car position + ray seed each)")
ap.add_argument("--height", type=float, default=6.0, help="radar height above road, m")
ap.add_argument("--theta", type=float, default=30.0, help="installation depression angle to the lane, deg")
ap.add_argument("--fc", type=float, default=2.45e9)
ap.add_argument("--fs", type=float, default=10_000.0, help="ADC rate after decimation, Hz")
ap.add_argument("--n", type=int, default=1024, help="samples per frame")
ap.add_argument("--adc-bits", type=int, default=12)
ap.add_argument("--coupling", choices=["ac", "dc"], default="ac",
                help="ac: analog HPF removes leakage + static clutter before the ADC; dc: they reach the ADC")
ap.add_argument("--ptx-dbm", type=float, default=14.0, help="EIRP (25 mW SRD limit = 14 dBm)")
ap.add_argument("--nf-db", type=float, default=20.0,
                help="receiver noise figure incl. mixer flicker noise at sub-kHz baseband")
ap.add_argument("--scatter", type=float, default=0.3, help="scattering coefficient of the car metal")
ap.add_argument("--plot", help="save the spectrum of the last frame to this PNG")
ap.add_argument("--save", help="save the last frame as a RADAR_HIL_V1 packet (binary)")
ap.add_argument("--pass", dest="pass_x", type=float, nargs=2, metavar=("X_START", "X_END"),
                help="continuous pass of one car (first --kmh) from X_START to X_END instead of random frames")
ap.add_argument("--save-seq", help="save all frames as concatenated RADAR_HIL_V1 packets (+ .csv ground truth)")
ap.add_argument("--carla-scene", help="scene directory from carla_geometry.py (default: Sionna's street canyon)")
ap.add_argument("--car-bp", default="vehicle.lincoln.mkz_2020",
                help="with --carla-scene: car mesh from car_surfaces/<bp>.npz (else Sionna's low-poly car)")
ap.add_argument("--lane", type=int, default=0,
                help="with --carla-scene: which lane towards the radar (0 = the one under the boresight)")
ap.add_argument("--max-depth", type=int, default=2)
ap.add_argument("--beam", type=float, default=40.0,
                help="one-way half-power beamwidth of the TX/RX patches, deg (0 = isotropic)")
args = ap.parse_args()

lam = C / args.fc
theta = math.radians(args.theta)
D = args.height / math.tan(theta)              # horizontal radar -> lane point at the nominal angle
t = (np.arange(args.n) - args.n / 2) / args.fs  # frame time, 0 = Sionna snapshot (mid-frame)

car_metal = rt.ITURadioMaterial("car-metal", "metal", thickness=0.01, scattering_coefficient=args.scatter)
if args.carla_scene:
    # ------------------------------------------------------------ CARLA geometry around the gantry
    sdir = Path(args.carla_scene)
    meta = json.loads((sdir / "scene.json").read_text())
    scene = rt.load_scene(str(sdir / "scene.xml"))
    scene.frequency = args.fc
    tx_pos = np.array(meta["gantry_position"])
    args.height = meta["radar_height"]
    bore = np.array(meta["boresight"])
    D = args.height / math.tan(theta)
    want = tx_pos + bore * D
    lanes = [l for l in meta["lanes"] if l["toward_radar"]]
    lanes.sort(key=lambda l: np.min(np.linalg.norm(np.array(l["points"])[:, :2] - want[:2], axis=1)))
    lane = np.array(lanes[args.lane]["points"])                 # along the driving direction
    seg = np.linalg.norm(np.diff(lane, axis=0), axis=1)
    arc = np.r_[0.0, np.cumsum(seg)]
    S_AIM = arc[np.argmin(np.linalg.norm(lane[:, :2] - want[:2], axis=1))]

    def lane_pose(s_before):
        """Point and unit tangent on the lane, s_before metres before the aim point."""
        s_ = S_AIM - s_before
        p_ = np.array([np.interp(s_, arc, lane[:, j]) for j in range(3)])
        k = int(np.clip(np.searchsorted(arc, s_) - 1, 0, len(seg) - 1))
        return p_, (lane[k + 1] - lane[k]) / seg[k]

    aim, road_dir = lane_pose(0.0)
    look = aim - tx_pos
    theta_inst = math.acos(abs(look / np.linalg.norm(look) @ road_dir))
    side = np.cross(look, [0, 0, 1])
    rx_pos = tx_pos + 0.2 * side / np.linalg.norm(side)
    # the car: scanned CARLA mesh (car frame, y mirrored to Sionna), one object per material
    surf = Path(__file__).resolve().parent / "car_surfaces" / f"{args.car_bp}.npz"
    car_parts = []                                             # (object, local vertices)
    if surf.exists() and "mesh_v" in np.load(surf).files:
        sys.path.insert(0, str(Path(__file__).resolve().parent))
        from carla_geometry import write_ply
        d = np.load(surf)
        mv = d["mesh_v"].astype(float) * [1, -1, 1]
        mf = d["mesh_f"][:, ::-1]                              # mirroring flips the winding
        mats = {0: car_metal,
                1: rt.ITURadioMaterial("car-glass", "glass", thickness=0.005, scattering_coefficient=0.05),
                2: rt.RadioMaterial("car-plastic", relative_permittivity=3.0, conductivity=0.005,
                                    thickness=0.004, scattering_coefficient=0.2),
                3: rt.RadioMaterial("car-tyre", relative_permittivity=5.0, conductivity=0.02,
                                    thickness=0.05, scattering_coefficient=0.3)}
        tmp = Path(tempfile.mkdtemp(prefix="carmesh_"))
        for kind, mat in mats.items():
            sel = d["mesh_kind"] == kind
            if not sel.any():
                continue
            used, fc = np.unique(mf[sel], return_inverse=True)
            write_ply(tmp / f"{kind}.ply", mv[used], fc.reshape(-1, 3))
            name = f"car-{kind}"
            scene.edit(add=rt.SceneObject(fname=str(tmp / f"{kind}.ply"), name=name, radio_material=mat))
            car_parts.append((scene.objects[name], mv[used]))
        CAR_REF = np.array([0.0, 0.0, float(d["centre"][2])])  # car centre (Doppler / angle reference)
        print(f"car: {args.car_bp} mesh, {len(mf)} triangles")
    else:
        scene.edit(add=rt.SceneObject(fname=rt.scene.low_poly_car, name="car", radio_material=car_metal))
        o = scene.objects["car"]
        v0 = np.asarray(o.mi_mesh.vertex_positions_buffer()).reshape(-1, 3)
        car_parts.append((o, v0 - [(v0[:, 0].min() + v0[:, 0].max()) / 2, (v0[:, 1].min() + v0[:, 1].max()) / 2,
                                   v0[:, 2].min()]))
        CAR_REF = np.array([0.0, 0.0, 0.7])
        print(f"car: {surf.name} has no mesh (rescan with car_surfaces.py --force) -> Sionna low-poly car")
    CAR_IDS = {o.object_id for o, _ in car_parts}

    def place_car(p_, dir_):
        """Put the car's ground-centre origin at p_, heading dir_ (Sionna frame)."""
        yaw_ = math.atan2(dir_[1], dir_[0])
        Rz = np.array([[math.cos(yaw_), -math.sin(yaw_), 0], [math.sin(yaw_), math.cos(yaw_), 0], [0, 0, 1]])
        for o, vloc in car_parts:
            o.orientation = [yaw_, 0.0, 0.0]
            w_ = vloc @ Rz.T
            o.position = (p_ + (w_.min(0) + w_.max(0)) / 2).tolist()   # Sionna position = AABB centre
        return p_ + Rz @ CAR_REF
    print(f"CARLA scene {sdir}: radar {args.height:.2f} m above the road at {np.round(tx_pos, 2).tolist()}, "
          f"aim {D:.1f} m ahead on lane {lanes[args.lane]['lane_id']}, installation angle "
          f"{math.degrees(theta_inst):.1f} deg")
else:
    # ------------------------------------------------------------ scene (same as sionna_doppler_test)
    scene = rt.load_scene(rt.scene.simple_street_canyon)
    scene.frequency = args.fc
    scene.edit(add=rt.SceneObject(fname=rt.scene.low_poly_car, name="car", radio_material=car_metal))
    car = scene.objects["car"]
    CAR_IDS = {car.object_id}
    X_MID = 5.0                                    # car x at mid-frame for the nominal geometry
    tx_pos = np.array([X_MID - D, 0.0, args.height])
    rx_pos = tx_pos + np.array([0.0, 0.2, 0.0])    # separate RX patch 0.2 m away
    aim = np.array([X_MID, 0.0, 0.0])
    theta_inst = theta

    def place_car(x_mid, _dir=None):
        car.position = [float(x_mid), 0.0, 0.0]
        return np.array([float(x_mid), 0.0, 0.0])
if args.beam > 0:
    # patch antenna: one-way power cos^n(off-boresight) with the requested half-power beamwidth,
    # normalised to its directivity 2(n+1), -25 dB floor behind it; boresight = local +x
    import drjit as dr
    import mitsuba as mi
    N_PAT = math.log(0.5) / math.log(math.cos(math.radians(args.beam / 2)))
    G0 = 2 * (N_PAT + 1)

    def v_patch_pattern(th, ph):
        c = dr.maximum(dr.sin(th) * dr.cos(ph), 0.0)
        g = G0 * dr.maximum(dr.power(c, N_PAT), 10 ** (-25 / 10))
        return mi.Complex2f(dr.sqrt(g), 0)

    rt.register_antenna_pattern("patch", lambda *, polarization, polarization_model="tr38901_2":
                                rt.PolarizedAntennaPattern(v_pattern=v_patch_pattern, polarization=polarization,
                                                           polarization_model=polarization_model))
    PATTERN, G_DBI = "patch", 10 * math.log10(G0)
else:
    PATTERN, G_DBI = "iso", 0.0
scene.tx_array = rt.PlanarArray(num_rows=1, num_cols=1, pattern=PATTERN, polarization="V")
scene.rx_array = scene.tx_array
scene.add(rt.Transmitter("tx", position=tx_pos.tolist(), look_at=aim.tolist()))
scene.add(rt.Receiver("rx", position=rx_pos.tolist(), look_at=aim.tolist()))
solver = rt.PathSolver()
INVALID = 0xFFFFFFFF


def channel(kmh, x_mid, seed):
    """Complex baseband channel h(t) over one frame, split into static and car parts.
    x_mid: car x (street canyon) or metres before the aim point along the lane (CARLA scene).
    Returns (h_static, h_car, mean car Doppler, Doppler check, car reference point, velocity)."""
    v = kmh / 3.6
    if args.carla_scene:
        p_, dir_ = lane_pose(x_mid)
        vel = v * dir_
        ref = place_car(p_, dir_)
        for o, _ in car_parts:
            o.velocity = vel.tolist()
    else:
        vel = np.array([-v, 0.0, 0.0])         # toward the radar
        ref = place_car(x_mid)
        car.velocity = vel.tolist()
    p = solver(scene, max_depth=args.max_depth, los=True, specular_reflection=True,
               diffuse_reflection=args.scatter > 0, refraction=False, seed=seed)
    a_re, a_im = p.a
    a = (np.asarray(a_re) + 1j * np.asarray(a_im)).reshape(-1)
    tau = np.asarray(p.tau).reshape(-1)
    dop = np.asarray(p.doppler).reshape(-1)
    valid = np.asarray(p.valid).reshape(-1)
    objs = np.asarray(p.objects)
    objs = objs.reshape(objs.shape[0], -1)
    verts = np.asarray(p.vertices)
    verts = verts.reshape(verts.shape[0], -1, 3)

    h_static = np.zeros(len(t), complex)
    h_car = np.zeros(len(t), complex)
    check = []                                 # |Sionna Doppler - geometric Doppler| of single-bounce paths
    car_pow, car_fd = [], []
    for i in np.flatnonzero(valid):
        hits = [int(o) for o in objs[:, i] if int(o) != INVALID and int(o) >= 0]
        if not CAR_IDS.intersection(hits):     # leakage or road/buildings: no motion
            h_static += a[i] * np.exp(-2j * np.pi * args.fc * tau[i])
        elif len(hits) == 1:                   # radar -> car -> radar: move the hit point with the car
            p0 = verts[0, i]
            pt = p0[None, :] + vel[None, :] * t[:, None]
            r1 = np.linalg.norm(pt - tx_pos, axis=1)
            r2 = np.linalg.norm(pt - rx_pos, axis=1)
            r10, r20 = np.linalg.norm(p0 - tx_pos), np.linalg.norm(p0 - rx_pos)
            h_car += a[i] * (r10 * r20) / (r1 * r2) * np.exp(-2j * np.pi * args.fc * (r1 + r2) / C)
            fd_geo = vel @ ((tx_pos - p0) / r10 + (rx_pos - p0) / r20) / lam
            check.append(abs(fd_geo - dop[i]))
            car_pow.append(abs(a[i]) ** 2)
            car_fd.append(dop[i])
        else:                                  # car <-> road 2-bounce: Sionna's Doppler, held for the frame
            h_car += a[i] * np.exp(-2j * np.pi * args.fc * tau[i]) * np.exp(2j * np.pi * dop[i] * t)
    fd_mean = float(np.average(car_fd, weights=car_pow)) if car_pow else float("nan")
    return h_static, h_car, fd_mean, (max(check) if check else float("nan")), ref, vel


def digitise(h_static, h_car, rng):
    """Real-only homodyne I channel -> AGC -> N-bit ADC (sign-extended int16, as in RADAR_HIL_V1)."""
    ptx = 1e-3 * 10 ** ((args.ptx_dbm - G_DBI) / 10)          # conducted power; EIRP fixed
    h = h_car + (h_static if args.coupling == "dc" else 0)   # ideal analog HPF removes the static part
    x = np.real(np.sqrt(ptx) * h)
    noise_var = K_BOLTZ * 290 * 10 ** (args.nf_db / 10) * args.fs / 2
    x = x + rng.normal(0, math.sqrt(noise_var), len(x))
    q_max = (1 << (args.adc_bits - 1)) - 1
    gain = 0.9 * q_max / np.max(np.abs(x))                   # AGC: peak at 90 % of full scale
    q = np.clip(np.round(x * gain), -q_max - 1, q_max).astype(np.int16)
    car_db = 10 * np.log10(ptx * np.mean(np.abs(h_car) ** 2) / 2 / noise_var)
    return q, car_db


def fpga_reference(q):
    """What the FPGA should do: DC removal, Hann, FFT, peak search in the speed band, interpolation."""
    x = q.astype(float) - q.mean()
    spec = np.abs(np.fft.rfft(x * np.hanning(len(x))))
    df = args.fs / len(x)
    f_lo = 2 * (15 / 3.6) * math.cos(theta_inst) / lam       # search 15 .. 220 km/h
    f_hi = 2 * (220 / 3.6) * math.cos(theta_inst) / lam
    band = np.arange(int(f_lo / df), int(f_hi / df) + 1)
    k = band[np.argmax(spec[band])]
    a_, b_, c_ = np.log(spec[k - 1:k + 2] + 1e-12)
    delta = 0.5 * (a_ - c_) / (a_ - 2 * b_ + c_)
    f_pk = (k + delta) * df
    snr = 20 * np.log10(spec[k] / np.median(spec[band]))
    return f_pk, f_pk * lam / (2 * math.cos(theta_inst)) * 3.6, snr, spec


print(f"fc={args.fc/1e9:.3f} GHz  H={args.height:.2f} m  theta={math.degrees(theta_inst):.1f} deg  fs={args.fs/1e3:g} kHz  "
      f"N={args.n} ({args.n/args.fs*1e3:.1f} ms)  ADC={args.adc_bits} bit  coupling={args.coupling}  "
      f"NF={args.nf_db} dB  EIRP={args.ptx_dbm} dBm  antenna {PATTERN} {G_DBI:.1f} dBi")
print(f"{'true':>6} {'frame':>5} {'car x':>6} {'geo f_D':>8} {'FFT f':>8} {'fixed θ':>8} {'error':>7} "
      f"{'cam θ':>8} {'error':>7} {'SNR in':>7} {'FFT SNR':>8} {'f_D chk':>8}")
rng = np.random.default_rng(1)
results = []
frames = []                                    # (frame_id, kmh, x_mid, theta_geo, est, est_cam, q)
if args.pass_x:                                # one car driving through, frame after frame
    kmh = args.kmh[0]
    step = kmh / 3.6 * args.n / args.fs
    jobs = [(kmh, x, 200 + k) for k, x in enumerate(np.arange(args.pass_x[0], args.pass_x[1], -step))]
else:                                          # independent frames around the nominal 30 deg point
    x0 = 0.0 if args.carla_scene else X_MID
    jobs = [(kmh, x0 + rng.uniform(-1.5, 1.5), 100 + k) for kmh in args.kmh for k in range(args.frames)]
for fid, (kmh, x_mid, seed) in enumerate(jobs):
    hs, hc, fd_geo, chk, ref, vel = channel(kmh, x_mid, seed=seed)
    q, snr_in = digitise(hs, hc, rng)
    f_pk, est, snr_fft, spec = fpga_reference(q)
    # camera-cued angle: the camera knows where the car is on the road at mid-frame
    los = tx_pos - ref
    theta_cam = math.acos(abs(los @ vel) / (np.linalg.norm(los) * np.linalg.norm(vel)))
    est_cam = f_pk * lam / (2 * math.cos(theta_cam)) * 3.6
    results.append((kmh, est, est_cam))
    frames.append((fid, kmh, x_mid, math.degrees(theta_cam), est, est_cam, q))
    print(f"{kmh:6.1f} {fid:5d} {x_mid:6.2f} {fd_geo:8.1f} {f_pk:8.1f} {est:8.2f} {est - kmh:+7.2f} "
          f"{est_cam:8.2f} {est_cam - kmh:+7.2f} {snr_in:6.1f}dB {snr_fft:7.1f}dB {chk:7.3f}Hz")

print("\nper speed: mean error ± std (km/h)      fixed θ            camera θ")
for kmh in args.kmh:
    e = np.array([est - kmh for s, est, _ in results if s == kmh])
    ec = np.array([ec - kmh for s, _, ec in results if s == kmh])
    print(f"  {kmh:6.1f} km/h:                  {e.mean():+6.2f} ±{e.std():5.2f}     {ec.mean():+6.2f} ±{ec.std():5.2f}")

def load_hil():
    src = next(p for p in (Path(__file__).resolve().parent.parent / d / "radar_hil_sender-v4.py" for d in ("hil", ".")) if p.exists())
    spec_ = importlib.util.spec_from_file_location("radar_hil_sender", src)
    mod = importlib.util.module_from_spec(spec_)
    spec_.loader.exec_module(mod)
    return mod


if args.save_seq:
    hil = load_hil()
    seq = Path(args.save_seq)
    with seq.open("wb") as fb, seq.with_suffix(".csv").open("w") as fc:
        fc.write("frame_id,t_s,true_kmh,car_x_m,theta_cam_deg,ref_kmh_fixed_theta,ref_kmh_cam_theta\n")
        for fid, kmh, x_mid, th, est, est_cam, q_ in frames:
            fb.write(hil.pack_radar_frame(q_, frame_id=fid, fs_hz=int(args.fs), adc_bits=args.adc_bits,
                                          angle_deg=round(math.degrees(theta_inst))))
            fc.write(f"{fid},{fid * args.n / args.fs:.4f},{kmh:.2f},{x_mid:.3f},{th:.2f},{est:.2f},{est_cam:.2f}\n")
    print(f"\nsaved {seq} ({len(frames)} packets, {seq.stat().st_size} B, "
          f"{len(frames) * args.n / args.fs:.2f} s of signal) + {seq.with_suffix('.csv')}")

if args.save:
    hil = load_hil()
    pkt = hil.pack_radar_frame(q, frame_id=0, fs_hz=int(args.fs), adc_bits=args.adc_bits,
                               angle_deg=round(math.degrees(theta_inst)))
    Path(args.save).write_bytes(pkt)
    print(f"\nsaved {args.save}: {len(pkt)} B RADAR_HIL_V1 packet, header {pkt[:12].hex(' ')}, CRC 0x{pkt[-1]:02X}")

if args.plot:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    f = np.arange(len(spec)) * args.fs / args.n
    fig, ax = plt.subplots(figsize=(7.2, 3.6), dpi=200)
    ax.plot(f, 20 * np.log10(spec / spec.max() + 1e-9), color="#3A3A3A", lw=0.8)
    ax.axvline(f_pk, color="#C55A11", ls="--", lw=1)
    ax.annotate(f"{f_pk:.0f} Hz → {est:.1f} km/h (true {args.kmh[-1]:.0f})", (f_pk, -5), xytext=(6, 0),
                textcoords="offset points", color="#C55A11", fontsize=9)
    ax.set_xlim(0, 1000)
    ax.set_ylim(-90, 3)
    ax.set_xlabel("Frequency (Hz)")
    ax.set_ylabel("Magnitude (dB)")
    ax.set_title(f"Sionna CW frame → {args.adc_bits}-bit ADC → Hann + {args.n}-pt FFT "
                 f"({args.coupling.upper()}-coupled)", fontsize=10)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(args.plot)
    print(f"saved {args.plot}")
