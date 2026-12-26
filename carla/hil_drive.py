#!/usr/bin/env python3
"""Drive a car yourself in CARLA while the FPGA measures its speed: live hardware-in-the-loop.

Every 102.4 ms of simulation time (one radar frame = 1024 samples at 10 kHz) the script
builds the radar baseband of that frame from what the cars actually did during it, sends it to the
Basys 3 over UART as a RADAR_HIL_V1 packet and shows the FPGA's telemetry reply next to the truth.

Radar model (fast enough for real time, unlike a Sionna solve per frame):
  * CW 2.45 GHz radar on the gantry, boresight on the approaching lanes at --theta deg depression;
    beam pattern cos^q (--beam deg half-power beamwidth), separate TX/RX patches 0.2 m apart
  * every car = ~60 point scatterers on the faces of its bounding box with fixed random strengths
    (speckle), each weighted by how much its face points at the radar; points move with the car
    sample by sample (quadratic interpolation between the CARLA snapshots around the frame), so acceleration,
    braking and lane changes are in the phase history
  * amplitude from the radar equation (EIRP 14 dBm, RX gain 10 dBi, car RCS ~10 m^2), thermal noise
    (NF 20 dB), real-only I channel, AC-coupled, AGC, 12-bit ADC -> exactly what sionna_cw_frame.py makes

Keys (CARLA manual_control.py layout; H shows them in the window):
  W/S or arrows throttle/brake, A/D steer, SPACE hand-brake, Q reverse, P autopilot,
  M manual gearbox with , / . gear down/up, Ctrl+W constant 60 km/h (PageUp/PageDown +-10),
  L lights, Shift+L high beam, Z/X blinkers, I interior light, TAB/N/` next camera,
  1-4 chase/driver/gantry/ALPR camera, C weather, BACKSPACE other car, O doors, T telemetry,
  G draw the radar beam, V/B map layers, R back to the start, Ctrl+R CARLA recorder,
  F1 HUD, H help, ESC quit.

    python hil_drive.py                               # Basys 3 via pyftdi (no ftdi_sio needed)
    python hil_drive.py --port /dev/ttyUSB1           # Basys 3 via the kernel driver
    python hil_drive.py --fake-fpga                   # no board: Python reference DSP answers
    python hil_drive.py --traffic 10                  # other cars on autopilot too
A per-frame log is written to --log (default hil_drive_log.csv).
"""
import argparse
import collections
import csv
import importlib.util
import math
import json
import queue
import socket
import struct
import subprocess
import threading
import time
from pathlib import Path

import carla
import numpy as np

import car_surfaces
import fpga_spectrum as fspec

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("radar_hil_sender", next(p for p in (HERE.parent / "hil" / "radar_hil_sender-v4.py", HERE.parent / "radar_hil_sender-v4.py") if p.exists()))
hil = importlib.util.module_from_spec(spec)
spec.loader.exec_module(hil)

C = 299792458.0
FC = 2.45e9
LAM = C / FC
FS = 10_000
N = 1024
GANTRY = carla.Transform(carla.Location(x=2.007405, y=135.373657, z=7.848005),
                         carla.Rotation(pitch=-34.503220, yaw=179.944504, roll=0.0))
K_BOLTZ = 1.380649e-23
MIN_KMH = 20.0          # FPGA searches 15..220 km/h; a peak within ~2 bins of the floor means "slower"
MIN_COS = 0.8           # car heading within ~37 deg of the radar line of sight
MIN_DIST = 12.0         # not right under the gantry
MAX_YAW_RATE = 15.0     # deg/s: a car turning or spinning faster than this is not measured

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--host", default="127.0.0.1")
ap.add_argument("--port", default="ftdi://ftdi:2232/2", help="ftdi://... (pyftdi) or /dev/ttyUSB1")
ap.add_argument("--baud", type=int, default=921600)
ap.add_argument("--fake-fpga", action="store_true", help="no board: answer with the Python reference DSP")
ap.add_argument("--bp", default="vehicle.lincoln.mkz_2020")
ap.add_argument("--start", type=float, default=70.0, help="start this many m before the gantry")
ap.add_argument("--theta", type=float, default=30.0, help="radar depression angle to the lane, deg")
ap.add_argument("--render-scale", type=float, default=1.0, help="CARLA renders the camera at this fraction of the "
                "window size and it is scaled up (e.g. 0.75: 2K window from a 1080p render, keeps real time)")
ap.add_argument("--plot", action="store_true", help="show the live speed-history plot (bottom left)")
ap.add_argument("--fullscreen", action="store_true", help="borderless fullscreen window (use with the screen's size)")
ap.add_argument("--loop", default="", help="demo loop: comma-separated speeds in km/h, e.g. '60' or '40,60,90'; the "
                "car drives each pass at constant speed in its lane and respawns at the start after the gantry")
ap.add_argument("--record", default="", help="record the window to this .mp4 (ffmpeg, NVENC if available)")
ap.add_argument("--angle", choices=["track", "fixed"], default="track",
                help="angle sent to the FPGA per frame: track = car's actual angle to the radar (FPGA output "
                     "is the final speed), fixed = installation angle (host corrects afterwards)")
ap.add_argument("--beam", type=float, default=40.0, help="half-power beamwidth, deg")
ap.add_argument("--no-wheels", action="store_true", help="no rotating-wheel scatterers")
ap.add_argument("--no-shadow", action="store_true", help="no occlusion test (every facing patch counts)")
ap.add_argument("--nf-db", type=float, default=20.0)
ap.add_argument("--ptx-dbm", type=float, default=14.0, help="EIRP")
ap.add_argument("--traffic", type=int, default=0, help="extra cars on autopilot")
ap.add_argument("--fps", type=float, default=30.0, help="display / simulation ticks per second of real time")
ap.add_argument("--width", type=int, default=1280)
ap.add_argument("--height", type=int, default=720)
ap.add_argument("--log", default="hil_drive_log.csv")
ap.add_argument("--autopilot", action="store_true", help="start with autopilot on (testing)")
ap.add_argument("--seconds", type=float, default=0, help="quit after this many seconds (0 = never)")
ap.add_argument("--test-keys", default="", help="comma-separated key names pressed every 0.77 s, e.g. "
                "'tab,c,ctrl+w,backspace' (pygame names; for testing without a keyboard)")
ap.add_argument("--screenshot", default="", help="save the window to this PNG when quitting")
ap.add_argument("--no-spectrum", action="store_true", help="do not ask the FPGA for its spectrum packet "
                "(older bitstreams ignore the request anyway)")
ap.add_argument("--dash-port", type=int, default=5600, help="UDP port of hil_dashboard.py on this machine (0 = off)")
args = ap.parse_args()
TICK = 1.0 / args.fps                     # simulation time per tick (radar frames are cut out separately)


# ------------------------------------------------------------------ geometry helpers
def lane_at(cmap, loc, toward_gantry):
    """Driving lane at loc whose traffic heads towards (or away from) the gantry."""
    wp = cmap.get_waypoint(loc, project_to_road=True)
    for _ in range(6):
        heading = (wp.transform.rotation.yaw - GANTRY.rotation.yaw + 180) % 360 - 180
        if (abs(heading) > 90) == toward_gantry:
            return wp
        nxt = wp.get_left_lane()
        if nxt is None or nxt.lane_type != carla.LaneType.Driving:
            return None
        wp = nxt
    return None


def vec(loc):
    return np.array([loc.x, loc.y, loc.z])


FACES = [  # fallback box model: (normal in car frame, two in-plane axes, grid)
    (np.array([1, 0, 0]), (1, 2), (20, 12)),    # front
    (np.array([-1, 0, 0]), (1, 2), (20, 12)),   # rear
    (np.array([0, 1, 0]), (0, 2), (40, 12)),    # right side
    (np.array([0, -1, 0]), (0, 2), (40, 12)),   # left side
    (np.array([0, 0, 1]), (0, 1), (40, 20)),    # roof / bonnet / boot
]
WHEEL_PTS = 8                 # rotating scatterers per wheel (tread blocks / rim spokes)
WHEEL_SQRT_SIGMA = 0.08       # m, each (sigma ~ -22 dBsm)


class CarModel:
    """Radar surface of one vehicle in its own frame: patches (position, normal, area, |Gamma|)
    scanned from the real mesh by car_surfaces.py, plus its wheels. Unscanned blueprints fall
    back to a metal box of the bounding-box size."""

    def __init__(self, actor):
        m = car_surfaces.load(actor.type_id)
        if m is not None:
            self.pts, self.nrm = m["pts"], m["nrm"]
            self.area, self.gamma = m["area"], m["gamma"]
            self.wheels = m["wheels"]
            self.source = "scan"
        else:
            bb = actor.bounding_box
            e = np.array([bb.extent.x, bb.extent.y, bb.extent.z])
            c = vec(bb.location)
            pts, nrm, area = [], [], []
            for n, (a1, a2), (g1, g2) in FACES:
                ax = int(np.argmax(np.abs(n)))
                for u in (np.arange(g1) + 0.5) / g1 * 2 - 1:
                    for w in (np.arange(g2) + 0.5) / g2 * 2 - 1:
                        p = np.zeros(3)
                        p[ax] = n[ax] * e[ax]
                        p[a1], p[a2] = u * e[a1], w * e[a2]
                        pts.append(c + p)
                        nrm.append(n.astype(float))
                        area.append(4 * e[a1] * e[a2] / (g1 * g2))
            self.pts, self.nrm, self.area = np.array(pts), np.array(nrm), np.array(area)
            self.gamma = np.ones(len(pts))
            self.wheels = np.zeros((0, 4))
            self.source = "box"
        rng = np.random.default_rng(actor.id)
        self.wheel_phase0 = rng.uniform(0, 2 * np.pi, (len(self.wheels), 1)) + \
            np.arange(WHEEL_PTS)[None, :] * 2 * np.pi / WHEEL_PTS


# ------------------------------------------------------------------ FPGA link
class Link:
    def __init__(self):
        self.replies = {}
        self.spectra = {}             # fid -> (t, uint16 log2 bins, "fpga" | "model")
        self.sent = {}
        self.q = queue.Queue()
        self.stop = threading.Event()
        self.bad = 0
        if args.fake_fpga:
            self.ser = None
        elif args.port.startswith("ftdi://"):
            from pyftdi import serialext
            try:
                self.ser = serialext.serial_for_url(args.port, baudrate=args.baud, timeout=0.02, write_timeout=5)
            except Exception as e:
                raise SystemExit(f"Basys 3 not found at {args.port} ({e}). Is it plugged in and switched on? "
                                 f"Run with --fake-fpga to drive without the board.")
            self.ser.udev.set_latency_timer(1)
        else:
            import serial
            self.ser = serial.Serial(args.port, args.baud, timeout=0.02, write_timeout=5)
            try:
                self.ser.set_low_latency_mode(True)
            except Exception:
                pass
        if self.ser is not None:
            self.ser.reset_input_buffer()
            threading.Thread(target=self._reader, daemon=True).start()
        threading.Thread(target=self._writer, daemon=True).start()

    def send(self, fid, pkt, q, angle):
        self.q.put((fid, pkt, q, angle))

    def _writer(self):
        while not self.stop.is_set():
            try:
                fid, pkt, q, angle = self.q.get(timeout=0.1)
            except queue.Empty:
                continue
            t0 = time.perf_counter()
            if self.ser is None:                           # reference DSP stand-in
                self.sent[fid] = t0
                self.replies[fid] = (time.perf_counter(), reference_dsp(fid, q, angle))
                if not args.no_spectrum:
                    self.spectra[fid] = (time.perf_counter(), fspec.model_spectrum(q), "model")
                continue
            self.ser.write(pkt)
            self.ser.flush()
            self.sent[fid] = time.perf_counter()

    def _reader(self):
        buf = bytearray()
        while not self.stop.is_set():
            try:
                chunk = self.ser.read(256)
            except Exception:
                break
            if not chunk:
                continue
            t = time.perf_counter()
            buf.extend(chunk)
            # two packet types: telemetry CC 77 (14 bytes) and spectrum CC 78 (variable length)
            while len(buf) >= 2:
                i = buf.find(b"\xCC")
                if i < 0:
                    buf.clear()
                    break
                del buf[:i]
                if len(buf) < 2:
                    break
                if buf[1] == hil.SYNC_RX[1]:
                    if len(buf) < hil.TELEM_SIZE:
                        break
                    p = hil.parse_telemetry_packet(bytes(buf[:hil.TELEM_SIZE]))
                    if p is None:
                        self.bad += 1
                        del buf[:1]
                        continue
                    del buf[:hil.TELEM_SIZE]
                    self.replies.setdefault(p["frame_id"], (t, p))
                elif buf[1] == fspec.SYNC_SPEC[1]:
                    n = fspec.spectrum_len(buf)
                    if n is None or len(buf) < n:
                        if n is not None and n > 4096:          # nonsense length: not a real header
                            del buf[:1]
                            continue
                        break
                    r = fspec.parse_spectrum_packet(bytes(buf[:n]))
                    if r is None:
                        self.bad += 1
                        del buf[:1]
                        continue
                    del buf[:n]
                    self.spectra.setdefault(r[0], (t, r[1], "fpga"))
                else:
                    del buf[:1]

    def close(self):
        self.stop.set()
        time.sleep(0.1)
        if self.ser is not None:
            self.ser.close()


def reference_dsp(fid, q, theta_deg):
    x = q.astype(float) - q.mean()
    mag = np.abs(np.fft.rfft(x * np.hanning(len(x))))
    df = FS / len(x)
    c = math.cos(math.radians(theta_deg))
    band = np.arange(int(2 * (15 / 3.6) * c / LAM / df), int(2 * (220 / 3.6) * c / LAM / df) + 1)
    k = int(band[np.argmax(mag[band])])
    a, b, g = np.log(mag[k - 1:k + 2] + 1e-12)
    kf = k + 0.5 * (a - g) / (a - 2 * b + g)
    snr = 20 * np.log10(mag[k] / np.median(mag[band]))
    return dict(frame_id=fid, speed_kmh=kf * df * LAM / (2 * c) * 3.6, snr_db=snr, target_valid=snr > 12,
                peak_bin=float(kf),
                rx_crc_err=False, status_raw=1)


# ------------------------------------------------------------------ radar frame synthesis
def lagrange(T, ts):
    """Lagrange weights (len(T), len(ts)) for distinct node times T at times ts (2 nodes = linear,
    3 = quadratic)."""
    W = []
    for j, Tj in enumerate(T):
        w = np.ones_like(ts)
        for m, Tm in enumerate(T):
            if m != j:
                w = w * (ts - Tm) / (Tj - Tm)
        W.append(w)
    return np.stack(W)


def frame_nodes(snaps, t0, t1):
    """Snapshots to interpolate the radar frame [t0, t1] from: the last one at/before t0, the one
    nearest the middle, the first one at/after t1 (2 nodes = linear if nothing lies in between)."""
    T = [x[0] for x in snaps]
    a = max([i for i, t in enumerate(T) if t <= t0 + 1e-6], default=0)
    c = min([i for i, t in enumerate(T) if t >= t1 - 1e-6], default=None)
    if c is None or c <= a:
        return None
    inner = range(a + 1, c)
    if not inner:
        return [snaps[a], snaps[c]]
    b = min(inner, key=lambda i: abs(T[i] - (t0 + t1) / 2))
    return [snaps[a], snaps[b], snaps[c]]


try:
    import torch
    DEV = torch.device("cuda") if torch.cuda.is_available() else None
except Exception:
    torch, DEV = None, None
SHADOW_BIN = math.radians(0.2)     # occlusion grid seen from the radar (5 cm at 15 m)
SHADOW_TOL = 0.3                   # m: patches this far behind the nearest one in a cell are hidden


def synth_frame(ticks, t_end, models, tx, rx, bore, q_pat, rng):
    """ticks: 2-3 x (sim time, frame, {actor_id: 4x4 car->world matrix}) around the frame. The radar
    frame is the N/FS = 102.4 ms of simulation time ending at t_end, sampled at FS.

    Physical optics, discretised: each lit patch returns sqrt(sigma) = 2 sqrt(pi)/lambda * A * cos(inc)
    * |Gamma| (a flat plate of area A seen head-on sums to sigma = 4 pi A^2 / lambda^2), with the
    exact two-way path phase of its own position at every sample. Patches hidden behind nearer
    ones (seen from the radar) do not count. Wheels add rotating point scatterers."""
    T = np.array([t_ for t_, _, _ in ticks])
    ts = t_end - N / FS + np.arange(N) / FS
    t_mid = t_end - N / FS / 2
    L = lagrange(T, ts)                                   # (k, N)
    Lm = lagrange(T, np.array([t_mid]))[:, 0]             # (k,)
    snaps_ = [d for _, _, d in ticks]
    ptx = 1e-3 * 10 ** (args.ptx_dbm / 10)
    g_rx = 10.0
    radar_eq = ptx * g_rx * LAM ** 2 / (4 * np.pi) ** 3
    body_nodes, body_amp, body_mid = [], [], []           # per car: (k,P,3) node positions, (P,), (P,3)
    wheel_list = []                                       # (Ms, model, v_long)
    for aid, model in models.items():
        if not all(aid in d for d in snaps_):
            continue
        Ms = np.stack([d[aid] for d in snaps_])           # (k,4,4)
        Mm = np.einsum("j,jab->ab", Lm, Ms)
        if np.linalg.norm(Mm[:3, 3] - tx) > 150:
            continue
        p_mid = model.pts @ Mm[:3, :3].T + Mm[:3, 3]
        n_mid = model.nrm @ Mm[:3, :3].T
        to_r = tx - p_mid
        dist = np.linalg.norm(to_r, axis=1)
        u = to_r / dist[:, None]
        cos_inc = np.sum(n_mid * u, axis=1)
        cos_off = -(u @ bore)
        lit = (cos_inc > 0) & (cos_off > 0)
        if not lit.any():
            continue
        sqrt_sigma = 2 * math.sqrt(math.pi) / LAM * model.area[lit] * cos_inc[lit] * model.gamma[lit]
        amp = np.sqrt(radar_eq) / dist[lit] ** 2 * sqrt_sigma * cos_off[lit] ** q_pat
        nodes = np.stack([model.pts[lit] @ M[:3, :3].T + M[:3, 3] for M in Ms])
        body_nodes.append(nodes)
        body_amp.append(amp)
        body_mid.append(p_mid[lit])
        if len(model.wheels) and not args.no_wheels:
            fwd = Ms[-1][:3, 0]
            v_long = float((Ms[-1][:3, 3] - Ms[0][:3, 3]) @ fwd / max(T[-1] - T[0], 1e-6))
            wheel_list.append((Ms, model, v_long))
    # rotating wheel points: car-frame position changes with the rotation angle at every sample
    wheel_pos, wheel_amp, wheel_mid = [], [], []
    for Ms, model, v_long in wheel_list:
        Mt = np.einsum("jn,jab->nab", L, Ms)              # (N,4,4) car pose at every sample
        for (wx, wy, wz, wr), ph0 in zip(model.wheels, model.wheel_phase0):
            ang = ph0[None, :] - (v_long / wr) * (ts - t_mid)[:, None]      # (N,K), forward roll
            loc = np.stack([wx + 0.75 * wr * np.cos(ang), np.full_like(ang, wy), wz + 0.75 * wr * np.sin(ang)], -1)
            pos = np.einsum("nab,nkb->nka", Mt[:, :3, :3], loc) + Mt[:, None, :3, 3]   # (N,K,3)
            mid = pos[N // 2]
            d_ = np.linalg.norm(tx - mid, axis=1)
            cos_off = -((tx - mid) / d_[:, None]) @ bore
            a_ = np.sqrt(radar_eq) / d_ ** 2 * WHEEL_SQRT_SIGMA * np.clip(cos_off, 0, None) ** q_pat
            wheel_pos.append(pos)
            wheel_amp.append(a_)
            wheel_mid.append(mid)
    x = np.zeros(N)
    if body_amp or wheel_amp:
        mids = np.concatenate(body_mid + wheel_mid)
        amps = np.concatenate(body_amp + wheel_amp)
        visible = np.ones(len(amps), bool)
        if not args.no_shadow:
            # occlusion: angular grid seen from the radar, keep what is near the closest surface
            d = mids - tx
            rng_ = np.linalg.norm(d, axis=1)
            az = np.floor(np.arctan2(d[:, 1], d[:, 0]) / SHADOW_BIN).astype(np.int64)
            el = np.floor(np.arcsin(np.clip(d[:, 2] / rng_, -1, 1)) / SHADOW_BIN).astype(np.int64)
            _, cell = np.unique(az * 100003 + el, return_inverse=True)
            nearest = np.full(cell.max() + 1, np.inf)
            np.minimum.at(nearest, cell, rng_)
            visible = rng_ <= nearest[cell] + SHADOW_TOL
        nb = sum(len(a) for a in body_amp)
        vb, vw = visible[:nb], visible[nb:]
        # body: positions at every sample from the node positions (Lagrange in time)
        if nb:
            nodes = np.concatenate(body_nodes, axis=1)[:, vb]          # (k,P,3)
            a_b = np.concatenate(body_amp)[vb]
            if DEV is not None:
                Lt = torch.as_tensor(L, device=DEV)
                nt = torch.as_tensor(nodes - tx, device=DEV)            # relative to TX (precision)
                P = torch.einsum("jn,jpk->npk", Lt, nt)
                r = torch.linalg.norm(P, dim=2) + torch.linalg.norm(P - torch.as_tensor(rx - tx, device=DEV), dim=2)
                x += (torch.as_tensor(a_b, device=DEV) * torch.cos(2 * math.pi / LAM * r)).sum(1).cpu().numpy()
            else:
                P = np.einsum("jn,jpk->npk", L, nodes - tx)
                r = np.linalg.norm(P, axis=2) + np.linalg.norm(P - (rx - tx), axis=2)
                x += (a_b * np.cos(2 * math.pi / LAM * r)).sum(1)
        if wheel_amp:
            pos = np.concatenate(wheel_pos, axis=1)[:, vw]
            a_w = np.concatenate(wheel_amp)[vw]
            r = np.linalg.norm(pos - tx, axis=2) + np.linalg.norm(pos - rx, axis=2)
            x += (a_w * np.cos(2 * math.pi / LAM * r)).sum(1)
    noise_var = K_BOLTZ * 290 * 10 ** (args.nf_db / 10) * FS / 2
    sig_pow = np.mean(x ** 2)
    x = x + rng.normal(0, math.sqrt(noise_var), N)
    q_max = 2047
    q = np.clip(np.round(x * 0.9 * q_max / np.max(np.abs(x))), -q_max - 1, q_max).astype(np.int16)
    snr_in = 10 * np.log10(sig_pow / noise_var + 1e-30)
    return q, snr_in


# ------------------------------------------------------------------ main
def main():
    import os
    if args.seconds and "DISPLAY" not in os.environ:
        os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
    import pygame

    client = carla.Client(args.host, 2000)
    client.set_timeout(30)
    world = client.get_world()
    if "Town10HD" not in world.get_map().name:
        world = client.load_world("Town10HD_Opt")
    cmap = world.get_map()
    lib = world.get_blueprint_library()
    tm = client.get_trafficmanager()
    original = world.get_settings()
    s = world.get_settings()
    s.synchronous_mode, s.fixed_delta_seconds = True, TICK
    world.apply_settings(s)
    # CARLA 0.9.16 quirk: after any idle gap, one world.tick() advances the server by TWO physics
    # steps (back-to-back ticks advance one). Measure it and size the step so one tick = TICK.
    f_ = []
    for _ in range(5):
        f_.append(world.tick())
        time.sleep(0.02)
    steps = int(round(float(np.median(np.diff(f_)))))
    if steps > 1:
        s.fixed_delta_seconds = TICK / steps
        world.apply_settings(s)
    print(f"CARLA advances {steps} physics step(s) per tick -> step {s.fixed_delta_seconds * 1e3:.1f} ms, "
          f"one tick = {steps * s.fixed_delta_seconds * 1e3:.1f} ms")
    # NOT tm.set_synchronous_mode(True): on CARLA 0.9.16 that makes every world.tick() advance the
    # world by two steps (frame +2), i.e. 102.4 ms per tick and everything at 2x speed. Autopilot
    # works without it.
    tm.set_synchronous_mode(False)

    g = GANTRY.location
    yaw = math.radians(GANTRY.rotation.yaw)
    fwd = carla.Location(math.cos(yaw), math.sin(yaw), 0)
    road_z = cmap.get_waypoint(g + fwd * 15).transform.location.z
    height = g.z - road_z
    d_aim = height / math.tan(math.radians(args.theta))
    aim_wp = lane_at(cmap, g + fwd * d_aim, True)
    aim = vec(aim_wp.transform.location)
    tx = vec(g)
    bore = (aim - tx) / np.linalg.norm(aim - tx)
    road_dir = vec(aim_wp.transform.get_forward_vector())
    theta_inst = math.degrees(math.acos(abs(bore @ road_dir)))
    rx = tx + 0.2 * np.cross(bore, [0, 0, 1]) / np.linalg.norm(np.cross(bore, [0, 0, 1]))
    q_pat = math.log(0.5) / math.log(math.cos(math.radians(args.beam / 2)))   # two-way amplitude exponent
    start_wp = lane_at(cmap, g + fwd * args.start, True) or aim_wp
    start_tf = carla.Transform(start_wp.transform.location + carla.Location(z=0.3), start_wp.transform.rotation)
    # fixed path along the start lane (the one the radar looks at), 2 m steps up to 60 m past the
    # gantry: the constant-speed lane keeping follows it, so the car never drifts into another lane
    lane_path = [start_wp]
    while len(lane_path) * 2.0 < args.start + 60:
        nx = lane_path[-1].next(2.0)
        if not nx:
            break
        same = [w for w in nx if w.lane_id == start_wp.lane_id]
        lane_path.append((same or nx)[0])
    lane_xy = np.array([[w.transform.location.x, w.transform.location.y] for w in lane_path])
    print(f"radar {height:.2f} m above the road, boresight on lane {aim_wp.lane_id} {d_aim:.1f} m ahead, "
          f"installation angle {theta_inst:.1f} deg (sent to the FPGA as {round(theta_inst)}), "
          f"beam {args.beam} deg")

    actors = []
    link = None
    log_rows = []
    spectra_log = {}              # fid -> uint16 bins, saved next to the CSV log
    dash = socket.socket(socket.AF_INET, socket.SOCK_DGRAM) if args.dash_port else None
    try:
        ego = world.spawn_actor(lib.find(args.bp), start_tf)
        actors.append(ego)
        four_wheel = sorted((b for b in lib.filter("vehicle.*") if int(b.get_attribute("number_of_wheels")) == 4),
                            key=lambda b: b.id)
        alpr_aim = lane_at(cmap, g + fwd * 18, True)
        alpr_rot = carla.Rotation(
            pitch=math.degrees(math.atan2(alpr_aim.transform.location.z + 0.5 - g.z,
                                          math.hypot(alpr_aim.transform.location.x - g.x,
                                                     alpr_aim.transform.location.y - g.y))),
            yaw=math.degrees(math.atan2(alpr_aim.transform.location.y - g.y, alpr_aim.transform.location.x - g.x)))
        # (name, transform, attached to the car, field of view)
        VIEWS = [("chase", carla.Transform(carla.Location(x=-6.5, z=2.6), carla.Rotation(pitch=-10)), True, 90),
                 ("driver", carla.Transform(carla.Location(x=0.3, y=-0.35, z=1.3)), True, 90),
                 ("gantry", GANTRY, False, 90),
                 ("ALPR 20 deg", carla.Transform(g, alpr_rot), False, 20)]
        cam_state = {"actor": None, "q": None}

        def set_view(i):
            if cam_state["actor"] is not None:
                cam_state["actor"].stop()
                cam_state["actor"].destroy()
                actors.remove(cam_state["actor"])
            name, tf, attached, fov = VIEWS[i]
            bp = lib.find("sensor.camera.rgb")
            bp.set_attribute("image_size_x", str(int(args.width * args.render_scale)))
            bp.set_attribute("image_size_y", str(int(args.height * args.render_scale)))
            bp.set_attribute("fov", str(fov))
            bp.set_attribute("sensor_tick", f"{0.9 * TICK:.4f}")   # one image per tick, not per physics step
            cam = world.spawn_actor(bp, tf, attach_to=ego) if attached else world.spawn_actor(bp, tf)
            qc = queue.Queue()
            cam.listen(qc.put)
            cam_state.update(actor=cam, q=qc)
            actors.append(cam)

        set_view(0)
        if args.traffic:
            spawns = cmap.get_spawn_points()
            np.random.default_rng(0).shuffle(spawns)
            cars = [b for b in lib.filter("vehicle.*") if int(b.get_attribute("number_of_wheels")) == 4]
            for sp in spawns[:args.traffic * 2]:
                if len(actors) - 2 >= args.traffic:
                    break
                a = world.try_spawn_actor(cars[np.random.randint(len(cars))], sp)
                if a:
                    a.set_autopilot(True, tm.get_port())
                    actors.append(a)

        link = Link()
        pygame.init()
        screen = pygame.display.set_mode((args.width, args.height),
                                         pygame.FULLSCREEN if args.fullscreen else 0)
        S = args.height / 720                  # HUD was laid out for 1280x720: scale it with the window
        def px(v):
            return int(round(v * S))
        pygame.display.set_caption("HIL drive: CARLA -> radar baseband -> Basys 3")
        font = pygame.font.SysFont("dejavusansmono", px(18))
        big = pygame.font.SysFont("dejavusans", px(30), bold=True)
        rec = None
        if args.record:                        # window -> ffmpeg (real-time timestamps, GPU encoder)
            enc = (["-c:v", "h264_nvenc", "-preset", "p5", "-cq", "20"] if "h264_nvenc" in subprocess.run(
                ["ffmpeg", "-hide_banner", "-encoders"], capture_output=True, text=True).stdout
                   else ["-c:v", "libx264", "-preset", "veryfast", "-crf", "20"])
            rec = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-use_wallclock_as_timestamps", "1",
                                    "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{args.width}x{args.height}",
                                    "-i", "-", *enc, "-pix_fmt", "yuv420p", "-fps_mode", "vfr", args.record],
                                   stdin=subprocess.PIPE)
            rec_q = queue.Queue(maxsize=4)
            def rec_writer():
                while True:
                    b = rec_q.get()
                    if b is None:
                        break
                    try:
                        rec.stdin.write(b)
                    except (BrokenPipeError, OSError):
                        break
            rec_thread = threading.Thread(target=rec_writer, daemon=True)
            rec_thread.start()
            print(f"recording the window -> {args.record}")
        clock = pygame.time.Clock()

        models = {}
        snaps = collections.deque(maxlen=64)    # recent (sim time, frame, {actor: matrix})
        t_next_end = None                      # end of the next radar frame (simulation time)
        fps_ema = None
        t_loop = time.perf_counter()
        frame_meta = {}
        hist = collections.deque(maxlen=int(30 / (N / FS)))
        zone_err = []
        sim0 = None
        v_now = carla.Vector3D()
        rng = np.random.default_rng(7)
        view, autopilot, reverse = 0, args.autopilot, False
        steer = 0.0
        if autopilot:
            ego.set_autopilot(True, tm.get_port())
        LS = type("LS", (), {n: int(getattr(carla.VehicleLightState, n)) for n in
                             ("NONE", "Position", "LowBeam", "HighBeam", "Brake", "RightBlinker", "LeftBlinker",
                              "Reverse", "Fog", "Interior")})
        lights = LS.NONE                      # driver-chosen lights (brake/reverse added per tick)
        manual_gear, gear = False, 1
        const_kmh = None                       # Ctrl+W constant-velocity mode
        telemetry = doors_open = False
        show_hud, show_help, show_beam = True, False, False
        weathers = sorted(x for x in dir(carla.WeatherParameters) if x[0].isupper() and x != "Default")
        weather_i = 0
        layers = [("Buildings", carla.MapLayer.Buildings), ("Decals", carla.MapLayer.Decals),
                  ("Foliage", carla.MapLayer.Foliage), ("Ground", carla.MapLayer.Ground),
                  ("ParkedVehicles", carla.MapLayer.ParkedVehicles), ("Particles", carla.MapLayer.Particles),
                  ("Props", carla.MapLayer.Props), ("StreetLights", carla.MapLayer.StreetLights),
                  ("Walls", carla.MapLayer.Walls), ("All", carla.MapLayer.All)]
        layer_i = 0
        recording = False
        note, note_until = "", 0.0

        def notify(msg):
            nonlocal note, note_until
            note, note_until = msg, time.perf_counter() + 2.5
            print(msg)
        fid = 0
        last = None
        t_wall0 = time.perf_counter()
        n_tick = 0
        running = True
        skipped_draw = False
        HELP_W = px(1000)
        def draw_help():
            if not show_help:
                return
            help_lines = [
                "W/S or arrows  throttle / brake        A/D  steer        SPACE  hand-brake",
                "Q  reverse     P  autopilot     M  manual gearbox     , / .  gear down / up",
                "Ctrl+W  constant 60 km/h  (PageUp/PageDown +-10 km/h)",
                "L  next lights   Shift+L  high beam   Z/X  left/right blinker   I  interior light",
                "TAB, N or `  next camera     1-4  chase / driver / gantry / ALPR 20 deg",
                "C / Shift+C  weather     BACKSPACE  other car     O  doors     T  vehicle telemetry",
                "G  draw radar beam     V / Shift+V  pick map layer   B / Shift+B  load / unload it",
                "R  back to the start     Ctrl+R  record simulation (CARLA recorder)",
                "F1  hide/show HUD     H or ?  this help     ESC  quit (writes the log)",
            ]
            hb = pygame.Surface((HELP_W, px(30 + 26 * len(help_lines))), pygame.SRCALPHA)
            hb.fill((15, 18, 24, 225))
            hx, hy = (args.width - HELP_W) // 2, (args.height - hb.get_height()) // 2
            screen.blit(hb, (hx, hy))
            for i, t in enumerate(help_lines):
                screen.blit(font.render(t, True, (230, 232, 238)), (hx + px(16), hy + px(14 + 26 * i)))
        test_keys = [k_ for k_ in args.test_keys.split(",") if k_] if args.test_keys else []
        loop_speeds = [float(x) for x in args.loop.split(",") if x.strip()] if args.loop else []
        loop_i, loop_wait = 0, 0
        def loop_start():
            nonlocal const_kmh, t_next_end, loop_wait
            ego.disable_constant_velocity()
            ego.set_target_velocity(carla.Vector3D())
            # respawn on the lane, already pointing along it (no steering transient)
            d0 = lane_xy[min(4, len(lane_xy) - 1)] - lane_xy[0]
            ego.set_transform(carla.Transform(start_tf.location, carla.Rotation(
                pitch=start_tf.rotation.pitch, yaw=math.degrees(math.atan2(d0[1], d0[0])), roll=0.0)))
            snaps.clear()
            t_next_end = None
            const_kmh = loop_speeds[loop_i % len(loop_speeds)]
            loop_wait = 3                      # let the respawn settle for a few ticks
            print(f"pass {loop_i + 1}: constant {const_kmh:.0f} km/h")   # console only: keeps the HUD clean
        if loop_speeds:
            loop_start()
        while running:
            if loop_speeds:
                if loop_wait > 0:
                    loop_wait -= 1
                    if loop_wait == 0:
                        ego.enable_constant_velocity(carla.Vector3D(const_kmh / 3.6, 0, 0))
                elif ego.get_location().distance(start_tf.location) > args.start + 30:
                    loop_i += 1                # 30 m past the gantry: next pass
                    loop_start()
            if test_keys and n_tick % 15 == 14:                     # scripted key presses (testing)
                k_ = test_keys.pop(0)
                mod = pygame.KMOD_CTRL if k_.startswith("ctrl+") else pygame.KMOD_SHIFT if k_.startswith("shift+") else 0
                name = k_.split("+")[-1]
                pygame.event.post(pygame.event.Event(pygame.KEYDOWN, key=pygame.key.key_code(name), mod=mod))
            for ev in pygame.event.get():
                if ev.type == pygame.QUIT:
                    running = False
                if ev.type != pygame.KEYDOWN:
                    continue
                key, ctrl, shift = ev.key, ev.mod & pygame.KMOD_CTRL, ev.mod & pygame.KMOD_SHIFT
                if key == pygame.K_ESCAPE:
                    running = False
                elif key == pygame.K_w and ctrl:                       # constant velocity 60 km/h
                    if const_kmh is None:
                        const_kmh = 60.0
                        ego.enable_constant_velocity(carla.Vector3D(const_kmh / 3.6, 0, 0))
                        notify("constant velocity 60 km/h (PageUp/PageDown +-10)")
                    else:
                        const_kmh = None
                        ego.disable_constant_velocity()
                        notify("constant velocity off")
                elif key in (pygame.K_PAGEUP, pygame.K_PAGEDOWN) and const_kmh is not None:
                    const_kmh = max(10.0, const_kmh + (10 if key == pygame.K_PAGEUP else -10))
                    ego.enable_constant_velocity(carla.Vector3D(const_kmh / 3.6, 0, 0))
                    notify(f"constant velocity {const_kmh:.0f} km/h")
                elif key == pygame.K_r and ctrl:                       # CARLA recorder
                    if not recording:
                        path = str(HERE / "hil_drive_recording.log")
                        client.start_recorder(path, True)
                        notify(f"recording simulation -> {path}")
                    else:
                        client.stop_recorder()
                        notify("recorder stopped (replay: PythonAPI/examples/start_replaying.py)")
                    recording = not recording
                elif key == pygame.K_r:                                 # back to the start
                    ego.set_autopilot(False)
                    autopilot = False
                    if const_kmh is not None:
                        ego.disable_constant_velocity()
                        const_kmh = None
                    ego.set_target_velocity(carla.Vector3D())
                    ego.set_transform(start_tf)
                    snaps.clear()
                    t_next_end = None
                    notify("reset to the start")
                elif key in (pygame.K_TAB, pygame.K_n, pygame.K_BACKQUOTE):
                    view = (view + 1) % len(VIEWS)
                    set_view(view)
                    notify(f"camera: {VIEWS[view][0]}")
                elif pygame.K_1 <= key <= pygame.K_1 + len(VIEWS) - 1:
                    view = key - pygame.K_1
                    set_view(view)
                    notify(f"camera: {VIEWS[view][0]}")
                elif key == pygame.K_c:                                 # weather
                    weather_i = (weather_i + (-1 if shift else 1)) % len(weathers)
                    world.set_weather(getattr(carla.WeatherParameters, weathers[weather_i]))
                    notify(f"weather: {weathers[weather_i]}")
                elif key == pygame.K_BACKSPACE:                         # change vehicle
                    tf = ego.get_transform()
                    bp = four_wheel[np.random.randint(len(four_wheel))]
                    if bp.has_attribute("color"):
                        bp.set_attribute("color", str(np.random.choice(bp.get_attribute("color").recommended_values)))
                    if cam_state["actor"] is not None and VIEWS[view][2]:   # camera rides on the old car
                        cam_state["actor"].stop()
                        cam_state["actor"].destroy()
                        actors.remove(cam_state["actor"])
                        cam_state["actor"] = None
                    actors.remove(ego)
                    models.pop(ego.id, None)
                    ego.destroy()
                    new = None
                    for cand in (carla.Transform(tf.location + carla.Location(z=0.5), tf.rotation),
                                 carla.Transform(tf.location + carla.Location(z=2.0), tf.rotation), start_tf):
                        new = world.try_spawn_actor(bp, cand)
                        if new is not None:
                            break
                    if new is None:                                   # should not happen: fall back
                        new = world.spawn_actor(lib.find(args.bp), start_tf)
                    ego = new
                    actors.append(ego)
                    if cam_state["actor"] is None:
                        set_view(view)
                    if autopilot:
                        ego.set_autopilot(True, tm.get_port())
                    const_kmh, doors_open, telemetry = None, False, False
                    snaps.clear()
                    t_next_end = None
                    src = car_surfaces.load(ego.type_id) is not None
                    notify(f"vehicle: {ego.type_id} ({'scanned surface' if src else 'box model'})")
                elif key == pygame.K_q:
                    reverse = not reverse
                    if manual_gear:
                        gear = -1 if reverse else 1
                elif key == pygame.K_p:
                    autopilot = not autopilot
                    ego.set_autopilot(autopilot, tm.get_port())
                    notify(f"autopilot {'on' if autopilot else 'off'}")
                elif key == pygame.K_m:
                    manual_gear = not manual_gear
                    gear = 1
                    notify(f"{'manual' if manual_gear else 'automatic'} transmission")
                elif key == pygame.K_COMMA and manual_gear:
                    gear = max(-1, gear - 1)
                elif key == pygame.K_PERIOD and manual_gear:
                    gear = min(6, gear + 1)
                elif key == pygame.K_l and shift:
                    lights ^= LS.HighBeam
                elif key == pygame.K_l:                                 # off -> position -> low beam -> fog -> off
                    if not lights & LS.Position:
                        lights |= LS.Position
                    elif not lights & LS.LowBeam:
                        lights |= LS.LowBeam
                    elif not lights & LS.Fog:
                        lights |= LS.Fog
                    else:
                        lights &= ~(LS.Position | LS.LowBeam | LS.Fog)
                elif key == pygame.K_z:
                    lights ^= LS.LeftBlinker
                elif key == pygame.K_x:
                    lights ^= LS.RightBlinker
                elif key == pygame.K_i:
                    lights ^= LS.Interior
                elif key == pygame.K_o:
                    doors_open = not doors_open
                    (ego.open_door if doors_open else ego.close_door)(carla.VehicleDoor.All)
                elif key == pygame.K_t:
                    telemetry = not telemetry
                    ego.show_debug_telemetry(telemetry)
                elif key == pygame.K_g:
                    show_beam = not show_beam
                    notify(f"radar beam drawing {'on' if show_beam else 'off'}")
                elif key == pygame.K_v:
                    layer_i = (layer_i + (-1 if shift else 1)) % len(layers)
                    notify(f"map layer selected: {layers[layer_i][0]} (B load, Shift+B unload)")
                elif key == pygame.K_b:
                    name, layer = layers[layer_i]
                    (world.unload_map_layer if shift else world.load_map_layer)(layer)
                    notify(f"map layer {name} {'unloaded' if shift else 'loaded'}")
                elif key == pygame.K_F1:
                    show_hud = not show_hud
                elif key == pygame.K_h or (key == pygame.K_SLASH and shift):
                    show_help = not show_help
            k = pygame.key.get_pressed()
            braking = bool(k[pygame.K_s] or k[pygame.K_DOWN])
            if not autopilot:
                target = (-1 if (k[pygame.K_a] or k[pygame.K_LEFT]) else 0) + \
                         (1 if (k[pygame.K_d] or k[pygame.K_RIGHT]) else 0)
                steer += (0.5 * target - steer) * 0.25
                if const_kmh is not None and target == 0:
                    # constant-velocity mode pushes the car along its own heading only, so without
                    # steering it drifts off the road: follow the lane centre 10 m ahead (pure pursuit)
                    etf = ego.get_transform()
                    i_ = int(np.argmin(np.hypot(lane_xy[:, 0] - etf.location.x, lane_xy[:, 1] - etf.location.y)))
                    if i_ + 5 < len(lane_xy):                   # aim 10 m ahead on the radar's lane
                        tx_, ty_ = lane_xy[i_ + 5]
                    else:                                       # past the path: plain lane following
                        wp_ = cmap.get_waypoint(etf.location, project_to_road=True)
                        nx_ = wp_.next(10.0) if wp_ else []
                        tx_, ty_ = (nx_[0].transform.location.x, nx_[0].transform.location.y) if nx_ \
                            else (etf.location.x + math.cos(math.radians(etf.rotation.yaw)),
                                  etf.location.y + math.sin(math.radians(etf.rotation.yaw)))
                    if True:
                        err = math.atan2(ty_ - etf.location.y, tx_ - etf.location.x) - math.radians(etf.rotation.yaw)
                        err = (err + math.pi) % (2 * math.pi) - math.pi
                        steer = float(np.clip(0.8 * err, -0.3, 0.3))
                ctl = carla.VehicleControl(
                    throttle=1.0 if (k[pygame.K_w] or k[pygame.K_UP]) and not pygame.key.get_mods() & pygame.KMOD_CTRL
                    else 0.0, brake=1.0 if braking else 0.0,
                    steer=steer, hand_brake=bool(k[pygame.K_SPACE]), reverse=reverse)
                if manual_gear:
                    ctl.manual_gear_shift, ctl.gear = True, gear
                    ctl.reverse = gear < 0
                ego.apply_control(ctl)
            ls = lights | (LS.Brake if braking else LS.NONE) | (LS.Reverse if reverse else LS.NONE)
            ego.set_light_state(carla.VehicleLightState(ls))
            if show_beam and n_tick % 8 == 0:                          # radar boresight + beam edges
                dbg = world.debug
                g_loc = carla.Location(*tx)
                ends = [aim]
                side = np.cross(bore, [0, 0, 1])
                side /= np.linalg.norm(side)
                h = math.tan(math.radians(args.beam / 2))
                for sx, sz in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    d_ = bore + h * (sx * side + sz * np.cross(side, bore))
                    t_ = (road_z - tx[2]) / d_[2] if d_[2] < -1e-3 else 60.0
                    ends.append(tx + d_ * min(t_, 60.0))
                for j, e_ in enumerate(ends):
                    dbg.draw_line(g_loc, carla.Location(*e_), thickness=0.06 if j == 0 else 0.03,
                                  color=carla.Color(255, 80, 0) if j == 0 else carla.Color(255, 200, 0),
                                  life_time=0.45)
                dbg.draw_point(carla.Location(*aim), size=0.15, color=carla.Color(255, 80, 0), life_time=0.45)

            frame = world.tick()
            n_tick += 1
            # positions AND their simulation time from the same world snapshot, so the motion is
            # right even if CARLA advanced more than one step since our last tick
            snapshot = world.get_snapshot()
            for a in world.get_actors().filter("vehicle.*"):
                if a.id not in models:
                    models[a.id] = CarModel(a)
            snap = {}
            for aid in models:
                s_ = snapshot.find(aid)
                if s_ is not None:
                    snap[aid] = np.array(s_.get_transform().get_matrix())
            ego_s = snapshot.find(ego.id)
            if ego_s is not None:
                v_now = ego_s.get_velocity()
            sim_now = snapshot.timestamp.elapsed_seconds
            if sim0 is None:
                sim0 = sim_now
            if not snaps or snapshot.frame != snaps[-1][1]:
                snaps.append((sim_now, snapshot.frame, snap))
            if t_next_end is None:
                t_next_end = sim_now + N / FS
            # radar frames = consecutive 102.4 ms blocks of simulation time, like a real ADC; build
            # every block the simulation has passed (independent of the display tick rate)
            while snaps and snaps[-1][0] >= t_next_end - 1e-6:
                t_end = t_next_end
                t_start = t_end - N / FS
                t_next_end += N / FS
                nodes = frame_nodes(snaps, t_start, t_end)
                if nodes is None or not all(ego.id in d for _, _, d in nodes):
                    continue
                T = np.array([t_ for t_, _, _ in nodes])
                q, snr_in = synth_frame(nodes, t_end, models, tx, rx, bore, q_pat, rng)
                # truth over exactly the radar frame, same interpolation as the radar
                Wt = lagrange(T, np.array([t_start, (t_start + t_end) / 2, t_end]))
                P = np.einsum("jn,jk->nk", Wt, np.stack([d[ego.id][:3, 3] for _, _, d in nodes]))
                v = (P[2] - P[0]) / (N / FS)
                pm = P[1]
                los = (tx - pm) / np.linalg.norm(tx - pm)
                speed = np.linalg.norm(v)
                cos_psi = float(v @ los / speed) if speed > 0.1 else 1.0
                Ma, Mb = nodes[0][2][ego.id], nodes[-1][2][ego.id]
                dyaw = math.degrees(math.atan2(Mb[1, 0], Mb[0, 0]) - math.atan2(Ma[1, 0], Ma[0, 0]))
                yaw_rate = ((dyaw + 180) % 360 - 180) / (T[-1] - T[0])
                # angle sent to the FPGA: --angle track = the car's actual angle to the radar line of
                # sight this frame (what camera tracking provides), so the FPGA's own cos correction
                # gives the final speed (the number on its 7-segment display); fixed = installation angle
                if args.angle == "track":
                    ang = min(89, round(math.degrees(math.acos(min(1.0, abs(cos_psi))))))
                else:
                    ang = round(theta_inst)
                pkt = hil.pack_radar_frame(q, frame_id=fid & 0xFFFF, fs_hz=FS, adc_bits=12,
                                           angle_deg=ang,
                                           reserved=0 if args.no_spectrum else fspec.REQ_SPECTRUM)
                link.send(fid & 0xFFFF, pkt, q, ang)
                frame_meta[fid & 0xFFFF] = dict(fid=fid, t=t_end, true_kmh=speed * 3.6,
                                               radial_kmh=speed * 3.6 * cos_psi, cos_psi=cos_psi,
                                               dist=float(np.linalg.norm(tx - pm)), snr_in=snr_in,
                                               x=pm[0], y=pm[1], sim_dt_ms=(T[-1] - T[0]) * 1e3,
                                               yaw_rate=yaw_rate, angle_sent=ang)
                fid += 1
            now_ = time.perf_counter()
            fps_ema = 1 / max(1e-6, now_ - t_loop) if fps_ema is None else 0.9 * fps_ema + 0.1 / max(1e-6, now_ - t_loop)
            t_loop = now_

            # newest answered frame
            t_now = time.perf_counter()
            done = [f for f in frame_meta if f in link.replies and "fpga_kmh" not in frame_meta[f]
                    and (args.no_spectrum or f in link.spectra or t_now - link.replies[f][0] > 0.06)]
            for f in sorted(done):
                t_rx, p = link.replies[f]
                m = frame_meta[f]
                m["fpga_kmh"] = p["speed_kmh"]
                m["valid"] = bool(p["target_valid"])
                m["snr_fpga"] = p["snr_db"]
                m["peak_bin"] = p.get("peak_bin", float("nan"))
                m["theta_inst"] = m["angle_sent"]
                m["status"] = p.get("status_raw", 0)
                sp = link.spectra.get(f)
                m["spec_src"] = sp[2] if sp else "none"
                if sp:
                    spectra_log[m["fid"]] = sp[1]
                m["latency_ms"] = (t_rx - link.sent.get(f, t_rx)) * 1e3
                # camera-cued angle correction: FPGA used the fixed installation angle; the radar
                # sees |radial speed|, so approaching (front) and receding (rear) cars both work
                ac = abs(m["cos_psi"])
                if args.angle == "track":                   # the FPGA already applied this frame's angle
                    m["corrected_kmh"] = p["speed_kmh"]
                else:
                    c_inst = math.cos(math.radians(round(theta_inst)))
                    m["corrected_kmh"] = p["speed_kmh"] * c_inst / ac if ac > 0.25 else float("nan")
                # measurement zone, decided from what the camera knows (car position + heading):
                # car moving along the radar's line of sight, not right under the gantry, and a
                # reading above the bottom of the FPGA search band (15 km/h)
                if not m["valid"]:
                    m["zone"] = "no target"
                elif p["speed_kmh"] < MIN_KMH:
                    m["zone"] = "below 15 km/h"
                elif ac < MIN_COS or m["dist"] < MIN_DIST:
                    m["zone"] = "crossing the beam"
                elif abs(m["yaw_rate"]) > MAX_YAW_RATE:
                    m["zone"] = "turning"
                else:
                    m["zone"] = "ok"
                m["in_zone"] = m["zone"] == "ok" and m["true_kmh"] > 1
                if m["in_zone"]:
                    m["err_pct"] = 100 * (m["corrected_kmh"] - m["true_kmh"]) / m["true_kmh"]
                    zone_err.append(abs(m["err_pct"]))
                hist.append((m["t"], m["true_kmh"], m["fpga_kmh"] if m["valid"] else float("nan"),
                             m["corrected_kmh"] if m["in_zone"] else float("nan")))
                log_rows.append(m)
                last = m
                if dash is not None:
                    msg = {k: (None if isinstance(v, float) and math.isnan(v) else v) for k, v in m.items()
                           if isinstance(v, (int, float, str, bool))}
                    msg.update(lost=max(0, fid - 3 - len(link.replies)),
                               bad=link.bad, fake=bool(args.fake_fpga), fps=fps_ema or 0.0,
                               bins=sp[1].tolist() if sp else None)
                    try:
                        dash.sendto(json.dumps(msg).encode(), ("127.0.0.1", args.dash_port))
                    except OSError:
                        pass

            # ---- draw (when the loop is behind real time, e.g. a 2K window, skip every other
            # redraw so the simulation and the FPGA frame stream stay in real time)
            if t_wall0 + (sim_now - sim0) - time.perf_counter() < -0.5 * TICK and not skipped_draw:
                skipped_draw = True
                if args.seconds and sim_now - sim0 >= args.seconds:
                    running = False
                continue
            skipped_draw = False
            qc = cam_state["q"]
            img = None
            while True:
                try:
                    im = qc.get(timeout=0.5)
                except queue.Empty:
                    break
                if im.frame >= frame:
                    img = im
                    break
            if img is not None:
                # CARLA image is BGRA: wrap it without copying (make_surface on a 2K array cost ~12 ms)
                surf_ = pygame.image.frombuffer(bytes(img.raw_data), (img.width, img.height), "BGRA")
                if surf_.get_size() != (args.width, args.height):
                    surf_ = pygame.transform.scale(surf_, (args.width, args.height))
                screen.blit(surf_, (0, 0))
            true_now = 3.6 * math.sqrt(v_now.x ** 2 + v_now.y ** 2 + v_now.z ** 2)
            if time.perf_counter() < note_until:
                t_ = big.render(note, True, (255, 255, 255))
                bg_ = pygame.Surface((t_.get_width() + px(24), t_.get_height() + px(12)), pygame.SRCALPHA)
                bg_.fill((15, 18, 24, 210))
                x_ = (args.width - bg_.get_width()) // 2
                screen.blit(bg_, (x_, px(60)))
                screen.blit(t_, (x_ + px(12), px(66)))
            if not show_hud:
                draw_help()
                pygame.display.flip()
                lag = t_wall0 + (sim_now - sim0) - time.perf_counter()
                if lag > 0:
                    time.sleep(lag)
                if args.seconds and sim_now - sim0 >= args.seconds:
                    running = False
                continue
            panel = pygame.Surface((px(470), px(226)), pygame.SRCALPHA)
            panel.fill((15, 18, 24, 200))
            screen.blit(panel, (px(12), px(12)))
            screen.blit(big.render(f"car  {true_now:6.1f} km/h", True, (235, 235, 235)), (px(24), px(20)))
            if last is not None:
                if last["in_zone"]:
                    screen.blit(big.render(f"radar{last['corrected_kmh']:6.1f} km/h", True, (90, 210, 120)), (px(24), px(56)))
                    screen.blit(font.render(f"{last['err_pct']:+5.1f}%", True, (90, 210, 120)), (px(400), px(66)))
                else:
                    screen.blit(big.render(f"radar  ({last['zone']})", True, (150, 150, 150)), (px(24), px(56)))
                med = sorted(zone_err)[len(zone_err) // 2] if zone_err else float("nan")
                lines = [
                    (f"FPGA (angle {last['angle_sent']} deg)  " if args.angle == "track" else f"FPGA raw (fixed {round(theta_inst)} deg) ") + (f"{last['fpga_kmh']:6.1f} km/h" if last["valid"] else "    -"),
                    f"in-zone frames {len(zone_err)}  median |err| {med:4.1f}%",
                    f"distance {last['dist']:5.1f} m   SNR in {last['snr_in']:5.1f} dB",
                    f"FPGA SNR {last['snr_fpga']:5.1f} dB   latency {last['latency_ms']:5.1f} ms",
                    f"frames {fid}  replies {len(link.replies)}  lost {max(0, fid - 3 - len(link.replies))}",
                ]
                for i, t in enumerate(lines):
                    screen.blit(font.render(t, True, (210, 215, 225)), (px(24), px(100 + 24 * i)))
            mode = "AUTOPILOT" if autopilot else ("REVERSE" if reverse else "manual")
            if manual_gear:
                mode += f" gear {'R' if gear < 0 else 'N' if gear == 0 else gear}"
            if const_kmh is not None:
                mode += f" const {const_kmh:.0f}"
            if recording:
                mode += " REC"
            sim_rate = (sim_now - sim0) / max(1e-6, time.perf_counter() - t_wall0)
            # (status line "mode / camera / fps / sim rate / port" left out of the HUD on purpose)
            # speed history plot (off by default; plots are made from the CSV log afterwards)
            if args.plot:
                W, H, X0, Y0 = px(470), px(150), px(12), args.height - px(162)
                plot = pygame.Surface((W, H), pygame.SRCALPHA)
                plot.fill((15, 18, 24, 200))
                screen.blit(plot, (X0, Y0))
                if len(hist) > 1:
                    t_end = hist[-1][0]
                    ymax = max(60.0, max(h[1] for h in hist) * 1.15)
                    for idx, colr in ((1, (235, 235, 235)), (2, (255, 170, 60)), (3, (90, 210, 120))):
                        # FPGA dots more than +-15 % off the true speed (car edges, entering/leaving the
                        # beam) are left out of the plot; they are still in the log
                        pts = [(X0 + W - (t_end - h[0]) / 30 * W, Y0 + H - px(8) - h[idx] / ymax * (H - px(16)))
                               for h in hist if not math.isnan(h[idx])
                               and (idx != 2 or (h[1] > 1 and abs(h[2] - h[1]) <= 0.15 * h[1]))]
                        for pnt in pts if idx > 1 else []:
                            pygame.draw.circle(screen, colr, (int(pnt[0]), int(pnt[1])), max(2, px(2)))
                        if idx == 1 and len(pts) > 1:
                            pygame.draw.lines(screen, colr, False, pts, max(2, px(2)))
                lx = X0 + px(8)
                for word, colr in (("last 30 s:", (180, 185, 195)), ("car", (235, 235, 235)),
                                   ("FPGA", (255, 170, 60)), ("radar (in zone)", (90, 210, 120))):
                    surf = font.render(word, True, colr)
                    screen.blit(surf, (lx, Y0 + px(4)))
                    lx += surf.get_width() + px(12)
            screen.blit(font.render("H = all keys   TAB camera   BACKSPACE car   Ctrl+W 60 km/h   R reset   ESC quit",
                                    True, (230, 230, 230)), (px(500), args.height - px(26)))
            draw_help()
            pygame.display.flip()
            if rec is not None:
                try:
                    rec_q.put_nowait(pygame.image.tobytes(screen, "RGB"))
                except queue.Full:
                    pass                       # encoder busy: drop this frame rather than stall the loop

            # real-time pacing: one tick per 51.2 ms of wall time
            lag = t_wall0 + (sim_now - sim0) - time.perf_counter()
            if lag > 0:
                time.sleep(lag)
            if args.seconds and sim_now - sim0 >= args.seconds:
                running = False
        if sim0 is not None:
            print(f"simulation ran at x{(sim_now - sim0) / max(1e-6, time.perf_counter() - t_wall0):.2f} real time, "
                  f"display {fps_ema or 0:.1f} fps")
        if args.screenshot:
            pygame.image.save(screen, args.screenshot)
        if rec is not None:
            rec_q.put(None)
            rec_thread.join(timeout=5)
            rec.stdin.close()
            rec.wait(timeout=30)
            print(f"video -> {args.record}")
    finally:
        if link:
            time.sleep(0.3)
            link.close()
        if log_rows:
            keys = ["fid", "t", "true_kmh", "radial_kmh", "fpga_kmh", "corrected_kmh", "valid", "zone", "err_pct",
                    "snr_in", "snr_fpga", "latency_ms", "dist", "cos_psi", "yaw_rate", "x", "y", "sim_dt_ms",
                    "peak_bin", "status", "spec_src", "theta_inst"]
            with open(args.log, "w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=keys, extrasaction="ignore")
                w.writeheader()
                w.writerows(log_rows)
            if spectra_log:
                fids = sorted(spectra_log)
                np.savez_compressed(str(Path(args.log).with_suffix(".spectra.npz")), fid=np.array(fids),
                                    bins=np.stack([spectra_log[k] for k in fids]))
            zs = collections.Counter(r.get("zone") for r in log_rows)
            print(f"{len(log_rows)} frames answered: " + ", ".join(f"{k} {v}" for k, v in zs.items()) +
                  f"; log -> {args.log}")
            e = np.array([r["err_pct"] for r in log_rows if "err_pct" in r])
            if len(e):
                print(f"in-zone speed error: mean {e.mean():+.2f}%, median |e| {np.median(abs(e)):.2f}%, "
                      f"p95 |e| {np.percentile(abs(e), 95):.2f}%  ({len(e)} frames)")
        client.apply_batch([carla.command.DestroyActor(a) for a in actors])
        world.apply_settings(original)
        tm.set_synchronous_mode(False)
        try:
            import pygame
            pygame.quit()
        except Exception:
            pass


if __name__ == "__main__":
    main()
