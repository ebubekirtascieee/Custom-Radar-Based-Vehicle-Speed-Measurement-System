"""Live dashboard for the CARLA -> Basys 3 radar HIL: what the FPGA computes, frame by frame.

    python hil_dashboard.py                       # listen for hil_drive.py on UDP 5600
    python hil_dashboard.py --fullscreen          # demo: put it on the second screen
    python hil_dashboard.py --replay hil_drive_log.csv   # replay a saved run (needs .spectra.npz next to it)

Panels: the FPGA's own FFT power bins (packet C from fpga/rtl/Spectrum_Tx.v) with the FPGA peak and the
true Doppler bin from CARLA, a waterfall of the last frames, speed vs time, the speed-error histogram
against the +-3 km/h band, and the link/telemetry status.  When hil_drive runs with --fake-fpga the bins
come from the PC model instead (labelled).

Keys: S screenshot (PNG next to the log / in results/), C clear statistics, F fullscreen, SPACE pause, ESC quit.
"""
import argparse
import collections
import csv
import json
import math
import socket
import time
from pathlib import Path

import numpy as np
import pygame

import fpga_spectrum as fspec

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--port", type=int, default=5600)
ap.add_argument("--width", type=int, default=1600)
ap.add_argument("--height", type=int, default=900)
ap.add_argument("--fullscreen", action="store_true")
ap.add_argument("--display", type=int, default=0, help="monitor index for the window")
ap.add_argument("--fc", type=float, default=2.45e9)
ap.add_argument("--bin-min", type=int, default=6, help="FPGA detector search band (Main.v DET1 BIN_MIN)")
ap.add_argument("--bin-max", type=int, default=126, help="... BIN_MAX")
ap.add_argument("--band", type=float, default=3.0, help="allowed error band, km/h (OIML R 91: 3 km/h up to 100 km/h)")
ap.add_argument("--replay", default="", help="hil_drive CSV log to play back instead of listening")
ap.add_argument("--replay-rate", type=float, default=1.0)
ap.add_argument("--shots", default="", help="folder for S screenshots (default: results/ next to this script)")
ap.add_argument("--screenshot", default="", help="replay: save this PNG at the end (or at --at) and quit")
ap.add_argument("--at", type=int, default=-1, help="replay: stop at this frame id (for report figures)")
args = ap.parse_args()

LAM = 299792458.0 / args.fc
KMH_PER_BIN = fspec.DF * LAM / 2 * 3.6          # radial km/h per FFT bin (2.15 at 2.45 GHz)
WATERFALL = 150                                  # frames kept (~15 s at 102.4 ms)

BG = (14, 17, 23)
PANEL = (24, 29, 38)
GRID = (52, 60, 74)
TEXT = (222, 226, 234)
MUTED = (140, 148, 162)
WHITE = (240, 240, 240)
ORANGE = (255, 170, 60)
GREEN = (90, 210, 120)
RED = (235, 85, 80)
BLUE = (100, 170, 255)


def viridis_lut():
    try:
        from matplotlib import colormaps
        c = colormaps["viridis"](np.linspace(0, 1, 256))[:, :3]
    except Exception:
        t = np.linspace(0, 1, 256)[:, None]
        c = np.hstack([t, t ** 0.7, 0.4 + 0.2 * t])
    return (c * 255).astype(np.uint8)


LUT = viridis_lut()


# ------------------------------------------------------------------ data sources
class UdpSource:
    def __init__(self, port):
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.bind(("127.0.0.1", port))
        self.s.setblocking(False)

    def poll(self):
        out = []
        while True:
            try:
                data, _ = self.s.recvfrom(65536)
            except BlockingIOError:
                return out
            try:
                out.append(json.loads(data))
            except ValueError:
                pass


class ReplaySource:
    """Plays a hil_drive log back at its own frame times."""

    def __init__(self, path, rate):
        rows = list(csv.DictReader(open(path)))
        npz = Path(path).with_suffix(".spectra.npz")
        spec = {}
        if npz.exists():
            z = np.load(npz)
            spec = {int(f): b for f, b in zip(z["fid"], z["bins"])}
        self.msgs = []
        for r in rows:
            m = {}
            for k, v in r.items():
                if v in ("", None):
                    m[k] = None
                elif v in ("True", "False"):
                    m[k] = v == "True"
                else:
                    try:
                        m[k] = float(v)
                        if not math.isfinite(m[k]):
                            m[k] = None
                    except ValueError:
                        m[k] = v
            m["fid"] = int(m["fid"])
            b = spec.get(m["fid"])
            m["bins"] = b.tolist() if b is not None else None
            m["in_zone"] = m.get("zone") == "ok" and (m.get("true_kmh") or 0) > 1
            self.msgs.append(m)
        self.rate = rate
        self.i = 0
        self.t0 = None

    def poll(self):
        if not self.msgs:
            return []
        now = time.perf_counter()
        if self.t0 is None:
            self.t0 = now - self.msgs[0]["t"] / self.rate
        out = []
        while self.i < len(self.msgs) and self.msgs[self.i]["t"] / self.rate <= now - self.t0:
            out.append(self.msgs[self.i])
            self.i += 1
        return out

    @property
    def finished(self):
        return self.i >= len(self.msgs)


# ------------------------------------------------------------------ drawing helpers
def panel(screen, rect, title, font):
    pygame.draw.rect(screen, PANEL, rect, border_radius=6)
    screen.blit(font.render(title, True, MUTED), (rect[0] + 12, rect[1] + 8))
    return pygame.Rect(rect[0] + 56, rect[1] + 56, rect[2] - 72, rect[3] - 88)   # plot area (legend row above)


def dashed_vline(screen, col, x, y0, y1, dash=7):
    for y in range(int(y0), int(y1), dash * 2):
        pygame.draw.line(screen, col, (x, y), (x, min(y + dash, y1)), 2)


def nice_step(span, n=5):
    raw = span / n
    mag = 10 ** math.floor(math.log10(raw))
    for m in (1, 2, 2.5, 5, 10):
        if raw <= m * mag:
            return m * mag
    return 10 * mag


def fmt(v, f="{:6.1f}", none="  --"):
    return none if v is None or (isinstance(v, float) and math.isnan(v)) else f.format(v)


def main():
    pygame.init()
    flags = pygame.FULLSCREEN if args.fullscreen else pygame.RESIZABLE
    size = (0, 0) if args.fullscreen else (args.width, args.height)
    screen = pygame.display.set_mode(size, flags, display=args.display)
    pygame.display.set_caption("Radar HIL dashboard: Basys 3 FPGA DSP")
    f_s = pygame.font.SysFont("dejavusans", 15)
    f_m = pygame.font.SysFont("dejavusans", 19)
    f_mono = pygame.font.SysFont("dejavusansmono", 17)
    f_b = pygame.font.SysFont("dejavusans", 32, bold=True)
    f_t = pygame.font.SysFont("dejavusans", 22, bold=True)
    clock = pygame.time.Clock()

    src = ReplaySource(args.replay, args.replay_rate) if args.replay else UdpSource(args.port)
    shots = Path(args.shots) if args.shots else Path(__file__).resolve().parent / "results"

    last = None
    bins_db = None
    wf = collections.deque(maxlen=WATERFALL)        # (fid, dB array or None, fpga peak bin, true bin)
    hist = collections.deque(maxlen=400)            # (t, true, fpga raw, corrected in zone)
    errs, lats = [], []
    db_top = None
    db_floor = None
    n_frames = 0
    paused = False
    t_last_msg = 0.0
    running = True
    while running:
        for e in pygame.event.get():
            if e.type == pygame.QUIT:
                running = False
            elif e.type == pygame.KEYDOWN:
                if e.key == pygame.K_ESCAPE:
                    running = False
                elif e.key == pygame.K_SPACE:
                    paused = not paused
                elif e.key == pygame.K_c:
                    errs.clear(); lats.clear(); hist.clear(); wf.clear(); n_frames = 0
                elif e.key == pygame.K_f:
                    pygame.display.toggle_fullscreen()
                elif e.key == pygame.K_s:
                    shots.mkdir(parents=True, exist_ok=True)
                    p = shots / time.strftime("dashboard_%Y%m%d_%H%M%S.png")
                    pygame.image.save(screen, str(p))
                    print("screenshot ->", p)

        msgs = src.poll()
        if paused:
            msgs = []
        for m in msgs:
            n_frames += 1
            t_last_msg = time.perf_counter()
            last = m
            db = fspec.to_db(m["bins"]) if m.get("bins") else None
            if db is not None:
                bins_db = db
                top = float(np.max(db))
                db_top = top if db_top is None else max(top, db_top - 0.3)      # slow decay
                fl = float(np.median(db[args.bin_min:args.bin_max + 1]))
                db_floor = fl if db_floor is None else 0.9 * db_floor + 0.1 * fl
            true_bin = (m.get("radial_kmh") or 0) / KMH_PER_BIN
            pk = m.get("peak_bin") if m.get("valid") else None
            if pk is not None and not math.isfinite(pk):
                pk = None
            wf.append((m["fid"], db, pk, abs(true_bin)))
            corr = m.get("corrected_kmh") if m.get("in_zone") else None
            hist.append((m.get("t") or 0, m.get("true_kmh"), m.get("fpga_kmh") if m.get("valid") else None, corr))
            if m.get("in_zone") and corr is not None and m.get("true_kmh") is not None:
                errs.append(corr - m["true_kmh"])
            if m.get("latency_ms") is not None:
                lats.append(m["latency_ms"])

        W, H = screen.get_size()
        screen.fill(BG)
        gap = 12

        # ---- header
        fake = bool(last and last.get("fake"))
        src_txt = ("REPLAY  " if args.replay else "") + (
            "bins: PC model (no board)" if fake or (last and last.get("spec_src") == "model")
            else "bins: FPGA (Basys 3, packet C)" if last and last.get("spec_src") == "fpga"
            else "bins: not received")
        src_col = ORANGE if "model" in src_txt else GREEN if "FPGA" in src_txt else RED
        screen.blit(f_t.render("CW Doppler radar HIL  -  CARLA  >  baseband  >  UART  >  Basys 3 DSP", True, TEXT),
                    (gap + 4, 10))
        badge = f_m.render(src_txt, True, BG)
        bx = W - badge.get_width() - 30
        pygame.draw.rect(screen, src_col, (bx - 10, 8, badge.get_width() + 20, 30), border_radius=15)
        screen.blit(badge, (bx, 12))
        live = time.perf_counter() - t_last_msg < 1.0
        screen.blit(f_s.render("live" if live else "waiting for hil_drive.py ..." if not args.replay else "", True,
                               GREEN if live else MUTED), (bx - 10 - 230, 15))

        top_y = 48
        col_w = int(W * 0.66)
        r_spec = (gap, top_y, col_w - gap, int(H * 0.42))
        r_info = (col_w + gap, top_y, W - col_w - 2 * gap, int(H * 0.42))
        r_wf = (gap, top_y + r_spec[3] + gap, W - 2 * gap, int(H * 0.22))
        y3 = r_wf[1] + r_wf[3] + gap
        r_spd = (gap, y3, col_w - gap, H - y3 - gap)
        r_err = (col_w + gap, y3, W - col_w - 2 * gap, H - y3 - gap)

        # ---- spectrum
        a = panel(screen, r_spec, "FFT power per bin (what the FPGA sees)", f_s)
        nb = len(bins_db) if bins_db is not None else 128
        if bins_db is not None and db_top is not None:
            lo = min(db_floor - 15, db_top - 30)
            bw = a.w / nb
            # search band
            x0 = a.x + args.bin_min * bw
            x1 = a.x + (args.bin_max + 1) * bw
            band = pygame.Surface((x1 - x0, a.h), pygame.SRCALPHA)
            band.fill((80, 120, 200, 28))
            screen.blit(band, (x0, a.y))
            for d in np.arange(math.ceil(lo / 10) * 10, db_top + 1, 10):
                y = a.bottom - (d - lo) / (db_top - lo) * a.h
                pygame.draw.line(screen, GRID, (a.x, y), (a.right, y), 1)
                screen.blit(f_s.render(f"{d:.0f}", True, MUTED), (a.x - 40, y - 9))
            screen.blit(f_s.render("dB", True, MUTED), (a.x - 44, a.y - 26))
            for k in range(nb):
                v = (bins_db[k] - lo) / (db_top - lo)
                if v <= 0:
                    continue
                h = min(1.0, v) * a.h
                col = (200, 205, 215) if args.bin_min <= k <= args.bin_max else (110, 115, 125)
                pygame.draw.rect(screen, col, (a.x + k * bw + 1, a.bottom - h, max(1, bw - 2), h))
            if last is not None:
                tb = abs((last.get("radial_kmh") or 0) / KMH_PER_BIN)
                if tb < nb:
                    dashed_vline(screen, WHITE, a.x + (tb + 0.5) * bw, a.y, a.bottom)
                if last.get("valid") and last.get("peak_bin") is not None and math.isfinite(last["peak_bin"]):
                    xp = a.x + (last["peak_bin"] + 0.5) * bw
                    pygame.draw.line(screen, GREEN, (xp, a.y), (xp, a.bottom), 3)
        else:
            screen.blit(f_m.render("no spectrum yet (run hil_drive.py; needs the bitstream with Spectrum_Tx "
                                   "or --fake-fpga)", True, MUTED), (a.x + 10, a.centery))
        # x axis: radial speed
        step = nice_step(nb * KMH_PER_BIN)
        for v in np.arange(0, nb * KMH_PER_BIN + 1, step):
            x = a.x + v / KMH_PER_BIN / nb * a.w
            pygame.draw.line(screen, GRID, (x, a.bottom), (x, a.bottom + 5), 1)
            s_ = f_s.render(f"{v:.0f}", True, MUTED)
            screen.blit(s_, (x - s_.get_width() / 2, a.bottom + 6))
        s_ = f_s.render("x: radial speed, km/h  (1 bin = %.2f km/h)" % KMH_PER_BIN, True, MUTED)
        screen.blit(s_, (a.right - s_.get_width(), a.y - 26))
        lx = a.x + 8
        for word, colr in (("FPGA peak", GREEN), ("true Doppler (CARLA)", WHITE), ("detector search band", BLUE)):
            pygame.draw.rect(screen, colr, (lx, a.y - 18, 14, 4))
            s_ = f_s.render(word, True, colr)
            screen.blit(s_, (lx + 20, a.y - 26))
            lx += s_.get_width() + 44

        # ---- info panel
        a = panel(screen, r_info, "Telemetry (packet B) and link", f_s)
        x0, y = r_info[0] + 18, r_info[1] + 36
        if last:
            corr = last.get("corrected_kmh") if last.get("in_zone") else None
            rows = [("car (CARLA truth)", last.get("true_kmh"), WHITE),
                    (f"FPGA raw  ({last.get('theta_inst', '?')} deg fixed)", last.get("fpga_kmh") if last.get("valid") else None, ORANGE),
                    ("radar, camera-cued angle", corr, GREEN)]
            for label, v, colr in rows:
                screen.blit(f_s.render(label, True, MUTED), (x0, y))
                s_ = f_b.render(fmt(v) + " km/h", True, colr)
                screen.blit(s_, (x0, y + 16))
                y += 54
            err = (corr - last["true_kmh"]) if corr is not None and last.get("true_kmh") is not None else None
            ok = err is not None and abs(err) <= args.band
            screen.blit(f_m.render("error " + (fmt(err, "{:+.2f} km/h") if err is not None else f"-- ({last.get('zone')})"),
                                   True, GREEN if ok else (RED if err is not None else MUTED)), (x0, y + 2))
            y += 34
            st = int(last.get("status") or 0)
            pills = [("TARGET", bool(last.get("valid")), GREEN), ("CRC ERR", bool(st & 2), RED),
                     ("CLIP", bool(st & 4), RED), ("CIC", bool(st & 8), BLUE)]
            px = x0
            for name, on, colr in pills:
                s_ = f_s.render(name, True, BG if on else MUTED)
                pygame.draw.rect(screen, colr if on else GRID, (px, y, s_.get_width() + 16, 24), border_radius=12)
                screen.blit(s_, (px + 8, y + 3))
                px += s_.get_width() + 26
            y += 34
            lat = np.array(lats[-200:]) if lats else None
            lines = [f"frame {int(last['fid']):6d}   FPGA SNR {fmt(last.get('snr_fpga'), '{:5.1f}')} dB",
                     f"peak bin {fmt(last.get('peak_bin'), '{:6.2f}')}   true {abs((last.get('radial_kmh') or 0) / KMH_PER_BIN):6.2f}",
                     f"latency {fmt(float(np.median(lat)) if lat is not None else None, '{:5.1f}')} ms median"
                     f"  p95 {fmt(float(np.percentile(lat, 95)) if lat is not None else None, '{:5.1f}')}",
                     f"frames {n_frames}  lost {int(last.get('lost') or 0)}  CRC-bad {int(last.get('bad') or 0)}"]
            for t in lines:
                screen.blit(f_mono.render(t, True, TEXT), (x0, y))
                y += 22

        # ---- waterfall
        a = panel(screen, r_wf, f"Waterfall: radial speed (km/h) vs time, last {WATERFALL * 0.1024:.0f} s, newest on the right   "
                  "(white: true Doppler, green: FPGA peak)", f_s)
        if wf and db_top is not None:
            lo = db_floor
            img = np.zeros((WATERFALL, nb, 3), np.uint8) + np.array(PANEL, np.uint8)
            off = WATERFALL - len(wf)
            for i, (_, db, _, _) in enumerate(wf):
                if db is not None and len(db) == nb:
                    idx = np.clip((db - lo) / (db_top - lo) * 255, 0, 255).astype(int)
                    img[off + i] = LUT[idx]
            # x = time, y = bin (low speeds at the bottom)
            surf = pygame.surfarray.make_surface(img[:, ::-1, :])
            screen.blit(pygame.transform.scale(surf, (a.w, a.h)), (a.x, a.y))
            cw = a.w / WATERFALL
            for i, (_, _, pk, tb) in enumerate(wf):
                x = a.x + (off + i + 0.5) * cw
                if tb < nb:
                    pygame.draw.circle(screen, WHITE, (int(x), int(a.bottom - (tb + 0.5) / nb * a.h)), 1)
                if pk is not None:
                    pygame.draw.circle(screen, GREEN, (int(x), int(a.bottom - (pk + 0.5) / nb * a.h)), 2)
        for v in np.arange(0, nb * KMH_PER_BIN + 1, nice_step(nb * KMH_PER_BIN, 3)):
            y = a.bottom - v / KMH_PER_BIN / nb * a.h
            screen.blit(f_s.render(f"{v:.0f}", True, MUTED), (a.x - 40, y - 9))

        # ---- speed vs time
        a = panel(screen, r_spd, "Speed over the last 30 s", f_s)
        if len(hist) > 1:
            t_end = hist[-1][0]
            ymax = max(60.0, max((h[1] or 0) for h in hist) * 1.2)
            st_ = nice_step(ymax, 4)
            for v in np.arange(0, ymax + 1, st_):
                y = a.bottom - v / ymax * a.h
                pygame.draw.line(screen, GRID, (a.x, y), (a.right, y), 1)
                screen.blit(f_s.render(f"{v:.0f}", True, MUTED), (a.x - 40, y - 9))
            for idx, colr in ((1, WHITE), (2, ORANGE), (3, GREEN)):
                pts = [(a.right - (t_end - h[0]) / 30 * a.w, a.bottom - h[idx] / ymax * a.h)
                       for h in hist if h[idx] is not None and t_end - h[0] <= 30]
                if idx == 1 and len(pts) > 1:
                    pygame.draw.lines(screen, colr, False, pts, 2)
                elif idx > 1:
                    for p in pts:
                        pygame.draw.circle(screen, colr, (int(p[0]), int(p[1])), 3)
        lx = a.x + 8
        for word, colr in (("car", WHITE), ("FPGA raw", ORANGE), ("radar in zone", GREEN)):
            s_ = f_s.render(word, True, colr)
            screen.blit(s_, (lx, a.y - 26))
            lx += s_.get_width() + 20

        # ---- error histogram
        a = panel(screen, r_err, f"Speed error in the measuring zone (band +-{args.band:g} km/h)", f_s)
        if errs:
            e = np.array(errs)
            span = max(6.0, min(20.0, float(np.percentile(np.abs(e), 99)) * 1.3))
            edges = np.linspace(-span, span, 41)
            cnt, _ = np.histogram(np.clip(e, -span, span), edges)
            cmax = max(1, cnt.max())
            bw = a.w / len(cnt)
            xb0 = a.x + (-args.band + span) / (2 * span) * a.w
            xb1 = a.x + (args.band + span) / (2 * span) * a.w
            band = pygame.Surface((xb1 - xb0, a.h), pygame.SRCALPHA)
            band.fill((90, 210, 120, 30))
            screen.blit(band, (xb0, a.y))
            for i, c in enumerate(cnt):
                h = c / cmax * (a.h - 24)
                mid = (edges[i] + edges[i + 1]) / 2
                pygame.draw.rect(screen, GREEN if abs(mid) <= args.band else RED,
                                 (a.x + i * bw + 1, a.bottom - h, max(1, bw - 2), h))
            tstep = nice_step(2 * span, 4)
            for v in np.arange(-math.floor(span / tstep) * tstep, span + 1e-6, tstep):
                x = a.x + (v + span) / (2 * span) * a.w
                s_ = f_s.render(f"{v:+.0f}" if v else "0", True, MUTED)
                screen.blit(s_, (x - s_.get_width() / 2, a.bottom + 6))
            inside = float(np.mean(np.abs(e) <= args.band)) * 100
            for i, t in enumerate([f"N {len(e)}   mean {e.mean():+.2f}   sd {e.std():.2f} km/h",
                                   f"p95 |e| {np.percentile(np.abs(e), 95):.2f} km/h   in band {inside:.1f} %"]):
                screen.blit(f_mono.render(t, True, TEXT), (r_err[0] + 18, r_err[1] + 30 + 20 * i))
        else:
            screen.blit(f_m.render("no in-zone frames yet", True, MUTED), (a.x + 10, a.centery))

        if paused:
            s_ = f_t.render("PAUSED", True, ORANGE)
            screen.blit(s_, (W // 2 - s_.get_width() // 2, 14))
        pygame.display.flip()
        clock.tick(60)
        if args.replay and args.at >= 0 and last is not None and last["fid"] >= args.at:
            paused = True
        if args.replay and args.screenshot and (src.finished or (args.at >= 0 and paused)):
            pygame.image.save(screen, args.screenshot)
            print("screenshot ->", args.screenshot)
            running = False
    pygame.quit()


if __name__ == "__main__":
    main()
