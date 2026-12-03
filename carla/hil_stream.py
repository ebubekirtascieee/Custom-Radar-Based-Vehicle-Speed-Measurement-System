"""Real-time HIL streamer: sends RADAR_HIL_V1 frames to the FPGA at the real ADC pace (a 1024-sample
frame every 102.4 ms at 10 kHz), reads the 14-byte telemetry replies and reports latency, lost frames,
pacing jitter, link load and the speed error against ground truth.

    python hil_stream.py --seq ../hil_vectors/pass_100kmh.bin --port /dev/ttyUSB1      # Basys 3
    python hil_stream.py --seq ../hil_vectors/pass_100kmh.bin --fake-fpga              # no board yet
    python hil_stream.py --synthetic 40 160 --frames 60 --rate max --fake-fpga         # stress test
    python hil_stream.py --seq ../hil_vectors/pass_100kmh.bin --relay 192.168.1.50     # board on the
        Windows PC, reached through hil_relay.py over TCP (port 5555 unless given as HOST:PORT)

--rate realtime  one frame per frame duration (what the real ADC would deliver)
--rate max       back to back, as fast as the UART allows (how many frames/s the FPGA keeps up with)
--rate <fps>     fixed frame rate

--fake-fpga runs a Python stand-in for the FPGA on a pseudo-terminal: it checks the CRC, runs the
reference DSP and answers with telemetry. A pty has no baud rate, so it tests pacing, framing and
frame matching, not UART timing; the wire time per frame is computed from the baud rate instead.

--relay sends the frames over TCP to hil_relay.py on the PC the FPGA is plugged into. The relay
reports how long the UART write took and how long the FPGA took to answer, so the latency is split
into network / UART / FPGA (+ USB) parts. --baud must match the relay's baud rate (it is only used
for the wire-time estimate here).
"""
import argparse
import csv
import importlib.util
import math
import os
import socket
import statistics
import struct
import threading
import time
from pathlib import Path

import numpy as np
import serial

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("radar_hil_sender", next(p for p in (HERE.parent / "hil" / "radar_hil_sender-v4.py", HERE.parent / "radar_hil_sender-v4.py") if p.exists()))
hil = importlib.util.module_from_spec(spec)
spec.loader.exec_module(hil)

FC = 2.45e9
LAM = 299792458.0 / FC

ap = argparse.ArgumentParser()
src = ap.add_mutually_exclusive_group(required=True)
src.add_argument("--seq", help="concatenated RADAR_HIL_V1 packets (sionna_cw_frame.py --save-seq); "
                               "ground truth read from the .csv next to it if present")
src.add_argument("--synthetic", type=float, nargs=2, metavar=("KMH_START", "KMH_END"),
                 help="generate frames with the GUI's CW synthesizer (preset 02), speed swept start -> end")
ap.add_argument("--frames", type=int, default=50, help="frames for --synthetic")
ap.add_argument("--repeat", type=int, default=1, help="send the sequence this many times")
ap.add_argument("--rate", default="realtime", help="realtime | max | <frames per second>")
ap.add_argument("--port", default="/dev/ttyUSB1", help="Basys 3 UART (ttyUSB0 is usually JTAG)")
ap.add_argument("--baud", type=int, default=921600)
ap.add_argument("--fake-fpga", action="store_true", help="talk to a Python FPGA stand-in on a pty")
ap.add_argument("--relay", metavar="HOST[:PORT]", help="FPGA behind hil_relay.py on another PC (TCP, default port 5555)")
ap.add_argument("--fake-proc-ms", type=float, default=0.1, help="processing time the stand-in pretends to need")
ap.add_argument("--wait", type=float, default=1.0, help="seconds to wait for late replies at the end")
ap.add_argument("--log", help="write a per-frame CSV log")
args = ap.parse_args()


# ------------------------------------------------------------------ frames to send
def split_packets(raw):
    out, i = [], 0
    while i + 12 <= len(raw):
        assert raw[i:i + 2] == hil.SYNC_TX, f"no sync at byte {i}"
        n = struct.unpack_from("<H", raw, i + 6)[0]
        out.append(raw[i:i + 12 + 2 * n + 1])
        i += 12 + 2 * n + 1
    return out


def frame_seconds(pkt):
    n = struct.unpack_from("<H", pkt, 6)[0]
    return n / (250_000 if pkt[3] & hil.FLAG_FS_250KHZ else 10_000)


frames = []                                    # (packet, true_kmh or None)
if args.seq:
    seq = Path(args.seq)
    pkts = split_packets(seq.read_bytes())
    truth = {}
    if seq.with_suffix(".csv").exists():
        for row in csv.DictReader(seq.with_suffix(".csv").open()):
            truth[int(row["frame_id"])] = float(row["true_kmh"])
    frames = [(p, truth.get(struct.unpack_from("<H", p, 4)[0])) for p in pkts]
else:
    rng = np.random.default_rng(3)
    base = dict(hil.PRESETS["02  Nominal Highway + Clutter + DC Leakage"], fc_ghz=FC / 1e9, random_phase=True)
    for k in range(args.frames):
        kmh = args.synthetic[0] + (args.synthetic[1] - args.synthetic[0]) * k / max(1, args.frames - 1)
        _, _, q, _ = hil.synthesize_cw_baseband(dict(base, speed_kmh=kmh), rng)
        frames.append((hil.pack_radar_frame(q, frame_id=k, fs_hz=10_000, adc_bits=12, angle_deg=30), kmh))
frames = frames * args.repeat


# ------------------------------------------------------------------ optional FPGA stand-in
def reference_dsp(q, theta_deg):
    x = q.astype(float) - q.mean()
    mag = np.abs(np.fft.rfft(x * np.hanning(len(x))))
    df = 10_000 / len(x)
    c = math.cos(math.radians(theta_deg))
    band = np.arange(int(2 * (15 / 3.6) * c / LAM / df), int(2 * (220 / 3.6) * c / LAM / df) + 1)
    k = int(band[np.argmax(mag[band])])
    a, b, g = np.log(mag[k - 1:k + 2] + 1e-12)
    kf = k + 0.5 * (a - g) / (a - 2 * b + g)
    kmh = kf * df * LAM / (2 * c) * 3.6
    return kf, kmh, 20 * np.log10(mag[k] / np.median(mag[band]))


def fake_fpga(fd, stop):
    buf = bytearray()
    while not stop.is_set():
        try:
            chunk = os.read(fd, 65536)
        except OSError:
            break
        buf.extend(chunk)
        while True:
            i = buf.find(hil.SYNC_TX)
            if i < 0 or len(buf) < i + 12:
                break
            del buf[:i]
            n = struct.unpack_from("<H", buf, 6)[0]
            total = 12 + 2 * n + 1
            if len(buf) < total:
                break
            pkt = bytes(buf[:total])
            del buf[:total]
            fid, angle = struct.unpack_from("<H", pkt, 4)[0], pkt[9]
            if hil.crc8_smbus(pkt[2:-1]) != pkt[-1]:
                body = struct.pack("<HhHHHB", fid, 0, 0, 0, 0, 0x02)
            else:
                kf, kmh, snr = reference_dsp(np.frombuffer(pkt[12:-1], "<i2"), angle)
                body = struct.pack("<HhHHHB", fid, round(kmh / 0.036), round(kf * 16), round(snr * 256), 0, 0x01)
            time.sleep(args.fake_proc_ms / 1000)
            os.write(fd, hil.SYNC_RX + body + bytes([hil.crc8_smbus(body)]))


class RelayLink:
    """Looks like a serial port to the rest of the script, talks to hil_relay.py over TCP."""
    ENV = struct.Struct("<2sBBHff")

    def __init__(self, target):
        host, _, port = target.partition(":")
        self.sock = socket.create_connection((host, int(port or 5555)), timeout=5)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.sock.settimeout(0.02)
        self.buf = bytearray()
        self.timing = {}                       # frame_id -> (uart_ms, fpga_ms) measured on the relay PC

    def write(self, data):
        self.sock.sendall(data)

    def flush(self):
        pass

    def reset_input_buffer(self):
        pass

    def read(self, n):
        try:
            chunk = self.sock.recv(65536)
            if not chunk:
                raise ConnectionError("relay closed the connection")
            self.buf.extend(chunk)
        except socket.timeout:
            pass
        out = bytearray()
        while len(self.buf) >= self.ENV.size:
            magic, kind, _, length, uart_ms, fpga_ms = self.ENV.unpack_from(self.buf)
            if magic != b"RH":
                raise ConnectionError("unexpected data from relay")
            if len(self.buf) < self.ENV.size + length:
                break
            payload = bytes(self.buf[self.ENV.size:self.ENV.size + length])
            del self.buf[:self.ENV.size + length]
            if kind == 1:
                self.timing[struct.unpack_from("<H", payload, 2)[0]] = (uart_ms, fpga_ms)
                out.extend(payload)
            else:
                print("relay:", payload.decode(errors="replace"))
        return bytes(out)

    def close(self):
        self.sock.close()


stop = threading.Event()
if args.relay:
    port = f"relay {args.relay}"
    ser = RelayLink(args.relay)
    low_latency = "set on the relay PC"
elif args.fake_fpga:
    master, slave = os.openpty()
    port = os.ttyname(slave)
    threading.Thread(target=fake_fpga, args=(master, stop), daemon=True).start()
else:
    port = args.port
if args.relay:
    pass
elif port.startswith("ftdi://"):
    # userspace FTDI access (pyftdi), for when the ftdi_sio kernel driver is not loaded,
    # e.g. ftdi://ftdi:2232/2 = second interface (UART) of the Basys 3's FT2232H
    from pyftdi import serialext
    ser = serialext.serial_for_url(port, baudrate=args.baud, timeout=0.02, write_timeout=5)
    ser.udev.set_latency_timer(1)
    low_latency = "on (pyftdi, 1 ms)"
    ser.reset_input_buffer()
else:
    ser = serial.Serial(port, args.baud, timeout=0.02, write_timeout=5)
    try:
        ser.set_low_latency_mode(True)          # FTDI latency timer 16 ms -> 1 ms (Linux)
        low_latency = "on"
    except Exception:
        low_latency = "n/a"
    ser.reset_input_buffer()

# ------------------------------------------------------------------ telemetry reader
replies = {}                                   # frame_id -> (t_rx, parsed)
bad_packets = 0


def reader():
    global bad_packets
    buf = bytearray()
    while not stop.is_set():
        chunk = ser.read(256)
        if not chunk:
            continue
        t_rx = time.perf_counter()
        buf.extend(chunk)
        while len(buf) >= hil.TELEM_SIZE:
            i = buf.find(hil.SYNC_RX)
            if i < 0:
                del buf[:-1]
                break
            del buf[:i]
            if len(buf) < hil.TELEM_SIZE:
                break
            p = hil.parse_telemetry_packet(bytes(buf[:hil.TELEM_SIZE]))
            if p is None:
                bad_packets += 1
                del buf[:2]
                continue
            del buf[:hil.TELEM_SIZE]
            replies.setdefault(p["frame_id"], (t_rx, p))


rx = threading.Thread(target=reader, daemon=True)
rx.start()

# ------------------------------------------------------------------ paced sender
period = frame_seconds(frames[0][0])
wire = len(frames[0][0]) * 10 / args.baud
if args.rate == "realtime":
    gap = period
elif args.rate == "max":
    gap = 0.0
else:
    gap = 1.0 / float(args.rate)
print(f"port {port}{' (fake FPGA)' if args.fake_fpga else ''} @ {args.baud} baud 8N1, low latency {low_latency}")
print(f"{len(frames)} frames of {period * 1e3:.1f} ms, {len(frames[0][0])} B each; wire time "
      f"{wire * 1e3:.1f} ms/frame -> link load {100 * wire / period:.0f}% in real time"
      + ("  ** slower than real time: raise the baud rate **" if wire > period else ""))
print(f"rate: {args.rate} ({'%.1f frames/s' % (1 / gap) if gap else 'back to back'})")

def with_frame_id(pkt, fid):
    """Give every sent frame its own FRAME_ID (repeats would otherwise collide) and fix the CRC."""
    b = bytearray(pkt)
    struct.pack_into("<H", b, 4, fid)
    b[-1] = hil.crc8_smbus(bytes(b[2:-1]))
    return bytes(b)


sent = []                                      # (frame_id, t_target, t_start, t_done, true_kmh)
t0 = time.perf_counter() + 0.05
for k, (pkt, true_kmh) in enumerate(frames):
    pkt = with_frame_id(pkt, k & 0xFFFF)
    target = t0 + k * gap
    while True:                                # sleep, then spin the last 2 ms for low jitter
        dt = target - time.perf_counter()
        if dt <= 0:
            break
        time.sleep(dt - 0.002 if dt > 0.003 else 0)
    t_start = time.perf_counter()
    ser.write(pkt)
    ser.flush()
    sent.append((struct.unpack_from("<H", pkt, 4)[0], target, t_start, time.perf_counter(), true_kmh))
t_end = time.perf_counter()
deadline = t_end + args.wait
while time.perf_counter() < deadline and len(replies) < len({s[0] for s in sent}):
    time.sleep(0.01)
stop.set()

# ------------------------------------------------------------------ report
rows, lat, late, err = [], [], [], []
for fid, target, t_start, t_done, true_kmh in sent:
    t_rx, p = replies.get(fid, (None, None))
    late.append((t_start - target) * 1e3)
    if p:
        lat.append((t_rx - t_done) * 1e3)
        if true_kmh is not None and p["target_valid"]:
            err.append(p["speed_kmh"] - true_kmh)
    rows.append((fid, true_kmh, p["speed_kmh"] if p else None, p["snr_db"] if p else None,
                 (t_rx - t_done) * 1e3 if p else None, (t_start - target) * 1e3,
                 p["status_raw"] if p else None))

n_ok = sum(1 for r in rows if r[2] is not None)
crc_err = sum(1 for _, (_, p) in replies.items() if p["rx_crc_err"])
span = sent[-1][3] - sent[0][2]
print(f"\nsent {len(sent)} frames in {span:.2f} s ({len(sent) / span:.2f} frames/s, "
      f"{len(sent) * len(frames[0][0]) / span / 1e3:.1f} kB/s); replies {n_ok}, missing {len(sent) - n_ok}, "
      f"FPGA-reported CRC errors {crc_err}, corrupt replies {bad_packets}")
if args.rate == "realtime":
    print(f"pacing: start lateness median {statistics.median(late):.2f} ms, max {max(late):.2f} ms "
          f"(signal time covered {len(sent) * period:.2f} s)")
if lat:
    lat_s = sorted(lat)
    what = "frame sent -> reply back (round trip)" if args.relay else "last byte -> reply"
    print(f"latency {what}: min {lat_s[0]:.2f}  median {statistics.median(lat_s):.2f}  "
          f"p95 {lat_s[int(0.95 * (len(lat_s) - 1))]:.2f}  max {lat_s[-1]:.2f} ms")
if args.relay and ser.timing:
    split = [(ser.timing[r[0]], r[4]) for r in rows if r[0] in ser.timing and r[4] is not None]
    uart = statistics.median(u for (u, f), t in split)
    fpga = statistics.median(f for (u, f), t in split)
    net = statistics.median(t - u - f for (u, f), t in split)
    print(f"  median split: network + relay {net:.2f} ms | UART write on relay {uart:.2f} ms | "
          f"write returned -> reply (rest of wire time + FPGA + USB) {fpga:.2f} ms")
if err:
    e = np.array(err)
    print(f"speed error vs ground truth: mean {e.mean():+.2f}, std {e.std():.2f}, max |e| {np.abs(e).max():.2f} km/h "
          f"({len(e)} frames)")

if len(rows) <= 40:
    print(f"\n{'frame':>5} {'true':>7} {'FPGA':>7} {'error':>7} {'SNR':>6} {'latency':>8} {'late':>6}")
    for fid, tk, fk, snr, l, lt, st in rows:
        print(f"{fid:5d} {tk if tk is not None else float('nan'):7.1f} "
              f"{fk if fk is not None else float('nan'):7.2f} "
              f"{(fk - tk) if (fk is not None and tk is not None) else float('nan'):+7.2f} "
              f"{snr if snr is not None else float('nan'):6.1f} {l if l is not None else float('nan'):7.2f}ms "
              f"{lt:5.2f}ms")
if args.log:
    with open(args.log, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["frame_id", "true_kmh", "fpga_kmh", "snr_db", "latency_ms", "send_late_ms", "status"])
        w.writerows(rows)
    print(f"log: {args.log}")
ser.close()
