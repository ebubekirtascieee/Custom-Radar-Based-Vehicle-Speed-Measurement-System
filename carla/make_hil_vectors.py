"""Test vectors for the FPGA: frames you would normally send over UART, as files Vivado can load into BRAM.

For every vector (written to ~/EE401/hil_vectors/<name>/):
  packet.bin         the exact RADAR_HIL_V1 bytes sent over UART (header + int16 samples + CRC8)
  packet.mem         same bytes, one 2-digit hex byte per line     -> $readmemh into reg [7:0]  m[0:N-1]
  samples.mem        payload only, one 4-digit hex int16 per line   -> $readmemh into reg [15:0] m[0:1023]
  samples.coe        payload only, for the Block Memory Generator IP (radix 16, width 16, depth 1024)
  samples.csv        index, value (for plotting / checking)
  expected.txt       header fields, reference DSP result and the 14-byte telemetry reply the FPGA should send
plus hann_1024.mem / .coe (Q1.15 window) and overview.png in the top folder.

    python make_hil_vectors.py
"""
import importlib.util
import math
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
OUT = HERE.parent / "hil_vectors"
FS = 10_000
N = 1024
FC = 2.45e9
LAM = 299792458.0 / FC
THETA = 30.0

spec = importlib.util.spec_from_file_location("radar_hil_sender", next(p for p in (HERE.parent / "hil" / "radar_hil_sender-v4.py", HERE.parent / "radar_hil_sender-v4.py") if p.exists()))
hil = importlib.util.module_from_spec(spec)
spec.loader.exec_module(hil)


def reference_dsp(q, theta_deg):
    """FPGA reference: mean removal, Hann, N-pt FFT, peak in 15..220 km/h, parabolic interpolation (log)."""
    x = q.astype(float) - q.mean()
    mag = np.abs(np.fft.rfft(x * np.hanning(len(x))))
    df = FS / len(x)
    c = math.cos(math.radians(theta_deg))
    band = np.arange(int(2 * (15 / 3.6) * c / LAM / df), int(2 * (220 / 3.6) * c / LAM / df) + 1)
    k = int(band[np.argmax(mag[band])])
    a, b, g = np.log(mag[k - 1:k + 2] + 1e-12)
    delta = 0.5 * (a - g) / (a - 2 * b + g)
    f = (k + delta) * df
    kmh = f * LAM / (2 * c) * 3.6
    snr = 20 * np.log10(mag[k] / np.median(mag[band]))
    return {"bin": k, "bin_interp": k + delta, "f_hz": f, "kmh": kmh, "snr_db": snr,
            "band": (int(band[0]), int(band[-1])), "mag": mag}


def telemetry(frame_id, ref):
    body = struct.pack("<HhHHHB", frame_id, round(ref["kmh"] / 0.036), round(ref["bin_interp"] * 16),
                       round(ref["snr_db"] * 256), 0, 0x01)
    return b"\xCC\x77" + body + bytes([hil.crc8_smbus(body)])


def write_vector(name, frame_id, q, note, true_kmh):
    d = OUT / name
    d.mkdir(parents=True, exist_ok=True)
    q = np.asarray(q, dtype=np.int16)
    pkt = hil.pack_radar_frame(q, frame_id=frame_id, fs_hz=FS, adc_bits=12, angle_deg=THETA)
    (d / "packet.bin").write_bytes(pkt)
    (d / "packet.mem").write_text(f"// {name}: RADAR_HIL_V1 packet, {len(pkt)} bytes\n"
                                  + "\n".join(f"{b:02X}" for b in pkt) + "\n")
    words = [f"{int(v) & 0xFFFF:04X}" for v in q]
    (d / "samples.mem").write_text(f"// {name}: {len(q)} x int16 (two's complement), 12-bit ADC sign-extended\n"
                                   + "\n".join(words) + "\n")
    (d / "samples.coe").write_text(f"; {name}: {len(q)} x int16, two's complement\n"
                                   "memory_initialization_radix=16;\nmemory_initialization_vector=\n"
                                   + ",\n".join(words) + ";\n")
    (d / "samples.csv").write_text("index,value\n" + "".join(f"{i},{int(v)}\n" for i, v in enumerate(q)))

    ref = reference_dsp(q, THETA)
    tel = telemetry(frame_id, ref)
    hdr = struct.unpack(hil.HEADER_FMT, pkt[:12])
    (d / "expected.txt").write_text(f"""{name}
{note}

PACKET ({len(pkt)} B = 12 header + {2 * len(q)} payload + 1 CRC)
  header bytes  : {pkt[:12].hex(' ').upper()}
  SYNC          : AA 55
  VER_MODE      : 0x{hdr[2]:02X}  (version 1, mode 1 = CW)
  FLAGS         : 0x{hdr[3]:02X}  (10 kHz direct, single frame, real-only)
  FRAME_ID      : {hdr[4]}
  SAMPLE_COUNT  : {hdr[5]}
  ADC_BITS      : {hdr[6]}
  ANGLE_DEG     : {hdr[7]}
  CRC8 (last B) : 0x{pkt[-1]:02X}   (CRC-8/SMBUS over bytes 2 .. {len(pkt) - 2})
  samples       : min {q.min()}, max {q.max()}, mean {q.mean():.1f}

REFERENCE DSP (mean removal -> Hann -> {N}-pt FFT -> peak in bins {ref['band'][0]}..{ref['band'][1]} -> parabolic interp.)
  peak bin            : {ref['bin']}            (must match exactly)
  interpolated bin    : {ref['bin_interp']:.3f}       (fixed-point FFT: expect within ~0.1 bin)
  Doppler             : {ref['f_hz']:.2f} Hz   ({FS / N:.4f} Hz per bin)
  speed (theta={THETA:g} deg): {ref['kmh']:.2f} km/h   (true speed {true_kmh:.1f} km/h)
  peak / median SNR   : {ref['snr_db']:.1f} dB

EXPECTED TELEMETRY REPLY (14 B)
  bytes      : {tel.hex(' ').upper()}
  FRAME_ID   : {frame_id}
  SPEED_CMS  : {round(ref['kmh'] / 0.036)}  (= {round(ref['kmh'] / 0.036) * 0.036:.2f} km/h)
  PEAK_BIN_Q4: {round(ref['bin_interp'] * 16)}  (= {round(ref['bin_interp'] * 16) / 16:.4f})
  PEAK_SNR_Q8: {round(ref['snr_db'] * 256)}
  RANGE_CM   : 0
  STATUS     : 0x01 (valid target)
  SPEED_CMS, PEAK_BIN_Q4 and SNR depend on the FPGA's fixed-point maths; compare with a tolerance.
""")
    print(f"{name:28s} id={frame_id}  {len(pkt)} B  peak bin {ref['bin']:3d} ({ref['bin_interp']:.2f})  "
          f"-> {ref['kmh']:6.2f} km/h (true {true_kmh:.1f})")
    return q, ref


def sionna_frame(kmh, coupling, name=None):
    """Sionna frame for a vector; an existing packet.bin is reused, because GPU ray tracing is not
    bit-exact between runs and vectors already tested on the board must stay the same."""
    old = OUT / name / "packet.bin" if name else None
    if old and old.exists():
        return np.frombuffer(old.read_bytes()[12:-1], dtype="<i2").copy()
    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp) / "f.bin"
        subprocess.run([sys.executable, str(HERE / "sionna_cw_frame.py"), "--kmh", str(kmh), "--frames", "1",
                        "--coupling", coupling, "--save", str(out)], check=True, capture_output=True, cwd=HERE)
        raw = out.read_bytes()
    assert hil.crc8_smbus(raw[2:-1]) == raw[-1]
    return np.frombuffer(raw[12:-1], dtype="<i2").copy()


OUT.mkdir(exist_ok=True)
rng = np.random.default_rng(7)
vectors = []

# 1. clean tone exactly on bin 40 (390.625 Hz): first test for the FFT core, no window leakage
t = np.arange(N) / FS
tone = np.round(0.5 * 2047 * np.cos(2 * np.pi * 40 * FS / N * t)).astype(np.int16)
f40 = 40 * FS / N
vectors.append(("v01_tone_bin40", write_vector(
    "v01_tone_bin40", 1, tone,
    "Pure cosine, 0.5 full scale, exactly on FFT bin 40 (390.625 Hz). No noise, no DC. First FFT sanity check.",
    f40 * LAM / (2 * math.cos(math.radians(THETA))) * 3.6)))

# 2. teammate's generator, preset 02: single tone + DC leakage + low-frequency clutter + noise
p = dict(hil.PRESETS["02  Nominal Highway + Clutter + DC Leakage"])
p.update(fc_ghz=2.45, random_phase=False)
_, _, q2, _ = hil.synthesize_cw_baseband(p, rng)
vectors.append(("v02_tone_118kmh_dc_clutter", write_vector(
    "v02_tone_118kmh_dc_clutter", 2, q2,
    "Generator preset 02: 118.5 km/h tone (amp 0.14) + DC leakage 0.35 + 3..21 Hz clutter + AWGN 0.04. "
    "Tests DC removal and the peak search band.", p["speed_kmh"])))

# 3-5. Sionna RT frames (car = many scattering points, realistic spread)
for i, (name, kmh, coupling, note) in enumerate([
        ("v03_sionna_100kmh_ac", 100, "ac",
         "Sionna RT car at 100 km/h, analog HPF assumed (no leakage at the ADC). Realistic Doppler spread."),
        ("v04_sionna_100kmh_dc", 100, "dc",
         "Same scene, no analog HPF: TX-RX leakage dominates the ADC range, car ~66 dB below it before AGC. "
         "Tests DC removal + dynamic range."),
        ("v05_sionna_160kmh_ac", 160, "ac",
         "Sionna RT car at 160 km/h: wide Doppler spread (~400-680 Hz). Peak = strongest scatterer, not the "
         "true speed; the FPGA should match the REFERENCE result, not the true speed.")], start=3):
    vectors.append((name, write_vector(name, i, sionna_frame(kmh, coupling, name), note, kmh)))

# car passes (sionna_cw_frame.py --pass ... --save-seq) split into one vector folder per frame, so the
# GUI's importer / full suite (one packet per file) can run them: hil_vectors/<pass>/fNN/
for seq in sorted(OUT.glob("pass_*.bin")):
    truth = {}
    if seq.with_suffix(".csv").exists():
        import csv
        truth = {int(r["frame_id"]): r for r in csv.DictReader(seq.with_suffix(".csv").open())}
    raw, i = seq.read_bytes(), 0
    while i + 12 <= len(raw):
        n = struct.unpack_from("<H", raw, i + 6)[0]
        pkt = raw[i:i + 12 + 2 * n + 1]
        i += len(pkt)
        fid = struct.unpack_from("<H", pkt, 4)[0]
        t = truth.get(fid, {})
        note = (f"Frame {fid} of a continuous Sionna car pass ({seq.stem}): car at x = {t.get('car_x_m', '?')} m, "
                f"camera angle {t.get('theta_cam_deg', '?')} deg. The FPGA assumes 30 deg, so far from the 30 deg "
                f"point the reference speed differs from the true speed (geometry, not an FPGA error).")
        write_vector(f"{seq.stem}/f{fid:02d}", fid, np.frombuffer(pkt[12:-1], "<i2"), note,
                     float(t.get("true_kmh", "nan")))

# Hann window, Q1.15 (0..32767), for the FPGA's window multiplier
w = np.round(np.hanning(N) * 32767).astype(int)
(OUT / "hann_1024.mem").write_text("// Hann window, 1024 x Q1.15 (numpy.hanning), unsigned 16-bit\n"
                                   + "\n".join(f"{v:04X}" for v in w) + "\n")
(OUT / "hann_1024.coe").write_text("; Hann window, 1024 x Q1.15\nmemory_initialization_radix=16;\n"
                                   "memory_initialization_vector=\n" + ",\n".join(f"{v:04X}" for v in w) + ";\n")

# overview plot: time signal + spectrum of each vector
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

fig, axes = plt.subplots(len(vectors), 2, figsize=(10, 2.1 * len(vectors)), dpi=130)
for row, (name, (q, ref)) in zip(axes, vectors):
    row[0].plot(np.arange(N) / FS * 1e3, q, lw=0.6, color="#3A3A3A")
    row[0].set_ylabel(name.split("_", 1)[0], fontsize=8)
    row[0].set_xlim(0, 102.4)
    f = np.arange(len(ref["mag"])) * FS / N
    row[1].plot(f, 20 * np.log10(ref["mag"] / ref["mag"].max() + 1e-9), lw=0.7, color="#3A3A3A")
    row[1].axvline(ref["f_hz"], color="#C55A11", ls="--", lw=0.9)
    row[1].set_xlim(0, 1000)
    row[1].set_ylim(-90, 3)
    row[1].set_title(f"{name}: bin {ref['bin']} -> {ref['kmh']:.1f} km/h", fontsize=8, loc="left")
for ax in axes.flat:
    ax.tick_params(labelsize=7)
    ax.grid(alpha=0.3)
axes[-1, 0].set_xlabel("time (ms) - ADC counts", fontsize=8)
axes[-1, 1].set_xlabel("frequency (Hz) - dB", fontsize=8)
fig.tight_layout()
fig.savefig(OUT / "overview.png")
print(f"\nwrote {OUT}")
