#!/usr/bin/env python3
"""
================================================================================
EE 401 / EE 402 — Radar HIL Baseband Generator, Vector Importer & Auto-Bench (v4)
================================================================================
Project : Design of a Radar Based Vehicle Speed Measurement System with
          FPGA Based DSP and Computer Vision (Özyeğin University)
Authors : Ebubekir Taşcı (RF / FPGA) & Salih Burak Aydoğdu (CARLA / Sionna / CV)
Advisor : Prof. Dr. H. Fatih Uğurdağ

New in v4:
  - One-click "Run Full Suite & Export Excel" automated hardware test runner:
      1. All 7 Built-in Synthetic Profiles (01..07, including 250 kHz CIC & 8-bit)
      2. All Imported Salih Sionna / CARLA HIL Vectors (auto-diffed vs expected.txt)
      3. Velocity Linearity Sweep (20 -> 200 km/h, 5 km/h steps, 3 frames/step)
      4. Depression Angle Sweep (0, 15, 30, 45, 60 deg @ 100 km/h)
      5. SNR / OS-CFAR Threshold Sensitivity Sweep (noise_rms 0.01 -> 0.50 FS)
      6. CRC-8/SMBUS Hardware Fault Injection (5 single-bit corrupted packets)
  - Exports a structured multi-sheet Excel workbook (.xlsx via openpyxl) with
    automatic CSV fallback if openpyxl is not installed.

Dependencies:
    pip install PyQt6 numpy matplotlib pyserial openpyxl
    (PyQt5 is also supported automatically if PyQt6 is not installed.)
================================================================================
"""

import csv
import datetime
import math
import os
import queue
import re
import struct
import sys
import threading
import time

import numpy as np

try:
    import serial
    import serial.tools.list_ports
    HAS_SERIAL = True
except ImportError:
    HAS_SERIAL = False

try:
    import openpyxl
    from openpyxl.styles import Alignment, Font, PatternFill
    from openpyxl.utils import get_column_letter
    HAS_OPENPYXL = True
except ImportError:
    HAS_OPENPYXL = False


# ==============================================================================
# 1. SHARED PROTOCOL LAYER (RADAR_HIL_V1)
# ==============================================================================
SYNC_TX = b"\xAA\x55"
SYNC_RX = b"\xCC\x77"
PROTO_VERSION = 0x1

MODE_CW = 0x1
MODE_FMCW_UD = 0x2
MODE_FMCW_2D = 0x3

FLAG_FS_250KHZ = 1 << 0   # 0 = 10 kHz direct (R=1), 1 = 250 kHz raw (R=25 CIC)
FLAG_BURST     = 1 << 1   # 0 = Single frame, 1 = Burst/stream frame
FLAG_COMPLEX   = 1 << 2   # 0 = Real-only (1 ADC), 1 = Complex I/Q (reserved)

HEADER_FMT = "<BBBBHHBBH"     # 12 bytes
TELEM_FMT  = "<BBHhHHHBB"     # 14 bytes
HEADER_SIZE = struct.calcsize(HEADER_FMT)
TELEM_SIZE  = struct.calcsize(TELEM_FMT)


def _build_crc8_table(poly: int = 0x07) -> bytes:
    table = bytearray(256)
    for i in range(256):
        crc = i
        for _ in range(8):
            crc = ((crc << 1) ^ poly) & 0xFF if (crc & 0x80) else (crc << 1) & 0xFF
        table[i] = crc
    return bytes(table)


_CRC8_TABLE = _build_crc8_table(0x07)


def crc8_smbus(data: bytes) -> int:
    """Fast lookup-table CRC-8/SMBUS (poly=0x07, init=0x00)."""
    crc = 0x00
    tbl = _CRC8_TABLE
    for b in data:
        crc = tbl[crc ^ b]
    return crc


def pack_radar_frame(
    samples_int16: np.ndarray,
    frame_id: int,
    fs_hz: int = 10_000,
    adc_bits: int = 12,
    angle_deg: int = 30,
    radar_mode: int = MODE_CW,
    is_burst: bool = False,
    is_complex: bool = False,
    reserved: int = 0,
) -> bytes:
    """Pack a 1D array of int16 baseband samples into a RADAR_HIL_V1 UART packet."""
    arr = np.ascontiguousarray(samples_int16, dtype="<i2")
    n_samples = len(arr)
    if not (1 <= n_samples <= 65535):
        raise ValueError(f"Sample count {n_samples} out of uint16 range [1..65535].")

    ver_mode = ((PROTO_VERSION & 0x0F) << 4) | (radar_mode & 0x0F)
    flags = 0
    if fs_hz >= 100_000:
        flags |= FLAG_FS_250KHZ
    if is_burst:
        flags |= FLAG_BURST
    if is_complex:
        flags |= FLAG_COMPLEX

    header = struct.pack(
        HEADER_FMT,
        0xAA,
        0x55,
        ver_mode,
        flags,
        frame_id & 0xFFFF,
        n_samples & 0xFFFF,
        int(adc_bits) & 0xFF,
        int(max(0, min(89, round(angle_deg)))) & 0xFF,
        reserved & 0xFFFF,
    )
    payload = arr.tobytes()
    crc = crc8_smbus(header[2:] + payload)
    return header + payload + bytes([crc])


def unpack_radar_frame(raw: bytes) -> dict:
    """Unpack and CRC-verify a RADAR_HIL_V1 binary packet (e.g., packet.bin)."""
    if len(raw) < HEADER_SIZE + 3:
        raise ValueError(f"Packet too short ({len(raw)} bytes).")
    if raw[0:2] != SYNC_TX:
        raise ValueError(f"Invalid sync word: 0x{raw[0]:02X} 0x{raw[1]:02X} (expected AA 55).")

    _, _, ver_mode, flags, frame_id, sample_count, adc_bits, angle_deg, reserved = struct.unpack(
        HEADER_FMT, raw[:HEADER_SIZE]
    )
    expected_len = HEADER_SIZE + (2 * sample_count) + 1
    if len(raw) != expected_len:
        raise ValueError(f"Length mismatch: got {len(raw)} B, header expects {expected_len} B.")

    calc_crc = crc8_smbus(raw[2:-1])
    file_crc = raw[-1]
    if calc_crc != file_crc:
        raise ValueError(f"CRC-8 mismatch: file=0x{file_crc:02X}, calculated=0x{calc_crc:02X}.")

    samples = np.frombuffer(raw[HEADER_SIZE:-1], dtype="<i2").copy()
    fs_hz = 250_000 if ((flags & FLAG_FS_250KHZ) or sample_count > 1024) else 10_000

    return {
        "proto_ver": (ver_mode >> 4) & 0x0F,
        "radar_mode": ver_mode & 0x0F,
        "flags": flags,
        "fs_hz": fs_hz,
        "frame_id": frame_id,
        "sample_count": sample_count,
        "adc_bits": adc_bits if adc_bits in (8, 10, 12, 14, 16) else 12,
        "angle_deg": min(89, angle_deg),
        "reserved": reserved,
        "crc8": file_crc,
        "samples": samples,
        "raw_packet": raw,
    }


def parse_telemetry_packet(raw: bytes):
    """Decode a 14-byte FPGA -> Host telemetry reply packet (SYNC = 0xCC 0x77)."""
    if len(raw) != TELEM_SIZE or raw[0:2] != SYNC_RX:
        return None
    if crc8_smbus(raw[2:13]) != raw[13]:
        return None
    _, _, frame_id, speed_cms, peak_bin_q4, peak_snr_q8, range_cm, status, _ = struct.unpack(
        TELEM_FMT, raw
    )
    return {
        "frame_id": frame_id,
        "speed_cms": speed_cms,
        "speed_kmh": speed_cms * 0.036,
        "peak_bin": peak_bin_q4 / 16.0,
        "snr_db": peak_snr_q8 / 256.0,
        "range_m": range_cm / 100.0,
        "target_valid": bool(status & 0x01),
        "rx_crc_err": bool(status & 0x02),
        "clip_warn": bool(status & 0x04),
        "cic_active": bool(status & 0x08),
        "status_raw": status,
    }


# ==============================================================================
# 2. SALIH'S SIONNA / HIL VECTOR IMPORTER (AUTO-MATCHER)
# ==============================================================================
def parse_expected_txt(path: str) -> dict:
    """Parse Salih's expected.txt ground-truth summary if present in a vector folder."""
    meta = {"path": path}
    if not os.path.isfile(path):
        return {}
    with open(path, "r", encoding="utf-8", errors="ignore") as f:
        text = f.read()

    lines = [ln.strip() for ln in text.splitlines() if ln.strip()]
    if len(lines) >= 1:
        meta["name"] = lines[0]
    if len(lines) >= 2 and not lines[1].startswith("PACKET"):
        meta["description"] = lines[1]

    def _find_int(pattern):
        m = re.search(pattern, text, re.IGNORECASE)
        return int(m.group(1), 0) if m else None

    def _find_float(pattern):
        m = re.search(pattern, text, re.IGNORECASE)
        return float(m.group(1)) if m else None

    for key, pat in (
        ("frame_id",     r"FRAME_ID\s*:\s*(\d+)"),
        ("sample_count", r"SAMPLE_COUNT\s*:\s*(\d+)"),
        ("adc_bits",     r"ADC_BITS\s*:\s*(\d+)"),
        ("angle_deg",    r"ANGLE_DEG\s*:\s*(\d+)"),
        ("flags",        r"FLAGS\s*:\s*(0x[0-9A-Fa-f]+|\d+)"),
        ("peak_bin_int", r"peak bin\s*:\s*(\d+)"),
        ("exp_speed_cms",r"SPEED_CMS\s*:\s*(-?\d+)"),
        ("exp_bin_q4",   r"PEAK_BIN_Q4\s*:\s*(\d+)"),
        ("exp_snr_q8",   r"PEAK_SNR_Q8\s*:\s*(\d+)"),
        ("exp_status",   r"STATUS\s*:\s*(0x[0-9A-Fa-f]+|\d+)"),
    ):
        val = _find_int(pat)
        if val is not None:
            meta[key] = val

    for key, pat in (
        ("interp_bin",     r"interpolated bin\s*:\s*([0-9]+(?:\.[0-9]+)?)"),
        ("doppler_hz",     r"Doppler\s*:\s*([0-9]+(?:\.[0-9]+)?)\s*Hz"),
        ("speed_kmh",      r"speed\s*\([^)]*\)\s*:\s*([0-9]+(?:\.[0-9]+)?)\s*km/h"),
        ("true_speed_kmh", r"true speed\s*([0-9]+(?:\.[0-9]+)?)\s*km/h"),
        ("snr_db",         r"peak\s*/\s*median\s*SNR\s*:\s*([-+]?[0-9]+(?:\.[0-9]+)?)\s*dB"),
    ):
        val = _find_float(pat)
        if val is not None:
            meta[key] = val

    return meta


def _parse_packet_mem(path: str) -> bytes:
    out = bytearray()
    with open(path, "r", encoding="utf-8", errors="ignore") as f:
        for line in f:
            line = line.split("//", 1)[0].split(";", 1)[0].strip()
            if not line:
                continue
            for tok in re.split(r"[\s,]+", line):
                if tok:
                    out.append(int(tok, 16) & 0xFF)
    return bytes(out)


def _parse_samples_hex16(path: str) -> np.ndarray:
    with open(path, "r", encoding="utf-8", errors="ignore") as f:
        text = f.read()

    radix = 16
    m_rad = re.search(r"memory_initialization_radix\s*=\s*(\d+)", text, re.IGNORECASE)
    if m_rad:
        radix = int(m_rad.group(1))
    m_vec = re.search(r"memory_initialization_vector\s*=(.*)", text, re.IGNORECASE | re.DOTALL)
    body = m_vec.group(1) if m_vec else text

    vals = []
    for line in body.splitlines():
        line = line.split("//", 1)[0].split(";", 1)[0].split("#", 1)[0].strip()
        if not line:
            continue
        for tok in re.split(r"[\s,]+", line):
            tok = tok.strip().rstrip(";")
            if not tok:
                continue
            if radix == 16:
                u = int(tok, 16) & 0xFFFF
                vals.append(u - 65536 if u >= 32768 else u)
            else:
                vals.append(int(tok, 10))
    if not vals:
        raise ValueError(f"No samples found in {os.path.basename(path)}.")
    return np.array(vals, dtype="<i2")


def _parse_samples_csv(path: str) -> np.ndarray:
    vals = []
    hex_hint = False
    with open(path, "r", encoding="utf-8", errors="ignore") as f:
        lines = f.readlines()

    for ln in lines[:10]:
        s = ln.split("//", 1)[0].split("#", 1)[0].strip()
        if s and re.fullmatch(r"[0-9A-Fa-f]{4}", s) and re.search(r"[A-Fa-f]", s):
            hex_hint = True
            break

    if hex_hint:
        return _parse_samples_hex16(path)

    for ln in lines:
        s = ln.split("//", 1)[0].split("#", 1)[0].strip()
        if not s:
            continue
        parts = [p.strip() for p in s.split(",") if p.strip()]
        cand = parts[-1]
        try:
            vals.append(int(round(float(cand))))
        except ValueError:
            continue
    if not vals:
        raise ValueError(f"No numeric samples found in {os.path.basename(path)}.")
    return np.clip(np.array(vals, dtype=np.int64), -32768, 32767).astype("<i2")


def load_hil_vector(path: str) -> dict:
    path = os.path.abspath(path)
    if os.path.isdir(path):
        folder = path
        selected_file = None
    elif os.path.isfile(path):
        folder = os.path.dirname(path)
        selected_file = os.path.basename(path).lower()
    else:
        raise FileNotFoundError(f"Path not found: {path}")

    expected_path = os.path.join(folder, "expected.txt")
    expected = parse_expected_txt(expected_path) if os.path.isfile(expected_path) else {}

    p_bin = os.path.join(folder, "packet.bin")
    p_pmem = os.path.join(folder, "packet.mem")

    pkt_info = None
    source_file = None

    if selected_file and selected_file.endswith(".bin"):
        with open(path, "rb") as f:
            pkt_info = unpack_radar_frame(f.read())
        source_file = path
    elif os.path.isfile(p_bin):
        with open(p_bin, "rb") as f:
            pkt_info = unpack_radar_frame(f.read())
        source_file = p_bin
    elif selected_file == "packet.mem" or os.path.isfile(p_pmem):
        target = path if selected_file == "packet.mem" else p_pmem
        pkt_info = unpack_radar_frame(_parse_packet_mem(target))
        source_file = target
    else:
        cand = path if selected_file else None
        if not cand:
            for fname in ("samples.mem", "samples.coe", "samples.csv"):
                fp = os.path.join(folder, fname)
                if os.path.isfile(fp):
                    cand = fp
                    break
        if not cand:
            raise FileNotFoundError(f"No supported HIL vector file found in {folder}")

        ext = os.path.splitext(cand)[1].lower()
        samples = _parse_samples_csv(cand) if ext == ".csv" else _parse_samples_hex16(cand)
        n_samples = len(samples)
        flags = expected.get("flags", FLAG_FS_250KHZ if n_samples > 1024 else 0)
        fs_hz = 250_000 if ((flags & FLAG_FS_250KHZ) or n_samples > 1024) else 10_000
        adc_bits = expected.get("adc_bits", 12)
        angle_deg = expected.get("angle_deg", 30)
        frame_id = expected.get("frame_id", 0)
        raw_pkt = pack_radar_frame(samples, frame_id=frame_id, fs_hz=fs_hz, adc_bits=adc_bits, angle_deg=angle_deg)
        pkt_info = unpack_radar_frame(raw_pkt)
        source_file = cand

    vec_name = expected.get("name") or os.path.basename(folder) or os.path.splitext(os.path.basename(source_file))[0]
    samples = pkt_info["samples"]
    n_samples = len(samples)
    fs_hz = pkt_info["fs_hz"]
    adc_bits = pkt_info["adc_bits"]
    q_max = (1 << (adc_bits - 1)) - 1
    q_min = -(1 << (adc_bits - 1))
    clip_pct = 100.0 * float(np.count_nonzero((samples >= q_max) | (samples <= q_min))) / n_samples

    return {
        "name": vec_name,
        "folder": folder,
        "source_file": source_file,
        "source_kind": os.path.basename(source_file),
        "description": expected.get("description", ""),
        "samples": samples,
        "raw_packet": pkt_info["raw_packet"],
        "fs_hz": fs_hz,
        "n_samples": n_samples,
        "duration_ms": 1000.0 * n_samples / fs_hz,
        "adc_bits": adc_bits,
        "angle_deg": pkt_info["angle_deg"],
        "frame_id": pkt_info["frame_id"],
        "radar_mode": pkt_info["radar_mode"],
        "flags": pkt_info["flags"],
        "crc8": pkt_info["crc8"],
        "q_min": q_min,
        "q_max": q_max,
        "clip_pct": clip_pct,
        "mean_counts": float(np.mean(samples)),
        "expected": expected,
    }


def is_vector_folder(folder: str) -> bool:
    for fname in ("packet.bin", "packet.mem", "samples.mem", "samples.coe", "samples.csv"):
        if os.path.isfile(os.path.join(folder, fname)):
            return True
    return False


def scan_hil_vectors_folder(root_dir: str) -> list:
    root_dir = os.path.abspath(root_dir)
    if is_vector_folder(root_dir):
        return [load_hil_vector(root_dir)]

    loaded = []
    for entry in sorted(os.listdir(root_dir)):
        sub = os.path.join(root_dir, entry)
        if os.path.isdir(sub) and is_vector_folder(sub):
            try:
                loaded.append(load_hil_vector(sub))
            except Exception:
                continue
    return loaded


# ==============================================================================
# 3. TIME-DOMAIN CW BASEBAND SIGNAL SYNTHESIZER
# ==============================================================================
C_LIGHT = 299_792_458.0


def synthesize_cw_baseband(params: dict, rng: np.random.Generator):
    """Synthesize a real-only CW homodyne radar baseband frame (102.4 ms window)."""
    fs = int(params["fs_hz"])
    n_samples = 25_600 if fs == 250_000 else 1_024
    t = np.arange(n_samples, dtype=np.float64) / fs

    fc_hz = float(params["fc_ghz"]) * 1e9
    theta_rad = math.radians(float(params["angle_deg"]))
    v_ms = float(params["speed_kmh"]) / 3.6
    v_radial = v_ms * math.cos(theta_rad)
    f_doppler = (2.0 * v_radial * fc_hz) / C_LIGHT

    sig = np.zeros(n_samples, dtype=np.float64)

    if params["car_present"] and params["target_amp"] > 0.0:
        phi0 = rng.uniform(0.0, 2.0 * math.pi) if params["random_phase"] else 0.0
        sig += float(params["target_amp"]) * np.cos(2.0 * math.pi * f_doppler * t + phi0)

    sig += float(params["dc_offset"])

    clutter_amp = float(params["clutter_amp"])
    if clutter_amp > 0.0:
        for cf, cw in ((3.2, 0.45), (7.8, 0.30), (13.5, 0.15), (21.0, 0.10)):
            c_phi = rng.uniform(0.0, 2.0 * math.pi) if params["random_phase"] else 0.3
            sig += (clutter_amp * cw) * np.cos(2.0 * math.pi * cf * t + c_phi)

    oob_amp = float(params["oob_amp"])
    oob_hz = float(params["oob_khz"]) * 1e3
    if oob_amp > 0.0 and oob_hz > 0.0:
        o_phi = rng.uniform(0.0, 2.0 * math.pi) if params["random_phase"] else 0.0
        sig += oob_amp * np.cos(2.0 * math.pi * oob_hz * t + o_phi)

    noise_rms = float(params["noise_rms"])
    if noise_rms > 0.0:
        sig += rng.normal(0.0, noise_rms, size=n_samples)

    adc_bits = int(params["adc_bits"])
    q_max = (1 << (adc_bits - 1)) - 1
    q_min = -(1 << (adc_bits - 1))

    analog_pre_adc = sig * float(params["vga_gain"])
    scaled = analog_pre_adc * q_max

    if params["dither"]:
        scaled = scaled + rng.uniform(-0.5, 0.5, size=n_samples)

    clip_pct = 100.0 * float(np.count_nonzero((scaled > q_max) | (scaled < q_min))) / n_samples
    quantized = np.clip(np.round(scaled), q_min, q_max).astype(np.int16)

    if params["car_present"] and params["target_amp"] > 0 and noise_rms > 0:
        in_snr_db = 10.0 * math.log10((0.5 * params["target_amp"] ** 2) / (noise_rms ** 2))
    elif not params["car_present"]:
        in_snr_db = float("-inf")
    else:
        in_snr_db = float("inf")

    info = {
        "n_samples": n_samples,
        "fs_hz": fs,
        "duration_ms": 1000.0 * n_samples / fs,
        "f_doppler_hz": f_doppler,
        "q_min": q_min,
        "q_max": q_max,
        "clip_pct": clip_pct,
        "in_snr_db": in_snr_db,
    }
    return t, analog_pre_adc, quantized, info


PRESETS = {
    "01  Clean Target — 100.0 km/h (10 kHz)": {
        "fs_hz": 10_000, "car_present": True, "speed_kmh": 100.0, "angle_deg": 30.0,
        "target_amp": 0.60, "dc_offset": 0.0, "clutter_amp": 0.0, "noise_rms": 0.01,
        "oob_amp": 0.0, "oob_khz": 40.0, "vga_gain": 1.0, "adc_bits": 12, "dither": False,
    },
    "02  Nominal Highway + Clutter + DC Leakage": {
        "fs_hz": 10_000, "car_present": True, "speed_kmh": 118.5, "angle_deg": 30.0,
        "target_amp": 0.14, "dc_offset": 0.35, "clutter_amp": 0.22, "noise_rms": 0.04,
        "oob_amp": 0.0, "oob_khz": 40.0, "vga_gain": 1.0, "adc_bits": 12, "dither": False,
    },
    "03  Low-Velocity Target — 35.0 km/h": {
        "fs_hz": 10_000, "car_present": True, "speed_kmh": 35.0, "angle_deg": 30.0,
        "target_amp": 0.20, "dc_offset": 0.20, "clutter_amp": 0.18, "noise_rms": 0.03,
        "oob_amp": 0.0, "oob_khz": 40.0, "vga_gain": 1.0, "adc_bits": 12, "dither": False,
    },
    "04  High-Velocity Target — 165.0 km/h": {
        "fs_hz": 10_000, "car_present": True, "speed_kmh": 165.0, "angle_deg": 30.0,
        "target_amp": 0.25, "dc_offset": 0.15, "clutter_amp": 0.15, "noise_rms": 0.03,
        "oob_amp": 0.0, "oob_khz": 40.0, "vga_gain": 1.0, "adc_bits": 12, "dither": False,
    },
    "05  Empty Lane — Clutter & AWGN Only": {
        "fs_hz": 10_000, "car_present": False, "speed_kmh": 0.0, "angle_deg": 30.0,
        "target_amp": 0.0, "dc_offset": 0.30, "clutter_amp": 0.25, "noise_rms": 0.05,
        "oob_amp": 0.0, "oob_khz": 40.0, "vga_gain": 1.0, "adc_bits": 12, "dither": False,
    },
    "06  250 kHz Raw + 40 kHz OOB Tone (CIC R=25)": {
        "fs_hz": 250_000, "car_present": True, "speed_kmh": 92.0, "angle_deg": 30.0,
        "target_amp": 0.12, "dc_offset": 0.20, "clutter_amp": 0.15, "noise_rms": 0.12,
        "oob_amp": 0.35, "oob_khz": 40.0, "vga_gain": 1.0, "adc_bits": 12, "dither": True,
    },
    "07  8-Bit Saturation / Clipping Stress": {
        "fs_hz": 10_000, "car_present": True, "speed_kmh": 80.0, "angle_deg": 30.0,
        "target_amp": 0.35, "dc_offset": 0.55, "clutter_amp": 0.30, "noise_rms": 0.05,
        "oob_amp": 0.0, "oob_khz": 40.0, "vga_gain": 1.25, "adc_bits": 8, "dither": False,
    },
}


# ==============================================================================
# 4. EXCEL / CSV BENCH REPORT EXPORTER
# ==============================================================================
def _safe_float(v):
    if v is None:
        return None
    if isinstance(v, (int, float)) and not math.isfinite(v):
        return None
    return round(float(v), 4)


def _summarize_group(rows: list) -> dict:
    """Compute statistical summary for a list of raw frame records belonging to one test case."""
    first = rows[0]
    n_sent = len(rows)
    rx_rows = [r for r in rows if r["rx_received"]]
    n_rx = len(rx_rows)
    crc_errs = sum(1 for r in rx_rows if r["fpga_crc_err"])
    locks = [r for r in rx_rows if r["fpga_target_lock"] and not r["fpga_crc_err"]]
    n_lock = len(locks)
    lock_pct = (100.0 * n_lock / n_rx) if n_rx > 0 else 0.0

    metric_rows = locks if (first["target_present"] and n_lock > 0) else [r for r in rx_rows if not r["fpga_crc_err"]]

    if metric_rows:
        vels = np.array([r["fpga_speed_kmh"] for r in metric_rows], dtype=np.float64)
        bins = np.array([r["fpga_peak_bin"] for r in metric_rows], dtype=np.float64)
        snrs = np.array([r["fpga_snr_db"] for r in metric_rows], dtype=np.float64)
        rtts = np.array([r["rtt_ms"] for r in rx_rows], dtype=np.float64)

        mean_vel = float(np.mean(vels))
        std_vel  = float(np.std(vels))
        mean_bin = float(np.mean(bins))
        mean_snr = float(np.mean(snrs))
        mean_rtt = float(np.mean(rtts))

        ref_v = first["ref_vel_kmh"]
        if first["target_present"] and ref_v is not None:
            errs = vels - float(ref_v)
            mean_err = float(np.mean(errs))
            rmse     = float(np.sqrt(np.mean(errs ** 2)))
            max_abs  = float(np.max(np.abs(errs)))
        else:
            mean_err = rmse = max_abs = None
    else:
        mean_vel = std_vel = mean_bin = mean_snr = mean_rtt = None
        mean_err = rmse = max_abs = None

    if n_rx == 0 or crc_errs > 0:
        verdict = "FAIL"
    elif not first["target_present"]:
        verdict = "PASS" if lock_pct == 0.0 else "FAIL"
    else:
        verdict = "PASS" if (lock_pct >= 99.0 and (max_abs is None or max_abs <= 1.0)) else "WARN"

    return {
        "Category":            first["category"],
        "Test_Name":           first["test_name"],
        "Fs_kHz":              first["fs_hz"] / 1000.0,
        "CIC_Expected":        "R=25" if first["fs_hz"] >= 100_000 else "R=1",
        "ADC_Bits":            first["adc_bits"],
        "Angle_deg":           first["angle_deg"],
        "Target_Present":      "YES" if first["target_present"] else "NO",
        "Ref_Vel_kmh":         _safe_float(first["ref_vel_kmh"]),
        "Expected_Doppler_Hz": _safe_float(first["expected_doppler_hz"]),
        "Expected_Bin":        _safe_float(first["expected_bin"]),
        "Input_Time_SNR_dB":   _safe_float(first["input_snr_db"]),
        "Noise_RMS_FS":        _safe_float(first["noise_rms"]),
        "Clip_pct":            _safe_float(first["clip_pct"]),
        "Frames_Sent":         n_sent,
        "Frames_RX":           n_rx,
        "CRC_Errors":          crc_errs,
        "Lock_Rate_pct":       round(lock_pct, 1),
        "Mean_FPGA_Vel_kmh":   _safe_float(mean_vel),
        "Std_FPGA_Vel_kmh":    _safe_float(std_vel),
        "Mean_Err_kmh":        _safe_float(mean_err),
        "RMSE_kmh":            _safe_float(rmse),
        "Max_Abs_Err_kmh":     _safe_float(max_abs),
        "Mean_Peak_Bin":       _safe_float(mean_bin),
        "Mean_FPGA_SNR_dB":    _safe_float(mean_snr),
        "Mean_RTT_ms":         _safe_float(mean_rtt),
        "Verdict":             verdict,
    }


def export_suite_results(out_path: str, meta: dict, raw_frames: list, crc_rows: list) -> str:
    """Save structured HIL suite results to a multi-sheet Excel (.xlsx) workbook (or CSV fallback)."""
    def _ordered_groups(cat_list):
        order = []
        buckets = {}
        for r in raw_frames:
            if r["category"] in cat_list:
                k = (r["category"], r["test_name"])
                if k not in buckets:
                    buckets[k] = []
                    order.append(k)
                buckets[k].append(r)
        return [_summarize_group(buckets[k]) for k in order]

    profile_summary = _ordered_groups(["SYNTHETIC_PROFILE", "SIONNA_HIL"])
    vel_sweep       = _ordered_groups(["VELOCITY_SWEEP"])
    angle_sweep     = _ordered_groups(["ANGLE_SWEEP"])
    snr_sweep       = _ordered_groups(["SNR_SWEEP"])

    vel_cols = [
        "Ref_Vel_kmh", "Expected_Doppler_Hz", "Expected_Bin", "Frames_Sent", "Frames_RX",
        "Lock_Rate_pct", "Mean_FPGA_Vel_kmh", "Mean_Err_kmh", "RMSE_kmh", "Max_Abs_Err_kmh",
        "Std_FPGA_Vel_kmh", "Mean_Peak_Bin", "Mean_FPGA_SNR_dB", "Mean_RTT_ms", "Verdict",
    ]
    ang_cols = [
        "Angle_deg", "Ref_Vel_kmh", "Expected_Doppler_Hz", "Expected_Bin", "Frames_RX",
        "Lock_Rate_pct", "Mean_FPGA_Vel_kmh", "Mean_Err_kmh", "Max_Abs_Err_kmh",
        "Mean_Peak_Bin", "Mean_FPGA_SNR_dB", "Verdict",
    ]
    snr_cols = [
        "Noise_RMS_FS", "Input_Time_SNR_dB", "Ref_Vel_kmh", "Frames_RX", "Lock_Rate_pct",
        "Mean_FPGA_SNR_dB", "Mean_FPGA_Vel_kmh", "Mean_Err_kmh", "Max_Abs_Err_kmh", "Verdict",
    ]
    prof_cols = [
        "Category", "Test_Name", "Fs_kHz", "CIC_Expected", "ADC_Bits", "Angle_deg",
        "Target_Present", "Ref_Vel_kmh", "Expected_Bin", "Frames_Sent", "Frames_RX",
        "CRC_Errors", "Lock_Rate_pct", "Mean_FPGA_Vel_kmh", "Mean_Err_kmh", "RMSE_kmh",
        "Max_Abs_Err_kmh", "Mean_Peak_Bin", "Mean_FPGA_SNR_dB", "Clip_pct", "Mean_RTT_ms", "Verdict",
    ]

    if HAS_OPENPYXL and out_path.lower().endswith(".xlsx"):
        wb = openpyxl.Workbook()
        hdr_fill  = PatternFill("solid", fgColor="002060")
        hdr_font  = Font(name="Calibri", size=10, bold=True, color="FFFFFF")
        pass_fill = PatternFill("solid", fgColor="E8F5E9")
        pass_font = Font(name="Calibri", size=10, bold=True, color="1E7E34")
        fail_fill = PatternFill("solid", fgColor="FEE2E2")
        fail_font = Font(name="Calibri", size=10, bold=True, color="B91C1C")
        warn_fill = PatternFill("solid", fgColor="FEF3C7")
        warn_font = Font(name="Calibri", size=10, bold=True, color="92400E")
        body_font = Font(name="Calibri", size=10)

        def _write_sheet(ws, columns, row_dicts):
            ws.freeze_panes = "A2"
            ws.append(columns)
            for c_idx in range(1, len(columns) + 1):
                cell = ws.cell(row=1, column=c_idx)
                cell.fill = hdr_fill
                cell.font = hdr_font
                cell.alignment = Alignment(horizontal="center", vertical="center")
            for rd in row_dicts:
                ws.append([rd.get(col) for col in columns])
                r_idx = ws.max_row
                for c_idx, col in enumerate(columns, start=1):
                    cell = ws.cell(row=r_idx, column=c_idx)
                    cell.font = body_font
                    if col == "Verdict":
                        v = str(cell.value or "")
                        cell.alignment = Alignment(horizontal="center")
                        if v == "PASS":
                            cell.fill, cell.font = pass_fill, pass_font
                        elif v == "FAIL":
                            cell.fill, cell.font = fail_fill, fail_font
                        elif v == "WARN":
                            cell.fill, cell.font = warn_fill, warn_font
            for c_idx, col in enumerate(columns, start=1):
                max_len = len(str(col))
                for r_idx in range(2, min(ws.max_row + 1, 200)):
                    val = ws.cell(row=r_idx, column=c_idx).value
                    if val is not None:
                        max_len = max(max_len, len(str(val)))
                ws.column_dimensions[get_column_letter(c_idx)].width = min(max_len + 4, 46)

        ws_meta = wb.active
        ws_meta.title = "Metadata"
        _write_sheet(ws_meta, ["Field", "Value"], [{"Field": k, "Value": v} for k, v in meta.items()])
        _write_sheet(wb.create_sheet("Profile_Summary"), prof_cols, profile_summary)
        _write_sheet(wb.create_sheet("Velocity_Sweep"), vel_cols, vel_sweep)
        _write_sheet(wb.create_sheet("Angle_Sweep"), ang_cols, angle_sweep)
        _write_sheet(wb.create_sheet("SNR_Sweep"), snr_cols, snr_sweep)

        crc_cols = [
            "Trial", "Frame_ID", "Corrupt_Byte_Index", "Original_Byte_Hex", "Corrupted_Byte_Hex",
            "Packet_CRC_Hex", "RX_Received", "FPGA_CRC_Err_Flag", "FPGA_Target_Lock", "RTT_ms", "Verdict",
        ]
        _write_sheet(wb.create_sheet("CRC_Injection"), crc_cols, crc_rows)

        raw_cols = [
            "timestamp", "category", "test_name", "frame_id", "fs_hz", "adc_bits", "angle_deg",
            "target_present", "ref_vel_kmh", "expected_doppler_hz", "expected_bin", "noise_rms",
            "input_snr_db", "clip_pct", "tx_len_bytes", "tx_crc_hex", "rx_received", "rtt_ms",
            "fpga_speed_cms", "fpga_speed_kmh", "vel_err_kmh", "fpga_peak_bin", "fpga_snr_db",
            "fpga_target_lock", "fpga_crc_err", "fpga_cic_active", "fpga_status_hex",
        ]
        _write_sheet(wb.create_sheet("Raw_Frames"), raw_cols, raw_frames)
        wb.save(out_path)
        return out_path

    base = os.path.splitext(out_path)[0]
    bundles = [
        (f"{base}_profile_summary.csv", prof_cols, profile_summary),
        (f"{base}_velocity_sweep.csv", vel_cols, vel_sweep),
        (f"{base}_angle_sweep.csv", ang_cols, angle_sweep),
        (f"{base}_snr_sweep.csv", snr_cols, snr_sweep),
        (f"{base}_crc_injection.csv", list(crc_rows[0].keys()) if crc_rows else ["Trial"], crc_rows),
        (f"{base}_raw_frames.csv", list(raw_frames[0].keys()) if raw_frames else ["frame_id"], raw_frames),
    ]
    for csv_path, cols, rows_list in bundles:
        with open(csv_path, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=cols, extrasaction="ignore")
            w.writeheader()
            w.writerows(rows_list)
    return f"{base}_profile_summary.csv"


# ==============================================================================
# 5. LABORATORY INSTRUMENT GUI (PyQt6 / PyQt5 Auto-Fallback)
# ==============================================================================
def _launch_gui():
    try:
        from PyQt6 import QtCore, QtGui, QtWidgets
        from matplotlib.backends.backend_qtagg import (
            FigureCanvasQTAgg as FigureCanvas,
            NavigationToolbar2QT as NavigationToolbar,
        )
        QT_VER = 6
    except ImportError:
        from PyQt5 import QtCore, QtGui, QtWidgets
        from matplotlib.backends.backend_qt5agg import (
            FigureCanvasQTAgg as FigureCanvas,
            NavigationToolbar2QT as NavigationToolbar,
        )
        QT_VER = 5

    from matplotlib.figure import Figure

    QtHorizontal = QtCore.Qt.Orientation.Horizontal if QT_VER == 6 else QtCore.Qt.Horizontal
    AlignRight   = QtCore.Qt.AlignmentFlag.AlignRight if QT_VER == 6 else QtCore.Qt.AlignRight
    AlignVCenter = QtCore.Qt.AlignmentFlag.AlignVCenter if QT_VER == 6 else QtCore.Qt.AlignVCenter
    NoFrame      = QtWidgets.QFrame.Shape.NoFrame if QT_VER == 6 else QtWidgets.QFrame.NoFrame

    LAB_QSS = """
    QMainWindow, QWidget {
        background-color: #1b1d21;
        color: #d4d8df;
        font-family: 'Segoe UI', 'Helvetica Neue', Arial, sans-serif;
        font-size: 11px;
    }
    QFrame#sidebarPanel {
        background-color: #202328;
        border-right: 1px solid #30353e;
    }
    QFrame#kpiCell {
        background-color: #202328;
        border: 1px solid #30353e;
        border-radius: 2px;
    }
    QLabel#kpiTitle {
        color: #7d8694;
        font-size: 9px;
        font-weight: 600;
        letter-spacing: 0.6px;
    }
    QLabel#kpiValue {
        color: #e6e9ef;
        font-family: 'Consolas', 'Courier New', monospace;
        font-size: 12.5px;
        font-weight: 700;
    }
    QLabel#sectionHeader {
        color: #9ba3b0;
        font-size: 10px;
        font-weight: 700;
        letter-spacing: 0.9px;
        padding: 4px 0px 2px 0px;
        border-bottom: 1px solid #30353e;
    }
    QLabel#paramLabel { color: #bcc3cf; font-size: 11px; }
    QLabel#hdrStrip {
        background-color: #17191d;
        border: 1px solid #2d323b;
        border-radius: 2px;
        padding: 5px 8px;
        font-family: 'Consolas', 'Courier New', monospace;
        font-size: 10.5px;
        color: #9ba3b0;
    }
    QLabel#vecBanner {
        background-color: #19222d;
        border: 1px solid #2f4b6e;
        border-radius: 2px;
        padding: 4px 8px;
        font-family: 'Consolas', 'Courier New', monospace;
        font-size: 10px;
        color: #b8cfe8;
    }
    QLineEdit, QComboBox, QSpinBox, QDoubleSpinBox {
        background-color: #16181c;
        border: 1px solid #363c46;
        border-radius: 2px;
        padding: 3px 6px;
        color: #e6e9ef;
        font-family: 'Consolas', 'Courier New', monospace;
        font-size: 11px;
        min-height: 18px;
    }
    QLineEdit:focus, QComboBox:focus, QSpinBox:focus, QDoubleSpinBox:focus { border: 1px solid #4a88c7; }
    QComboBox:disabled, QSpinBox:disabled, QDoubleSpinBox:disabled {
        background-color: #1a1c20; color: #6b7380; border-color: #2b3038;
    }
    QComboBox::drop-down { border-left: 1px solid #363c46; width: 18px; }
    QRadioButton, QCheckBox { spacing: 6px; color: #c7cdd8; font-size: 11px; }
    QRadioButton:disabled, QCheckBox:disabled { color: #6b7380; }
    QRadioButton::indicator, QCheckBox::indicator {
        width: 13px; height: 13px; background-color: #16181c;
        border: 1px solid #4c5462; border-radius: 2px;
    }
    QRadioButton::indicator { border-radius: 7px; }
    QRadioButton::indicator:checked, QCheckBox::indicator:checked {
        background-color: #3d75ad; border: 1px solid #6ba0d6;
    }
    QPushButton {
        background-color: #2a2e36; border: 1px solid #3e4551; border-radius: 2px;
        padding: 5px 10px; color: #dde1e8; font-weight: 600; font-size: 11px;
    }
    QPushButton:hover { background-color: #333944; border-color: #525b6b; }
    QPushButton:pressed { background-color: #23272e; }
    QPushButton:disabled { background-color: #1e2126; border-color: #2a2e35; color: #5c6370; }
    QPushButton#btnPrimary { background-color: #2a5580; border: 1px solid #467bb0; color: #eef3f8; }
    QPushButton#btnPrimary:hover { background-color: #326496; }
    QPushButton#btnSuite {
        background-color: #1e6b38; border: 1px solid #2fa356; color: #f0fdf4; padding: 6px 10px;
    }
    QPushButton#btnSuite:hover { background-color: #258044; }
    QPushButton#btnConnect[connected="true"] {
        background-color: #6b2929; border: 1px solid #964242; color: #f4e6e6;
    }
    QPushButton#btnStop:enabled {
        background-color: #6b2929; border: 1px solid #964242; color: #f4e6e6;
    }
    QProgressBar {
        background-color: #14161a; border: 1px solid #363c46; border-radius: 2px;
        text-align: center; color: #e6e9ef;
        font-family: 'Consolas', 'Courier New', monospace; font-size: 10px; height: 16px;
    }
    QProgressBar::chunk { background-color: #2a7a47; }
    QSlider::groove:horizontal { height: 3px; background: #333842; border-radius: 1px; }
    QSlider::sub-page:horizontal { background: #4a88c7; height: 3px; border-radius: 1px; }
    QSlider::sub-page:horizontal:disabled { background: #333842; }
    QSlider::handle:horizontal {
        background: #c8cfd9; border: 1px solid #16181c;
        width: 9px; height: 14px; margin: -6px 0; border-radius: 1px;
    }
    QSlider::handle:horizontal:disabled { background: #555c68; }
    QPlainTextEdit {
        background-color: #131518; border: 1px solid #30353e; border-radius: 2px;
        font-family: 'Consolas', 'Courier New', monospace; font-size: 10.5px;
        color: #c5cbd6; padding: 4px;
    }
    QStatusBar {
        background-color: #17191d; border-top: 1px solid #2d323b; color: #8c95a4;
        font-family: 'Consolas', 'Courier New', monospace; font-size: 10.5px;
    }
    QScrollBar:vertical { background: #1b1d21; width: 8px; margin: 0; }
    QScrollBar::handle:vertical { background: #383e48; min-height: 24px; border-radius: 2px; }
    QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height: 0px; }
    """

    class SectionHeader(QtWidgets.QLabel):
        def __init__(self, text: str):
            super().__init__(text.upper())
            self.setObjectName("sectionHeader")

    class KPICell(QtWidgets.QFrame):
        def __init__(self, title: str, init_val: str = "--"):
            super().__init__()
            self.setObjectName("kpiCell")
            lay = QtWidgets.QVBoxLayout(self)
            lay.setContentsMargins(9, 5, 9, 5)
            lay.setSpacing(1)
            self.lbl_t = QtWidgets.QLabel(title.upper())
            self.lbl_t.setObjectName("kpiTitle")
            self.lbl_v = QtWidgets.QLabel(init_val)
            self.lbl_v.setObjectName("kpiValue")
            lay.addWidget(self.lbl_t)
            lay.addWidget(self.lbl_v)

        def set_title(self, title: str):
            self.lbl_t.setText(title.upper())

        def set_value(self, val: str, color: str = "#e6e9ef"):
            self.lbl_v.setText(val)
            self.lbl_v.setStyleSheet(f"color: {color};")

    class ParamRow(QtWidgets.QWidget):
        valueChanged = QtCore.pyqtSignal(float)

        def __init__(self, label: str, unit: str, vmin: float, vmax: float, step: float, decimals: int, init_val: float):
            super().__init__()
            self._scale = int(round(1.0 / step))
            lay = QtWidgets.QHBoxLayout(self)
            lay.setContentsMargins(0, 1, 0, 1)
            lay.setSpacing(6)

            lbl = QtWidgets.QLabel(label)
            lbl.setObjectName("paramLabel")
            lbl.setFixedWidth(134)
            lay.addWidget(lbl)

            self.slider = QtWidgets.QSlider(QtHorizontal)
            self.slider.setRange(int(round(vmin * self._scale)), int(round(vmax * self._scale)))
            lay.addWidget(self.slider, stretch=1)

            self.spin = QtWidgets.QDoubleSpinBox()
            self.spin.setRange(vmin, vmax)
            self.spin.setSingleStep(step)
            self.spin.setDecimals(decimals)
            self.spin.setFixedWidth(78)
            self.spin.setAlignment(AlignRight | AlignVCenter)
            if unit:
                self.spin.setSuffix(f" {unit}")
            lay.addWidget(self.spin)

            self.setValue(init_val)
            self.slider.valueChanged.connect(self._on_slider)
            self.spin.valueChanged.connect(self._on_spin)

        def _on_slider(self, iv: int):
            val = iv / self._scale
            self.spin.blockSignals(True)
            self.spin.setValue(val)
            self.spin.blockSignals(False)
            self.valueChanged.emit(val)

        def _on_spin(self, val: float):
            self.slider.blockSignals(True)
            self.slider.setValue(int(round(val * self._scale)))
            self.slider.blockSignals(False)
            self.valueChanged.emit(val)

        def value(self) -> float:
            return float(self.spin.value())

        def setValue(self, val: float):
            self.slider.blockSignals(True)
            self.spin.blockSignals(True)
            self.spin.setValue(val)
            self.slider.setValue(int(round(val * self._scale)))
            self.slider.blockSignals(False)
            self.spin.blockSignals(False)

    class SerialRxWorker(QtCore.QObject):
        """Background QThread listener decoding 14-byte FPGA telemetry replies."""
        packetReceived = QtCore.pyqtSignal(dict)
        errorOccurred = QtCore.pyqtSignal(str)

        def __init__(self, ser_obj, rx_queue: queue.Queue):
            super().__init__()
            self.ser = ser_obj
            self.rx_queue = rx_queue
            self.running = True

        @QtCore.pyqtSlot()
        def run(self):
            buf = bytearray()
            while self.running and self.ser and self.ser.is_open:
                try:
                    chunk = self.ser.read(64)
                    if not chunk:
                        continue
                    buf.extend(chunk)
                    while len(buf) >= TELEM_SIZE:
                        idx = buf.find(SYNC_RX)
                        if idx < 0:
                            del buf[:-1]
                            break
                        if idx > 0:
                            del buf[:idx]
                        if len(buf) < TELEM_SIZE:
                            break
                        parsed = parse_telemetry_packet(bytes(buf[:TELEM_SIZE]))
                        if parsed:
                            del buf[:TELEM_SIZE]
                            self.rx_queue.put((time.perf_counter(), parsed))
                            self.packetReceived.emit(parsed)
                        else:
                            del buf[:2]
                except Exception as exc:
                    if self.running:
                        self.errorOccurred.emit(str(exc))
                    break

    class RadarHILWindow(QtWidgets.QMainWindow):
        burstFrameReady = QtCore.pyqtSignal(dict, object, object, object, dict)
        burstLogMsg = QtCore.pyqtSignal(str, str)
        burstFinished = QtCore.pyqtSignal()
        suiteProgress = QtCore.pyqtSignal(int, int, str)
        suiteFinished = QtCore.pyqtSignal(str, str)

        def __init__(self):
            super().__init__()
            self.setWindowTitle(
                "RADAR HIL SIGNAL GENERATOR, VECTOR IMPORTER & AUTO-BENCH (v4)  |  RADAR_HIL_V1"
            )
            self.resize(1460, 900)

            self.rng = np.random.default_rng()
            self.ser = None
            self.rx_thread = None
            self.rx_worker = None
            self.rx_queue = queue.Queue()
            self.burst_thread = None
            self.burst_stop = threading.Event()
            self.suite_thread = None
            self.suite_stop = threading.Event()
            self._suite_running = False
            self.frame_id = 0

            self.imported_vectors = {}
            self.active_vector = None
            self._loading_profile = False

            self.current_t = None
            self.current_analog = None
            self.current_quant = None
            self.current_info = None

            self.burstFrameReady.connect(self._update_plots)
            self.burstLogMsg.connect(self._log)
            self.burstFinished.connect(self._on_burst_finished)
            self.suiteProgress.connect(self._on_suite_progress)
            self.suiteFinished.connect(self._on_suite_finished)

            self._build_ui()
            self._refresh_ports()
            self._apply_profile("02  Nominal Highway + Clutter + DC Leakage")

        def _build_ui(self):
            central = QtWidgets.QWidget()
            self.setCentralWidget(central)
            root_lay = QtWidgets.QHBoxLayout(central)
            root_lay.setContentsMargins(0, 0, 0, 0)
            root_lay.setSpacing(0)

            # ---------------- LEFT BENCH CONTROL SIDEBAR ----------------
            sidebar = QtWidgets.QFrame()
            sidebar.setObjectName("sidebarPanel")
            sidebar.setFixedWidth(400)
            sb_lay = QtWidgets.QVBoxLayout(sidebar)
            sb_lay.setContentsMargins(0, 0, 0, 0)
            root_lay.addWidget(sidebar)

            scroll = QtWidgets.QScrollArea()
            scroll.setWidgetResizable(True)
            scroll.setFrameShape(NoFrame)
            sb_lay.addWidget(scroll)

            ctrl_host = QtWidgets.QWidget()
            ctrl_host.setStyleSheet("background-color: #202328;")
            ctrl_lay = QtWidgets.QVBoxLayout(ctrl_host)
            ctrl_lay.setContentsMargins(12, 10, 12, 10)
            ctrl_lay.setSpacing(6)
            scroll.setWidget(ctrl_host)

            # SECTION 1: TEST PROFILE & VECTOR IMPORT
            ctrl_lay.addWidget(SectionHeader("Test Profile & Sionna Vector Import"))
            self.cb_preset = QtWidgets.QComboBox()
            self.cb_preset.addItems(list(PRESETS.keys()))
            self.cb_preset.currentTextChanged.connect(self._apply_profile)
            ctrl_lay.addWidget(self.cb_preset)

            r_path = QtWidgets.QHBoxLayout()
            self.ed_vec_path = QtWidgets.QLineEdit()
            self.ed_vec_path.setPlaceholderText("Path to packet.bin, samples.*, or hil_vectors folder...")
            self.ed_vec_path.returnPressed.connect(self._import_from_path_box)
            r_path.addWidget(self.ed_vec_path, stretch=1)
            btn_load_path = QtWidgets.QPushButton("Load")
            btn_load_path.setFixedWidth(50)
            btn_load_path.clicked.connect(self._import_from_path_box)
            r_path.addWidget(btn_load_path)
            ctrl_lay.addLayout(r_path)

            r_imp = QtWidgets.QHBoxLayout()
            btn_imp_file = QtWidgets.QPushButton("Import File...")
            btn_imp_file.clicked.connect(self._browse_vector_file)
            btn_imp_dir = QtWidgets.QPushButton("Import Folder...")
            btn_imp_dir.clicked.connect(self._browse_vector_folder)
            r_imp.addWidget(btn_imp_file)
            r_imp.addWidget(btn_imp_dir)
            ctrl_lay.addLayout(r_imp)

            self.chk_exact_fid = QtWidgets.QCheckBox("Use imported file Frame ID (bit-exact CRC)")
            self.chk_exact_fid.setChecked(True)
            self.chk_exact_fid.setEnabled(False)
            self.chk_exact_fid.stateChanged.connect(self._on_exact_fid_toggled)
            ctrl_lay.addWidget(self.chk_exact_fid)

            # SECTION 2: SIGNAL & KINEMATICS
            ctrl_lay.addSpacing(4)
            ctrl_lay.addWidget(SectionHeader("Signal & Kinematics"))

            row_fs = QtWidgets.QHBoxLayout()
            row_fs.addWidget(QtWidgets.QLabel("Sample Rate:"))
            self.rb_10k = QtWidgets.QRadioButton("10 kHz (R=1)")
            self.rb_250k = QtWidgets.QRadioButton("250 kHz (CIC R=25)")
            self.rb_10k.setChecked(True)
            self.rb_10k.toggled.connect(self._on_synth_param_changed)
            row_fs.addWidget(self.rb_10k)
            row_fs.addWidget(self.rb_250k)
            row_fs.addStretch(1)
            ctrl_lay.addLayout(row_fs)

            row_chk = QtWidgets.QHBoxLayout()
            self.chk_car = QtWidgets.QCheckBox("Target Present")
            self.chk_car.setChecked(True)
            self.chk_car.stateChanged.connect(self._on_synth_param_changed)
            self.chk_rand_phi = QtWidgets.QCheckBox("Random Phase")
            self.chk_rand_phi.setChecked(True)
            self.chk_rand_phi.stateChanged.connect(self._on_synth_param_changed)
            row_chk.addWidget(self.chk_car)
            row_chk.addWidget(self.chk_rand_phi)
            row_chk.addStretch(1)
            ctrl_lay.addLayout(row_chk)

            self.s_speed = ParamRow("Target Velocity", "km/h", 0.0, 220.0, 0.5, 1, 118.5)
            self.s_angle = ParamRow("Depression Angle", "deg", 0.0, 75.0, 1.0, 0, 30.0)
            self.s_fc    = ParamRow("Carrier Frequency", "GHz", 2.400, 2.485, 0.005, 3, 2.450)
            self.s_amp   = ParamRow("Target Echo Amp", "FS", 0.0, 1.0, 0.01, 2, 0.14)
            for w in (self.s_speed, self.s_angle, self.s_fc, self.s_amp):
                w.valueChanged.connect(self._on_synth_param_changed)
                ctrl_lay.addWidget(w)

            # SECTION 3: RF IMPAIRMENTS & NOISE
            ctrl_lay.addSpacing(4)
            ctrl_lay.addWidget(SectionHeader("Channel Impairments & AWGN"))
            self.s_dc      = ParamRow("TX-RX DC Leakage", "FS", -0.80, 0.80, 0.01, 2, 0.35)
            self.s_clutter = ParamRow("Static Clutter (LF)", "FS", 0.00, 0.80, 0.01, 2, 0.22)
            self.s_noise   = ParamRow("AWGN Noise RMS", "FS", 0.000, 0.500, 0.005, 3, 0.040)
            self.s_oob_amp = ParamRow("OOB Interferer Amp", "FS", 0.00, 0.80, 0.01, 2, 0.00)
            self.s_oob_khz = ParamRow("OOB Interferer Freq", "kHz", 1.0, 100.0, 1.0, 1, 40.0)
            for w in (self.s_dc, self.s_clutter, self.s_noise, self.s_oob_amp, self.s_oob_khz):
                w.valueChanged.connect(self._on_synth_param_changed)
                ctrl_lay.addWidget(w)

            # SECTION 4: ADC QUANTIZATION
            ctrl_lay.addSpacing(4)
            ctrl_lay.addWidget(SectionHeader("ADC Quantization & Scope"))
            row_q = QtWidgets.QHBoxLayout()
            row_q.addWidget(QtWidgets.QLabel("Resolution:"))
            self.cb_bits = QtWidgets.QComboBox()
            self.cb_bits.addItems(["8", "10", "12", "14", "16"])
            self.cb_bits.setCurrentText("12")
            self.cb_bits.setFixedWidth(64)
            self.cb_bits.currentTextChanged.connect(self._on_synth_param_changed)
            row_q.addWidget(self.cb_bits)
            row_q.addWidget(QtWidgets.QLabel("bit"))
            row_q.addSpacing(12)
            self.chk_dither = QtWidgets.QCheckBox("±0.5 LSB Dither")
            self.chk_dither.stateChanged.connect(self._on_synth_param_changed)
            row_q.addWidget(self.chk_dither)
            row_q.addStretch(1)
            ctrl_lay.addLayout(row_q)

            self.s_vga  = ParamRow("Analog VGA Gain", "x", 0.25, 3.00, 0.05, 2, 1.00)
            self.s_zoom = ParamRow("Timebase Zoom", "ms", 0.5, 50.0, 0.5, 1, 12.0)
            self.s_vga.valueChanged.connect(self._on_synth_param_changed)
            self.s_zoom.valueChanged.connect(self._on_zoom_changed)
            ctrl_lay.addWidget(self.s_vga)
            ctrl_lay.addWidget(self.s_zoom)

            self.btn_regen = QtWidgets.QPushButton("Regenerate Frame")
            self.btn_regen.clicked.connect(self._on_synth_param_changed)
            ctrl_lay.addWidget(self.btn_regen)

            self._synth_only_widgets = [
                self.rb_10k, self.rb_250k, self.chk_car, self.chk_rand_phi,
                self.s_speed, self.s_angle, self.s_fc, self.s_amp,
                self.s_dc, self.s_clutter, self.s_noise, self.s_oob_amp, self.s_oob_khz,
                self.cb_bits, self.chk_dither, self.s_vga, self.btn_regen,
            ]

            # SECTION 5: SERIAL HIL INTERFACE
            ctrl_lay.addSpacing(4)
            ctrl_lay.addWidget(SectionHeader("UART HIL Interface"))

            r_com = QtWidgets.QHBoxLayout()
            r_com.addWidget(QtWidgets.QLabel("Port:"))
            self.cb_port = QtWidgets.QComboBox()
            r_com.addWidget(self.cb_port, stretch=1)
            btn_ref = QtWidgets.QPushButton("Scan")
            btn_ref.setFixedWidth(58)
            btn_ref.clicked.connect(self._refresh_ports)
            r_com.addWidget(btn_ref)
            ctrl_lay.addLayout(r_com)

            r_baud = QtWidgets.QHBoxLayout()
            r_baud.addWidget(QtWidgets.QLabel("Baud:"))
            self.cb_baud = QtWidgets.QComboBox()
            self.cb_baud.addItems(["115200", "230400", "460800", "921600", "1000000"])
            self.cb_baud.setCurrentText("921600")
            self.cb_baud.setFixedWidth(92)
            r_baud.addWidget(self.cb_baud)
            self.btn_connect = QtWidgets.QPushButton("Connect")
            self.btn_connect.setObjectName("btnConnect")
            self.btn_connect.setProperty("connected", False)
            self.btn_connect.clicked.connect(self._toggle_connect)
            r_baud.addWidget(self.btn_connect, stretch=1)
            ctrl_lay.addLayout(r_baud)

            self.btn_single = QtWidgets.QPushButton("Transmit Single Frame")
            self.btn_single.setObjectName("btnPrimary")
            self.btn_single.clicked.connect(self._send_single_packet)
            ctrl_lay.addWidget(self.btn_single)

            r_b1 = QtWidgets.QHBoxLayout()
            r_b1.addWidget(QtWidgets.QLabel("Count (0=∞):"))
            self.sp_bcount = QtWidgets.QSpinBox()
            self.sp_bcount.setRange(0, 10000)
            self.sp_bcount.setValue(10)
            r_b1.addWidget(self.sp_bcount)
            r_b1.addWidget(QtWidgets.QLabel("Interval:"))
            self.sp_bgap = QtWidgets.QSpinBox()
            self.sp_bgap.setRange(0, 5000)
            self.sp_bgap.setSingleStep(10)
            self.sp_bgap.setValue(100)
            self.sp_bgap.setSuffix(" ms")
            r_b1.addWidget(self.sp_bgap)
            ctrl_lay.addLayout(r_b1)

            r_b2 = QtWidgets.QHBoxLayout()
            self.chk_sweep = QtWidgets.QCheckBox("Vel. Sweep:")
            r_b2.addWidget(self.chk_sweep)
            self.sp_sw_start = QtWidgets.QDoubleSpinBox()
            self.sp_sw_start.setRange(0, 220)
            self.sp_sw_start.setDecimals(0)
            self.sp_sw_start.setValue(30)
            r_b2.addWidget(self.sp_sw_start)
            r_b2.addWidget(QtWidgets.QLabel("to"))
            self.sp_sw_end = QtWidgets.QDoubleSpinBox()
            self.sp_sw_end.setRange(0, 220)
            self.sp_sw_end.setDecimals(0)
            self.sp_sw_end.setValue(160)
            self.sp_sw_end.setSuffix(" km/h")
            r_b2.addWidget(self.sp_sw_end)
            ctrl_lay.addLayout(r_b2)

            r_b3 = QtWidgets.QHBoxLayout()
            self.btn_burst_start = QtWidgets.QPushButton("Start Burst")
            self.btn_burst_start.clicked.connect(self._start_burst)
            self.btn_burst_stop = QtWidgets.QPushButton("Stop")
            self.btn_burst_stop.setObjectName("btnStop")
            self.btn_burst_stop.setEnabled(False)
            self.btn_burst_stop.clicked.connect(self._stop_burst)
            r_b3.addWidget(self.btn_burst_start, stretch=2)
            r_b3.addWidget(self.btn_burst_stop, stretch=1)
            ctrl_lay.addLayout(r_b3)

            # SECTION 6: ONE-CLICK AUTOMATED FPGA SUITE & EXCEL LOGGER
            ctrl_lay.addSpacing(6)
            ctrl_lay.addWidget(SectionHeader("Automated HIL Test Suite & Excel Logger"))

            r_sc1 = QtWidgets.QHBoxLayout()
            self.chk_suite_presets = QtWidgets.QCheckBox("Presets (01–07)")
            self.chk_suite_presets.setChecked(True)
            self.chk_suite_sionna = QtWidgets.QCheckBox("Imported Sionna")
            self.chk_suite_sionna.setChecked(True)
            r_sc1.addWidget(self.chk_suite_presets)
            r_sc1.addWidget(self.chk_suite_sionna)
            ctrl_lay.addLayout(r_sc1)

            r_sc2 = QtWidgets.QHBoxLayout()
            self.chk_suite_vel = QtWidgets.QCheckBox("Vel Sweep (20–200)")
            self.chk_suite_vel.setChecked(True)
            self.chk_suite_extra = QtWidgets.QCheckBox("Angle / SNR / CRC")
            self.chk_suite_extra.setChecked(True)
            r_sc2.addWidget(self.chk_suite_vel)
            r_sc2.addWidget(self.chk_suite_extra)
            ctrl_lay.addLayout(r_sc2)

            r_sbtn = QtWidgets.QHBoxLayout()
            self.btn_suite_run = QtWidgets.QPushButton("Run Full Suite & Export Excel")
            self.btn_suite_run.setObjectName("btnSuite")
            self.btn_suite_run.clicked.connect(self._start_auto_suite)
            self.btn_suite_stop = QtWidgets.QPushButton("Abort")
            self.btn_suite_stop.setObjectName("btnStop")
            self.btn_suite_stop.setEnabled(False)
            self.btn_suite_stop.clicked.connect(self._stop_auto_suite)
            r_sbtn.addWidget(self.btn_suite_run, stretch=3)
            r_sbtn.addWidget(self.btn_suite_stop, stretch=1)
            ctrl_lay.addLayout(r_sbtn)

            self.pb_suite = QtWidgets.QProgressBar()
            self.pb_suite.setValue(0)
            self.pb_suite.setFormat("Idle — Import Sionna folder first if desired")
            ctrl_lay.addWidget(self.pb_suite)

            ctrl_lay.addStretch(1)

            # ---------------- RIGHT INSTRUMENT DISPLAY AREA ----------------
            right_host = QtWidgets.QWidget()
            right_lay = QtWidgets.QVBoxLayout(right_host)
            right_lay.setContentsMargins(10, 10, 10, 8)
            right_lay.setSpacing(6)
            root_lay.addWidget(right_host, stretch=1)

            kpi_row = QtWidgets.QHBoxLayout()
            kpi_row.setSpacing(6)
            self.kpi_fs   = KPICell("Sample Rate / CIC")
            self.kpi_win  = KPICell("Samples / Window")
            self.kpi_fd   = KPICell("Expected Doppler f_d")
            self.kpi_adc  = KPICell("ADC Quantization")
            self.kpi_snr  = KPICell("Input SNR (Time)")
            self.kpi_clip = KPICell("ADC Clipping")
            for cell in (self.kpi_fs, self.kpi_win, self.kpi_fd, self.kpi_adc, self.kpi_snr, self.kpi_clip):
                kpi_row.addWidget(cell, stretch=1)
            right_lay.addLayout(kpi_row)

            self.lbl_vec_banner = QtWidgets.QLabel("")
            self.lbl_vec_banner.setObjectName("vecBanner")
            self.lbl_vec_banner.setVisible(False)
            right_lay.addWidget(self.lbl_vec_banner)

            self.lbl_hdr = QtWidgets.QLabel("FRAME HEADER: --")
            self.lbl_hdr.setObjectName("hdrStrip")
            right_lay.addWidget(self.lbl_hdr)

            self.fig = Figure(figsize=(9.5, 5.1), dpi=100, facecolor="#1b1d21")
            self.ax_full = self.fig.add_subplot(211, facecolor="#111317")
            self.ax_zoom = self.fig.add_subplot(212, facecolor="#111317")
            self.fig.subplots_adjust(hspace=0.38, left=0.075, right=0.985, top=0.93, bottom=0.10)

            self.canvas = FigureCanvas(self.fig)
            right_lay.addWidget(self.canvas, stretch=3)

            toolbar = NavigationToolbar(self.canvas, self)
            toolbar.setStyleSheet(
                "QToolBar { background-color: #202328; border: 1px solid #30353e; spacing: 4px; }"
                "QToolButton { background-color: transparent; color: #c5cbd6; padding: 2px; }"
            )
            right_lay.addWidget(toolbar)

            log_hdr = QtWidgets.QHBoxLayout()
            lbl_log = QtWidgets.QLabel("SERIAL TELEMETRY & PACKET LOG")
            lbl_log.setStyleSheet("color: #8c95a4; font-size: 10px; font-weight: 700; letter-spacing: 0.8px;")
            log_hdr.addWidget(lbl_log)
            log_hdr.addStretch(1)
            btn_clr = QtWidgets.QPushButton("Clear")
            btn_clr.setFixedSize(54, 22)
            btn_clr.clicked.connect(lambda: self.txt_log.clear())
            log_hdr.addWidget(btn_clr)
            right_lay.addLayout(log_hdr)

            self.txt_log = QtWidgets.QPlainTextEdit()
            self.txt_log.setReadOnly(True)
            self.txt_log.setMaximumHeight(148)
            right_lay.addWidget(self.txt_log, stretch=1)

            self.status_bar = self.statusBar()
            xlsx_tag = "XLSX: openpyxl READY" if HAS_OPENPYXL else "XLSX: CSV Fallback (pip install openpyxl)"
            self.status_bar.showMessage(f"DISCONNECTED  |  PROTOCOL: RADAR_HIL_V1  |  {xlsx_tag}")

        # ---------------- VECTOR IMPORT HANDLERS ----------------
        def _set_synth_controls_enabled(self, enabled: bool):
            for w in self._synth_only_widgets:
                w.setEnabled(enabled)
            self.chk_exact_fid.setEnabled(not enabled)
            self.chk_sweep.setEnabled(enabled)
            self.sp_sw_start.setEnabled(enabled)
            self.sp_sw_end.setEnabled(enabled)
            if not enabled:
                self.chk_sweep.setChecked(False)

        def _register_and_select_vectors(self, vectors: list):
            if not vectors:
                QtWidgets.QMessageBox.warning(self, "No Vectors Found", "No valid RADAR_HIL_V1 files were found.")
                return
            first_key = None
            for vec in vectors:
                key = f"[FILE] {vec['name']} ({vec['fs_hz']//1000}k, {vec['adc_bits']}-bit)"
                self.imported_vectors[key] = vec
                if self.cb_preset.findText(key) < 0:
                    self.cb_preset.addItem(key)
                if first_key is None:
                    first_key = key
                exp = vec["expected"]
                exp_str = f" | expected.txt matched (bin={exp.get('interp_bin', exp.get('peak_bin_int', '--'))}, v={exp.get('speed_kmh', '--')} km/h)" if exp else ""
                self._log(
                    f"IMPORT {vec['name']} <- {vec['source_kind']} ({len(vec['raw_packet']):,} B, "
                    f"CRC=0x{vec['crc8']:02X}){exp_str}",
                    "#7ea8d4",
                )
            self.pb_suite.setFormat(f"Ready ({len(self.imported_vectors)} Sionna vectors queued)")
            if first_key:
                self.cb_preset.setCurrentText(first_key)

        def _browse_vector_file(self):
            start_dir = self.ed_vec_path.text().strip()
            if start_dir and not os.path.isdir(start_dir):
                start_dir = os.path.dirname(start_dir)
            if not start_dir or not os.path.isdir(start_dir):
                start_dir = os.getcwd()
            fpath, _ = QtWidgets.QFileDialog.getOpenFileName(
                self,
                "Import Salih HIL Vector File (Auto-matches packet.bin & expected.txt)",
                start_dir,
                "HIL Vector Files (packet.bin packet.mem samples.mem samples.coe samples.csv expected.txt);;All Files (*)",
            )
            if fpath:
                self.ed_vec_path.setText(fpath)
                self._import_path(fpath)

        def _browse_vector_folder(self):
            start_dir = self.ed_vec_path.text().strip()
            if start_dir and not os.path.isdir(start_dir):
                start_dir = os.path.dirname(start_dir)
            if not start_dir or not os.path.isdir(start_dir):
                start_dir = os.getcwd()
            dpath = QtWidgets.QFileDialog.getExistingDirectory(
                self,
                "Select Single Vector Folder or Parent hil_vectors Directory",
                start_dir,
            )
            if dpath:
                self.ed_vec_path.setText(dpath)
                self._import_path(dpath)

        def _import_from_path_box(self):
            p = self.ed_vec_path.text().strip().strip('"')
            if not p:
                self._browse_vector_file()
                return
            self._import_path(p)

        def _import_path(self, path: str):
            try:
                vecs = scan_hil_vectors_folder(path) if os.path.isdir(path) else [load_hil_vector(path)]
                self._register_and_select_vectors(vecs)
            except Exception as exc:
                QtWidgets.QMessageBox.critical(self, "Import Failed", str(exc))
                self._log(f"ERR    Import failed: {exc}", "#d97777")

        def _apply_profile(self, name: str):
            self._loading_profile = True
            try:
                if name in self.imported_vectors:
                    vec = self.imported_vectors[name]
                    self.active_vector = vec
                    self._set_synth_controls_enabled(False)
                    self.ed_vec_path.setText(vec["source_file"])
                    self.rb_250k.setChecked(vec["fs_hz"] == 250_000)
                    self.rb_10k.setChecked(vec["fs_hz"] == 10_000)
                    self.chk_car.setChecked(True)
                    self.s_angle.setValue(float(vec["angle_deg"]))
                    self.cb_bits.setCurrentText(str(vec["adc_bits"]))
                    exp = vec["expected"]
                    if "speed_kmh" in exp:
                        self.s_speed.setValue(float(exp["speed_kmh"]))
                    elif "true_speed_kmh" in exp:
                        self.s_speed.setValue(float(exp["true_speed_kmh"]))
                    self.s_zoom.setValue(1.5 if vec["fs_hz"] == 250_000 else 12.0)
                    self._load_active_vector_to_plots()
                elif name in PRESETS:
                    self.active_vector = None
                    self._set_synth_controls_enabled(True)
                    self.lbl_vec_banner.setVisible(False)
                    p = PRESETS[name]
                    self.rb_250k.setChecked(p["fs_hz"] == 250_000)
                    self.rb_10k.setChecked(p["fs_hz"] == 10_000)
                    self.chk_car.setChecked(p["car_present"])
                    self.s_speed.setValue(p["speed_kmh"])
                    self.s_angle.setValue(p["angle_deg"])
                    self.s_amp.setValue(p["target_amp"])
                    self.s_dc.setValue(p["dc_offset"])
                    self.s_clutter.setValue(p["clutter_amp"])
                    self.s_noise.setValue(p["noise_rms"])
                    self.s_oob_amp.setValue(p["oob_amp"])
                    self.s_oob_khz.setValue(p["oob_khz"])
                    self.s_vga.setValue(p["vga_gain"])
                    self.cb_bits.setCurrentText(str(p["adc_bits"]))
                    self.chk_dither.setChecked(p["dither"])
                    self.s_zoom.setValue(1.5 if p["fs_hz"] == 250_000 else 12.0)
                    self._regenerate_and_plot()
            finally:
                self._loading_profile = False

        def _on_synth_param_changed(self, *_):
            if self._loading_profile or self.active_vector is not None:
                return
            self._regenerate_and_plot()

        def _on_zoom_changed(self, *_):
            if self._loading_profile:
                return
            if self.active_vector is not None:
                self._load_active_vector_to_plots()
            else:
                self._regenerate_and_plot()

        def _on_exact_fid_toggled(self, *_):
            if self.active_vector is not None:
                self._load_active_vector_to_plots()

        def _load_active_vector_to_plots(self):
            vec = self.active_vector
            t = np.arange(vec["n_samples"], dtype=np.float64) / vec["fs_hz"]
            quant = vec["samples"]
            exp = vec["expected"]

            fd_hz = exp.get("doppler_hz")
            if fd_hz is None and "speed_kmh" in exp:
                fd_hz = (2.0 * (exp["speed_kmh"] / 3.6) * math.cos(math.radians(vec["angle_deg"])) * 2.45e9) / C_LIGHT

            params = {
                "fs_hz": vec["fs_hz"], "fc_ghz": 2.45, "angle_deg": vec["angle_deg"],
                "car_present": True, "speed_kmh": exp.get("speed_kmh", 0.0),
                "adc_bits": vec["adc_bits"], "radar_mode": vec["radar_mode"],
                "imported": True, "vector_name": vec["name"], "file_frame_id": vec["frame_id"],
            }
            info = {
                "n_samples": vec["n_samples"], "fs_hz": vec["fs_hz"],
                "duration_ms": vec["duration_ms"], "f_doppler_hz": fd_hz if fd_hz is not None else 0.0,
                "q_min": vec["q_min"], "q_max": vec["q_max"], "clip_pct": vec["clip_pct"],
                "in_snr_db": exp.get("snr_db", float("nan")), "imported": True,
                "expected": exp, "mean_counts": vec["mean_counts"],
                "source_kind": vec["source_kind"], "vector_name": vec["name"],
                "description": vec["description"],
            }
            self.current_t, self.current_analog, self.current_quant, self.current_info = t, None, quant, info
            self._update_plots(params, t, None, quant, info)

        def _collect_params(self, speed_override=None) -> dict:
            if self.active_vector is not None:
                vec = self.active_vector
                exp = vec["expected"]
                return {
                    "fs_hz": vec["fs_hz"], "fc_ghz": 2.45, "angle_deg": vec["angle_deg"],
                    "car_present": True, "speed_kmh": exp.get("speed_kmh", 0.0),
                    "adc_bits": vec["adc_bits"], "radar_mode": vec["radar_mode"],
                    "imported": True, "vector_name": vec["name"], "file_frame_id": vec["frame_id"],
                }
            return {
                "fs_hz": 250_000 if self.rb_250k.isChecked() else 10_000,
                "fc_ghz": self.s_fc.value(), "angle_deg": self.s_angle.value(),
                "car_present": self.chk_car.isChecked(),
                "speed_kmh": float(speed_override) if speed_override is not None else self.s_speed.value(),
                "target_amp": self.s_amp.value(), "dc_offset": self.s_dc.value(),
                "clutter_amp": self.s_clutter.value(), "noise_rms": self.s_noise.value(),
                "oob_amp": self.s_oob_amp.value(), "oob_khz": self.s_oob_khz.value(),
                "vga_gain": self.s_vga.value(), "adc_bits": int(self.cb_bits.currentText()),
                "dither": self.chk_dither.isChecked(), "random_phase": self.chk_rand_phi.isChecked(),
                "imported": False,
            }

        def _regenerate_and_plot(self, *_):
            params = self._collect_params()
            t, analog, quant, info = synthesize_cw_baseband(params, self.rng)
            self.current_t, self.current_analog, self.current_quant, self.current_info = t, analog, quant, info
            self._update_plots(params, t, analog, quant, info)

        def _style_scope_axis(self, ax, title: str, xlabel: str, ylabel: str):
            ax.set_facecolor("#111317")
            ax.set_title(title, color="#d4d8df", fontsize=9.5, fontweight="bold", loc="left", pad=6)
            ax.set_xlabel(xlabel, color="#8c95a4", fontsize=8.5)
            ax.set_ylabel(ylabel, color="#8c95a4", fontsize=8.5)
            ax.tick_params(colors="#8c95a4", labelsize=8, direction="in", length=4)
            for sp in ax.spines.values():
                sp.set_color("#343942")
                sp.set_linewidth(0.9)
            ax.grid(True, which="major", color="#232830", linestyle="-", linewidth=0.7)
            ax.minorticks_on()
            ax.grid(True, which="minor", color="#1a1e24", linestyle=":", linewidth=0.5)

        @QtCore.pyqtSlot(dict, object, object, object, dict)
        def _update_plots(self, params, t, analog, quant, info):
            t_ms = t * 1000.0
            q_max, q_min = info["q_max"], info["q_min"]
            cic_str = "CIC R=25" if info["fs_hz"] == 250_000 else "DIRECT R=1"
            is_imp = info.get("imported", False)

            self.kpi_fs.set_value(f"{info['fs_hz']/1e3:.0f} kHz ({cic_str})")
            self.kpi_win.set_value(f"{info['n_samples']:,} / {info['duration_ms']:.1f} ms")
            self.kpi_adc.set_value(f"{params['adc_bits']}-bit [{q_min}..{q_max}]")
            clip_color = "#d97777" if info["clip_pct"] > 0.0 else "#98c379"
            self.kpi_clip.set_value(f"{info['clip_pct']:.2f}%", color=clip_color)

            if is_imp:
                exp = info.get("expected", {})
                self.kpi_fd.set_title("Ref. Doppler / Bin")
                if "doppler_hz" in exp and "peak_bin_int" in exp:
                    self.kpi_fd.set_value(f"{exp['doppler_hz']:.2f} Hz (b{exp['peak_bin_int']})")
                elif "doppler_hz" in exp:
                    self.kpi_fd.set_value(f"{exp['doppler_hz']:.2f} Hz")
                else:
                    self.kpi_fd.set_value("--")

                self.kpi_snr.set_title("Ref. FFT SNR" if "snr_db" in exp else "Signal Mean")
                self.kpi_snr.set_value(f"{exp['snr_db']:.1f} dB" if "snr_db" in exp else f"{info['mean_counts']:+.1f} cnt")

                ref_parts = [f"IMPORTED: {info['vector_name']} ({info['source_kind']})"]
                if "speed_kmh" in exp:
                    ref_parts.append(f"REF v={exp['speed_kmh']:.2f} km/h")
                if "interp_bin" in exp:
                    ref_parts.append(f"REF bin={exp['interp_bin']:.3f}")
                ref_parts.append(f"MEAN={info['mean_counts']:+.1f}")
                if info.get("description"):
                    ref_parts.append(info["description"][:70])
                self.lbl_vec_banner.setText("  |  ".join(ref_parts))
                self.lbl_vec_banner.setVisible(True)
            else:
                self.kpi_fd.set_title("Expected Doppler f_d")
                self.kpi_fd.set_value(f"{info['f_doppler_hz']:.2f} Hz" if params["car_present"] else "NO TARGET")
                self.kpi_snr.set_title("Input SNR (Time)")
                snr_str = f"{info['in_snr_db']:+.1f} dB" if math.isfinite(info["in_snr_db"]) else "--"
                self.kpi_snr.set_value(snr_str)
                self.lbl_vec_banner.setVisible(False)

            preview_fid = params["file_frame_id"] if (is_imp and self.chk_exact_fid.isChecked()) else self.frame_id
            pkt_prev = pack_radar_frame(
                quant, preview_fid, fs_hz=info["fs_hz"],
                adc_bits=params["adc_bits"], angle_deg=params["angle_deg"],
                radar_mode=params.get("radar_mode", MODE_CW),
            )
            hdr_hex = " ".join(f"{b:02X}" for b in pkt_prev[:12])
            self.lbl_hdr.setText(
                f"RADAR_HIL_V1  |  FRAME #{preview_fid:04d}  |  LEN={len(pkt_prev):,} B  |  "
                f"HDR=[{hdr_hex}]  |  CRC8=0x{pkt_prev[-1]:02X}"
            )

            self.ax_full.clear()
            lbl_ch1 = f"CH1: {info['vector_name']} (int16)" if is_imp else "CH1: Quantized Baseband (int16)"
            self.ax_full.plot(t_ms, quant, color="#e0b44c", linewidth=0.85, label=lbl_ch1)
            self.ax_full.axhline(q_max, color="#a84848", linestyle="--", linewidth=0.75, alpha=0.85, label="Full-Scale Clip")
            self.ax_full.axhline(q_min, color="#a84848", linestyle="--", linewidth=0.75, alpha=0.85)
            q_span = int(np.max(quant)) - int(np.min(quant))
            if is_imp and q_span < 30:
                pad = max(2.0, q_span * 0.4)
                self.ax_full.set_ylim(float(np.min(quant)) - pad, float(np.max(quant)) + pad)
            self._style_scope_axis(
                self.ax_full,
                f"CH1  BASEBAND ACQUISITION  ({info['duration_ms']:.1f} ms  |  {info['n_samples']:,} pts)",
                "Time (ms)", "ADC Counts",
            )
            leg1 = self.ax_full.legend(loc="upper right", fontsize=8, facecolor="#181b20", edgecolor="#343942", framealpha=0.95)
            for txt in leg1.get_texts():
                txt.set_color("#c5cbd6")

            zoom_ms = self.s_zoom.value()
            n_zoom = max(16, min(len(t_ms), int(round((zoom_ms / 1000.0) * info["fs_hz"]))))
            self.ax_zoom.clear()
            if analog is not None:
                self.ax_zoom.plot(
                    t_ms[:n_zoom], analog[:n_zoom] * q_max, color="#6d92b8",
                    linewidth=1.15, alpha=0.9, label="REF: Analog Pre-ADC",
                )
            self.ax_zoom.step(
                t_ms[:n_zoom], quant[:n_zoom], where="post", color="#e0b44c",
                linewidth=1.0, label=f"CH1: Quantized ({params['adc_bits']}-bit)",
            )
            self._style_scope_axis(
                self.ax_zoom,
                f"ZOOM  DETAIL  (0.0 to {zoom_ms:.1f} ms  |  Sample Staircase View)",
                "Time (ms)", "ADC Counts",
            )
            leg2 = self.ax_zoom.legend(loc="upper right", fontsize=8, facecolor="#181b20", edgecolor="#343942", framealpha=0.95)
            for txt in leg2.get_texts():
                txt.set_color("#c5cbd6")

            self.canvas.draw_idle()

        @QtCore.pyqtSlot(str, str)
        def _log(self, msg: str, color: str = "#c5cbd6"):
            ts = time.strftime("%H:%M:%S")
            self.txt_log.appendHtml(
                f'<span style="color:#656e7c;">[{ts}]</span> '
                f'<span style="color:{color};">{msg}</span>'
            )

        def _refresh_ports(self):
            self.cb_port.clear()
            if not HAS_SERIAL:
                self._log("WARN   pyserial not installed (run: pip install pyserial)", "#d19a66")
                return
            ports = [p.device for p in serial.tools.list_ports.comports()]
            self.cb_port.addItems(ports)
            self._log(f"SYS    Serial scan complete: {ports if ports else 'no ports detected'}", "#8c95a4")

        def _toggle_connect(self):
            if not HAS_SERIAL:
                QtWidgets.QMessageBox.critical(self, "Missing Dependency", "Run: pip install pyserial")
                return
            if self.ser and self.ser.is_open:
                self._disconnect()
                return
            port = self.cb_port.currentText()
            baud = int(self.cb_baud.currentText())
            if not port:
                QtWidgets.QMessageBox.warning(self, "No COM Port", "Select a serial port first.")
                return
            try:
                self.ser = serial.Serial(port=port, baudrate=baud, timeout=0.05, write_timeout=3.0)
                self.ser.reset_input_buffer()
                self.ser.reset_output_buffer()
                self._drain_rx_queue()
                self.btn_connect.setText("Disconnect")
                self.btn_connect.setProperty("connected", True)
                self.btn_connect.style().unpolish(self.btn_connect)
                self.btn_connect.style().polish(self.btn_connect)
                self.status_bar.showMessage(f"CONNECTED: {port} @ {baud} bps (8N1)  |  PROTOCOL: RADAR_HIL_V1")
                self._log(f"LINK   Opened {port} @ {baud} bps (8N1)", "#98c379")

                self.rx_thread = QtCore.QThread()
                self.rx_worker = SerialRxWorker(self.ser, self.rx_queue)
                self.rx_worker.moveToThread(self.rx_thread)
                self.rx_thread.started.connect(self.rx_worker.run)
                self.rx_worker.packetReceived.connect(self._on_fpga_packet)
                self.rx_worker.errorOccurred.connect(lambda e: self._log(f"ERR    Serial RX: {e}", "#d97777"))
                self.rx_thread.start()
            except Exception as exc:
                QtWidgets.QMessageBox.critical(self, "Serial Error", f"Failed to open {port}:\n{exc}")

        def _disconnect(self):
            self._stop_burst()
            self._stop_auto_suite()
            if self.rx_worker:
                self.rx_worker.running = False
            if self.rx_thread:
                self.rx_thread.quit()
                self.rx_thread.wait(500)
                self.rx_thread = None
                self.rx_worker = None
            if self.ser:
                try:
                    pname = self.ser.port
                    self.ser.close()
                    self._log(f"LINK   Closed {pname}", "#d19a66")
                except Exception:
                    pass
                self.ser = None
            self.btn_connect.setText("Connect")
            self.btn_connect.setProperty("connected", False)
            self.btn_connect.style().unpolish(self.btn_connect)
            self.btn_connect.style().polish(self.btn_connect)
            self.status_bar.showMessage("DISCONNECTED  |  PROTOCOL: RADAR_HIL_V1  |  CRC-8/SMBUS (0x07)")

        def _drain_rx_queue(self):
            while True:
                try:
                    self.rx_queue.get_nowait()
                except queue.Empty:
                    break

        @QtCore.pyqtSlot(dict)
        def _on_fpga_packet(self, p: dict):
            if self._suite_running:
                return
            tag = "LOCK" if p["target_valid"] else "NO_LOCK"
            err = " [CRC_ERR]" if p["rx_crc_err"] else ""
            clr = "#98c379" if p["target_valid"] and not p["rx_crc_err"] else "#d19a66"
            self._log(
                f"RX     FRM={p['frame_id']:04d}  STATE={tag:7s}  "
                f"VEL={p['speed_kmh']:6.2f} km/h  BIN={p['peak_bin']:6.2f}  "
                f"SNR={p['snr_db']:5.1f} dB{err}",
                clr,
            )
            if self.active_vector and self.active_vector.get("expected"):
                exp = self.active_vector["expected"]
                diffs = []
                if "speed_kmh" in exp:
                    dv = p["speed_kmh"] - exp["speed_kmh"]
                    diffs.append(f"EXP_VEL={exp['speed_kmh']:.2f} (Δ={dv:+.2f} km/h)")
                if "interp_bin" in exp:
                    db = p["peak_bin"] - exp["interp_bin"]
                    diffs.append(f"EXP_BIN={exp['interp_bin']:.2f} (Δ={db:+.2f})")
                if "snr_db" in exp:
                    diffs.append(f"EXP_SNR={exp['snr_db']:.1f} dB")
                if diffs:
                    self._log("REF    " + "  |  ".join(diffs), "#7ea8d4")

        def _transmit_packet(self, params: dict, quant: np.ndarray, is_burst: bool):
            if not (self.ser and self.ser.is_open):
                raise RuntimeError("Serial port is not connected.")

            use_file_fid = params.get("imported", False) and (not is_burst) and self.chk_exact_fid.isChecked()
            fid = params["file_frame_id"] if use_file_fid else self.frame_id

            pkt = pack_radar_frame(
                quant, frame_id=fid, fs_hz=params["fs_hz"],
                adc_bits=params["adc_bits"], angle_deg=params["angle_deg"],
                radar_mode=params.get("radar_mode", MODE_CW), is_burst=is_burst,
            )
            t0 = time.perf_counter()
            self.ser.write(pkt)
            self.ser.flush()
            dt_ms = (time.perf_counter() - t0) * 1000.0
            if not use_file_fid:
                self.frame_id = (self.frame_id + 1) & 0xFFFF

            mode_str = "BURST " if is_burst else "SINGLE"
            src_tag = params.get("vector_name", f"VEL={params['speed_kmh']:5.1f} km/h")
            self.burstLogMsg.emit(
                f"TX     FRM={fid:04d}  MODE={mode_str}  LEN={len(pkt):5d} B  "
                f"FS={params['fs_hz']//1000:3d}k  {src_tag}  "
                f"CRC=0x{pkt[-1]:02X}  ({dt_ms:.1f} ms)",
                "#d4d8df",
            )

        def _send_single_packet(self):
            if not (self.ser and self.ser.is_open):
                QtWidgets.QMessageBox.warning(self, "Not Connected", "Connect to a COM port first.")
                return
            params = self._collect_params()
            try:
                self._transmit_packet(params, self.current_quant, is_burst=False)
                self._update_plots(params, self.current_t, self.current_analog, self.current_quant, self.current_info)
            except Exception as exc:
                self._log(f"ERR    TX failed: {exc}", "#d97777")

        def _start_burst(self):
            if not (self.ser and self.ser.is_open):
                QtWidgets.QMessageBox.warning(self, "Not Connected", "Connect to a COM port first.")
                return
            if (self.burst_thread and self.burst_thread.is_alive()) or self._suite_running:
                return
            self.burst_stop.clear()
            self.btn_burst_start.setEnabled(False)
            self.btn_single.setEnabled(False)
            self.btn_suite_run.setEnabled(False)
            self.btn_burst_stop.setEnabled(True)

            cfg = {
                "count": self.sp_bcount.value(),
                "gap_s": self.sp_bgap.value() / 1000.0,
                "sweep": self.chk_sweep.isChecked() and (self.active_vector is None),
                "v_start": self.sp_sw_start.value(),
                "v_end": self.sp_sw_end.value(),
                "base_params": self._collect_params(),
                "imported": self.active_vector is not None,
                "imported_t": self.current_t,
                "imported_q": self.current_quant,
                "imported_info": self.current_info,
            }
            self.burst_thread = threading.Thread(target=self._burst_worker, args=(cfg,), daemon=True)
            self.burst_thread.start()

        def _stop_burst(self):
            self.burst_stop.set()

        def _burst_worker(self, cfg: dict):
            total = cfg["count"]
            sent = 0
            self.burstLogMsg.emit(
                f"SYS    Burst started (N={'INF' if total == 0 else total}, interval={cfg['gap_s']*1000:.0f} ms)",
                "#8c95a4",
            )
            try:
                while not self.burst_stop.is_set():
                    if total > 0 and sent >= total:
                        break
                    params = dict(cfg["base_params"])
                    if cfg["imported"]:
                        t, analog, quant, info = cfg["imported_t"], None, cfg["imported_q"], cfg["imported_info"]
                    else:
                        if cfg["sweep"]:
                            frac = (sent / (total - 1)) if total > 1 else ((sent % 20) / 19.0)
                            params["speed_kmh"] = cfg["v_start"] + frac * (cfg["v_end"] - cfg["v_start"])
                        t, analog, quant, info = synthesize_cw_baseband(params, self.rng)
                    self._transmit_packet(params, quant, is_burst=True)
                    self.burstFrameReady.emit(params, t, analog, quant, info)
                    sent += 1
                    if cfg["gap_s"] > 0 and self.burst_stop.wait(cfg["gap_s"]):
                        break
            except Exception as exc:
                self.burstLogMsg.emit(f"ERR    Burst halted: {exc}", "#d97777")
            finally:
                self.burstLogMsg.emit(f"SYS    Burst complete (transmitted: {sent})", "#8c95a4")
                self.burstFinished.emit()

        @QtCore.pyqtSlot()
        def _on_burst_finished(self):
            self.btn_burst_start.setEnabled(True)
            self.btn_single.setEnabled(True)
            self.btn_suite_run.setEnabled(True)
            self.btn_burst_stop.setEnabled(False)

        # ======================================================================
        # 6. ONE-CLICK AUTOMATED FPGA HIL BENCH SUITE & EXCEL LOGGER
        # ======================================================================
        def _start_auto_suite(self):
            if not (self.ser and self.ser.is_open):
                QtWidgets.QMessageBox.warning(self, "Not Connected", "Connect to the Basys 3 COM port first.")
                return
            if self._suite_running or (self.burst_thread and self.burst_thread.is_alive()):
                return

            run_presets = self.chk_suite_presets.isChecked()
            run_sionna  = self.chk_suite_sionna.isChecked() and len(self.imported_vectors) > 0
            run_vel     = self.chk_suite_vel.isChecked()
            run_extra   = self.chk_suite_extra.isChecked()

            if not (run_presets or run_sionna or run_vel or run_extra):
                QtWidgets.QMessageBox.warning(
                    self, "Nothing Selected",
                    "Select at least one test category (or import a Sionna hil_vectors folder first).",
                )
                return

            ts_name = datetime.datetime.now().strftime("hil_bench_results_%Y%m%d_%H%M%S")
            default_ext = ".xlsx" if HAS_OPENPYXL else ".csv"
            filt = "Excel Workbook (*.xlsx);;CSV Bundle (*.csv)" if HAS_OPENPYXL else "CSV Bundle (*.csv)"
            out_path, _ = QtWidgets.QFileDialog.getSaveFileName(
                self,
                "Save Automated FPGA HIL Results",
                os.path.join(os.getcwd(), ts_name + default_ext),
                filt,
            )
            if not out_path:
                return

            self.suite_stop.clear()
            self._suite_running = True
            self.btn_suite_run.setEnabled(False)
            self.btn_suite_stop.setEnabled(True)
            self.btn_single.setEnabled(False)
            self.btn_burst_start.setEnabled(False)

            suite_cfg = {
                "out_path": out_path,
                "run_presets": run_presets,
                "run_sionna": run_sionna,
                "run_vel": run_vel,
                "run_extra": run_extra,
                "imported_vectors": list(self.imported_vectors.values()),
                "port": self.ser.port,
                "baud": self.ser.baudrate,
            }
            self.suite_thread = threading.Thread(target=self._suite_worker, args=(suite_cfg,), daemon=True)
            self.suite_thread.start()

        def _stop_auto_suite(self):
            self.suite_stop.set()

        def _tx_and_wait_reply(self, pkt: bytes, expected_fid: int, timeout_s: float):
            """Send one RADAR_HIL_V1 packet and synchronously wait for matching FPGA reply."""
            self._drain_rx_queue()
            t_tx = time.perf_counter()
            self.ser.write(pkt)
            self.ser.flush()

            deadline = t_tx + timeout_s
            while time.perf_counter() < deadline:
                if self.suite_stop.is_set():
                    return None, None
                rem = max(0.01, deadline - time.perf_counter())
                try:
                    t_rx, parsed = self.rx_queue.get(timeout=min(0.05, rem))
                except queue.Empty:
                    continue
                if parsed["frame_id"] == expected_fid:
                    return parsed, (t_rx - t_tx) * 1000.0
            return None, None

        def _suite_worker(self, cfg: dict):
            suite_rng = np.random.default_rng(2026)
            t_suite_start = time.perf_counter()
            raw_frames = []
            crc_rows = []

            jobs = []
            if cfg["run_presets"]:
                for pname, pdict in PRESETS.items():
                    n_rep = 5 if pdict["fs_hz"] >= 100_000 else 8
                    jobs.append(("SYNTHETIC_PROFILE", pname, pdict, n_rep, None))
            if cfg["run_sionna"]:
                for vec in cfg["imported_vectors"]:
                    n_rep = 3 if vec["fs_hz"] >= 100_000 else 5
                    jobs.append(("SIONNA_HIL", vec["name"], None, n_rep, vec))
            if cfg["run_vel"]:
                for spd in range(20, 205, 5):  # 20, 25, ..., 200 km/h (37 points)
                    pdict = {
                        "fs_hz": 10_000, "fc_ghz": 2.45, "car_present": True,
                        "speed_kmh": float(spd), "angle_deg": 30.0, "target_amp": 0.45,
                        "dc_offset": 0.15, "clutter_amp": 0.10, "noise_rms": 0.02,
                        "oob_amp": 0.0, "oob_khz": 40.0, "vga_gain": 1.0,
                        "adc_bits": 12, "dither": False, "random_phase": True,
                    }
                    jobs.append(("VELOCITY_SWEEP", f"Sweep {spd:03d} km/h", pdict, 3, None))
            if cfg["run_extra"]:
                for ang in (0, 15, 30, 45, 60):
                    pdict = {
                        "fs_hz": 10_000, "fc_ghz": 2.45, "car_present": True,
                        "speed_kmh": 100.0, "angle_deg": float(ang), "target_amp": 0.45,
                        "dc_offset": 0.10, "clutter_amp": 0.05, "noise_rms": 0.02,
                        "oob_amp": 0.0, "oob_khz": 40.0, "vga_gain": 1.0,
                        "adc_bits": 12, "dither": False, "random_phase": True,
                    }
                    jobs.append(("ANGLE_SWEEP", f"Angle {ang:02d} deg", pdict, 3, None))
                for n_rms in (0.01, 0.05, 0.10, 0.15, 0.20, 0.25, 0.30, 0.40, 0.50):
                    pdict = {
                        "fs_hz": 10_000, "fc_ghz": 2.45, "car_present": True,
                        "speed_kmh": 100.0, "angle_deg": 30.0, "target_amp": 0.15,
                        "dc_offset": 0.10, "clutter_amp": 0.0, "noise_rms": float(n_rms),
                        "oob_amp": 0.0, "oob_khz": 40.0, "vga_gain": 1.0,
                        "adc_bits": 12, "dither": False, "random_phase": True,
                    }
                    jobs.append(("SNR_SWEEP", f"Noise {n_rms:.2f} FS", pdict, 3, None))

            n_crc_trials = 5 if cfg["run_extra"] else 0
            total_frames = sum(j[3] for j in jobs) + n_crc_trials
            done_frames = 0

            self.burstLogMsg.emit(
                f"SUITE  Starting automated FPGA HIL benchmark ({total_frames} total frames)...",
                "#7ea8d4",
            )

            try:
                for cat, tname, pdict, n_rep, vec in jobs:
                    if self.suite_stop.is_set():
                        break
                    group_rows = []
                    for rep in range(n_rep):
                        if self.suite_stop.is_set():
                            break
                        fid = self.frame_id
                        self.frame_id = (self.frame_id + 1) & 0xFFFF

                        if vec is not None:
                            quant = vec["samples"]
                            fs_hz = vec["fs_hz"]
                            adc_bits = vec["adc_bits"]
                            angle_deg = vec["angle_deg"]
                            exp = vec.get("expected", {})
                            ref_vel = exp.get("true_speed_kmh", exp.get("speed_kmh"))
                            exp_dop = exp.get("doppler_hz")
                            exp_bin = exp.get("interp_bin", exp.get("peak_bin_int"))
                            in_snr  = exp.get("snr_db", float("nan"))
                            clip_pct = vec["clip_pct"]
                            car_present = True if (ref_vel is None or ref_vel > 0.5) else False
                            noise_rms = None
                            radar_mode = vec["radar_mode"]
                            t_arr = np.arange(len(quant), dtype=np.float64) / fs_hz
                            analog = None
                            plot_params = {
                                "fs_hz": fs_hz, "fc_ghz": 2.45, "angle_deg": angle_deg,
                                "car_present": car_present, "speed_kmh": ref_vel or 0.0,
                                "adc_bits": adc_bits, "radar_mode": radar_mode,
                                "imported": True, "vector_name": vec["name"], "file_frame_id": fid,
                            }
                            plot_info = {
                                "n_samples": len(quant), "fs_hz": fs_hz,
                                "duration_ms": vec["duration_ms"], "f_doppler_hz": exp_dop or 0.0,
                                "q_min": vec["q_min"], "q_max": vec["q_max"], "clip_pct": clip_pct,
                                "in_snr_db": in_snr, "imported": True, "expected": exp,
                                "mean_counts": vec["mean_counts"], "source_kind": vec["source_kind"],
                                "vector_name": vec["name"], "description": vec["description"],
                            }
                        else:
                            full_p = dict(pdict)
                            full_p.setdefault("fc_ghz", 2.45)
                            full_p.setdefault("random_phase", True)
                            full_p["imported"] = False
                            t_arr, analog, quant, plot_info = synthesize_cw_baseband(full_p, suite_rng)
                            fs_hz = full_p["fs_hz"]
                            adc_bits = full_p["adc_bits"]
                            angle_deg = full_p["angle_deg"]
                            car_present = full_p["car_present"]
                            ref_vel = full_p["speed_kmh"] if car_present else 0.0
                            exp_dop = plot_info["f_doppler_hz"] if car_present else 0.0
                            exp_bin = (exp_dop / (10_000.0 / 1024.0)) if car_present else 0.0
                            in_snr  = plot_info["in_snr_db"]
                            clip_pct = plot_info["clip_pct"]
                            noise_rms = full_p["noise_rms"]
                            radar_mode = MODE_CW
                            plot_params = full_p

                        pkt = pack_radar_frame(
                            quant, frame_id=fid, fs_hz=fs_hz,
                            adc_bits=adc_bits, angle_deg=angle_deg,
                            radar_mode=radar_mode, is_burst=True,
                        )
                        timeout_s = 2.5 if fs_hz >= 100_000 else 0.8
                        rx, rtt_ms = self._tx_and_wait_reply(pkt, fid, timeout_s)

                        if rep == 0:
                            self.burstFrameReady.emit(plot_params, t_arr, analog, quant, plot_info)

                        vel_err = None
                        if rx and car_present and ref_vel is not None:
                            vel_err = rx["speed_kmh"] - float(ref_vel)

                        rec = {
                            "timestamp": datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3],
                            "category": cat,
                            "test_name": tname,
                            "frame_id": fid,
                            "fs_hz": fs_hz,
                            "adc_bits": adc_bits,
                            "angle_deg": angle_deg,
                            "target_present": car_present,
                            "ref_vel_kmh": _safe_float(ref_vel),
                            "expected_doppler_hz": _safe_float(exp_dop),
                            "expected_bin": _safe_float(exp_bin),
                            "noise_rms": _safe_float(noise_rms),
                            "input_snr_db": _safe_float(in_snr),
                            "clip_pct": _safe_float(clip_pct),
                            "tx_len_bytes": len(pkt),
                            "tx_crc_hex": f"0x{pkt[-1]:02X}",
                            "rx_received": rx is not None,
                            "rtt_ms": _safe_float(rtt_ms),
                            "fpga_speed_cms": rx["speed_cms"] if rx else None,
                            "fpga_speed_kmh": _safe_float(rx["speed_kmh"]) if rx else None,
                            "vel_err_kmh": _safe_float(vel_err),
                            "fpga_peak_bin": _safe_float(rx["peak_bin"]) if rx else None,
                            "fpga_snr_db": _safe_float(rx["snr_db"]) if rx else None,
                            "fpga_target_lock": rx["target_valid"] if rx else False,
                            "fpga_crc_err": rx["rx_crc_err"] if rx else False,
                            "fpga_cic_active": rx["cic_active"] if rx else False,
                            "fpga_status_hex": f"0x{rx['status_raw']:02X}" if rx else None,
                        }
                        raw_frames.append(rec)
                        group_rows.append(rec)
                        done_frames += 1
                        self.suiteProgress.emit(done_frames, total_frames, f"{cat}: {tname} ({rep+1}/{n_rep})")
                        time.sleep(0.015)

                    if group_rows:
                        s = _summarize_group(group_rows)
                        clr = "#98c379" if s["Verdict"] == "PASS" else ("#d19a66" if s["Verdict"] == "WARN" else "#d97777")
                        v_txt = f"{s['Mean_FPGA_Vel_kmh']:.2f}" if s["Mean_FPGA_Vel_kmh"] is not None else "--"
                        e_txt = f"{s['Mean_Err_kmh']:+.2f}" if s["Mean_Err_kmh"] is not None else "--"
                        snr_t = f"{s['Mean_FPGA_SNR_dB']:.1f}" if s["Mean_FPGA_SNR_dB"] is not None else "--"
                        self.burstLogMsg.emit(
                            f"SUITE  [{s['Verdict']:4s}] {tname[:38]:38s}  "
                            f"VEL={v_txt:>6s} (err {e_txt:>6s})  SNR={snr_t:>5s} dB  LOCK={s['Lock_Rate_pct']:5.1f}%",
                            clr,
                        )

                # CRC-8 Single-Bit Fault Injection Trials
                if n_crc_trials > 0 and not self.suite_stop.is_set():
                    base_p = dict(PRESETS["01  Clean Target — 100.0 km/h (10 kHz)"])
                    base_p.update({"fc_ghz": 2.45, "random_phase": False})
                    _, _, quant_c, _ = synthesize_cw_baseband(base_p, suite_rng)
                    corrupt_offsets = [12, 250, 1024, 1800, 2059]
                    for t_idx, b_off in enumerate(corrupt_offsets, start=1):
                        if self.suite_stop.is_set():
                            break
                        fid = self.frame_id
                        self.frame_id = (self.frame_id + 1) & 0xFFFF
                        pkt_good = bytearray(pack_radar_frame(quant_c, frame_id=fid, fs_hz=10_000, adc_bits=12, angle_deg=30))
                        orig_b = pkt_good[b_off]
                        pkt_good[b_off] ^= 0x01  # Flip 1 bit
                        bad_b = pkt_good[b_off]
                        rx, rtt_ms = self._tx_and_wait_reply(bytes(pkt_good), fid, 0.5)
                        verdict = "PASS" if ((rx is not None and rx["rx_crc_err"] and not rx["target_valid"]) or rx is None) else "FAIL"
                        crc_rows.append({
                            "Trial": t_idx,
                            "Frame_ID": fid,
                            "Corrupt_Byte_Index": b_off,
                            "Original_Byte_Hex": f"0x{orig_b:02X}",
                            "Corrupted_Byte_Hex": f"0x{bad_b:02X}",
                            "Packet_CRC_Hex": f"0x{pkt_good[-1]:02X}",
                            "RX_Received": rx is not None,
                            "FPGA_CRC_Err_Flag": rx["rx_crc_err"] if rx else None,
                            "FPGA_Target_Lock": rx["target_valid"] if rx else False,
                            "RTT_ms": _safe_float(rtt_ms),
                            "Verdict": verdict,
                        })
                        done_frames += 1
                        self.suiteProgress.emit(done_frames, total_frames, f"CRC Fault Injection ({t_idx}/{n_crc_trials})")
                        time.sleep(0.02)
                    crc_pass = sum(1 for r in crc_rows if r["Verdict"] == "PASS")
                    self.burstLogMsg.emit(
                        f"SUITE  [CRC ] Fault Injection Complete: {crc_pass}/{len(crc_rows)} corrupted frames rejected.",
                        "#98c379" if crc_pass == len(crc_rows) else "#d97777",
                    )

                elapsed_s = time.perf_counter() - t_suite_start
                n_rx_ok = sum(1 for r in raw_frames if r["rx_received"])
                n_crc_bad = sum(1 for r in raw_frames if r["fpga_crc_err"])
                meta = {
                    "Timestamp": datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
                    "Protocol": "RADAR_HIL_V1 (CRC-8/SMBUS 0x07)",
                    "Serial_Port": cfg["port"],
                    "Baud_Rate": cfg["baud"],
                    "Total_Normal_Frames_Sent": len(raw_frames),
                    "Total_Normal_Frames_RX": n_rx_ok,
                    "Total_Timeouts": len(raw_frames) - n_rx_ok,
                    "Normal_CRC_Errors": n_crc_bad,
                    "CRC_Fault_Injection_Trials": len(crc_rows),
                    "Sionna_Vectors_Tested": ", ".join(v["name"] for v in cfg["imported_vectors"]) if cfg["run_sionna"] else "None",
                    "Suite_Duration_sec": round(elapsed_s, 2),
                    "Aborted_Early": self.suite_stop.is_set(),
                }
                saved_path = export_suite_results(cfg["out_path"], meta, raw_frames, crc_rows)
                self.suiteFinished.emit(saved_path, "")
            except Exception as exc:
                self.suiteFinished.emit("", str(exc))

        @QtCore.pyqtSlot(int, int, str)
        def _on_suite_progress(self, cur: int, tot: int, desc: str):
            self.pb_suite.setMaximum(max(1, tot))
            self.pb_suite.setValue(cur)
            self.pb_suite.setFormat(f"{cur}/{tot}  {desc}")

        @QtCore.pyqtSlot(str, str)
        def _on_suite_finished(self, saved_path: str, err_msg: str):
            self._suite_running = False
            self.btn_suite_run.setEnabled(True)
            self.btn_suite_stop.setEnabled(False)
            self.btn_single.setEnabled(True)
            self.btn_burst_start.setEnabled(True)
            if err_msg:
                self._log(f"ERR    Automated suite failed: {err_msg}", "#d97777")
                self.pb_suite.setFormat("Suite failed — see log")
                QtWidgets.QMessageBox.critical(self, "Suite Error", err_msg)
            else:
                self._log(f"EXPORT Saved FPGA HIL benchmark report -> {saved_path}", "#98c379")
                self.pb_suite.setFormat("Complete! Exported successfully")
                QtWidgets.QMessageBox.information(
                    self, "HIL Suite Exported",
                    f"Real Basys 3 FPGA test results saved to:\n\n{saved_path}",
                )

        def closeEvent(self, event):
            self._disconnect()
            event.accept()

    app = QtWidgets.QApplication(sys.argv)
    app.setStyleSheet(LAB_QSS)
    win = RadarHILWindow()
    win.show()
    sys.exit(app.exec() if QT_VER == 6 else app.exec_())


if __name__ == "__main__":
    _launch_gui()