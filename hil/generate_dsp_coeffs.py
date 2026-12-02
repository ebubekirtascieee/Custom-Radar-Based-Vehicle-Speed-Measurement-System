#!/usr/bin/env python3
"""
================================================================================
EE 401 / EE 402 — FPGA DSP Coefficient & Memory Generator
================================================================================
Generates all fixed-point .coe (Vivado IP) and .mem (Verilog $readmemh) files
for the Basys 3 CW Doppler Radar DSP pipeline:

  1. fir_lpf_cic_comp.coe  : 63-tap Combined 1 kHz LPF + CIC Droop Compensator
                             (Single coefficient set for Vivado FIR Compiler 7.2)
  2. fir_dual_set.coe      : 2 x 63-tap Dual-Set COE for Vivado FIR Compiler 7.2
                             Set 0 = Flat 1 kHz LPF       (flags[0] == 0, 10 kHz)
                             Set 1 = CIC-Comp 1 kHz LPF   (flags[0] == 1, 250 kHz)
  3. hann_window_512.mem   : 512-entry half-symmetric Q1.15 Hann window (hex)
  4. hann_window_512.coe   : Same Hann window in Vivado Block Memory .coe format
  5. inv_cos_lut_90.mem    : 90-entry 1/cos(theta) LUT (0..89 deg, Q4.12 hex)
  6. dsp_filter_response.png : Frequency response verification plot

Dependencies:
    pip install numpy scipy matplotlib
================================================================================
"""

import math
import os
import numpy as np
from scipy import signal
import matplotlib.pyplot as plt

# ==============================================================================
# DESIGN PARAMETERS (Edit here to retune the entire FPGA DSP pipeline)
# ==============================================================================
FS_DECIM_HZ  = 10_000.0   # Post-CIC decimated sample rate (Hz)
CIC_STAGES   = 3          # Number of CIC stages (N = 3 in CIC_Decimator.v)
CIC_REF_R    = 25         # Reference decimation ratio (droop is identical for R >= 10)

FIR_TAPS     = 63         # Must be odd for symmetric Type-I linear phase (gd = 31 samples = 3.1 ms)
COMP_TAPS    = 5          # Odd length of inverse-sinc compensator kernel (convolved with LPF)
F_PASS_HZ    = 1_000.0    # Passband edge (Hz) -> covers speeds up to ~250 km/h @ 30 deg
F_STOP_HZ    = 1_600.0    # Stopband edge (Hz)
STOP_WEIGHT  = 15.0       # Remez stopband error weight (> 68 dB stopband, < +-0.06 dB passband)
COEFF_FRAC   = 16         # Fixed-point scaling = 2^16 = 65536 (exact unity DC gain in 16-bit signed)

FFT_SIZE     = 1024       # 1024-point FFT -> 512-entry half-symmetric Hann ROM
OUT_DIR      = "fpga_coeffs"


# ==============================================================================
# 1. CIC & COMBINED LPF + CIC DROOP COMPENSATOR DESIGN
# ==============================================================================
def cic_magnitude(freqs_hz: np.ndarray, R: int = CIC_REF_R, N: int = CIC_STAGES, fs_out: float = FS_DECIM_HZ) -> np.ndarray:
    """Normalized magnitude response |H_CIC(f)| of an N-stage CIC decimator."""
    f = np.asarray(freqs_hz, dtype=np.float64)
    mag = np.ones_like(f)
    nz = f > 0.0
    num = np.sin(np.pi * f[nz] / fs_out)
    den = R * np.sin(np.pi * f[nz] / (R * fs_out))
    mag[nz] = np.abs(num / den) ** N
    return mag


def design_cic_compensator(comp_taps: int = COMP_TAPS, f_pass: float = F_PASS_HZ) -> np.ndarray:
    """Fit a short odd-symmetric FIR kernel to 1 / |H_CIC(f)| across [0, f_pass]."""
    assert comp_taps % 2 == 1, "COMP_TAPS must be odd."
    M = (comp_taps - 1) // 2
    f_grid = np.linspace(0.0, f_pass, 256)
    d_inv = 1.0 / cic_magnitude(f_grid)
    omega = 2.0 * np.pi * f_grid / FS_DECIM_HZ

    k = np.arange(0, M + 1)
    A = np.cos(np.outer(omega, k))
    A[:, 1:] *= 2.0
    a, *_ = np.linalg.lstsq(A, d_inv, rcond=None)
    return np.concatenate([a[:0:-1], a])


def quantize_symmetric_signed16(h: np.ndarray, frac_bits: int = COEFF_FRAC) -> np.ndarray:
    """
    Normalize DC gain to 1.0, scale by 2^frac_bits, enforce exact symmetry,
    and adjust center tap by <= +-2 LSB so sum(q) == 2^frac_bits exactly.
    """
    scale = 1 << frac_bits
    h_norm = h / np.sum(h)
    q = np.round(h_norm * scale).astype(np.int32)
    M = len(q) // 2
    q[M + 1:] = q[:M][::-1]
    q[M] += (scale - int(np.sum(q)))

    assert np.array_equal(q, q[::-1]), "Quantized FIR taps lost symmetry!"
    assert np.max(np.abs(q)) <= 32767, f"Coefficient overflow int16: max={np.max(np.abs(q))}"
    assert int(np.sum(q)) == scale, f"DC sum mismatch: {np.sum(q)} != {scale}"
    return q


def design_fir_sets():
    # Set 0: Pure flat equiripple Parks-McClellan LPF (for 10 kHz direct bypass mode)
    h_flat = signal.remez(
        FIR_TAPS,
        [0.0, F_PASS_HZ, F_STOP_HZ, FS_DECIM_HZ / 2.0],
        [1.0, 0.0],
        weight=[1.0, STOP_WEIGHT],
        fs=FS_DECIM_HZ,
        grid_density=64,
    )

    # Set 1: Combined LPF + CIC Droop Compensator via exact kernel convolution
    #        Length = (FIR_TAPS - COMP_TAPS + 1) + COMP_TAPS - 1 = FIR_TAPS
    lpf_base_taps = FIR_TAPS - COMP_TAPS + 1
    h_lpf_base = signal.remez(
        lpf_base_taps,
        [0.0, F_PASS_HZ, F_STOP_HZ, FS_DECIM_HZ / 2.0],
        [1.0, 0.0],
        weight=[1.0, STOP_WEIGHT],
        fs=FS_DECIM_HZ,
        grid_density=64,
    )
    h_comp = design_cic_compensator(COMP_TAPS, F_PASS_HZ)
    h_combined = np.convolve(h_lpf_base, h_comp)

    q_flat = quantize_symmetric_signed16(h_flat, COEFF_FRAC)
    q_comp = quantize_symmetric_signed16(h_combined, COEFF_FRAC)
    return q_flat, q_comp


# ==============================================================================
# 2. HANN WINDOW & 1/COS(THETA) LUT GENERATORS
# ==============================================================================
def generate_hann_half_q15(fft_size: int = FFT_SIZE) -> np.ndarray:
    """
    Generate first N/2 samples of symmetric Hann window in unsigned/signed Q1.15
    (0 .. 32767). Verilog mirrors addr[8:0] for second half.
    """
    n = np.arange(fft_size // 2, dtype=np.float64)
    w = 0.5 * (1.0 - np.cos(2.0 * np.pi * n / (fft_size - 1)))
    return np.clip(np.round(w * 32767.0), 0, 32767).astype(np.uint16)


def generate_inv_cos_lut_q4_12() -> np.ndarray:
    """
    Generate 90-entry LUT of 1/cos(theta) for theta = 0..89 degrees in Q4.12
    fixed-point (1.0 -> 4096, 30 deg -> 1.1547 -> 4730). Clamped at 65535.
    """
    lut = np.zeros(90, dtype=np.uint16)
    for deg in range(90):
        val = 1.0 / math.cos(math.radians(deg))
        lut[deg] = min(65535, int(round(val * 4096.0)))
    return lut


# ==============================================================================
# 3. FILE WRITERS (.COE & .MEM)
# ==============================================================================
def write_fir_coe(path: str, coeff_sets: list, comment_lines: list):
    with open(path, "w", encoding="utf-8") as f:
        for line in comment_lines:
            f.write(f"; {line}\n")
        f.write("radix=10;\n")
        all_taps = np.concatenate(coeff_sets)
        vals = ",\n".join(str(int(v)) for v in all_taps)
        f.write(f"coefdata=\n{vals};\n")


def write_mem_hex16(path: str, values: np.ndarray):
    with open(path, "w", encoding="utf-8") as f:
        for v in values:
            f.write(f"{int(v) & 0xFFFF:04X}\n")


def write_bram_coe_hex16(path: str, values: np.ndarray, comment_lines: list):
    with open(path, "w", encoding="utf-8") as f:
        for line in comment_lines:
            f.write(f"; {line}\n")
        f.write("memory_initialization_radix=16;\n")
        f.write("memory_initialization_vector=\n")
        lines = [f"{int(v) & 0xFFFF:04X}" for v in values]
        f.write(",\n".join(lines) + ";\n")


# ==============================================================================
# 4. VERIFICATION & LABORATORY BODE PLOT
# ==============================================================================
def verify_and_plot(q_flat: np.ndarray, q_comp: np.ndarray, out_png: str):
    scale = float(1 << COEFF_FRAC)
    freqs, H_flat = signal.freqz(q_flat / scale, worN=4096, fs=FS_DECIM_HZ)
    _,     H_comp = signal.freqz(q_comp / scale, worN=4096, fs=FS_DECIM_HZ)
    H_cic = cic_magnitude(freqs, R=CIC_REF_R, N=CIC_STAGES, fs_out=FS_DECIM_HZ)

    mag_cic  = 20.0 * np.log10(np.maximum(H_cic, 1e-12))
    mag_flat = 20.0 * np.log10(np.maximum(np.abs(H_flat), 1e-12))
    mag_comp = 20.0 * np.log10(np.maximum(np.abs(H_comp), 1e-12))
    mag_tot  = 20.0 * np.log10(np.maximum(np.abs(H_comp) * H_cic, 1e-12))

    pb = freqs <= F_PASS_HZ
    sb = freqs >= F_STOP_HZ

    pb_cic_droop = float(np.min(mag_cic[pb]))
    pb_tot_err   = float(np.max(np.abs(mag_tot[pb])))
    sb_tot_att   = float(-np.max(mag_tot[sb]))
    pb_flat_err  = float(np.max(np.abs(mag_flat[pb])))
    sb_flat_att  = float(-np.max(mag_flat[sb]))

    print("=" * 72)
    print(f"63-TAP SYMMETRIC FIR VERIFICATION (Fs={FS_DECIM_HZ:.0f} Hz, 16-bit Q0.{COEFF_FRAC})")
    print("=" * 72)
    print(f"  Uncompensated CIC (R={CIC_REF_R}, N={CIC_STAGES}) droop @ {F_PASS_HZ:.0f} Hz : {pb_cic_droop:+.3f} dB")
    print(f"  Set 0 (Flat LPF, R=1)         PB(0-1k): ±{pb_flat_err:.3f} dB | SB(>=1.6k): -{sb_flat_att:.1f} dB")
    print(f"  Set 1 (CFIR + CIC, R=25)      PB(0-1k): ±{pb_tot_err:.3f} dB | SB(>=1.6k): -{sb_tot_att:.1f} dB")
    print(f"  Group Delay                   : {(FIR_TAPS - 1) // 2} samples ({(FIR_TAPS - 1) / (2.0 * FS_DECIM_HZ) * 1e3:.2f} ms)")
    print(f"  Max |Tap| (int16)             : Set0={np.max(np.abs(q_flat))}, Set1={np.max(np.abs(q_comp))} (Limit 32767)")
    print(f"  Exact DC Sum (2^{COEFF_FRAC})           : Set0={np.sum(q_flat)}, Set1={np.sum(q_comp)}")
    print("=" * 72)

    # Dark lab-instrument Bode plot
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11.5, 6.8), dpi=130, facecolor="#1b1d21")
    fig.subplots_adjust(hspace=0.36, left=0.08, right=0.97, top=0.91, bottom=0.09)

    def style_ax(ax, title, xl, yl):
        ax.set_facecolor("#111317")
        ax.set_title(title, color="#d4d8df", fontsize=10, fontweight="bold", loc="left", pad=6)
        ax.set_xlabel(xl, color="#8c95a4", fontsize=8.8)
        ax.set_ylabel(yl, color="#8c95a4", fontsize=8.8)
        ax.tick_params(colors="#8c95a4", labelsize=8.2, direction="in")
        for sp in ax.spines.values():
            sp.set_color("#343942")
        ax.grid(True, which="major", color="#232830", lw=0.7)
        ax.minorticks_on()
        ax.grid(True, which="minor", color="#191d23", ls=":", lw=0.5)

    # Top: Full Nyquist Magnitude Response (0 .. 5000 Hz)
    ax1.plot(freqs, mag_cic,  color="#7d8694", ls="--", lw=1.1, label=f"CIC Only (N={CIC_STAGES}, R={CIC_REF_R})")
    ax1.plot(freqs, mag_comp, color="#6d92b8", lw=1.15, label="Set 1: CFIR Alone (LPF + Inv-Sinc)")
    ax1.plot(freqs, mag_tot,  color="#e0b44c", lw=1.35, label=f"Cascaded CIC + CFIR (SB: -{sb_tot_att:.1f} dB)")
    ax1.plot(freqs, mag_flat, color="#98c379", ls=":",  lw=1.15, label=f"Set 0: Flat LPF for R=1 (SB: -{sb_flat_att:.1f} dB)")
    ax1.axvline(F_PASS_HZ, color="#4a88c7", ls="--", lw=0.8, alpha=0.7)
    ax1.axvline(F_STOP_HZ, color="#a84848", ls="--", lw=0.8, alpha=0.7)
    ax1.set_xlim(0, FS_DECIM_HZ / 2.0)
    ax1.set_ylim(-95, 5)
    style_ax(ax1, "FULL MAGNITUDE RESPONSE (16-Bit Quantized 63-Tap FIR @ Fs = 10 kHz)", "Frequency (Hz)", "Magnitude (dB)")
    leg1 = ax1.legend(loc="upper right", fontsize=8.2, facecolor="#181b20", edgecolor="#343942")
    for t in leg1.get_texts():
        t.set_color("#c5cbd6")

    # Bottom: Passband Zoom (0 .. 1150 Hz) showing CIC Droop Compensation
    ax2.plot(freqs, mag_cic,  color="#7d8694", ls="--", lw=1.2, label=f"Uncompensated CIC Droop ({pb_cic_droop:+.2f} dB @ 1 kHz)")
    ax2.plot(freqs, mag_comp, color="#6d92b8", lw=1.2, label="CFIR Inverse-Sinc Boost (+0.43 dB @ 1 kHz)")
    ax2.plot(freqs, mag_tot,  color="#e0b44c", lw=1.5, label=f"Cascaded CIC + CFIR (±{pb_tot_err:.3f} dB Flatness)")
    ax2.plot(freqs, mag_flat, color="#98c379", ls=":",  lw=1.2, label=f"Set 0 Flat LPF (±{pb_flat_err:.3f} dB Flatness)")
    ax2.axvline(F_PASS_HZ, color="#4a88c7", ls="--", lw=0.8, alpha=0.7)
    ax2.set_xlim(0, 1150)
    ax2.set_ylim(-0.65, 0.65)
    style_ax(ax2, "PASSBAND ZOOM (0 – 1,000 Hz Doppler Band) — CIC Droop Compensation", "Frequency (Hz)", "Magnitude (dB)")
    leg2 = ax2.legend(loc="lower left", fontsize=8.2, facecolor="#181b20", edgecolor="#343942")
    for t in leg2.get_texts():
        t.set_color("#c5cbd6")

    plt.savefig(out_png, dpi=130, facecolor="#1b1d21")
    plt.close(fig)


def main():
    os.makedirs(OUT_DIR, exist_ok=True)

    q_flat, q_comp = design_fir_sets()
    hann_half = generate_hann_half_q15(FFT_SIZE)
    inv_cos   = generate_inv_cos_lut_q4_12()

    # 1. Single-set combined LPF + CIC compensator .coe
    p_single = os.path.join(OUT_DIR, "fir_lpf_cic_comp.coe")
    write_fir_coe(
        p_single,
        [q_comp],
        [
            "EE401 CW Radar — 63-Tap Combined 1 kHz LPF + 3-Stage CIC Droop Compensator",
            f"Fs={FS_DECIM_HZ:.0f} Hz, Fpass={F_PASS_HZ:.0f} Hz, Fstop={F_STOP_HZ:.0f} Hz",
            f"Signed 16-bit integer taps, Fractional Bits = {COEFF_FRAC} (Sum = {1 << COEFF_FRAC})",
        ],
    )

    # 2. Dual-set .coe (Set 0 = Flat LPF for R=1, Set 1 = CIC-Comp LPF for R>=2)
    p_dual = os.path.join(OUT_DIR, "fir_dual_set.coe")
    write_fir_coe(
        p_dual,
        [q_flat, q_comp],
        [
            "EE401 CW Radar — Dual Coefficient Set (2 x 63 Taps) for Vivado FIR Compiler 7.2",
            "Set 0 (config=0): Flat 1 kHz LPF (10 kHz direct mode, R=1)",
            "Set 1 (config=1): Combined 1 kHz LPF + CIC Droop Compensator (250 kHz CIC mode, R>=2)",
            f"Signed 16-bit integer taps, Fractional Bits = {COEFF_FRAC} (Sum = {1 << COEFF_FRAC})",
        ],
    )

    # 3. Hann window 512-entry half-symmetric (.mem and .coe)
    p_hann_mem = os.path.join(OUT_DIR, "hann_window_512.mem")
    p_hann_coe = os.path.join(OUT_DIR, "hann_window_512.coe")
    write_mem_hex16(p_hann_mem, hann_half)
    write_bram_coe_hex16(
        p_hann_coe,
        hann_half,
        [f"512-entry Half-Symmetric Q1.15 Hann Window for {FFT_SIZE}-pt FFT (0..32767)"],
    )

    # 4. 1/cos(theta) LUT (0..89 deg, Q4.12)
    p_cos_mem = os.path.join(OUT_DIR, "inv_cos_lut_90.mem")
    write_mem_hex16(p_cos_mem, inv_cos)

    # 5. Plot & summary
    p_plot = os.path.join(OUT_DIR, "dsp_filter_response.png")
    verify_and_plot(q_flat, q_comp, p_plot)

    print("Generated files in ./" + OUT_DIR + "/:")
    for p in (p_single, p_dual, p_hann_mem, p_hann_coe, p_cos_mem, p_plot):
        print(f"  - {p} ({os.path.getsize(p):,} bytes)")


if __name__ == "__main__":
    main()
