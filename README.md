# 2.45 GHz Radar-Based Vehicle Speed Measurement System (FPGA DSP + HIL + CV)

An open, modular overhead vehicle speed measurement platform combining a **2.45 GHz ISM-band CW/FMCW radar architecture**, a **single-clock Xilinx Artix-7 (Digilent Basys 3) FPGA DSP engine**, a **921.6 kbps UART Hardware-in-the-Loop (HIL) testbench**, and **CARLA + NVIDIA Sionna / Computer Vision** co-simulation.

* **Course:** EE 401 / EE 402 – Senior Design Project (Özyeğin University, EEE Dept., Fall '26–'27)
* **Authors:** Ebubekir Taşcı & Salih Burak Aydoğdu
* **Supervisor:** Prof. Dr. H. Fatih Uğurdağ

---

## Live Physical HIL Bench (Basys 3 + VGA + PyQt Host)

<p align="center">
  <img src="media/Setup.jpg" alt="Basys 3 Live HIL Bench" width="49%"/>
  <img src="media/Test_Profile_01.png" alt="PyQt HIL Bench Utility" width="49%"/>
</p>

---

## CARLA + Sionna RT Co-Simulation and Computer Vision (`carla/`)

Simulation and camera side: CARLA 0.9.16 gantry scenes, Sionna RT / physical-optics 2.45 GHz baseband synthesis, real-time `RADAR_HIL_V1` streaming to the Basys 3 (`hil_stream.py`, `hil_drive.py`), lane cueing, and Turkish ALPR with radar-informed deblurring. See [`carla/README.md`](carla/README.md).

---

## FPGA Signal Processing Pipeline (`XC7A35T` @ 100 MHz)

All 14 custom Verilog modules and 2 Vivado DSP IPs execute inside a single 100 MHz clock domain (`1 BUFGCTRL`, zero CDC FIFOs):

1. **UART & Framing (`UART_Controller`, `HIL_Packet_Parser`, `Tx_HIL_Parser`):** `921,600 bps` 8N1 `RADAR_HIL_V1` binary protocol (`SYNC = 0xAA 0x55` Host $\to$ FPGA; `SYNC = 0xCC 0x77` 14-byte reply FPGA $\to$ Host) protected by a single-cycle byte-parallel **CRC-8/SMBUS (`0x07`)** XOR tree.
2. **CIC Decimator (`CIC_Decimator`):** 3-stage multiplier-free CIC ($R = 25$ for `250 kSPS` $\to$ `10 kSPS`, or bypass $R = 1$) with automatic `8/10/12/16-bit` left-shift scaling (`0 DSP48E1`).
3. **DC Leakage Removal (`Frame_Buffer_DC_Remover`):** `1024 × 16` BRAM frame buffer (`0.5` tile) performing exact zero-divider mean subtraction triggered only upon valid CRC-8.
4. **Dual-Set 63-Tap Symmetric FIR (`FIR_Stage_Wrapper` + `fir_lpf_63`):** `0–1 kHz` passband, `> 73 dB` stopband attenuation ($\ge 1.8\text{ kHz}$). Dynamically selects Set 0 (flat LPF) or Set 1 (inverse-$\text{sinc}^3$ CIC droop compensator) folded onto **1 DSP48E1** (`Sample Period = 32`).
5. **Mirrored Hann Window (`Hann_Window`):** Half-symmetry `512 × 16-bit` Q1.15 ROM mirrored (50% ROM saved).
6. **Unscaled 1024-pt FFT & Exact Power (`FFT_Stage_Wrapper`, `FFT_Power_Stage`):** Radix-2 Burst I/O (Re/Im) feeding a 3-stage exact **54-bit `Re² + Im²`** engine (eliminating the `+3.01 dB` phase bias of L1 approximations).
7. **OS-CFAR, Parabolic Interpolation & Velocity (`Radar_Target_Detector`):** 14-step binary-search median noise floor (`14.0 dB` lock threshold, 0 sorting hardware), 3-bin $\log_2$ parabolic peak fitting (Q12.4 via a single 18-clock sequential divider), and fixed-point $1/\cos\theta$ angle correction (`inv_cos_lut_90.mem`).
8. **On-Board Displays (`VGA_Controller`, `VGA_FFT_Display`, `Speed_SevenSeg_Display`):** Zero-PLL `640×480 @ 60 Hz` tear-free ping-pong FFT bars with exact shift-add `100 Hz` Red/Cyan ruler, plus Double-Dabble `XXX.X km/h` 7-segment readout.

---

## Verified Vivado Post-Implementation Metrics (`xc7a35tcpg236-1`)

| Metric | Measured Value | Notes |
| :--- | :--- | :--- |
| **Slice LUTs / LUTRAM** | `3,417 / 20,800` (`16.4%`) / `500` (`5.2%`) | `≥ 78%` compute headroom free |
| **Flip-Flops (FF)** | `3,828 / 41,600` (`9.2%`) | Single 100 MHz clock domain (`1 BUFG`, `0 PLL`) |
| **Block RAM / DSP48E1** | `3.0 / 50` (`6.0%`) / `19 / 90` (`21.1%`) | `FFT1`: 6 DSP, `PWR1`: 6, `DET1`: 4, `FIR1/HANN1/SEG1`: 1 ea. |
| **Timing Closure (100 MHz)** | `WNS = +0.185 ns`, `WHS = +0.014 ns` | `0 / 12,221` failing endpoints ($F_{\max} = 101.9\text{ MHz}$) |
| **On-Chip Power & Thermal** | `123 mW` (`51 mW` dyn, `72 mW` stat) | Junction temp `25.6 °C` (max ambient `84.4 °C`) |
| **End-to-End DSP Latency** | `0.41 ms` (`~41,018` clocks) | `0.40%` of `102.4 ms` frame (`250×` faster than real time) |

---

## Measured Basys 3 HIL Verification (`236 / 236` Live Frames, `0` Drops)

Full frame-by-frame logs are stored in `results/hil_bench_results_20261129_155555.xlsx`.

| Verification Suite | Scope | Measured Basys 3 Result | Status |
| :--- | :--- | :--- | :---: |
| **Velocity Linearity Sweep** | `20 → 200 km/h` (37 × 3 = 111 frames) | **RMSE `0.056 km/h`**, max `0.120 km/h`, $R^2 = 0.999999$, `100%` lock | PASS |
| **Depression Angle Sweep** | `0° – 60°` @ `100.0 km/h` (15 frames) | **RMSE `0.032 km/h`**, max `0.064 km/h`, `100%` lock | PASS |
| **OS-CFAR Low-SNR Sweep** | `+20.5` to `−13.5 dB` input SNR (27 frames) | **`100%` lock down to `−11.5 dB`** (`+26.8 dB` coherent FFT gain) | PASS |
| **Synthetic Stress Profiles** | Clean, Clutter+DC, Empty, `250 kHz` CIC+OOB, 8-bit `37%` clip | **7 / 7 PASS**, `0%` empty-lane false alarms, `5/5` CIC active | PASS |
| **Static Sionna Vectors** | Pre-recorded `v01–v05` (`packet.bin`, 25 frames) | **5 / 5 Locked** (`25/25` frames, `\|Δbin\| ≤ 0.05` vs. `expected.txt`) | PASS |
| **CRC-8 Fault Injection** | 5 single-bit corrupted frames (bytes `12..2059`) | **5 / 5 Rejected** (`CRC_ERR = 1`, `TARGET_LOCK = 0`) | PASS |

---

## Repository Structure

```text
├── fpga/          # Verilog RTL, Vivado IPs, .coe/.mem ROMs, Basys 3 XDC, testbenches
├── hil/           # PyQt HIL signal generator & automated Excel logger (v4), Sionna vectors
├── results/       # Basys 3 Excel bench logs, Vivado timing/power/utilization reports, plots
├── media/         # Bench photographs & GUI/VGA captures
├── hardware/      # (EE402) 2.45 GHz RF front-end, patch array antenna & PCB design
└── docs/          # Project presentations & technical references
