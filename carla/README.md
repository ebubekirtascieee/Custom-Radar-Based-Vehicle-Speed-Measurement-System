# CARLA + Sionna RT Co-Simulation, UART HIL Streaming and Computer Vision

Simulation side of the project: CARLA 0.9.16 scenes at the overpass gantry, 2.45 GHz CW radar
baseband synthesis (Sionna RT and a fast physical-optics model), real-time `RADAR_HIL_V1` streaming
to the Basys 3, and the camera pipeline (speed estimation, lane cueing, Turkish ALPR with
radar-informed deblurring).

## Setup

- CARLA 0.9.16 server, Python 3.10–3.12 client (`pip install carla==0.9.16`).
- `pip install numpy opencv-python pyserial pyftdi pygame torch matplotlib pandas pillow`
- Sionna scripts: `pip install sionna` (Sionna RT 2.x).
- Camera / ALPR scripts: `pip install ultralytics fast-alpr` (weights are downloaded on first run).
- The HIL scripts load the packet format from `../hil/radar_hil_sender-v4.py`.
- Start the server, then `./wait_for_carla.sh` blocks until it accepts clients.

## Scripts

| Area | Script | Purpose |
| :--- | :--- | :--- |
| Scene | `carla_scene.py` | Trimmed-down scene around the speed gantry (e.g. `--map Town10HD_Opt`), optional traffic |
| Scene | `record_test_clip.py` | Automated gantry-camera test clips: car driven kinematically at a known speed |
| Radar | `sionna_doppler_test.py`, `plot_doppler_paths.py` | Sionna RT 2.x monostatic 2.45 GHz Doppler check and path plot |
| Radar | `sionna_cw_frame.py` | CW baseband frames from Sionna RT, packed as `RADAR_HIL_V1` (static vectors / car passes) |
| Radar | `car_surfaces.py` | Scan CARLA vehicle meshes into radar surface patches (`--all` writes `car_surfaces/`) |
| HIL | `make_hil_vectors.py` | BRAM test vectors (`.mem` / `.coe` + expected telemetry) |
| HIL | `hil_stream.py` | Stream frames to the FPGA at the real ADC pace (`--fake-fpga` without a board) |
| HIL | `hil_relay.py` | TCP <-> UART relay on the PC the Basys 3 is plugged into |
| HIL | `hil_drive.py` | Live closed loop: drive a car in CARLA while the Basys 3 measures it |
| CV | `camera_speed.py`, `speed_simple.py`, `test_from_video.py` | Monocular speed estimate (YOLO + ByteTrack) and its evaluation |
| CV | `lane_detect.py` | Lane lines of the fixed gantry view (bird's-eye view + paint mask), writes `lanes.json` |
| ALPR | `carla_plate_mod.py` | Put a Turkish plate texture on every CARLA car (`install "34 OZU 401"` / `restore`) |
| ALPR | `test_plate_texture.py`, `view_plates.py` | Plate texture checks in the running simulator |
| ALPR | `alpr_gantry_test.py` | Plate reading range of the wide and narrow cameras |
| ALPR | `tr_plate_decode.py` | Turkish-format constrained decoding for fast-plate-ocr |
| ALPR | `blur_video.py`, `deblur.py`, `fig_blur_comparison.py` | Physically rendered motion blur and Wiener deblurring with the radar-known blur kernel |

`results/` holds the logs and figures referred to in the progress report (live drive log, plate range
results, lane detection, blur comparison, Sionna spectrum).

## Notes

- **Timing:** in synchronous mode CARLA 0.9.16 can advance two physics steps for one `world.tick()`
  after an idle gap (seen with a 51.2 ms step). Use `snapshot.timestamp` as the time base, never
  tick count × step.
- **Sionna RT:** `paths.a` carries no carrier phase (multiply by `exp(-j2π f_c τ)`), and re-solving
  every few ms with diffuse scattering is not phase-coherent; solve once per frame and move the hit
  points rigidly with the car.
- **Plate mod:** set `CARLA_ROOT` to the CARLA install and get
  [UE4-DDS-Tools](https://github.com/matyalatte/UE4-DDS-Tools) into `tools/UE4-DDS-Tools`
  (or pass `--tool`). Restart CARLA after `install` / `restore`.
- Not committed (large or regenerated): `car_surfaces/` scans, CARLA texture backups, videos,
  model weights.
