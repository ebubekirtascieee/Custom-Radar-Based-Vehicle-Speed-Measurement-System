# camera_speed.py — monocular speed estimation from the gantry camera

Reads the CARLA gantry camera feed, detects + tracks vehicles with a pretrained
YOLO model, back-projects each vehicle onto the road plane using the known
camera calibration, and differentiates world position over time to get speed.

## How it works

```
/dev/video2 (raw BGR 1280x720, from test_radar.py)
  → threaded grabber keeps the newest frame + capture timestamp
  → YOLO11 detection + ByteTrack tracking (ultralytics)   [GPU]
  → bottom-centre of each box → ray → intersect road plane z = --road-z
     (pinhole intrinsics from FOV; extrinsics = gantry pose from test_radar.py)
  → least-squares velocity over a ~1.2 s window → km/h
  → flag > --limit
```

Monocular assumptions: flat road at a known height, box bottom sits on the road,
and CARLA runs at ~real time (default non-synchronous mode) so wall-clock dt
matches sim dt. Near-field lanes (lower half of the frame) are well conditioned;
near the horizon a 1 px error is several metres, so speeds there are noisy.

## Run

Terminal 1 — CARLA server, then the camera streamer:
```
python3 test_radar.py            # streams CARLA RGB → /dev/video2
```

Terminal 2:
```
python3 camera_speed.py                      # console readout
python3 camera_speed.py --view               # + live annotated window
python3 camera_speed.py --save run.mp4       # + write annotated video
python3 camera_speed.py --limit 50 --road-z 0.0
```

First run downloads `yolo11s.pt` (~19 MB) from GitHub.

## Key options

| flag | default | meaning |
|------|---------|---------|
| `--source` | `/dev/video2` | device, video file, or camera index |
| `--raw` | off | force fixed-size raw BGR reads (auto for `/dev/video*`) |
| `--model` | `yolo11s.pt` | any ultralytics weights (`yolo11n.pt` = faster) |
| `--road-z` | `0.0` | world z of the road surface, metres |
| `--limit` | `50` | speed limit for flagging, km/h |
| `--imgsz` | `960` | inference resolution (`1280` detects farther, slower) |
| `--cam` | gantry pose | override extrinsics: `x,y,z,pitch,yaw,roll` |
| `--device` | `0` | `0` for GPU, `cpu` for CPU |

## Calibration notes

- Extrinsics default to the pose in `test_radar.py`
  (`x=2.007405, y=135.373657, z=7.848005`, `pitch=-34.5`, `yaw=179.94`).
  If you move the gantry, pass `--cam` or edit `DEFAULTS`.
- `--road-z` is the biggest error knob. Get the true value from CARLA
  (a spawn point's `z`, or a downward raycast at the gantry) and pass it.
- To validate: spawn one vehicle with `set_target_velocity`, or read
  `vehicle.get_velocity()` from the CARLA API and compare.

## Deps

`pip install --user ultralytics opencv-python lap` (torch comes with ultralytics).
Installed and GPU-verified on this machine (torch 2.14 + cu130, RTX 4070).
