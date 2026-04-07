# CCDS25-0312 Human-Virtual Robot Interaction

Live indoor SLAM using a RealSense D435i. Record a space, build a stereo map, then run live relocalization against it. Poses and map points stream to Unity over UDP/TCP.

## Stack

- **ORB-SLAM3** (stereo-inertial mode) running inside Docker
- **RealSense D435i** for stereo IR + IMU capture
- **Unity** for 3D visualization (C# scripts in `unity/`)
- **Web control panel** (`server/`) for pipeline control + robot chat

## Architecture

```
Linux VM (192.168.64.2)                      Mac (192.168.64.1)
┌──────────────────────────────────┐         ┌──────────────────────────────┐
│ Docker: orbslam3:latest          │         │ Unity                        │
│   └─ slam_processor_realsense.py │ UDP 9999│   ├─ PoseCreator.cs          │
│      (ORB-SLAM3 Python bindings) │────────▶│   ├─ MapPointRenderer.cs     │
│                                  │ TCP 9998│   ├─ SemanticLabelRenderer.cs│
│ Host:                            │────────▶│   ├─ TrailVisualizer.cs      │
│   ├─ realsense_streamer.py       │ TCP 9997│   └─ WebcamOverlay.cs        │
│   ├─ slam_to_unity.py            │────────▶│                              │
│   └─ scripts/launch*.sh          │         └──────────────────────────────┘
└──────────────────────────────────┘
```

## Setup

### 1. Get the Docker image

```bash
cd docker && ./run-container.sh
```

If `orbslam3:latest` isn't found locally, it pulls from Docker Hub automatically. To rebuild from scratch instead (takes ~15-20 min):

```bash
cd docker && ./rebuild.sh
```

### 2. Install host dependencies

```bash
pip3 install -r requirements.txt
```

This installs all Pythond dependencies for both the Python scripts and server-side developments.

### 3. Check camera config

`config/d435i_stereo_inertial.yaml` has the D435i calibration metrics. If you're using a different camera or recalibrating, update that file.

---

## Workflow

### Record a session

```bash
python3 scripts/realsense_recorder.py --duration 120
# outputs to workspace/recordings/session_YYYYMMDD_HHMMSS/
```

This is the primary recording script that will sense the attached camera device and record for the specified duration, which is a configurable parameter.

### Build a map from the recording

```bash
cd docker && ./run-container.sh   # start container if not running
./scripts/launch_replay.sh workspace/recordings/session_XXXX
```

This runs the recording through ORB-SLAM3, saves a `.osa` atlas + poses + map points into the session directory.

### Run live relocalization

```bash
./scripts/launch.sh workspace/recordings/session_XXXX
```

Primes the map from the recording, then switches to live RealSense. Poses stream to Unity.

### (Optional) Object detection

Runs YOLO offline against the map points. Do this after building the map (running ./launch_replay.sh on the recording):

```bash
python3 scripts/label_map_points.py workspace/recordings/session_XXXX
# outputs semantic_map.json into the session dir
# launch.sh and launch_replay.sh pick it up automatically if present
```

### (Optional) 3DGS export

```bash
python3 scripts/export_for_3dgs.py workspace/recordings/session_XXXX
# then use 3dgs_training.ipynb in Colab to train splatfacto
```

---

## Web Control Panel

Runs on port 8080. Lets you control the pipeline and chat with the robot.

```bash
uvicorn server.app:app --host 0.0.0.0 --port 8080
```

---

## Unity Setup

Copy the scripts from `unity/` into your Unity project's SLAM scripts folder, or use the sync helper:

```bash
./scripts/sync_unity.sh           # one-shot
./scripts/sync_unity.sh --watch   # watch for changes
```

Edit `MAC_USER`, `MAC_IP`, and `MAC_DEST` in `sync_unity.sh` for your setup.

---

## Repo Structure

```
slam-testing/
├── scripts/
│   ├── launch.sh                   # live SLAM entry point
│   ├── launch_replay.sh            # map-building from recording
│   ├── launch_replay_mono.sh       # experimental mono mode
│   ├── realsense_recorder.py       # capture stereo + IMU
│   ├── realsense_replay.py         # replay recording into SLAM
│   ├── realsense_streamer.py       # live RealSense → Docker
│   ├── slam_processor_realsense.py # ORB-SLAM3 stereo processor (runs in Docker)
│   ├── slam_processor_mono.py      # ORB-SLAM3 mono processor (runs in Docker)
│   ├── slam_to_unity.py            # pose/map bridge to Unity
│   ├── label_map_points.py         # YOLO object detection (offline)
│   ├── export_for_3dgs.py          # 3DGS export
│   └── sync_unity.sh               # rsync unity/ to Mac
│
├── docker/
│   ├── Dockerfile                  # ARM64 Ubuntu 20.04 + ORB-SLAM3 + Python bindings
│   ├── run-container.sh            # start container (pulls from Docker Hub if needed)
│   ├── rebuild.sh                  # full rebuild from Dockerfile
│   ├── python_binding/             # C++ pybind11 wrapper for ORB-SLAM3
│   └── scripts/                    # patch scripts applied at build time
│
├── config/
│   ├── d435i_stereo_inertial.yaml  # D435i camera + IMU calibration
│   └── camera_calibration.yaml     # intrinsics reference
│
├── server/                         # FastAPI web control panel (port 8080)
│   ├── app.py
│   ├── robot_brain.py
│   ├── pipeline_runner.py
│   └── static/                     # frontend (HTML/CSS/JS)
│
├── unity/                          # Unity C# scripts
│
├── workspace/                      # runtime outputs (gitignored except stats/)
│   └── stats/                      # experiment CSVs
│
├── 3dgs_training.ipynb             # Colab notebook for Gaussian Splat training
├── requirements.txt
└── requirements-server.txt
```
