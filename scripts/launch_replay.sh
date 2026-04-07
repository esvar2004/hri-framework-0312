#!/usr/bin/env bash
# launch_replay.sh — Replay a recorded D435i session through the SLAM pipeline
# Starts SLAM processor (Docker), slam_to_unity bridge, then replays recording.
#
# After replay, SLAM saves the map atlas (.osa) into the session directory.
# Run ./launch.sh <session_dir> to livestream against that map.
#
# Usage:
#   ./launch_replay.sh workspace/recordings/session_XXXX
#   ./launch_replay.sh workspace/recordings/session_XXXX --speed 0.5
#   ./launch_replay.sh workspace/recordings/session_XXXX --unity        # also stream color to Unity

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
PROJECT_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
cd "$PROJECT_ROOT"

# ---------- Parse args ----------
if [[ $# -lt 1 ]]; then
    echo "Usage: ./launch_replay.sh <recording_dir> [--speed X] [--unity] [--scale X] [--save-map]"
    echo ""
    echo "Example:"
    echo "  ./launch_replay.sh workspace/recordings/session_20260313_140000"
    echo "  ./launch_replay.sh workspace/recordings/session_20260313_140000 --speed 0.5 --unity"
    echo ""
    echo "After replay, the map atlas (.osa) is saved in the session directory."
    echo "Use ./launch.sh <session_dir> to livestream against the map."
    exit 1
fi

RECORDING_DIR="$1"
shift

SPEED=1.0
SCALE=1.0
UNITY_IP="192.168.64.1"
UNITY_FLAG=""
while [[ $# -gt 0 ]]; do
    case "$1" in
        --speed)    SPEED="$2"; shift 2 ;;
        --scale)    SCALE="$2"; shift 2 ;;
        --unity-ip) UNITY_IP="$2"; shift 2 ;;
        --unity)    UNITY_FLAG="--unity"; shift ;;
        --save-map) SAVE_KEYFRAMES=true; shift ;;
        *)          echo "Unknown arg: $1"; exit 1 ;;
    esac
done

# Validate recording
if [[ ! -d "$RECORDING_DIR" ]]; then
    echo "ERROR: Recording directory not found: $RECORDING_DIR"
    exit 1
fi

if [[ ! -f "$RECORDING_DIR/stereo.txt" ]]; then
    echo "ERROR: stereo.txt not found in $RECORDING_DIR"
    exit 1
fi

# ---------- Resolve Docker-side recording path ----------
# The workspace/ dir is mounted at /workspace in Docker.
# Convert host recording path to container path.
ABS_RECORDING="$(cd "$RECORDING_DIR" && pwd)"
DOCKER_RECORDING="/workspace/${ABS_RECORDING#$PROJECT_ROOT/workspace/}"

# ---------- PID tracking for cleanup ----------
BRIDGE_PID=""
REPLAY_PID=""

cleanup() {
    echo ""
    echo "Shutting down replay..."

    # Stop replay
    if [[ -n "$REPLAY_PID" ]] && kill -0 "$REPLAY_PID" 2>/dev/null; then
        kill "$REPLAY_PID" 2>/dev/null || true
        wait "$REPLAY_PID" 2>/dev/null || true
        echo "  Replay stopped"
    fi

    # Stop slam_to_unity bridge
    if [[ -n "$BRIDGE_PID" ]] && kill -0 "$BRIDGE_PID" 2>/dev/null; then
        kill "$BRIDGE_PID" 2>/dev/null || true
        wait "$BRIDGE_PID" 2>/dev/null || true
        echo "  SLAM-to-Unity bridge stopped"
    fi

    echo "All components stopped."
    exit 0
}

trap cleanup INT TERM EXIT

# ---------- Step 1: Check Docker ----------
echo "============================================================"
echo "         SLAM Replay Pipeline"
echo "============================================================"
echo ""
echo "  Recording: $RECORDING_DIR"
echo "  Speed:     ${SPEED}x"
echo "  Scale:     ${SCALE}x"
echo ""

if ! docker ps --format '{{.Names}}' | grep -q '^orbslam3-python$'; then
    echo "ERROR: Docker container 'orbslam3-python' is not running."
    echo ""
    echo "Start it first with:"
    echo "  cd docker && ./run-container.sh"
    exit 1
fi
echo "[1/5] Docker container 'orbslam3-python' is running."

# ---------- Step 2: Kill existing SLAM if running (replay needs fresh map) ----------
if docker exec orbslam3-python pgrep -f slam_processor_realsense > /dev/null 2>&1; then
    echo "[2/5] Killing existing SLAM processor (replay builds fresh map)..."
    docker exec orbslam3-python bash -c "kill -9 \$(pgrep -f slam_processor_realsense) 2>/dev/null || true" 2>/dev/null || true
    sleep 3
else
    echo "[2/5] No existing SLAM processor."
fi

# Kill any lingering host-side processes
pkill -9 -f slam_to_unity 2>/dev/null || true
pkill -9 -f realsense_replay 2>/dev/null || true
sleep 1

# ---------- Step 3: Clean old data + start SLAM ----------
echo "[3/5] Cleaning old data..."
rm -rf workspace/live_stream
mkdir -p workspace/live_stream/left workspace/live_stream/right

# Do NOT create imu.txt — we want STEREO mode (not IMU_STEREO).
# Stereo-only gives 100% tracking vs ~37% with IMU sync issues.

echo "  Cleaned live_stream."

echo "  Starting SLAM processor in Docker (stereo mode)..."
docker exec -d orbslam3-python bash -c \
    "python3 -u /scripts/slam_processor_realsense.py \
        --save-map ${DOCKER_RECORDING}/slam_map \
        --pose-output ${DOCKER_RECORDING}/universal_realtime_pose.txt \
        --map-output ${DOCKER_RECORDING}/MapPoints.txt \
        > /workspace/slam_processor.log 2>&1"

# Wait for SLAM to be ready
echo "  Waiting for SLAM vocabulary to load..."
TIMEOUT=120
ELAPSED=0
while [ $ELAPSED -lt $TIMEOUT ]; do
    if docker exec orbslam3-python test -f /workspace/slam_processor.log 2>/dev/null; then
        if docker exec orbslam3-python grep -q "SLAM processor ready" /workspace/slam_processor.log 2>/dev/null; then
            break
        fi
        if docker exec orbslam3-python grep -q "Error\|FATAL\|Traceback" /workspace/slam_processor.log 2>/dev/null; then
            echo "  ERROR: SLAM processor failed to start. Logs:"
            docker exec orbslam3-python cat /workspace/slam_processor.log 2>/dev/null || true
            exit 1
        fi
    fi
    sleep 1
    ELAPSED=$((ELAPSED + 1))
    if [ $((ELAPSED % 10)) -eq 0 ]; then
        echo "  Still loading... (${ELAPSED}s)"
    fi
done

if [ $ELAPSED -ge $TIMEOUT ]; then
    echo "  TIMEOUT: SLAM processor did not start within ${TIMEOUT}s."
    docker exec orbslam3-python tail -20 /workspace/slam_processor.log 2>/dev/null || true
    exit 1
fi
echo "  SLAM processor ready (stereo mode)."

# ---------- Step 4: Start bridge ----------
echo "[4/5] Starting SLAM-to-Unity bridge..."
BRIDGE_ARGS="--scale $SCALE --ip $UNITY_IP --slam-file ${RECORDING_DIR}/universal_realtime_pose.txt --map-file ${RECORDING_DIR}/MapPoints.txt"
if [[ -f "${RECORDING_DIR}/semantic_map.json" ]]; then
    BRIDGE_ARGS="$BRIDGE_ARGS --semantic-map ${RECORDING_DIR}/semantic_map.json"
fi
python3 scripts/slam_to_unity.py $BRIDGE_ARGS &
BRIDGE_PID=$!
sleep 1

if ! kill -0 "$BRIDGE_PID" 2>/dev/null; then
    echo "  ERROR: slam_to_unity.py failed to start."
    exit 1
fi
echo "  Bridge running (PID $BRIDGE_PID)."

# Check for pre-computed semantic map
SEMANTIC_MAP="${RECORDING_DIR}/semantic_map.json"
if [[ -f "$SEMANTIC_MAP" ]]; then
    echo "[5/5] Found semantic map: $SEMANTIC_MAP"
    echo "  Object labels will be sent to Unity via the bridge."
else
    echo "[5/5] No semantic map found. Run label_map_points.py after replay:"
    echo "       python3 scripts/label_map_points.py $RECORDING_DIR"
fi

echo ""
echo "============================================================"
echo "  Starting replay in 3 seconds..."
echo "  Switch to Unity now!"
echo "============================================================"
echo ""
sleep 3

echo "Replaying recording..."
echo ""

# Run replay
python3 scripts/realsense_replay.py "$RECORDING_DIR" --speed "$SPEED" $UNITY_FLAG &
REPLAY_PID=$!

# Wait for replay to finish
wait "$REPLAY_PID" 2>/dev/null || true

echo ""
echo "Replay finished. Waiting 15s for SLAM to complete loop closure + bundle adjustment..."
sleep 15

# ---------- Gracefully stop SLAM to trigger .osa atlas save ----------
echo ""
echo "Saving map atlas..."
docker exec orbslam3-python bash -c "pkill -TERM -f slam_processor_realsense || true" 2>/dev/null || true

# Wait for .osa file to appear and stabilize
OSA_PATH="${RECORDING_DIR}/slam_map.osa"
TIMEOUT=120
ELAPSED=0
PREV_SIZE=0
echo "  Waiting for atlas file: $OSA_PATH"
while [ $ELAPSED -lt $TIMEOUT ]; do
    if [ -f "$OSA_PATH" ]; then
        CUR_SIZE=$(stat -c%s "$OSA_PATH" 2>/dev/null || echo "0")
        if [ "$CUR_SIZE" -gt 0 ] && [ "$CUR_SIZE" -eq "$PREV_SIZE" ]; then
            OSA_SIZE=$(du -h "$OSA_PATH" | cut -f1)
            echo "  Atlas saved: $OSA_PATH ($OSA_SIZE)"
            break
        fi
        PREV_SIZE=$CUR_SIZE
    fi
    sleep 2
    ELAPSED=$((ELAPSED + 2))
done

if [ $ELAPSED -ge $TIMEOUT ]; then
    echo "  WARNING: .osa file not found after ${TIMEOUT}s."
    echo "  Check logs: docker exec orbslam3-python cat /workspace/slam_processor.log"
fi

# Copy SLAM processor log into session directory for metrics analysis
docker exec orbslam3-python cat /workspace/slam_processor.log > "${RECORDING_DIR}/slam_processor.log" 2>/dev/null || true
if [ -f "${RECORDING_DIR}/slam_processor.log" ]; then
    echo "  SLAM log saved: ${RECORDING_DIR}/slam_processor.log"
fi

echo ""
echo "============================================================"
echo "  Replay done! Map atlas saved."
echo "  Poses:      ${RECORDING_DIR}/universal_realtime_pose.txt"
echo "  Map points: ${RECORDING_DIR}/MapPoints.txt"
echo "  Atlas:      ${RECORDING_DIR}/slam_map.osa"
echo "  SLAM log:   ${RECORDING_DIR}/slam_processor.log"
echo ""
echo "  To livestream against this map:"
echo "    ./launch.sh $RECORDING_DIR"
echo "============================================================"
