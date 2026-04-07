#!/usr/bin/env bash
# launch_replay_mono.sh — Replay a recorded session through ORB-SLAM3 in MONOCULAR mode.
# Experimental comparison against stereo. Does NOT touch stereo outputs.
# Outputs go to <session_dir>/mono/ subdirectory.
#
# Usage:
#   ./launch_replay_mono.sh workspace/recordings/session_XXXX
#   ./launch_replay_mono.sh workspace/recordings/session_XXXX --speed 0.5

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
PROJECT_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
cd "$PROJECT_ROOT"

if [[ $# -lt 1 ]]; then
    echo "Usage: ./launch_replay_mono.sh <recording_dir> [--speed X]"
    echo ""
    echo "Outputs: <recording_dir>/mono/{universal_realtime_pose.txt,MapPoints.txt,slam_processor.log}"
    exit 1
fi

RECORDING_DIR="$1"
shift

SPEED=1.0
while [[ $# -gt 0 ]]; do
    case "$1" in
        --speed) SPEED="$2"; shift 2 ;;
        *)       echo "Unknown arg: $1"; exit 1 ;;
    esac
done

if [[ ! -d "$RECORDING_DIR" ]]; then
    echo "ERROR: Recording directory not found: $RECORDING_DIR"
    exit 1
fi
if [[ ! -f "$RECORDING_DIR/stereo.txt" ]]; then
    echo "ERROR: stereo.txt not found in $RECORDING_DIR"
    exit 1
fi

# Resolve Docker-side paths
ABS_RECORDING="$(cd "$RECORDING_DIR" && pwd)"
DOCKER_RECORDING="/workspace/${ABS_RECORDING#$PROJECT_ROOT/workspace/}"

MONO_OUT_HOST="${RECORDING_DIR}/mono"
MONO_OUT_DOCKER="${DOCKER_RECORDING}/mono"

REPLAY_PID=""

cleanup() {
    echo ""
    echo "Shutting down mono replay..."
    if [[ -n "$REPLAY_PID" ]] && kill -0 "$REPLAY_PID" 2>/dev/null; then
        kill "$REPLAY_PID" 2>/dev/null || true
        wait "$REPLAY_PID" 2>/dev/null || true
    fi
    echo "All components stopped."
    exit 0
}
trap cleanup INT TERM EXIT

echo "============================================================"
echo "         SLAM Mono Replay (Experimental Comparison)"
echo "============================================================"
echo ""
echo "  Recording: $RECORDING_DIR"
echo "  Speed:     ${SPEED}x"
echo "  Output:    $MONO_OUT_HOST"
echo ""

# Check Docker
if ! docker ps --format '{{.Names}}' | grep -q '^orbslam3-python$'; then
    echo "ERROR: Docker container 'orbslam3-python' is not running."
    echo "  cd docker && ./run-container.sh"
    exit 1
fi
echo "[1/4] Docker container 'orbslam3-python' is running."

# Kill any existing SLAM processor
if docker exec orbslam3-python pgrep -f slam_processor > /dev/null 2>&1; then
    echo "[2/4] Killing existing SLAM processor..."
    docker exec orbslam3-python bash -c "kill -9 \$(pgrep -f slam_processor) 2>/dev/null || true" 2>/dev/null || true
    sleep 3
else
    echo "[2/4] No existing SLAM processor."
fi

pkill -9 -f realsense_replay 2>/dev/null || true
sleep 1

# Clean live_stream + create mono output dir
echo "[3/4] Cleaning live_stream and preparing output dir..."
rm -rf workspace/live_stream
mkdir -p workspace/live_stream/left workspace/live_stream/right
mkdir -p "${MONO_OUT_HOST}"
echo "  Ready."

# Start monocular SLAM processor in Docker
echo "  Starting monocular SLAM processor in Docker..."
docker exec -d orbslam3-python bash -c \
    "python3 -u /scripts/slam_processor_mono.py \
        --pose-output ${MONO_OUT_DOCKER}/universal_realtime_pose.txt \
        --map-output  ${MONO_OUT_DOCKER}/MapPoints.txt \
        > /workspace/slam_processor_mono.log 2>&1"

# Wait for ready
echo "  Waiting for SLAM vocabulary to load..."
TIMEOUT=120
ELAPSED=0
while [ $ELAPSED -lt $TIMEOUT ]; do
    if docker exec orbslam3-python test -f /workspace/slam_processor_mono.log 2>/dev/null; then
        if docker exec orbslam3-python grep -q "SLAM processor ready" /workspace/slam_processor_mono.log 2>/dev/null; then
            break
        fi
        if docker exec orbslam3-python grep -q "Error\|FATAL\|Traceback" /workspace/slam_processor_mono.log 2>/dev/null; then
            echo "  ERROR: Mono SLAM processor failed. Logs:"
            docker exec orbslam3-python cat /workspace/slam_processor_mono.log 2>/dev/null || true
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
    echo "  TIMEOUT: Mono SLAM processor did not start within ${TIMEOUT}s."
    docker exec orbslam3-python tail -20 /workspace/slam_processor_mono.log 2>/dev/null || true
    exit 1
fi
echo "  Mono SLAM processor ready."

echo ""
echo "============================================================"
echo "  Starting mono replay in 3 seconds..."
echo "============================================================"
echo ""
sleep 3

echo "[4/4] Replaying recording..."
python3 scripts/realsense_replay.py "$RECORDING_DIR" --speed "$SPEED" &
REPLAY_PID=$!
wait "$REPLAY_PID" 2>/dev/null || true

echo ""
echo "Replay finished. Waiting 15s for SLAM to finalize..."
sleep 15

# Gracefully stop SLAM
docker exec orbslam3-python bash -c "pkill -TERM -f slam_processor_mono || true" 2>/dev/null || true
sleep 5

# Copy log
docker exec orbslam3-python cat /workspace/slam_processor_mono.log > "${MONO_OUT_HOST}/slam_processor.log" 2>/dev/null || true

# Report
echo ""
echo "============================================================"
echo "  Mono replay done!"
echo "  Poses:      ${MONO_OUT_HOST}/universal_realtime_pose.txt"
echo "  Map points: ${MONO_OUT_HOST}/MapPoints.txt"
echo "  SLAM log:   ${MONO_OUT_HOST}/slam_processor.log"
echo "============================================================"
