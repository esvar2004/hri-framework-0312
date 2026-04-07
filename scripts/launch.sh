#!/usr/bin/env bash
# launch.sh — Live SLAM with map priming from a previous recording.
# Primes SLAM by fast-replaying recorded frames (builds BoW + map in memory),
# then seamlessly switches to live RealSense frames.
# Docker container must already be running.
#
# Usage: ./launch.sh <session_dir> [--scale X]
# Example: ./launch.sh workspace/recordings/session_20260326_194431

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
PROJECT_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
cd "$PROJECT_ROOT"

# ---------- Parse args ----------
if [[ $# -lt 1 ]]; then
    echo "Usage: ./launch.sh <session_dir> [--scale X]"
    echo ""
    echo "Example:"
    echo "  ./launch.sh workspace/recordings/session_20260326_194431"
    echo ""
    echo "The session directory must contain stereo.txt + left/ + right/ (from a recording)."
    exit 1
fi

SESSION_DIR="$1"
shift

SCALE=1.0
UNITY_IP="192.168.64.1"
PRIME_SKIP=17

while [[ $# -gt 0 ]]; do
    case "$1" in
        --scale)      SCALE="$2"; shift 2 ;;
        --unity-ip)   UNITY_IP="$2"; shift 2 ;;
        --prime-skip) PRIME_SKIP="$2"; shift 2 ;;
        *)            echo "Unknown arg: $1"; exit 1 ;;
    esac
done

# Validate session dir
if [[ ! -d "$SESSION_DIR" ]]; then
    echo "ERROR: Session directory not found: $SESSION_DIR"
    exit 1
fi

if [[ ! -f "$SESSION_DIR/stereo.txt" ]]; then
    echo "ERROR: No stereo.txt found in $SESSION_DIR"
    echo "Run a recording first (realsense_recorder.py) or use launch_replay.sh."
    exit 1
fi

# Resolve Docker-side path
ABS_SESSION="$(cd "$SESSION_DIR" && pwd)"
DOCKER_SESSION="/workspace/${ABS_SESSION#$PROJECT_ROOT/workspace/}"

# ---------- PID tracking for cleanup ----------
BRIDGE_PID=""
STREAMER_PID=""

cleanup() {
    echo ""
    echo "Shutting down..."

    # Stop RealSense streamer
    if [[ -n "$STREAMER_PID" ]] && kill -0 "$STREAMER_PID" 2>/dev/null; then
        kill "$STREAMER_PID" 2>/dev/null || true
        wait "$STREAMER_PID" 2>/dev/null || true
        echo "  RealSense streamer stopped"
    fi

    # Stop slam_to_unity bridge
    if [[ -n "$BRIDGE_PID" ]] && kill -0 "$BRIDGE_PID" 2>/dev/null; then
        kill "$BRIDGE_PID" 2>/dev/null || true
        wait "$BRIDGE_PID" 2>/dev/null || true
        echo "  SLAM-to-Unity bridge stopped"
    fi

    # Stop SLAM processor in Docker
    docker exec orbslam3-python bash -c "pkill -f slam_processor_realsense || true" 2>/dev/null || true
    echo "  SLAM processor stopped (in Docker)"

    # Clean live_stream so SLAM detects session ended
    rm -rf workspace/live_stream/

    echo "All components stopped."
    exit 0
}

trap cleanup INT TERM EXIT

# ---------- Step 1: Check Docker ----------
echo "============================================================"
echo "         SLAM Live Session (Map Priming)"
echo "============================================================"
echo ""
echo "  Session:  $SESSION_DIR"
echo "  Priming:  Fast-replay recorded frames to build map"
echo "  Scale:    ${SCALE}x"
echo ""

if ! docker ps --format '{{.Names}}' | grep -q '^orbslam3-python$'; then
    echo "ERROR: Docker container 'orbslam3-python' is not running."
    echo ""
    echo "Start it first with:"
    echo "  cd docker && ./run-container.sh"
    exit 1
fi
echo "[1/4] Docker container 'orbslam3-python' is running."

# ---------- Step 2: Kill existing SLAM + clean old data ----------
if docker exec orbslam3-python pgrep -f slam_processor_realsense > /dev/null 2>&1; then
    echo "[2/4] Killing existing SLAM processor..."
    docker exec orbslam3-python bash -c "kill -9 \$(pgrep -f slam_processor_realsense) 2>/dev/null || true" 2>/dev/null || true
    sleep 3
    if docker exec orbslam3-python pgrep -f slam_processor_realsense > /dev/null 2>&1; then
        echo "  WARNING: SLAM processor still running, force killing..."
        docker exec orbslam3-python bash -c "kill -9 \$(pgrep -f slam_processor_realsense) 2>/dev/null || true" 2>/dev/null || true
        sleep 2
    fi
else
    echo "[2/4] No existing SLAM processor."
fi

# Also kill any lingering host-side processes from previous runs
pkill -9 -f slam_to_unity 2>/dev/null || true
pkill -9 -f realsense_streamer 2>/dev/null || true
sleep 1

rm -rf workspace/live_stream/
mkdir -p workspace/live_stream/left workspace/live_stream/right workspace/live_stream/rgb

echo "  Cleaned workspace/live_stream/"

# ---------- Step 3: Start SLAM with map priming ----------
echo "[3/4] Starting SLAM processor in Docker (priming from recording)..."
docker exec -d orbslam3-python bash -c \
    "python3 -u /scripts/slam_processor_realsense.py \
        --prime ${DOCKER_SESSION} \
        --prime-skip ${PRIME_SKIP} \
        --pose-output ${DOCKER_SESSION}/live_pose.txt \
        --map-output ${DOCKER_SESSION}/MapPoints.txt \
        > /workspace/slam_processor.log 2>&1"

# Wait for SLAM to finish priming and be ready for live frames
echo "  Waiting for vocabulary load + map priming..."
TIMEOUT=180
ELAPSED=0
while [ $ELAPSED -lt $TIMEOUT ]; do
    if docker exec orbslam3-python test -f /workspace/slam_processor.log 2>/dev/null; then
        if docker exec orbslam3-python grep -q "SLAM processor ready" /workspace/slam_processor.log 2>/dev/null; then
            break
        fi
        if docker exec orbslam3-python grep -q "ERROR\|FATAL\|Traceback" /workspace/slam_processor.log 2>/dev/null; then
            echo "  ERROR: SLAM processor failed to start. Logs:"
            docker exec orbslam3-python cat /workspace/slam_processor.log 2>/dev/null || true
            exit 1
        fi
        # Show priming progress
        LAST_PROGRESS=$(docker exec orbslam3-python grep -o '\[.*\]' /workspace/slam_processor.log 2>/dev/null | tail -1 || true)
        if [ -n "$LAST_PROGRESS" ] && [ $((ELAPSED % 5)) -eq 0 ]; then
            echo "  Priming... $LAST_PROGRESS"
        fi
    fi
    sleep 1
    ELAPSED=$((ELAPSED + 1))
done

if [ $ELAPSED -ge $TIMEOUT ]; then
    echo "  TIMEOUT: SLAM processor did not start within ${TIMEOUT}s."
    echo "  Log output:"
    docker exec orbslam3-python tail -20 /workspace/slam_processor.log 2>/dev/null || true
    exit 1
fi
echo "  SLAM primed and ready for live frames."

# ---------- Step 4: Start slam_to_unity bridge ----------
echo "[4/4] Starting SLAM-to-Unity bridge..."
BRIDGE_ARGS="--scale $SCALE --ip $UNITY_IP --slam-file ${SESSION_DIR}/live_pose.txt --map-file ${SESSION_DIR}/MapPoints.txt"
if [[ -f "${SESSION_DIR}/semantic_map.json" ]]; then
    BRIDGE_ARGS="$BRIDGE_ARGS --semantic-map ${SESSION_DIR}/semantic_map.json"
    echo "  Loading semantic map from session."
fi
python3 scripts/slam_to_unity.py $BRIDGE_ARGS &
BRIDGE_PID=$!
sleep 1

if ! kill -0 "$BRIDGE_PID" 2>/dev/null; then
    echo "  ERROR: slam_to_unity.py failed to start."
    exit 1
fi
echo "  Bridge running (PID $BRIDGE_PID)."

# ---------- Ready — start camera ----------
echo ""
echo "============================================================"
echo "  Map primed! Switch to Unity now."
echo "  SLAM will seamlessly track from the live camera."
echo "============================================================"
echo ""

for i in 5 4 3 2 1; do
    echo "  Starting RealSense streamer in ${i}..."
    sleep 1
done

echo ""
echo "  RealSense streamer starting — Ctrl+C to stop everything."
echo ""

# Start RealSense streamer (--no-display: no cv2 popup)
python3 scripts/realsense_streamer.py --no-display &
STREAMER_PID=$!

# Wait for the streamer to finish (Ctrl+C triggers cleanup via trap)
wait "$STREAMER_PID" 2>/dev/null || true
