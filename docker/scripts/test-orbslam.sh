#!/bin/bash

# Simple test script for ORB-SLAM3 inside Docker container
# This script helps test SLAM with videos in /workspace

set -e

echo "======================================"
echo "ORB-SLAM3 Test Script"
echo "======================================"
echo ""

# Check if we're in the container
if [ ! -d "/root/ORB_SLAM3" ]; then
    echo "Error: This script should be run inside the Docker container"
    exit 1
fi

cd /root/ORB_SLAM3

# List available videos
echo "Available videos in /workspace:"
echo ""
ls -lh /workspace/*.mp4 2>/dev/null || echo "  (no videos found)"
echo ""

# List available calibration files
echo "Available calibration files:"
echo ""
ls -lh /root/ORB_SLAM3/camera_calibration/*.yaml 2>/dev/null || echo "  (no calibration files found)"
echo ""

# Check for default calibration
DEFAULT_CALIB="/root/ORB_SLAM3/camera_calibration/camera_calibration.yaml"
if [ ! -f "$DEFAULT_CALIB" ]; then
    echo "Warning: Default calibration file not found!"
    echo "Expected: $DEFAULT_CALIB"
    echo ""
    echo "Please copy your calibration file from the host:"
    echo "  (on Mac) cp config/camera_calibration.yaml workspace/"
    echo "  (in container) cp /workspace/camera_calibration.yaml /root/ORB_SLAM3/camera_calibration/"
    echo ""
fi

# Prompt for video
read -p "Enter video filename (or full path): " VIDEO_INPUT

# Handle relative paths
if [[ "$VIDEO_INPUT" != /* ]]; then
    # Not an absolute path, assume it's in /workspace
    VIDEO_PATH="/workspace/$VIDEO_INPUT"
else
    VIDEO_PATH="$VIDEO_INPUT"
fi

# Check if video exists
if [ ! -f "$VIDEO_PATH" ]; then
    echo "Error: Video not found: $VIDEO_PATH"
    exit 1
fi

# Prompt for calibration
read -p "Calibration file (press Enter for default): " CALIB_INPUT

if [ -z "$CALIB_INPUT" ]; then
    CALIB_PATH="$DEFAULT_CALIB"
elif [[ "$CALIB_INPUT" != /* ]]; then
    CALIB_PATH="/root/ORB_SLAM3/camera_calibration/$CALIB_INPUT"
else
    CALIB_PATH="$CALIB_INPUT"
fi

# Check if calibration exists
if [ ! -f "$CALIB_PATH" ]; then
    echo "Error: Calibration file not found: $CALIB_PATH"
    exit 1
fi

echo ""
echo "======================================"
echo "Running ORB-SLAM3"
echo "======================================"
echo "Video: $VIDEO_PATH"
echo "Calibration: $CALIB_PATH"
echo ""
echo "Note: Viewer is disabled, no window will open"
echo "      Trajectory files will be saved to /workspace/"
echo ""

# Run process-video.sh script
if [ -f "/scripts/process-video.sh" ]; then
    /scripts/process-video.sh "$VIDEO_PATH" "trajectory" "$CALIB_PATH"
else
    echo "Running SLAM directly..."
    cd /root/ORB_SLAM3
    ./Examples/Monocular/mono_tum \
        Vocabulary/ORBvoc.txt \
        "$CALIB_PATH" \
        "$VIDEO_PATH"
fi

echo ""
echo "======================================"
echo "✓ Test Complete"
echo "======================================"
echo ""
echo "Output files in /workspace/:"
ls -lh /workspace/*.txt 2>/dev/null || echo "(no output files found)"
echo ""
