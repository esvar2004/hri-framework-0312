#!/bin/bash

# Process video with ORB-SLAM3
# Run this INSIDE the Docker container

set -e

if [ $# -lt 1 ]; then
    echo "Usage: $0 <video_file> [output_name] [calibration_file]"
    echo ""
    echo "Example:"
    echo "  $0 /workspace/my_video.mp4"
    echo "  $0 /workspace/my_video.mp4 my_trajectory"
    echo "  $0 /workspace/phone_video.mp4 phone_traj /root/ORB_SLAM3/phone_calibration.yaml"
    exit 1
fi

VIDEO_PATH=$1
OUTPUT_NAME=${2:-"trajectory"}
CALIB_FILE=${3:-"/root/ORB_SLAM3/camera_calibration/camera_calibration.yaml"}

echo "======================================"
echo "ORB-SLAM3 Video Processing"
echo "======================================"
echo ""
echo "Video: $VIDEO_PATH"
echo ""

# Check if video exists
if [ ! -f "$VIDEO_PATH" ]; then
    echo "Error: Video file not found: $VIDEO_PATH"
    exit 1
fi

# Get video filename without extension
VIDEO_NAME=$(basename "$VIDEO_PATH" | sed 's/\.[^.]*$//')
WORK_DIR="/workspace/${VIDEO_NAME}_orbslam"

echo "Step 1/4: Extracting frames from video..."
rm -rf "$WORK_DIR"
mkdir -p "$WORK_DIR/rgb"

ffmpeg -i "$VIDEO_PATH" -qscale:v 2 "$WORK_DIR/rgb/%06d.jpg" \
    -hide_banner -loglevel error

FRAME_COUNT=$(ls "$WORK_DIR/rgb" | wc -l)
echo "✓ Extracted $FRAME_COUNT frames"
echo ""

echo "Step 2/4: Creating timestamp file..."
cd "$WORK_DIR"
ls rgb | awk '{printf "%.6f rgb/%s\n", (NR-1)/30.0, $1}' > rgb.txt
echo "✓ Created rgb.txt with timestamps"
echo ""

echo "Step 3/4: Running ORB-SLAM3..."
echo "Using calibration: $CALIB_FILE"
echo "This will take 3-5 minutes (vocabulary loading + processing)"
echo ""

cd /root/ORB_SLAM3
rm -f *.txt

# Viewer is disabled at compile time, no display needed
./Examples/Monocular/mono_tum \
    Vocabulary/ORBvoc.txt \
    "$CALIB_FILE" \
    "$WORK_DIR"

echo ""
echo "Step 4/4: Saving results..."

# Copy trajectory files to workspace
if [ -f "KeyFrameTrajectory.txt" ]; then
    cp KeyFrameTrajectory.txt "/workspace/${OUTPUT_NAME}_KeyFrameTrajectory.txt"
    echo "✓ Saved: /workspace/${OUTPUT_NAME}_KeyFrameTrajectory.txt"
    echo "  Lines: $(wc -l < KeyFrameTrajectory.txt)"
fi

if [ -f "CameraTrajectory.txt" ]; then
    cp CameraTrajectory.txt "/workspace/${OUTPUT_NAME}_CameraTrajectory.txt"
    echo "✓ Saved: /workspace/${OUTPUT_NAME}_CameraTrajectory.txt"
    echo "  Lines: $(wc -l < CameraTrajectory.txt)"
fi

if [ -f "FrameTrajectory_TUM_Format.txt" ]; then
    cp FrameTrajectory_TUM_Format.txt "/workspace/${OUTPUT_NAME}_FrameTrajectory.txt"
    echo "✓ Saved: /workspace/${OUTPUT_NAME}_FrameTrajectory.txt"
fi

if [ -f "MapPoints.txt" ]; then
    cp MapPoints.txt "/workspace/${OUTPUT_NAME}_MapPoints.txt"
    echo "✓ Saved: /workspace/${OUTPUT_NAME}_MapPoints.txt"
    echo "  Points: $(wc -l < MapPoints.txt)"
fi

if [ -f "realtime_pose.txt" ]; then
    cp realtime_pose.txt "/workspace/${OUTPUT_NAME}_realtime_pose.txt"
    echo "✓ Saved: /workspace/${OUTPUT_NAME}_realtime_pose.txt"
    echo "  Lines: $(wc -l < realtime_pose.txt)"
fi

echo ""
echo "======================================"
echo "✓ Processing Complete!"
echo "======================================"
echo ""
echo "Output files are in: /workspace/"
echo ""
echo "To clean up intermediate files:"
echo "  rm -rf $WORK_DIR"
echo ""
