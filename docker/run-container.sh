#!/bin/bash

# ORB-SLAM3 Container Run Script — Linux VM (Ubuntu 24.04 ARM64)

set -e

echo "======================================"
echo "Starting ORB-SLAM3 Python Container"
echo "======================================"
echo "Display: $DISPLAY"
echo ""

# Get the absolute path to the project root
PROJECT_ROOT="$(cd "$(dirname "$0")/.." && pwd)"

# Create necessary directories if they don't exist
mkdir -p "$PROJECT_ROOT/workspace"
mkdir -p "$PROJECT_ROOT/config"

# Allow X11 connections from Docker
xhost +local:docker 2>/dev/null || true

DOCKERHUB_IMAGE="esvar2004/orbslam3:latest"

# Pull from Docker Hub if image not found locally
if ! docker image inspect orbslam3:latest > /dev/null 2>&1; then
    echo "orbslam3:latest not found locally. Pulling from Docker Hub..."
    docker pull "$DOCKERHUB_IMAGE"
    docker tag "$DOCKERHUB_IMAGE" orbslam3:latest
fi

echo "Launching container..."
echo "Working directory: /workspace"
echo ""

# Run the container
docker run -d --rm \
    --name orbslam3-python \
    -e DISPLAY=${DISPLAY:-:0} \
    -e LIBGL_ALWAYS_SOFTWARE=1 \
    -e GALLIUM_DRIVER=llvmpipe \
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    -v "$PROJECT_ROOT/workspace:/workspace" \
    -v "$PROJECT_ROOT/config:/root/ORB_SLAM3/camera_calibration" \
    -v "$PROJECT_ROOT/scripts:/scripts" \
    --workdir /workspace \
    orbslam3:latest \
    sleep infinity

echo ""
echo "Container running in background."
