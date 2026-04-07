#!/bin/bash

# Rebuild ORB-SLAM3 Docker Container
# Use this when you've made changes to the Dockerfile

set -e

echo "======================================"
echo "  ORB-SLAM3 Container Rebuild"
echo "======================================"
echo ""

# Get script directory
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
cd "$SCRIPT_DIR"

# Check if required build files exist
echo "Checking required files..."
if [ ! -f "Dockerfile" ]; then
    echo "✗ Error: Dockerfile not found"
    exit 1
fi

if [ ! -d "scripts" ]; then
    echo "✗ Error: scripts/ directory not found in docker/"
    echo ""
    echo "  Creating docker/scripts/ with required files..."
    mkdir -p scripts

    # Copy required build scripts
    if [ -f "../archive/scripts/patch_orbslam_realtime.sh" ]; then
        cp ../archive/scripts/{patch_orbslam_realtime.sh,test-orbslam.sh,disable_viewer.sh} scripts/ 2>/dev/null || true
    fi
    if [ -f "../scripts/process-video.sh" ]; then
        cp ../scripts/process-video.sh scripts/ 2>/dev/null || true
    fi

    if [ ! -d "scripts" ] || [ -z "$(ls -A scripts)" ]; then
        echo "✗ Error: Could not create scripts directory"
        echo "  Please ensure archive/scripts/ exists with required files"
        exit 1
    fi
    echo "✓ Created scripts directory"
fi

# Verify required scripts exist
REQUIRED_SCRIPTS=("patch_orbslam_realtime.sh" "test-orbslam.sh" "disable_viewer.sh" "process-video.sh")
MISSING_SCRIPTS=()

for script in "${REQUIRED_SCRIPTS[@]}"; do
    if [ ! -f "scripts/$script" ]; then
        MISSING_SCRIPTS+=("$script")
    fi
done

if [ ${#MISSING_SCRIPTS[@]} -gt 0 ]; then
    echo "✗ Error: Missing required scripts in docker/scripts/:"
    for script in "${MISSING_SCRIPTS[@]}"; do
        echo "  - $script"
    done
    exit 1
fi

echo "✓ Build files found"
echo ""

# Stop and remove existing container if running
echo "Step 1/4: Stopping existing containers..."
docker stop orbslam3 2>/dev/null && echo "  ✓ Stopped running container" || echo "  • No running container"
docker rm orbslam3 2>/dev/null && echo "  ✓ Removed container" || echo "  • No container to remove"
echo ""

# Optional: Remove old image to force clean build
read -p "Remove old image for clean rebuild? (y/N): " -n 1 -r
echo ""
if [[ $REPLY =~ ^[Yy]$ ]]; then
    echo "Step 2/4: Removing old image..."
    docker rmi orbslam3:latest 2>/dev/null && echo "  ✓ Old image removed" || echo "  • No old image found"
else
    echo "Step 2/4: Keeping old image (incremental build)"
fi
echo ""

# Check disk space
echo "Step 3/4: Checking disk space..."
FREE_SPACE=$(df -h . | awk 'NR==2 {print $4}')
echo "  Available space: $FREE_SPACE"
echo "  Required: ~5GB for build"
echo ""

# Build new image
echo "Step 4/4: Building Docker image..."
echo ""
echo "This will take 15-30 minutes on first build."
echo "Subsequent builds are faster (5-10 minutes)."
echo ""
echo "Build started at: $(date '+%H:%M:%S')"
echo "----------------------------------------"
echo ""

BUILD_START=$(date +%s)

docker build --platform linux/arm64 -t orbslam3:latest . 2>&1 | while IFS= read -r line; do
    # Show important build steps
    if echo "$line" | grep -qE "Step [0-9]+/[0-9]+|Successfully built|Successfully tagged"; then
        echo "$line"
    fi
done

BUILD_END=$(date +%s)
BUILD_TIME=$((BUILD_END - BUILD_START))
BUILD_MINUTES=$((BUILD_TIME / 60))
BUILD_SECONDS=$((BUILD_TIME % 60))

echo ""
echo "----------------------------------------"
echo "Build completed at: $(date '+%H:%M:%S')"
echo "Total time: ${BUILD_MINUTES}m ${BUILD_SECONDS}s"
echo ""

# Verify image
echo "Verifying image..."
if docker images | grep -q "orbslam3.*latest"; then
    IMAGE_SIZE=$(docker images orbslam3:latest --format "{{.Size}}")
    echo "✓ Image created successfully"
    echo "  Image size: $IMAGE_SIZE"
else
    echo "✗ Error: Image not found after build"
    exit 1
fi

echo ""
echo "======================================"
echo "  ✓ Rebuild Complete!"
echo "======================================"
echo ""
echo "Next steps:"
echo ""
echo "1. Test the container:"
echo "   cd docker && ./run-container.sh"
echo ""
echo "2. Run real-time SLAM workflow:"
echo "   # Terminal 1: Stream webcam"
echo "   python3 scripts/webcam_streamer.py"
echo ""
echo "   # Terminal 2: Process with SLAM"
echo "   cd docker && ./run-container.sh"
echo "   python3 /workspace/scripts/slam_processor.py"
echo ""
echo "   # Terminal 3: Send to Unity"
echo "   python3 scripts/slam_to_unity.py"
echo ""
