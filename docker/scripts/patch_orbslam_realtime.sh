#!/bin/bash

# Patch ORB-SLAM3 to output all trajectory files and enable real-time pose streaming
# This modifies mono_tum.cc to:
# 1. Save CameraTrajectory.txt (all frames)
# 2. Save KeyFrameTrajectory.txt (keyframes only)
# 3. Save MapPoints.txt (map data)
# 4. Write poses in real-time to a separate file (for pose bridge)

set -e

echo "======================================"
echo "Patching ORB-SLAM3 for Real-Time Poses"
echo "======================================"
echo ""

MONO_TUM="/root/ORB_SLAM3/Examples/Monocular/mono_tum.cc"

# Create backup
if [ ! -f "${MONO_TUM}.original" ]; then
    cp "$MONO_TUM" "${MONO_TUM}.original"
    echo "✓ Created backup at ${MONO_TUM}.original"
else
    echo "✓ Backup already exists"
fi

echo ""
echo "Step 1: Checking current state..."

# Check if already patched
if grep -q "SaveTrajectoryTUM.*CameraTrajectory" "$MONO_TUM" && \
   grep -q "GetAllMapPoints" "$MONO_TUM"; then
    echo "✓ Already patched for full output"
    NEEDS_FULL_PATCH=false
else
    echo "  Needs full trajectory/map export patch"
    NEEDS_FULL_PATCH=true
fi

if grep -q "realtime_pose_file" "$MONO_TUM"; then
    echo "✓ Already patched for real-time output"
    NEEDS_REALTIME_PATCH=false
else
    echo "  Needs real-time pose output patch"
    NEEDS_REALTIME_PATCH=true
fi

# Apply full output patch
if [ "$NEEDS_FULL_PATCH" = true ]; then
    echo ""
    echo "Step 2: Adding full trajectory and map export..."

    # First, ensure System.h has GetAllMapPoints method
    SYSTEM_H="/root/ORB_SLAM3/include/System.h"
    if ! grep -q "std::vector<MapPoint\*> GetAllMapPoints()" "$SYSTEM_H"; then
        sed -i '/std::vector<MapPoint\*> GetTrackedMapPoints();/a\    std::vector<MapPoint*> GetAllMapPoints();' "$SYSTEM_H"
        echo "  ✓ Added GetAllMapPoints() to System.h"
    fi

    # Add implementation to System.cc
    SYSTEM_CC="/root/ORB_SLAM3/src/System.cc"
    if ! grep -q "std::vector<ORB_SLAM3::MapPoint\*> ORB_SLAM3::System::GetAllMapPoints()" "$SYSTEM_CC"; then
        cat >> "$SYSTEM_CC" << 'EOF'

std::vector<ORB_SLAM3::MapPoint*> ORB_SLAM3::System::GetAllMapPoints()
{
    return mpAtlas->GetAllMapPoints();
}
EOF
        echo "  ✓ Added GetAllMapPoints() to System.cc"
    fi

    # Modify mono_tum.cc to save all outputs
    # Find the line with SaveKeyFrameTrajectoryTUM and add after it
    if ! grep -q "SaveTrajectoryTUM.*CameraTrajectory" "$MONO_TUM"; then
        sed -i '/SLAM\.SaveKeyFrameTrajectoryTUM("KeyFrameTrajectory\.txt");/a\
\
    // Save full camera trajectory\
    cout << "Saving camera trajectory to CameraTrajectory.txt ..." << endl;\
    SLAM.SaveTrajectoryTUM("CameraTrajectory.txt");\
\
    // Save all map points\
    cout << "Saving map points to MapPoints.txt ..." << endl;\
    vector<ORB_SLAM3::MapPoint*> allMapPoints = SLAM.GetAllMapPoints();\
    ofstream fMap;\
    fMap.open("MapPoints.txt");\
    fMap << fixed << setprecision(6);\
\
    int savedCount = 0;\
    for(size_t i=0; i<allMapPoints.size(); i++)\
    {\
        ORB_SLAM3::MapPoint* pMP = allMapPoints[i];\
        if(pMP && !pMP->isBad())\
        {\
            Eigen::Vector3f pos = pMP->GetWorldPos();\
            fMap << pos(0) << " " << pos(1) << " " << pos(2) << endl;\
            savedCount++;\
        }\
    }\
    fMap.close();\
    cout << "Map points saved: " << savedCount << " points" << endl;' "$MONO_TUM"

        echo "  ✓ Patched mono_tum.cc for full output"
    fi
fi

# Apply real-time output patch
if [ "$NEEDS_REALTIME_PATCH" = true ]; then
    echo ""
    echo "Step 3: Adding real-time pose output..."

    # Add includes at the top if not present
    if ! grep -q "#include <fstream>" "$MONO_TUM"; then
        sed -i '1i#include <fstream>' "$MONO_TUM"
    fi

    # Add real-time pose file opening before the main loop
    # Insert after the SLAM system is created
    if ! grep -q "realtime_pose_file" "$MONO_TUM"; then
        # Add after SLAM system construction line
        sed -i '/ORB_SLAM3::System SLAM.*MONOCULAR/a\
\
    // Open real-time pose output file\
    std::ofstream realtime_pose_file;\
    realtime_pose_file.open("realtime_pose.txt", std::ios::out | std::ios::trunc);\
    if (!realtime_pose_file.is_open()) {\
        cerr << "Cannot open realtime_pose.txt for writing" << endl;\
    }\
    realtime_pose_file << std::fixed << std::setprecision(6);' "$MONO_TUM"

        echo "  ✓ Added real-time pose file initialization"

        # Now modify the TrackMonocular call to capture pose and write it
        # Change: SLAM.TrackMonocular(im,tframe);
        # To: Sophus::SE3f Tcw = SLAM.TrackMonocular(im,tframe); + write pose
        sed -i 's/SLAM\.TrackMonocular(im,tframe);/Sophus::SE3f Tcw = SLAM.TrackMonocular(im,tframe);\
\
        \/\/ Write pose to real-time file (if tracking succeeded, pose will not be identity)\
        if(realtime_pose_file.is_open()) {\
            Sophus::SE3f Twc = Tcw.inverse();\
            Eigen::Vector3f twc = Twc.translation();\
            Eigen::Quaternionf q = Twc.unit_quaternion();\
            realtime_pose_file << tframe << " "\
                              << twc(0) << " " << twc(1) << " " << twc(2) << " "\
                              << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << std::endl;\
            realtime_pose_file.flush();\
        }/' "$MONO_TUM"

        echo "  ✓ Added real-time pose capture and writing in tracking loop"

        # Close the file before shutdown
        sed -i '/SLAM\.Shutdown();/i\
    // Close real-time pose file\
    if (realtime_pose_file.is_open()) {\
        realtime_pose_file.close();\
    }' "$MONO_TUM"

        echo "  ✓ Added real-time pose file closing"
    fi
fi

echo ""
if [ "${SKIP_REBUILD}" = "1" ]; then
    echo "✓ Patching complete (build skipped, will be done by Dockerfile)"
    echo ""
    echo "======================================"
    echo "✓ Source Code Patched!"
    echo "======================================"
    echo ""
    echo "ORB-SLAM3 will output (after build):"
    echo "  1. CameraTrajectory.txt - All camera poses"
    echo "  2. KeyFrameTrajectory.txt - Keyframe poses"
    echo "  3. MapPoints.txt - 3D map points"
    echo "  4. realtime_pose.txt - Real-time pose stream"
    echo ""
else
    echo "Step 4: Rebuilding ORB-SLAM3..."
    cd /root/ORB_SLAM3/build

    # Clean and rebuild
    rm -f ../Examples/Monocular/mono_tum
    make -j$(nproc) mono_tum > /tmp/patch_orbslam.log 2>&1

    if [ $? -eq 0 ]; then
        echo "✓ Rebuild successful!"
        echo ""
        echo "======================================"
        echo "✓ Patching Complete!"
        echo "======================================"
        echo ""
        echo "ORB-SLAM3 will now output:"
        echo "  1. CameraTrajectory.txt - All camera poses"
        echo "  2. KeyFrameTrajectory.txt - Keyframe poses"
        echo "  3. MapPoints.txt - 3D map points"
        echo "  4. realtime_pose.txt - Real-time pose stream (for bridge)"
        echo ""
    else
        echo "✗ Build failed!"
        echo ""
        echo "Error log:"
        tail -50 /tmp/patch_orbslam.log
        exit 1
    fi
fi
