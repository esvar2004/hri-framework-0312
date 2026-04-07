#!/bin/bash
# Patch mono_inertial_euroc.cc to:
#  1. Disable Pangolin viewer (headless Docker)
#  2. Write poses in real-time to realtime_pose.txt
#  3. Save CameraTrajectory.txt and MapPoints.txt at end
# Mirrors the pattern used by patch_orbslam_realtime.sh for mono_tum.

set -e

echo "============================================"
echo "Patching mono_inertial_euroc for real-time"
echo "============================================"

MI_CC="/root/ORB_SLAM3/Examples/Monocular-Inertial/mono_inertial_euroc.cc"

if [ ! -f "$MI_CC" ]; then
    echo "ERROR: $MI_CC not found"
    exit 1
fi

# Backup
if [ ! -f "${MI_CC}.original" ]; then
    cp "$MI_CC" "${MI_CC}.original"
    echo "✓ Backup created"
fi

# ── 1. Disable viewer ─────────────────────────────────────────────────────────
if grep -q "IMU_MONOCULAR, false" "$MI_CC"; then
    echo "✓ Viewer already disabled"
elif grep -q "IMU_MONOCULAR" "$MI_CC"; then
    sed -i 's/System::IMU_MONOCULAR,\s*true)/System::IMU_MONOCULAR, false)/g' "$MI_CC"
    echo "✓ Viewer disabled"
else
    echo "ERROR: Could not find IMU_MONOCULAR in source — check path"
    exit 1
fi

# ── 2. Add #include <fstream> if missing ──────────────────────────────────────
if ! grep -q "#include <fstream>" "$MI_CC"; then
    sed -i '1i#include <fstream>' "$MI_CC"
    echo "✓ Added #include <fstream>"
fi

# ── 3. Open realtime_pose.txt after SLAM system is created ────────────────────
if ! grep -q "realtime_pose_file" "$MI_CC"; then
    sed -i '/ORB_SLAM3::System SLAM.*IMU_MONOCULAR/a\
\
    // Open real-time pose output file\
    std::ofstream realtime_pose_file;\
    realtime_pose_file.open("realtime_pose.txt", std::ios::out | std::ios::trunc);\
    realtime_pose_file << std::fixed << std::setprecision(6);' "$MI_CC"
    echo "✓ Added realtime_pose_file init"

    # ── 4. Capture pose from TrackMonocular and write to file ─────────────────
    # mono_inertial_euroc already captures: Sophus::SE3f Tcw = SLAM.TrackMonocular(...)
    # We add pose writing immediately after. Match the vImuMeas argument to target MI call.
    sed -i '/Sophus::SE3f Tcw = SLAM\.TrackMonocular(im,tframe,vImuMeas);/a\
\
        if(realtime_pose_file.is_open()) {\
            Sophus::SE3f Twc = Tcw.inverse();\
            Eigen::Vector3f twc = Twc.translation();\
            Eigen::Quaternionf q  = Twc.unit_quaternion();\
            realtime_pose_file << tframe << " "\
                << twc(0) << " " << twc(1) << " " << twc(2) << " "\
                << q.x()  << " " << q.y()  << " " << q.z()  << " " << q.w() << std::endl;\
            realtime_pose_file.flush();\
        }' "$MI_CC"
    echo "✓ Added real-time pose writing"

    # ── 5. Close file before shutdown ─────────────────────────────────────────
    sed -i '/SLAM\.Shutdown();/i\
    if(realtime_pose_file.is_open()) realtime_pose_file.close();' "$MI_CC"
    echo "✓ Added file close"
else
    echo "✓ Real-time pose output already patched"
fi

# ── 6. Add CameraTrajectory.txt + MapPoints.txt output at end ─────────────────
if ! grep -q "SaveTrajectoryTUM.*CameraTrajectory" "$MI_CC"; then
    # Ensure GetAllMapPoints is available (already added by patch_orbslam_realtime.sh,
    # but add defensively in case this runs standalone)
    SYSTEM_H="/root/ORB_SLAM3/include/System.h"
    SYSTEM_CC="/root/ORB_SLAM3/src/System.cc"
    if ! grep -q "GetAllMapPoints" "$SYSTEM_H"; then
        sed -i '/std::vector<MapPoint\*> GetTrackedMapPoints();/a\    std::vector<MapPoint*> GetAllMapPoints();' "$SYSTEM_H"
        cat >> "$SYSTEM_CC" << 'EOF'

std::vector<ORB_SLAM3::MapPoint*> ORB_SLAM3::System::GetAllMapPoints()
{
    return mpAtlas->GetAllMapPoints();
}
EOF
        echo "✓ Added GetAllMapPoints() to System"
    fi

    sed -i '/SLAM\.SaveKeyFrameTrajectoryTUM.*KeyFrameTrajectory/a\
\
    // Save full camera trajectory (TUM format for pose bridge compatibility)\
    SLAM.SaveTrajectoryTUM("CameraTrajectory.txt");\
\
    // Save all map points\
    std::vector<ORB_SLAM3::MapPoint*> allMP = SLAM.GetAllMapPoints();\
    std::ofstream fMap("MapPoints.txt");\
    fMap << std::fixed << std::setprecision(6);\
    int mpCount = 0;\
    for(auto* pMP : allMP) {\
        if(pMP \&\& !pMP->isBad()) {\
            Eigen::Vector3f p = pMP->GetWorldPos();\
            fMap << p(0) << " " << p(1) << " " << p(2) << "\\n";\
            mpCount++;\
        }\
    }\
    fMap.close();\
    std::cout << "Saved " << mpCount << " map points." << std::endl;' "$MI_CC"
    echo "✓ Added CameraTrajectory.txt + MapPoints.txt output"
else
    echo "✓ Trajectory output already patched"
fi

echo ""
if [ "${SKIP_REBUILD}" = "1" ]; then
    echo "✓ Patch complete (rebuild deferred to Dockerfile)"
else
    echo "Rebuilding mono_inertial_euroc..."
    cd /root/ORB_SLAM3/build
    rm -f ../Examples/Monocular-Inertial/mono_inertial_euroc
    make -j$(nproc) > /tmp/patch_mi.log 2>&1
    if [ $? -eq 0 ]; then
        echo "✓ Build successful"
    else
        echo "✗ Build failed — see /tmp/patch_mi.log"
        tail -30 /tmp/patch_mi.log
        exit 1
    fi
fi

echo "============================================"
echo "✓ mono_inertial_euroc patched!"
echo "  Outputs: realtime_pose.txt (live)"
echo "           CameraTrajectory.txt (end)"
echo "           MapPoints.txt (end)"
echo "============================================"
