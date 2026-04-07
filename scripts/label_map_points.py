#!/usr/bin/env python3
"""
Offline Object Labeler — YOLO + SLAM Map Points → 3D Semantic Map

Processes color frames from a recording, runs YOLOv8 for 2D detection,
then projects SLAM 3D map points into each frame to find which points
fall inside detected bounding boxes. Clusters same-label detections
within 0.75m to deduplicate.

Outputs:
  - semantic_map.json  (for slam_to_unity.py SemanticStreamer)
  - room_memory.json   (lightweight dict for NLP navigation)

Usage:
    python3 scripts/label_map_points.py workspace/recordings/session_XXXX
    python3 scripts/label_map_points.py workspace/recordings/session_XXXX --every 30 --confidence 0.85
"""
import os
import sys
import json
import argparse
import math
import numpy as np
from scipy.spatial.transform import Rotation

try:
    import cv2
except ImportError:
    print("ERROR: opencv-python not found. pip install opencv-python-headless")
    sys.exit(1)

try:
    from ultralytics import YOLO
except ImportError:
    print("ERROR: ultralytics not found. pip install ultralytics")
    sys.exit(1)


def load_poses(pose_file):
    """Load SLAM poses (Twc) from universal_realtime_pose.txt.

    Returns dict mapping timestamp → (t_wc, R_wc) where
    t_wc is [3] translation and R_wc is [3,3] rotation matrix.
    """
    poses = {}
    with open(pose_file, 'r') as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith('#'):
                continue
            parts = line.split()
            if len(parts) < 8:
                continue
            ts = float(parts[0])
            tx, ty, tz = float(parts[1]), float(parts[2]), float(parts[3])
            qx, qy, qz, qw = float(parts[4]), float(parts[5]), float(parts[6]), float(parts[7])
            R_wc = Rotation.from_quat([qx, qy, qz, qw]).as_matrix()
            t_wc = np.array([tx, ty, tz])
            poses[ts] = (t_wc, R_wc)
    return poses


def load_map_points(map_file):
    """Load 3D map points from MapPoints.txt. Returns [N, 3] array."""
    points = []
    with open(map_file, 'r') as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith('#'):
                continue
            parts = line.split()
            if len(parts) >= 3:
                points.append([float(parts[0]), float(parts[1]), float(parts[2])])
    return np.array(points)


def load_intrinsics(intrinsics_file):
    """Load camera intrinsics from color_intrinsics.txt."""
    intr = {}
    with open(intrinsics_file, 'r') as f:
        for line in f:
            parts = line.strip().split()
            if len(parts) == 2:
                intr[parts[0]] = float(parts[1])
    return intr['fx'], intr['fy'], intr['cx'], intr['cy'], int(intr['w']), int(intr['h'])


def load_stereo_timestamps(stereo_file):
    """Load frame index → timestamp mapping from stereo.txt."""
    timestamps = []
    with open(stereo_file, 'r') as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith('#'):
                continue
            parts = line.split()
            if len(parts) >= 1:
                timestamps.append(float(parts[0]))
    return timestamps


def find_closest_pose(frame_ts, poses, max_dt=0.05):
    """Find the pose with the closest timestamp within max_dt seconds."""
    best_ts = None
    best_dt = float('inf')
    for ts in poses:
        dt = abs(ts - frame_ts)
        if dt < best_dt:
            best_dt = dt
            best_ts = ts
    if best_dt <= max_dt:
        return poses[best_ts]
    return None


def project_points_to_frame(map_points, t_wc, R_wc, fx, fy, cx, cy, w, h):
    """Project 3D world points into a camera frame.

    Args:
        map_points: [N, 3] world coordinates
        t_wc, R_wc: camera pose (world-to-camera origin)
        fx, fy, cx, cy: intrinsics
        w, h: image dimensions

    Returns:
        pixels: [N, 2] pixel coordinates (u, v)
        depths: [N] depth in camera frame
        mask: [N] bool — True if point is in front of camera and within image
    """
    # Twc → Tcw
    R_cw = R_wc.T
    t_cw = -R_cw @ t_wc

    # Transform to camera frame
    pts_cam = (R_cw @ map_points.T).T + t_cw  # [N, 3]

    depths = pts_cam[:, 2]
    valid_depth = depths > 0.1  # at least 10cm in front

    # Project to pixels
    u = fx * pts_cam[:, 0] / pts_cam[:, 2] + cx
    v = fy * pts_cam[:, 1] / pts_cam[:, 2] + cy

    in_bounds = (u >= 0) & (u < w) & (v >= 0) & (v < h)
    mask = valid_depth & in_bounds

    pixels = np.stack([u, v], axis=1)
    return pixels, depths, mask


def get_3d_position_for_bbox(bbox, pixels, depths, mask, map_points):
    """Find median 3D position of map points inside a bounding box.

    Args:
        bbox: (x1, y1, x2, y2) bounding box in pixels
        pixels: [N, 2] projected pixel coordinates
        depths: [N] depths
        mask: [N] valid projection mask
        map_points: [N, 3] original 3D coordinates

    Returns:
        (x, y, z) median 3D position, or None if no points found
    """
    x1, y1, x2, y2 = bbox

    in_box = (
        mask &
        (pixels[:, 0] >= x1) & (pixels[:, 0] <= x2) &
        (pixels[:, 1] >= y1) & (pixels[:, 1] <= y2)
    )

    if np.sum(in_box) < 3:
        return None

    pts = map_points[in_box]
    return np.median(pts, axis=0)


def cluster_detections(detections, distance_threshold=0.75):
    """Cluster same-label detections within distance_threshold meters.

    Each detection is {"label": str, "position": [x, y, z], "confidence": float}.
    Returns clustered objects with averaged positions and detection counts.
    """
    clusters = []  # {"label", "position", "total_conf", "count"}

    for det in detections:
        label = det['label']
        pos = np.array(det['position'])
        conf = det['confidence']

        merged = False
        for cluster in clusters:
            if cluster['label'] != label:
                continue
            dist = np.linalg.norm(pos - np.array(cluster['position']))
            if dist < distance_threshold:
                # Average position toward new detection
                n = cluster['count']
                cluster['position'] = [
                    (cluster['position'][i] * n + pos[i]) / (n + 1)
                    for i in range(3)
                ]
                cluster['total_conf'] += conf
                cluster['count'] += 1
                merged = True
                break

        if not merged:
            clusters.append({
                'label': label,
                'position': list(pos),
                'total_conf': conf,
                'count': 1
            })

    return clusters


def main():
    parser = argparse.ArgumentParser(
        description='Offline object labeler: YOLO + SLAM map points → 3D semantic map')
    parser.add_argument('recording_dir',
                        help='Path to recording directory (e.g. workspace/recordings/session_XXXX)')
    parser.add_argument('--poses', default=None,
                        help='Path to pose file (default: workspace/universal_realtime_pose.txt)')
    parser.add_argument('--map-points', default=None,
                        help='Path to MapPoints.txt (default: workspace/MapPoints.txt)')
    parser.add_argument('--every', type=int, default=30,
                        help='Process every Nth frame (default: 30)')
    parser.add_argument('--confidence', type=float, default=0.85,
                        help='YOLO confidence threshold (default: 0.85)')
    parser.add_argument('--cluster-dist', type=float, default=0.75,
                        help='Clustering distance in meters (default: 0.75)')
    parser.add_argument('--model', default='yolov8n.pt',
                        help='YOLO model (default: yolov8n.pt)')
    parser.add_argument('--min-detections', type=int, default=5,
                        help='Minimum detection count to keep an object (default: 5)')
    parser.add_argument('--output', default=None,
                        help='Output directory (default: same as recording_dir)')
    args = parser.parse_args()

    recording_dir = os.path.abspath(args.recording_dir)
    script_dir = os.path.dirname(os.path.abspath(__file__))
    project_root = os.path.dirname(script_dir)
    workspace = os.path.join(project_root, 'workspace')

    # Resolve paths
    color_dir = os.path.join(recording_dir, 'color')
    stereo_txt = os.path.join(recording_dir, 'stereo.txt')
    intrinsics_file = os.path.join(recording_dir, 'color_intrinsics.txt')
    pose_file = args.poses or os.path.join(workspace, 'universal_realtime_pose.txt')
    map_file = args.map_points or os.path.join(workspace, 'MapPoints.txt')
    output_dir = args.output or recording_dir

    # Validate inputs
    for path, name in [
        (color_dir, 'color/ directory'),
        (stereo_txt, 'stereo.txt'),
        (intrinsics_file, 'color_intrinsics.txt'),
        (pose_file, 'pose file'),
        (map_file, 'MapPoints.txt'),
    ]:
        if not os.path.exists(path):
            print(f"ERROR: {name} not found: {path}")
            sys.exit(1)

    # Load data
    print("=" * 60)
    print("Offline Object Labeler (YOLO + SLAM Map Points)".center(60))
    print("=" * 60)

    print(f"\n  Recording: {recording_dir}")
    print(f"  Sampling:  every {args.every}th frame")
    print(f"  YOLO conf: {args.confidence}")
    print(f"  Cluster:   {args.cluster_dist}m")

    print("\nLoading data...")
    fx, fy, cx, cy, w, h = load_intrinsics(intrinsics_file)
    print(f"  Intrinsics: fx={fx:.1f} fy={fy:.1f} cx={cx:.1f} cy={cy:.1f} ({w}x{h})")

    poses = load_poses(pose_file)
    print(f"  Poses: {len(poses)}")

    map_points = load_map_points(map_file)
    print(f"  Map points: {len(map_points)}")

    timestamps = load_stereo_timestamps(stereo_txt)
    print(f"  Frames: {len(timestamps)}")

    # List color frames
    color_frames = sorted([f for f in os.listdir(color_dir) if f.endswith('.png')])
    print(f"  Color frames: {len(color_frames)}")

    if len(color_frames) != len(timestamps):
        print(f"  WARNING: color frame count ({len(color_frames)}) != stereo.txt entries ({len(timestamps)})")

    # Load YOLO
    print(f"\nLoading YOLO model ({args.model})...")
    model = YOLO(args.model)

    # Process frames
    candidates = list(range(0, min(len(color_frames), len(timestamps)), args.every))
    print(f"Processing {len(candidates)} frames...\n")

    all_detections = []
    frames_with_detections = 0
    total_detections = 0

    for idx, frame_idx in enumerate(candidates):
        frame_path = os.path.join(color_dir, color_frames[frame_idx])
        frame_ts = timestamps[frame_idx]

        # Find matching pose
        pose = find_closest_pose(frame_ts, poses)
        if pose is None:
            continue

        t_wc, R_wc = pose

        # Read frame
        img = cv2.imread(frame_path)
        if img is None:
            continue

        # Run YOLO
        results = model(img, conf=args.confidence, verbose=False)

        if len(results) == 0 or len(results[0].boxes) == 0:
            continue

        # Project map points into this frame
        pixels, depths, mask = project_points_to_frame(
            map_points, t_wc, R_wc, fx, fy, cx, cy, w, h)

        frame_dets = 0
        for box in results[0].boxes:
            x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()
            conf = float(box.conf[0])
            cls_id = int(box.cls[0])
            label = model.names[cls_id]

            # Get 3D position from map points inside bbox
            pos = get_3d_position_for_bbox(
                (x1, y1, x2, y2), pixels, depths, mask, map_points)

            if pos is None:
                continue

            all_detections.append({
                'label': label,
                'position': [float(pos[0]), float(pos[1]), float(pos[2])],
                'confidence': conf
            })
            frame_dets += 1

        if frame_dets > 0:
            frames_with_detections += 1
            total_detections += frame_dets

        if (idx + 1) % 10 == 0 or idx == len(candidates) - 1:
            print(f"  [{idx + 1}/{len(candidates)}] Detections so far: {total_detections}")

    print(f"\nTotal raw detections: {total_detections} across {frames_with_detections} frames")

    if not all_detections:
        print("No objects detected. Try lowering --confidence or --every.")
        sys.exit(0)

    # Cluster
    print(f"\nClustering (threshold={args.cluster_dist}m)...")
    clusters = cluster_detections(all_detections, args.cluster_dist)

    # Assign unique names (chair_1, chair_2, etc.)
    label_counts = {}
    named_objects = []
    for cluster in clusters:
        label = cluster['label']
        label_counts[label] = label_counts.get(label, 0) + 1
        name = f"{label}_{label_counts[label]}"
        named_objects.append({
            'name': name,
            'label': label,
            'position': cluster['position'],
            'avg_confidence': cluster['total_conf'] / cluster['count'],
            'detection_count': cluster['count']
        })

    # Filter out low-count detections (likely false positives)
    named_objects = [o for o in named_objects if o['detection_count'] >= args.min_detections]

    # Sort by detection count (most confident first)
    named_objects.sort(key=lambda o: o['detection_count'], reverse=True)

    print(f"\nFound {len(named_objects)} unique objects:")
    for obj in named_objects:
        pos = obj['position']
        print(f"  {obj['name']:20s} ({pos[0]:6.2f}, {pos[1]:6.2f}, {pos[2]:6.2f}) "
              f"conf:{obj['avg_confidence']:.2f} seen:{obj['detection_count']}x")

    # Write semantic_map.json (for SemanticStreamer)
    semantic_path = os.path.join(output_dir, 'semantic_map.json')
    semantic_data = {
        'objects': [{
            'label': obj['name'],
            'position': obj['position'],
            'avg_confidence': obj['avg_confidence'],
            'detection_count': obj['detection_count']
        } for obj in named_objects]
    }
    with open(semantic_path, 'w') as f:
        json.dump(semantic_data, f, indent=2)
    print(f"\n  Wrote {semantic_path}")

    # Write room_memory.json (for NLP navigation)
    room_memory_path = os.path.join(output_dir, 'room_memory.json')
    room_memory = {}
    for obj in named_objects:
        pos = obj['position']
        room_memory[obj['name']] = {'x': round(pos[0], 3), 'y': round(pos[1], 3), 'z': round(pos[2], 3)}
    with open(room_memory_path, 'w') as f:
        json.dump(room_memory, f, indent=2)
    print(f"  Wrote {room_memory_path}")

    print(f"\n{'=' * 60}")
    print("  Object labeling complete!")
    print(f"{'=' * 60}")
    print(f"\n  To send to Unity during replay:")
    print(f"    --semantic-map {semantic_path}")
    print()


if __name__ == "__main__":
    main()
