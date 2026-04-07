#!/usr/bin/env python3
"""
Export a D435i stereo recording + SLAM poses to Nerfstudio format for 3DGS training.

Produces:
  <output_dir>/
    images/          ← sampled left frames
    transforms.json  ← camera intrinsics + per-frame poses in NeRF convention
  <output_dir>.zip   ← ready to upload to Google Colab

Usage:
  python3 scripts/export_for_3dgs.py workspace/recordings/session_XXXX
  python3 scripts/export_for_3dgs.py workspace/recordings/session_XXXX --every 5 --out workspace/3dgs_export
"""
import argparse
import json
import math
import os
import shutil
import sys
import zipfile
from pathlib import Path

import cv2
import numpy as np


# D435i IR left camera intrinsics (matches config/d435i_stereo_inertial.yaml)
# Used as fallback when no color_intrinsics.txt is present.
IR_INTRINSICS = {
    'fx': 385.003998,
    'fy': 385.003998,
    'cx': 325.346130,
    'cy': 238.490540,
    'w':  640,
    'h':  480,
}


def load_stereo_txt(path):
    """Returns list of (timestamp, left_rel_path)."""
    entries = []
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith('#'):
                continue
            parts = line.split()
            if len(parts) >= 2:
                entries.append((float(parts[0]), parts[1]))
    return entries


def load_poses(path):
    """Load TUM poses. Returns dict: timestamp -> 4x4 Twc (OpenCV convention)."""
    poses = {}
    with open(path) as f:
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

            if tx == 0.0 and ty == 0.0 and tz == 0.0:
                continue

            R = quat_to_rot(qx, qy, qz, qw)
            Twc = np.eye(4)
            Twc[:3, :3] = R
            Twc[:3, 3] = [tx, ty, tz]
            poses[ts] = Twc
    return poses


def quat_to_rot(qx, qy, qz, qw):
    return np.array([
        [1 - 2*(qy*qy + qz*qz), 2*(qx*qy - qz*qw),     2*(qx*qz + qy*qw)],
        [2*(qx*qy + qz*qw),     1 - 2*(qx*qx + qz*qz), 2*(qy*qz - qx*qw)],
        [2*(qx*qz - qy*qw),     2*(qy*qz + qx*qw),     1 - 2*(qx*qx + qy*qy)]
    ])


def find_closest_pose(ts, poses, max_dt=0.05):
    best_ts, best_dt = None, float('inf')
    for t in poses:
        dt = abs(t - ts)
        if dt < best_dt:
            best_dt, best_ts = dt, t
    if best_dt > max_dt:
        return None
    return poses[best_ts]


def load_color_intrinsics(path):
    """Load color_intrinsics.txt written by realsense_recorder. Returns dict or None."""
    if not Path(path).exists():
        return None
    data = {}
    with open(path) as f:
        for line in f:
            parts = line.strip().split()
            if len(parts) == 2:
                data[parts[0]] = float(parts[1])
    required = {'fx', 'fy', 'cx', 'cy', 'w', 'h'}
    if not required.issubset(data):
        return None
    return {k: (int(v) if k in ('w', 'h') else v) for k, v in data.items()}


def blur_score(img_path):
    """Laplacian variance of image — higher = sharper."""
    img = cv2.imread(str(img_path), cv2.IMREAD_GRAYSCALE)
    if img is None:
        return 0.0
    return float(cv2.Laplacian(img, cv2.CV_64F).var())


def apply_blur_filter(frames, threshold, max_gap):
    """Remove frames below blur threshold while preserving continuity.

    If more than max_gap consecutive candidates would be removed, the
    least-blurry frame in that run is forced through so SLAM tracking
    and GS coverage are not broken by long gaps.

    Args:
        frames:    list of dicts with at least 'blur_score' key
        threshold: Laplacian variance below which a frame is considered blurry
        max_gap:   max consecutive blurry sampled frames before forcing one through
    Returns:
        filtered list of frame dicts
    """
    if threshold <= 0:
        return frames

    result = []
    run = []  # accumulates current streak of blurry frames

    def flush_run(run):
        """Pick the least-blurry frame from a forced-continuity run."""
        best = max(run, key=lambda f: f['blur_score'])
        best['forced'] = True
        return best

    for frame in frames:
        if frame['blur_score'] >= threshold:
            if run:
                # Flush any accumulated blurry run that hit the gap limit
                # (already handled inline below — run was flushed on overflow)
                run.clear()
            result.append(frame)
        else:
            run.append(frame)
            if len(run) >= max_gap:
                result.append(flush_run(run))
                run.clear()

    # Handle trailing blurry run — no continuity required at the end
    # (don't force through blurry frames at the tail)

    return result


def opencv_to_nerf(Twc_opencv):
    """
    Convert camera-to-world matrix from OpenCV convention to NeRF/OpenGL convention.
    OpenCV: X right, Y down,  Z forward
    OpenGL: X right, Y up,    Z back
    Apply 180° rotation around X: flip Y and Z axes of the camera frame.
    """
    flip_yz = np.diag([1.0, -1.0, -1.0, 1.0])
    return Twc_opencv @ flip_yz


def main():
    parser = argparse.ArgumentParser(description='Export recording to Nerfstudio 3DGS format')
    parser.add_argument('recording', help='Recording directory (e.g. workspace/recordings/session_XXXX)')
    parser.add_argument('--poses', default='workspace/universal_realtime_pose.txt',
                        help='SLAM pose file (default: workspace/universal_realtime_pose.txt)')
    parser.add_argument('--out', default=None,
                        help='Output directory (default: <recording>_3dgs)')
    parser.add_argument('--every', type=int, default=10,
                        help='Sample every Nth frame (default: 10, ~360 frames for 2-min scan)')
    parser.add_argument('--skip-start', type=int, default=0,
                        help='Skip first N frames (default: 0)')
    parser.add_argument('--blur-threshold', type=float, default=30.0,
                        help='Laplacian variance below which a frame is blurry (default: 30, 0=disabled)')
    parser.add_argument('--max-gap', type=int, default=15,
                        help='Max consecutive blurry sampled frames before forcing one through (default: 15)')
    parser.add_argument('--no-color', action='store_true',
                        help='Use IR left frames even if color/ directory is present')
    parser.add_argument('--no-zip', action='store_true',
                        help='Skip creating zip file')
    args = parser.parse_args()

    project_root = Path(__file__).parent.parent

    def resolve(p):
        p = Path(p)
        return p if p.is_absolute() else project_root / p

    recording_dir = resolve(args.recording)
    stereo_txt = recording_dir / 'stereo.txt'
    pose_file = resolve(args.poses)
    out_dir = resolve(args.out) if args.out else Path(str(recording_dir) + '_3dgs')
    images_dir = out_dir / 'images'

    # Validate inputs
    for label, path in [('Recording', recording_dir), ('stereo.txt', stereo_txt), ('Poses', pose_file)]:
        if not path.exists():
            print(f'ERROR: {label} not found: {path}')
            sys.exit(1)

    # Detect color directory and intrinsics
    color_dir = recording_dir / 'color'
    use_color = color_dir.exists() and not args.no_color
    intrinsics = IR_INTRINSICS.copy()
    if use_color:
        color_intr = load_color_intrinsics(recording_dir / 'color_intrinsics.txt')
        if color_intr:
            intrinsics = color_intr
            print(f'Color frames detected — using color camera intrinsics: '
                  f'fx={intrinsics["fx"]:.2f} fy={intrinsics["fy"]:.2f}')
        else:
            print('WARNING: color/ dir found but no color_intrinsics.txt — using IR intrinsics as fallback')
    else:
        if args.no_color:
            print('Using IR left frames (--no-color specified)')
        else:
            print('No color/ dir found — using IR left frames with IR intrinsics')

    images_dir.mkdir(parents=True, exist_ok=True)
    print(f'Output: {out_dir}')

    # Load data
    print('Loading stereo.txt...')
    entries = load_stereo_txt(stereo_txt)
    print(f'  {len(entries)} frames total')

    print('Loading SLAM poses...')
    poses = load_poses(pose_file)
    print(f'  {len(poses)} valid poses')

    # Sample every Nth frame, skipping the first N frames
    sampled = entries[args.skip_start::args.every]
    print(f'\nSkipping first {args.skip_start} frames, sampling every {args.every}th → {len(sampled)} candidates')

    # Score blur for each candidate (before pose matching to avoid wasted I/O)
    print('Computing blur scores...')
    scored = []
    for ts, left_rel in sampled:
        img_path = recording_dir / (
            str(left_rel).replace('left/', 'color/') if use_color else left_rel
        )
        score = blur_score(img_path)
        scored.append({'ts': ts, 'left_rel': left_rel, 'blur_score': score})

    # Apply blur filter with continuity preservation
    if args.blur_threshold > 0:
        before = len(scored)
        scored = apply_blur_filter(scored, args.blur_threshold, args.max_gap)
        forced = sum(1 for f in scored if f.get('forced'))
        removed = before - len(scored)
        print(f'Blur filter (threshold={args.blur_threshold}): removed {removed} blurry frames, '
              f'{forced} forced through for continuity → {len(scored)} remaining')
    else:
        print('Blur filter disabled (--blur-threshold 0)')

    # Match poses and export
    frames_out = []
    skipped = 0

    for i, frame in enumerate(scored):
        ts, left_rel = frame['ts'], frame['left_rel']

        Twc_opencv = find_closest_pose(ts, poses)
        if Twc_opencv is None:
            skipped += 1
            continue

        src = recording_dir / (
            str(left_rel).replace('left/', 'color/') if use_color else left_rel
        )
        if not src.exists():
            skipped += 1
            continue

        img_name = f'{len(frames_out):06d}.png'
        dst = images_dir / img_name
        shutil.copy2(src, dst)

        Twc_nerf = opencv_to_nerf(Twc_opencv)

        frames_out.append({
            'file_path': f'images/{img_name}',
            'transform_matrix': Twc_nerf.tolist()
        })

        if (i + 1) % 20 == 0 or i == len(scored) - 1:
            print(f'  [{len(frames_out)} frames exported, {skipped} skipped]')

    print(f'\n✓ Exported {len(frames_out)} frames ({skipped} skipped — no matching pose)')

    # Write transforms.json
    transforms = {
        'fl_x':  intrinsics['fx'],
        'fl_y':  intrinsics['fy'],
        'cx':    intrinsics['cx'],
        'cy':    intrinsics['cy'],
        'w':     intrinsics['w'],
        'h':     intrinsics['h'],
        'camera_model': 'OPENCV',
        'k1': 0.0, 'k2': 0.0, 'p1': 0.0, 'p2': 0.0,
        'frames': frames_out
    }

    transforms_path = out_dir / 'transforms.json'
    with open(transforms_path, 'w') as f:
        json.dump(transforms, f, indent=2)
    print(f'✓ Wrote transforms.json ({len(frames_out)} frames)')

    # Zip it up
    if not args.no_zip:
        zip_path = Path(str(out_dir) + '.zip')
        print(f'\nCreating {zip_path.name}...')
        with zipfile.ZipFile(zip_path, 'w', zipfile.ZIP_DEFLATED) as zf:
            for fpath in out_dir.rglob('*'):
                zf.write(fpath, fpath.relative_to(out_dir.parent))
        size_mb = zip_path.stat().st_size / 1024 / 1024
        print(f'✓ Zip created: {zip_path} ({size_mb:.1f} MB)')

    print(f'''
{"="*60}
  Export complete!
{"="*60}

  Frames:        {len(frames_out)}
  Output dir:    {out_dir}
  Zip to upload: {str(out_dir) + ".zip"}

  Next steps:
  1. Upload the .zip to Google Drive
  2. Open the Colab notebook
  3. Mount Drive and run training:
       ns-train splatfacto --data /path/to/{out_dir.name}
  4. Download output/splat.ply → drop into Unity
{"="*60}
''')


if __name__ == '__main__':
    main()
