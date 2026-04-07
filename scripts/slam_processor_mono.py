#!/usr/bin/env python3
"""Monocular SLAM processor for D435i — experimental comparison. Runs inside Docker."""
import os
import sys
import time
import signal
import argparse
import cv2
import numpy as np
from datetime import datetime
from scipy.spatial.transform import Rotation

_shutdown_requested = False

def _sigterm_handler(sig, frame):
    global _shutdown_requested
    _shutdown_requested = True

signal.signal(signal.SIGTERM, _sigterm_handler)
signal.signal(signal.SIGINT, _sigterm_handler)

try:
    import orbslam3
except ImportError:
    print("ERROR: orbslam3 module not found. Run inside Docker.")
    sys.exit(1)


class MonoSLAMProcessor:
    def __init__(self,
                 input_dir='/workspace/live_stream',
                 calib_file='/root/ORB_SLAM3/camera_calibration/camera_calibration.yaml',
                 vocab_file='/root/ORB_SLAM3/Vocabulary/ORBvoc.txt',
                 pose_output=None,
                 map_output=None):
        self.input_dir = input_dir
        self.left_dir = os.path.join(input_dir, 'left')
        self.stereo_txt = os.path.join(input_dir, 'stereo.txt')
        self.calib_file = calib_file
        self.vocab_file = vocab_file
        self.pose_output = pose_output or '/workspace/mono_pose.txt'
        self.map_output = map_output or '/workspace/mono_MapPoints.txt'

        self.slam = None
        self.last_processed_line = 0
        self.last_frame_timestamp = 0.0
        self.poses_written = 0
        self.tracking_ok_count = 0
        self.tracking_lost_count = 0
        self.last_map_save_time = 0

    def init_slam(self):
        print("=" * 60)
        print("Mono SLAM Processor (D435i)".center(60))
        print("=" * 60)
        print(f"Loading ORB-SLAM3 vocabulary and settings...")
        print(f"  Vocabulary: {self.vocab_file}")
        print(f"  Calibration: {self.calib_file}")
        print(f"  Mode: MONOCULAR")
        t0 = time.time()
        self.slam = orbslam3.System(self.vocab_file, self.calib_file, orbslam3.MONOCULAR)
        print(f"  Loaded in {time.time() - t0:.1f}s")

    def get_new_frames(self):
        if not os.path.exists(self.stereo_txt):
            return []
        try:
            with open(self.stereo_txt, 'r') as f:
                lines = f.readlines()
        except IOError:
            return []

        new_entries = []
        for i in range(self.last_processed_line, len(lines)):
            line = lines[i].strip()
            if not line or line.startswith('#'):
                continue
            parts = line.split()
            if len(parts) >= 2:
                timestamp = float(parts[0])
                left_path = os.path.join(self.input_dir, parts[1])
                new_entries.append((timestamp, left_path))

        if new_entries:
            self.last_processed_line = len(lines)
        return new_entries

    def process_frame(self, timestamp, left_path):
        if not os.path.exists(left_path):
            return None
        img = cv2.imread(left_path, cv2.IMREAD_GRAYSCALE)
        if img is None:
            return None

        result = self.slam.process_image_mono(img, timestamp)
        tracking_state = result.get('tracking_state', -1)
        if tracking_state == 2:
            self.tracking_ok_count += 1
        else:
            self.tracking_lost_count += 1
            return None

        tx = float(result['tx'])
        ty = float(result['ty'])
        tz = float(result['tz'])
        qx = float(result['qx'])
        qy = float(result['qy'])
        qz = float(result['qz'])
        qw = float(result['qw'])

        if tx == 0.0 and ty == 0.0 and tz == 0.0:
            return None

        # Invert Tcw → Twc
        R_cw = Rotation.from_quat([qx, qy, qz, qw]).as_matrix()
        t_cw = np.array([tx, ty, tz])
        R_wc = R_cw.T
        t_wc = -R_wc @ t_cw
        q_wc = Rotation.from_matrix(R_wc).as_quat()

        tx, ty, tz = t_wc[0], t_wc[1], t_wc[2]
        qx, qy, qz, qw = q_wc[0], q_wc[1], q_wc[2], q_wc[3]

        with open(self.pose_output, 'a') as f:
            f.write(f"{timestamp:.6f} {tx:.6f} {ty:.6f} {tz:.6f} "
                    f"{qx:.6f} {qy:.6f} {qz:.6f} {qw:.6f}\n")
        self.poses_written += 1
        return (tx, ty, tz)

    def run(self):
        if not os.path.exists(self.vocab_file):
            print(f"ERROR: Vocabulary not found: {self.vocab_file}")
            return
        if not os.path.exists(self.calib_file):
            print(f"ERROR: Calibration not found: {self.calib_file}")
            return

        self.init_slam()

        if os.path.exists(self.pose_output):
            os.remove(self.pose_output)

        os.makedirs(os.path.dirname(self.pose_output), exist_ok=True)
        os.makedirs(os.path.dirname(self.map_output), exist_ok=True)

        print(f"Monitoring: {self.stereo_txt}")
        print(f"Output:     {self.pose_output}")
        print(f"\nSLAM processor ready — waiting for camera frames.")
        print("Press Ctrl+C to stop\n")

        while not os.path.exists(self.stereo_txt) and not _shutdown_requested:
            time.sleep(0.5)

        print("Stream detected. Processing frames in real-time...\n")

        last_log_time = time.time()
        last_pos = None

        while not _shutdown_requested:
            new_frames = self.get_new_frames()

            for timestamp, left_path in new_frames:
                if _shutdown_requested:
                    break
                if timestamp == self.last_frame_timestamp:
                    continue
                pos = self.process_frame(timestamp, left_path)
                self.last_frame_timestamp = timestamp
                if pos:
                    last_pos = pos

            now = time.time()
            if now - last_log_time >= 2.0:
                total = self.tracking_ok_count + self.tracking_lost_count
                pos_str = f"({last_pos[0]:.3f}, {last_pos[1]:.3f}, {last_pos[2]:.3f})" if last_pos else "---"

                map_count = 0
                if now - self.last_map_save_time >= 2.0 and self.slam:
                    try:
                        map_points = self.slam.get_all_map_points()
                        if map_points:
                            with open(self.map_output, 'w') as f:
                                for pt in map_points:
                                    f.write(f"{pt[0]:.6f} {pt[1]:.6f} {pt[2]:.6f}\n")
                            map_count = len(map_points)
                            self.last_map_save_time = now
                    except Exception:
                        pass

                print(f"[{datetime.now().strftime('%H:%M:%S')}] "
                      f"Poses: {self.poses_written} | "
                      f"Tracking: {self.tracking_ok_count}/{total} OK | "
                      f"Map: {map_count} pts | "
                      f"Pos: {pos_str}")
                last_log_time = now

            if not new_frames:
                time.sleep(0.01)

        print("\n\nShutting down SLAM...", flush=True)
        try:
            self.slam.shutdown()
            print("  SLAM shutdown complete.", flush=True)
        except Exception as e:
            print(f"  shutdown error (non-fatal): {e}", flush=True)

        print(f"\nDone. Wrote {self.poses_written} poses to {self.pose_output}", flush=True)
        print(f"Tracking: {self.tracking_ok_count} OK, {self.tracking_lost_count} lost", flush=True)


def main():
    parser = argparse.ArgumentParser(
        description='Monocular SLAM processor for D435i — experimental comparison (runs in Docker)')
    parser.add_argument('--input', default='/workspace/live_stream',
                        help='Input directory with frames (default: /workspace/live_stream)')
    parser.add_argument('--calib',
                        default='/root/ORB_SLAM3/camera_calibration/camera_calibration.yaml',
                        help='Monocular camera calibration YAML')
    parser.add_argument('--vocab',
                        default='/root/ORB_SLAM3/Vocabulary/ORBvoc.txt',
                        help='ORB vocabulary file')
    parser.add_argument('--pose-output', default=None, metavar='PATH',
                        help='Output path for pose file')
    parser.add_argument('--map-output', default=None, metavar='PATH',
                        help='Output path for map points file')
    args = parser.parse_args()

    processor = MonoSLAMProcessor(
        input_dir=args.input,
        calib_file=args.calib,
        vocab_file=args.vocab,
        pose_output=args.pose_output,
        map_output=args.map_output,
    )
    processor.run()


if __name__ == "__main__":
    main()
