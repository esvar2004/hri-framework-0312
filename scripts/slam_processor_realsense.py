#!/usr/bin/env python3
"""Stereo SLAM processor for D435i. Runs inside Docker. Supports map-priming from a prior recording."""
import os
import sys
import time
import signal
import argparse
import cv2
import numpy as np
from datetime import datetime
from scipy.spatial.transform import Rotation

# Flag-based shutdown — KeyboardInterrupt from a signal handler can be swallowed inside C extensions.
_shutdown_requested = False

def _sigterm_handler(sig, frame):
    global _shutdown_requested
    _shutdown_requested = True
signal.signal(signal.SIGTERM, _sigterm_handler)
signal.signal(signal.SIGINT, _sigterm_handler)

try:
    import orbslam3
except ImportError:
    print("ERROR: orbslam3 module not found.")
    print("This script must run inside the Docker container where the Python binding is built.")
    print("  cd docker && ./run-container.sh")
    print("  python3 /workspace/scripts/slam_processor_realsense.py")
    sys.exit(1)


class RealsenseSLAMProcessor:
    def __init__(self,
                 input_dir='/workspace/live_stream',
                 workspace_dir='/workspace',
                 calib_file='/root/ORB_SLAM3/camera_calibration/d435i_stereo_inertial.yaml',
                 vocab_file='/root/ORB_SLAM3/Vocabulary/ORBvoc.txt',
                 save_map_path=None,
                 prime_dir=None,
                 prime_skip=3,
                 pose_output=None,
                 map_output=None):
        self.input_dir = input_dir
        self.left_dir = os.path.join(input_dir, 'left')
        self.right_dir = os.path.join(input_dir, 'right')
        self.stereo_txt = os.path.join(input_dir, 'stereo.txt')
        self.workspace_dir = workspace_dir
        self.calib_file = calib_file
        self.vocab_file = vocab_file
        self.save_map_path = save_map_path
        self.prime_dir = prime_dir
        self.prime_skip = prime_skip

        # Output files (explicit paths or defaults)
        self.pose_output = pose_output or os.path.join(workspace_dir, 'universal_realtime_pose.txt')
        self.map_output = map_output or os.path.join(workspace_dir, 'MapPoints.txt')

        self.slam = None
        self.last_processed_line = 0
        self.last_frame_timestamp = 0.0
        self.poses_written = 0
        self.tracking_ok_count = 0
        self.tracking_lost_count = 0
        self.last_map_save_time = 0

    def _build_settings_file(self):
        if not self.save_map_path:
            return self.calib_file

        with open(self.calib_file, 'r') as f:
            content = f.read()

        # Strip any existing atlas keys
        lines = [l for l in content.splitlines()
                 if not l.strip().startswith('System.SaveAtlasToFile')
                 and not l.strip().startswith('System.LoadAtlasFromFile')]

        cwd = os.getcwd()
        def _make_relative(p):
            if p.startswith(cwd + '/'):
                return p[len(cwd) + 1:]
            return p

        if self.save_map_path:
            save_path = _make_relative(self.save_map_path)
            lines.append(f'System.SaveAtlasToFile: "{save_path}"')
            print(f"  Map will be saved to: {save_path}.osa")

        tmp_path = '/tmp/slam_settings_with_atlas.yaml'
        with open(tmp_path, 'w') as f:
            f.write('\n'.join(lines) + '\n')

        return tmp_path

    def init_slam(self):
        print(f"Loading ORB-SLAM3 vocabulary and settings...")
        print(f"  Vocabulary: {self.vocab_file}")
        print(f"  Calibration: {self.calib_file}")
        print(f"  Mode: STEREO")

        t0 = time.time()
        settings_file = self._build_settings_file()
        self.slam = orbslam3.System(self.vocab_file, settings_file, orbslam3.STEREO)
        print(f"  Loaded in {time.time() - t0:.1f}s")

    def prime_from_recording(self):
        prime_stereo = os.path.join(self.prime_dir, 'stereo.txt')
        if not os.path.exists(prime_stereo):
            print(f"ERROR: No stereo.txt in prime directory: {self.prime_dir}")
            return False

        entries = []
        with open(prime_stereo, 'r') as f:
            for line in f:
                line = line.strip()
                if not line or line.startswith('#'):
                    continue
                parts = line.split()
                if len(parts) >= 3:
                    ts = float(parts[0])
                    left = os.path.join(self.prime_dir, parts[1])
                    right = os.path.join(self.prime_dir, parts[2])
                    entries.append((ts, left, right))

        if not entries:
            print(f"ERROR: No frames found in {prime_stereo}")
            return False

        skip = max(1, self.prime_skip)
        sampled = entries[::skip]

        print(f"\n--- Map Priming ---")
        print(f"  Recording: {self.prime_dir}")
        print(f"  Frames: {len(sampled)}/{len(entries)} (every {skip})")
        print(f"  Replaying at max speed...")

        t0 = time.time()
        ok_count = 0
        lost_count = 0

        for i, (ts, left_path, right_path) in enumerate(sampled):
            if _shutdown_requested:
                print("  Priming interrupted.")
                return False

            left_img = cv2.imread(left_path, cv2.IMREAD_GRAYSCALE)
            right_img = cv2.imread(right_path, cv2.IMREAD_GRAYSCALE)
            if left_img is None or right_img is None:
                continue

            result = self.slam.process_image_stereo(left_img, right_img, ts)
            state = result.get('tracking_state', -1)
            if state == 2:
                ok_count += 1
            else:
                lost_count += 1

            self.last_frame_timestamp = ts

            # Progress every 100 processed frames
            if (i + 1) % 100 == 0 or i == len(sampled) - 1:
                elapsed = time.time() - t0
                fps = (i + 1) / elapsed if elapsed > 0 else 0
                try:
                    pts = len(self.slam.get_all_map_points())
                except Exception:
                    pts = 0
                print(f"  [{i+1}/{len(sampled)}] {fps:.0f} fps | "
                      f"Tracking: {ok_count}/{ok_count+lost_count} OK | "
                      f"Map: {pts} pts")

        elapsed = time.time() - t0
        try:
            final_pts = len(self.slam.get_all_map_points())
        except Exception:
            final_pts = 0

        print(f"\n  Priming complete in {elapsed:.1f}s")
        print(f"  Tracking: {ok_count} OK, {lost_count} lost")
        print(f"  Map points: {final_pts}")
        print(f"  BoW database ready — transitioning to live...\n")

        # Update tracking counters
        self.tracking_ok_count = ok_count
        self.tracking_lost_count = lost_count

        return True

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
            if len(parts) >= 3:
                timestamp = float(parts[0])
                left_path = os.path.join(self.input_dir, parts[1])
                right_path = os.path.join(self.input_dir, parts[2])
                new_entries.append((timestamp, left_path, right_path))

        if new_entries:
            self.last_processed_line = len(lines)

        return new_entries

    def process_frame(self, timestamp, left_path, right_path):
        if not os.path.exists(left_path) or not os.path.exists(right_path):
            return None

        left_img = cv2.imread(left_path, cv2.IMREAD_GRAYSCALE)
        right_img = cv2.imread(right_path, cv2.IMREAD_GRAYSCALE)
        if left_img is None or right_img is None:
            return None

        result = self.slam.process_image_stereo(left_img, right_img, timestamp)

        tracking_state = result.get('tracking_state', -1)
        if tracking_state == 2:  # OK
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

        # Skip zero poses (not initialized)
        if tx == 0.0 and ty == 0.0 and tz == 0.0:
            return None

        # Invert Tcw → Twc (camera position in world frame)
        R_cw = Rotation.from_quat([qx, qy, qz, qw]).as_matrix()
        t_cw = np.array([tx, ty, tz])
        R_wc = R_cw.T
        t_wc = -R_wc @ t_cw
        q_wc = Rotation.from_matrix(R_wc).as_quat()  # [qx, qy, qz, qw]

        tx, ty, tz = t_wc[0], t_wc[1], t_wc[2]
        qx, qy, qz, qw = q_wc[0], q_wc[1], q_wc[2], q_wc[3]

        with open(self.pose_output, 'a') as f:
            f.write(f"{timestamp:.6f} {tx:.6f} {ty:.6f} {tz:.6f} "
                    f"{qx:.6f} {qy:.6f} {qz:.6f} {qw:.6f}\n")

        self.poses_written += 1
        return (tx, ty, tz)

    def run(self):
        print("=" * 60)
        print("Stereo SLAM Processor (D435i)".center(60))
        print("=" * 60)

        if not os.path.exists(self.vocab_file):
            print(f"ERROR: Vocabulary not found: {self.vocab_file}")
            return
        if not os.path.exists(self.calib_file):
            print(f"ERROR: Calibration not found: {self.calib_file}")
            return

        self.init_slam()

        if self.prime_dir:
            if not self.prime_from_recording():
                print("ERROR: Priming failed.")
                return

        if os.path.exists(self.pose_output):
            os.remove(self.pose_output)

        print(f"Monitoring: {self.stereo_txt}")
        print(f"Output:     {self.pose_output}")
        print(f"\nSLAM processor ready — waiting for camera frames.")
        print("Press Ctrl+C to stop\n")

        while not os.path.exists(self.stereo_txt) and not _shutdown_requested:
            time.sleep(0.5)

        print(f"Stream detected. Processing frames in real-time...\n")

        last_log_time = time.time()
        last_pos = None

        while not _shutdown_requested:
            new_frames = self.get_new_frames()

            for timestamp, left_path, right_path in new_frames:
                if _shutdown_requested:
                    break

                # Skip duplicate timestamps
                if timestamp == self.last_frame_timestamp:
                    continue

                pos = self.process_frame(timestamp, left_path, right_path)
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

            # Poll at ~100Hz
            if not new_frames:
                time.sleep(0.01)

        print("\n\nShutting down SLAM...", flush=True)

        # Explicitly save atlas BEFORE shutdown — shutdown() can hang on thread joins
        if self.save_map_path:
            try:
                print("  Saving atlas explicitly...", flush=True)
                self.slam.save_atlas()
                print("  save_atlas() returned.", flush=True)
            except Exception as e:
                print(f"  save_atlas error: {e}", flush=True)

        try:
            self.slam.shutdown()
            print("  SLAM shutdown complete.", flush=True)
        except Exception as e:
            print(f"  shutdown error (non-fatal): {e}", flush=True)

        if self.save_map_path:
            osa_path = self.save_map_path + '.osa'
            if os.path.exists(osa_path):
                size = os.path.getsize(osa_path)
                print(f"  Atlas saved: {osa_path} ({size:,} bytes)", flush=True)
            else:
                print(f"  WARNING: Atlas file not found at {osa_path}", flush=True)

        print(f"\nDone. Wrote {self.poses_written} poses to {self.pose_output}", flush=True)
        print(f"Tracking: {self.tracking_ok_count} OK, {self.tracking_lost_count} lost", flush=True)


def main():
    parser = argparse.ArgumentParser(
        description='Stereo SLAM processor for D435i (runs in Docker)')
    parser.add_argument('--input', default='/workspace/live_stream',
                        help='Input directory with stereo frames (default: /workspace/live_stream)')
    parser.add_argument('--workspace', default='/workspace',
                        help='Workspace directory for output (default: /workspace)')
    parser.add_argument('--calib',
                        default='/root/ORB_SLAM3/camera_calibration/d435i_stereo_inertial.yaml',
                        help='Camera calibration file')
    parser.add_argument('--vocab',
                        default='/root/ORB_SLAM3/Vocabulary/ORBvoc.txt',
                        help='ORB vocabulary file')
    parser.add_argument('--save-map',
                        default=None,
                        metavar='PATH',
                        help='Save ORB-SLAM3 map atlas on shutdown (e.g. /workspace/map → writes map.osa)')
    parser.add_argument('--prime',
                        default=None,
                        metavar='DIR',
                        help='Prime SLAM by fast-replaying a recorded session before going live. '
                             'Builds the full map in memory (BoW, keyframes, map points) '
                             'then seamlessly transitions to live frames.')
    parser.add_argument('--prime-skip',
                        type=int,
                        default=3,
                        metavar='N',
                        help='Process every Nth frame during priming (default: 3). '
                             'Higher = faster priming, lower = denser map.')
    parser.add_argument('--pose-output',
                        default=None,
                        metavar='PATH',
                        help='Output path for pose file (default: <workspace>/universal_realtime_pose.txt)')
    parser.add_argument('--map-output',
                        default=None,
                        metavar='PATH',
                        help='Output path for map points file (default: <workspace>/MapPoints.txt)')
    args = parser.parse_args()

    processor = RealsenseSLAMProcessor(
        input_dir=args.input,
        workspace_dir=args.workspace,
        calib_file=args.calib,
        vocab_file=args.vocab,
        save_map_path=args.save_map,
        prime_dir=args.prime,
        prime_skip=args.prime_skip,
        pose_output=args.pose_output,
        map_output=args.map_output,
    )
    processor.run()


if __name__ == "__main__":
    main()
