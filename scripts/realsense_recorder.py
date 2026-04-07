#!/usr/bin/env python3
"""Record D435i IR stereo + color + IMU to workspace/recordings/session_YYYYMMDD_HHMMSS/."""
import os
import sys
import time
import argparse
import threading
from datetime import datetime
from concurrent.futures import ThreadPoolExecutor

try:
    import pyrealsense2 as rs
except ImportError:
    print("ERROR: pyrealsense2 not found.")
    sys.exit(1)

import cv2
import numpy as np


class RealSenseRecorder:
    def __init__(self, output_dir, width=640, height=480, fps=30, duration=None):
        self.output_dir = output_dir
        self.left_dir = os.path.join(output_dir, 'left')
        self.right_dir = os.path.join(output_dir, 'right')
        self.color_dir = os.path.join(output_dir, 'color')
        self.stereo_txt = os.path.join(output_dir, 'stereo.txt')
        self.imu_txt = os.path.join(output_dir, 'imu.txt')
        self.metadata_file = os.path.join(output_dir, 'metadata.txt')

        self.width = width
        self.height = height
        self.fps = fps
        self.duration = duration

        self.frame_counter = 0
        self.imu_count = 0
        self.pipeline = None
        self.running = False
        self._first_timestamp = None
        self._last_timestamp = -1.0

        self._color_intrinsics = None

        # IMU state
        self._latest_accel = [0.0, 0.0, 0.0]
        self._latest_gyro = [0.0, 0.0, 0.0]
        self._imu_lock = threading.Lock()
        self._imu_file = None

    def _imu_callback(self, frame):
        if not self.running:
            return

        motion = frame.as_motion_frame()
        data = motion.get_motion_data()
        ts = motion.get_timestamp() / 1000.0  # ms -> seconds

        with self._imu_lock:
            if motion.profile.stream_type() == rs.stream.gyro:
                self._latest_gyro = [data.x, data.y, data.z]
                gx, gy, gz = data.x, data.y, data.z
                ax, ay, az = self._latest_accel
            elif motion.profile.stream_type() == rs.stream.accel:
                self._latest_accel = [data.x, data.y, data.z]
                ax, ay, az = data.x, data.y, data.z
                gx, gy, gz = self._latest_gyro
            else:
                return

        if self._imu_file:
            self._imu_file.write(f"{ts:.6f} {gx:.6f} {gy:.6f} {gz:.6f} "
                                 f"{ax:.6f} {ay:.6f} {az:.6f}\n")
            self.imu_count += 1
            if self.imu_count % 100 == 0:
                self._imu_file.flush()

    def setup(self):
        print("=" * 60)
        print("RealSense D435i Recorder (Stereo + IMU + Color)".center(60))
        print("=" * 60)
        print(f"\nOutput: {self.output_dir}")
        print(f"Resolution: {self.width}x{self.height} @ {self.fps}fps")
        if self.duration:
            print(f"Duration: {self.duration}s")
        else:
            print("Duration: until stopped (Ctrl+C)")
        print()

        os.makedirs(self.left_dir, exist_ok=True)
        os.makedirs(self.right_dir, exist_ok=True)
        os.makedirs(self.color_dir, exist_ok=True)

        with open(self.stereo_txt, 'w') as f:
            f.write("# timestamp left_image right_image\n")

        self._imu_file = open(self.imu_txt, 'w')
        self._imu_file.write("# timestamp gx gy gz ax ay az\n")

        print("Connecting to D435i...")

        self.pipeline = rs.pipeline()
        config = rs.config()

        config.enable_stream(rs.stream.infrared, 1, self.width, self.height, rs.format.y8, self.fps)
        config.enable_stream(rs.stream.infrared, 2, self.width, self.height, rs.format.y8, self.fps)
        config.enable_stream(rs.stream.color, 0, self.width, self.height, rs.format.bgr8, self.fps)

        profile = None
        for attempt in range(5):
            try:
                profile = self.pipeline.start(config)
                break
            except RuntimeError as e:
                print(f"  Attempt {attempt + 1}/5 failed: {e}")
                time.sleep(2)

        if profile is None:
            print("\nERROR: Could not start D435i. Unplug and replug.")
            return False

        device = profile.get_device()
        print(f"  Device: {device.get_info(rs.camera_info.name)}")
        print(f"  Serial: {device.get_info(rs.camera_info.serial_number)}")

        # Save color intrinsics for 3DGS export
        color_profile = profile.get_stream(rs.stream.color)
        color_intr = color_profile.as_video_stream_profile().get_intrinsics()
        self._color_intrinsics = color_intr

        depth_sensor = device.first_depth_sensor()
        color_sensor = device.first_color_sensor()

        # Disable IR emitter (clean stereo for SLAM)
        if depth_sensor.supports(rs.option.emitter_enabled):
            depth_sensor.set_option(rs.option.emitter_enabled, 0)
            print("  IR emitter: disabled")


        self._motion_sensor = None
        for sensor in device.query_sensors():
            if sensor.is_motion_sensor():
                self._motion_sensor = sensor
                break

        if self._motion_sensor:
            motion_profiles = []
            for p in self._motion_sensor.get_stream_profiles():
                if p.stream_type() == rs.stream.accel and p.fps() == 250:
                    motion_profiles.append(p)
                elif p.stream_type() == rs.stream.gyro and p.fps() == 400:
                    motion_profiles.append(p)
            if len(motion_profiles) == 2:
                self._motion_sensor.open(motion_profiles)
                self._motion_sensor.start(self._imu_callback)
                print("  IMU streaming (accel 250Hz + gyro 400Hz)")
            else:
                print("  WARNING: Could not find expected IMU profiles (250Hz/400Hz)")
        else:
            print("  WARNING: No motion sensor found")

        # Warmup: drain frames for 3 seconds so sensor stabilizes
        print("\n  Warming up (3s)...", end='', flush=True)
        warmup_end = time.time() + 3.0
        while time.time() < warmup_end:
            try:
                self.pipeline.wait_for_frames(timeout_ms=1000)
            except:
                pass
        print(" ready!")

        print("\nD435i ready. Recording...")
        return True

    def record(self):
        if not self.setup():
            return

        print("Press Ctrl+C to stop recording")
        print("=" * 60)
        print()

        self.running = True
        self._write_pool = ThreadPoolExecutor(max_workers=6)
        start_wall = time.time()
        last_status = start_wall
        png_params = [cv2.IMWRITE_PNG_COMPRESSION, 1]

        try:
            while self.running:
                frames = self.pipeline.wait_for_frames(timeout_ms=5000)

                ir1_frame = frames.get_infrared_frame(1)
                ir2_frame = frames.get_infrared_frame(2)
                color_frame = frames.get_color_frame()

                if not ir1_frame or not ir2_frame or not color_frame:
                    continue

                # All timestamps use get_timestamp() — same time domain as IMU
                timestamp = ir1_frame.get_timestamp() / 1000.0  # ms -> seconds

                if timestamp <= self._last_timestamp:
                    continue
                self._last_timestamp = timestamp

                if self._first_timestamp is None:
                    self._first_timestamp = timestamp

                fname = f"{self.frame_counter:06d}.png"
                left_img = np.asanyarray(ir1_frame.get_data()).copy()
                right_img = np.asanyarray(ir2_frame.get_data()).copy()
                color_img = np.asanyarray(color_frame.get_data()).copy()

                self._write_pool.submit(cv2.imwrite, os.path.join(self.left_dir, fname), left_img, png_params)
                self._write_pool.submit(cv2.imwrite, os.path.join(self.right_dir, fname), right_img, png_params)
                self._write_pool.submit(cv2.imwrite, os.path.join(self.color_dir, fname), color_img, png_params)

                with open(self.stereo_txt, 'a') as f:
                    f.write(f"{timestamp:.6f} left/{fname} right/{fname}\n")

                self.frame_counter += 1
                elapsed = time.time() - start_wall

                now = time.time()
                if now - last_status >= 1.0:
                    fps_actual = self.frame_counter / elapsed if elapsed > 0 else 0
                    print(f"[REC {elapsed:.0f}s] Frames: {self.frame_counter} | "
                          f"IMU: {self.imu_count} | FPS: {fps_actual:.1f}  ", end='\r')
                    last_status = now

                if self.duration and elapsed >= self.duration:
                    print(f"\n\nReached {self.duration}s duration limit.")
                    break

        except KeyboardInterrupt:
            print("\n\nStopping recording...")
        finally:
            self.stop()

    def stop(self):
        self.running = False

        if self._imu_file:
            self._imu_file.flush()
            self._imu_file.close()
            self._imu_file = None

        if hasattr(self, '_motion_sensor') and self._motion_sensor:
            try:
                self._motion_sensor.stop()
                self._motion_sensor.close()
            except Exception:
                pass

        if self.pipeline:
            t = threading.Thread(target=self.pipeline.stop, daemon=True)
            t.start()
            t.join(timeout=3.0)
            self.pipeline = None

        if hasattr(self, '_write_pool'):
            self._write_pool.shutdown(wait=True)

        duration = 0
        if self._first_timestamp and self.frame_counter > 0:
            try:
                with open(self.stereo_txt, 'r') as f:
                    lines = [l.strip() for l in f.readlines() if l.strip() and not l.startswith('#')]
                if lines:
                    last_ts = float(lines[-1].split()[0])
                    duration = last_ts - self._first_timestamp
            except Exception:
                pass

        if self._color_intrinsics:
            intr = self._color_intrinsics
            with open(os.path.join(self.output_dir, 'color_intrinsics.txt'), 'w') as f:
                f.write(f"fx {intr.fx}\n")
                f.write(f"fy {intr.fy}\n")
                f.write(f"cx {intr.ppx}\n")
                f.write(f"cy {intr.ppy}\n")
                f.write(f"w {intr.width}\n")
                f.write(f"h {intr.height}\n")

        with open(self.metadata_file, 'w') as f:
            f.write(f"recording_date: {datetime.now().isoformat()}\n")
            f.write(f"width: {self.width}\n")
            f.write(f"height: {self.height}\n")
            f.write(f"target_fps: {self.fps}\n")
            f.write(f"total_frames: {self.frame_counter}\n")
            f.write(f"total_imu_samples: {self.imu_count}\n")
            f.write(f"duration_seconds: {duration:.3f}\n")
            if self._first_timestamp:
                f.write(f"first_timestamp: {self._first_timestamp:.6f}\n")

        print("\n" + "=" * 60)
        print("Recording Complete".center(60))
        print("=" * 60)
        print(f"\n  Frames: {self.frame_counter}")
        print(f"  IMU samples: {self.imu_count}")
        print(f"  Duration: {duration:.1f}s")
        print(f"\n  Saved to: {self.output_dir}/\n")


def main():
    script_dir = os.path.dirname(os.path.abspath(__file__))
    project_root = os.path.dirname(script_dir)

    session_name = datetime.now().strftime("session_%Y%m%d_%H%M%S")
    default_output = os.path.join(project_root, 'workspace', 'recordings', session_name)

    parser = argparse.ArgumentParser(description='Record D435i IR stereo + color + IMU for ORB-SLAM3')
    parser.add_argument('--output', default=default_output)
    parser.add_argument('--width', type=int, default=640)
    parser.add_argument('--height', type=int, default=480)
    parser.add_argument('--fps', type=int, default=30)
    parser.add_argument('--duration', type=float, default=None)

    args = parser.parse_args()

    recorder = RealSenseRecorder(
        output_dir=args.output,
        width=args.width,
        height=args.height,
        fps=args.fps,
        duration=args.duration
    )
    recorder.record()


if __name__ == "__main__":
    main()
