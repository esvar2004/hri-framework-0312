#!/usr/bin/env python3
"""RealSense D435i live streamer — writes IR stereo + IMU to workspace/live_stream/, streams color to Unity."""
import os
import sys
import time
import argparse
import shutil
import socket
import threading
import struct
from datetime import datetime
from collections import deque

try:
    import pyrealsense2 as rs
except ImportError:
    print("ERROR: pyrealsense2 not found.")
    print("Install with: pip install pyrealsense2-macosx")
    sys.exit(1)

import cv2
import numpy as np


class RealSenseStreamer:
    def __init__(self,
                 output_dir=None,
                 width=640,
                 height=480,
                 fps=30,
                 max_frames=3000,
                 show_display=True,
                 unity_ip="127.0.0.1",
                 webcam_port=9996):
        if output_dir is None:
            script_dir = os.path.dirname(os.path.abspath(__file__))
            project_root = os.path.dirname(script_dir)
            output_dir = os.path.join(project_root, 'workspace', 'live_stream')

        self.output_dir = output_dir
        self.left_dir = os.path.join(output_dir, 'left')
        self.right_dir = os.path.join(output_dir, 'right')
        self.stereo_txt = os.path.join(output_dir, 'stereo.txt')
        self.imu_txt = os.path.join(output_dir, 'imu.txt')
        self.width = width
        self.height = height
        self.fps = fps
        self.max_frames = max_frames
        self.show_display = show_display
        self.unity_ip = unity_ip
        self.webcam_port = webcam_port

        self.frame_counter = 0
        self.start_time = None
        self.pipeline = None
        self.running = False

        self._latest_accel = [0.0, 0.0, 0.0]
        self._latest_gyro = [0.0, 0.0, 0.0]
        self._imu_lock = threading.Lock()
        self._imu_file = None
        self._imu_count = 0

        self._tcp_server = None
        self._tcp_client = None
        self._last_frame_send = 0
        self._frame_send_interval = 1.0 / 15

    def _start_tcp_server(self):
        self._tcp_server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._tcp_server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._tcp_server.bind((self.unity_ip, self.webcam_port))
        self._tcp_server.listen(1)
        self._tcp_server.setblocking(False)
        print(f"Color TCP server listening on {self.unity_ip}:{self.webcam_port}")

    def _accept_client(self):
        if self._tcp_client is not None:
            return
        try:
            self._tcp_client, addr = self._tcp_server.accept()
            self._tcp_client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            print(f"Unity connected for color feed from {addr}")
        except BlockingIOError:
            pass

    def _send_color_frame(self, frame):
        now = time.time()
        if now - self._last_frame_send < self._frame_send_interval:
            return

        self._accept_client()
        if self._tcp_client is None:
            return

        try:
            _, jpeg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
            data = jpeg.tobytes()
            header = len(data).to_bytes(4, byteorder='big')
            self._tcp_client.sendall(header + data)
            self._last_frame_send = now
        except (BrokenPipeError, ConnectionResetError, OSError):
            print("Unity color client disconnected, waiting for reconnect...")
            self._tcp_client.close()
            self._tcp_client = None

    def _imu_callback(self, frame):
        # Runs at sensor rate — keep fast, no blocking
        if not self.running:
            return

        motion = frame.as_motion_frame()
        data = motion.get_motion_data()
        ts = motion.get_timestamp() / 1000.0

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
            self._imu_count += 1
            if self._imu_count % 100 == 0:
                self._imu_file.flush()

    def setup(self):
        print("=" * 60)
        print("RealSense D435i Streamer".center(60))
        print("=" * 60)
        print(f"\nOutput directory: {self.output_dir}")
        print(f"Resolution: {self.width}x{self.height}")
        print(f"Target FPS: {self.fps}")
        print(f"Max frames buffer: {self.max_frames}")
        print()

        if os.path.exists(self.output_dir):
            print(f"Cleaning existing directory: {self.output_dir}")
            shutil.rmtree(self.output_dir)

        os.makedirs(self.left_dir, exist_ok=True)
        os.makedirs(self.right_dir, exist_ok=True)

        with open(self.stereo_txt, 'w') as f:
            f.write("# timestamp left_image right_image\n")

        self._imu_file = open(self.imu_txt, 'w')
        self._imu_file.write("# timestamp gx gy gz ax ay az\n")

        print("Directories created")
        print("\nStarting D435i...")

        ctx = rs.context()
        devices = ctx.query_devices()
        if len(devices) == 0:
            print("ERROR: No RealSense device found. Check USB connection.")
            return False

        self.pipeline = rs.pipeline()
        config = rs.config()

        config.enable_stream(rs.stream.infrared, 1, self.width, self.height, rs.format.y8, self.fps)
        config.enable_stream(rs.stream.infrared, 2, self.width, self.height, rs.format.y8, self.fps)
        config.enable_stream(rs.stream.color, self.width, self.height, rs.format.bgr8, self.fps)

        # IMU handled via direct sensor callback (not in pipeline)

        try:
            profile = self.pipeline.start(config)
        except RuntimeError as e:
            print(f"ERROR: Could not start D435i: {e}")
            print("\nTroubleshooting:")
            print("  - Check USB 3.0 connection")
            print("  - Close other apps using the camera")
            print("  - Try unplugging and replugging the camera")
            return False

        device = profile.get_device()
        print(f"  Device: {device.get_info(rs.camera_info.name)}")
        print(f"  Serial: {device.get_info(rs.camera_info.serial_number)}")

        # Disable IR emitter (pattern interference with stereo SLAM)
        depth_sensor = device.first_depth_sensor()
        if depth_sensor.supports(rs.option.emitter_enabled):
            depth_sensor.set_option(rs.option.emitter_enabled, 0)
            print("  IR emitter disabled")

        for sensor in device.query_sensors():
            if sensor.supports(rs.option.global_time_enabled):
                sensor.set_option(rs.option.global_time_enabled, 1)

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
                elif p.stream_type() == rs.stream.gyro and p.fps() == 200:
                    motion_profiles.append(p)
            if motion_profiles:
                self._motion_sensor.open(motion_profiles)
                self._motion_sensor.start(self._imu_callback)
                print("  IMU streaming (accel 250Hz + gyro 200Hz)")
            else:
                print("  WARNING: Could not find expected IMU profiles")
        else:
            print("  WARNING: No motion sensor found — streaming stereo-only")

        print("\nD435i ready")
        return True

    def save_stereo_frame(self, ir1_frame, ir2_frame, timestamp):
        left_filename = f"{self.frame_counter:06d}.png"
        right_filename = f"{self.frame_counter:06d}.png"

        left_path = os.path.join(self.left_dir, left_filename)
        right_path = os.path.join(self.right_dir, right_filename)

        left_img = np.asanyarray(ir1_frame.get_data())
        right_img = np.asanyarray(ir2_frame.get_data())

        cv2.imwrite(left_path, left_img)
        cv2.imwrite(right_path, right_img)

        with open(self.stereo_txt, 'a') as f:
            f.write(f"{timestamp:.6f} left/{left_filename} right/{right_filename}\n")

        self.frame_counter += 1

        if self.frame_counter > self.max_frames:
            self._cleanup_old_frames()

        return left_img

    def _cleanup_old_frames(self):
        frames_to_remove = self.frame_counter - self.max_frames
        for i in range(frames_to_remove):
            for d in [self.left_dir, self.right_dir]:
                old_frame = os.path.join(d, f"{i:06d}.png")
                if os.path.exists(old_frame):
                    os.remove(old_frame)

    def stream(self):
        if not self.setup():
            return

        print("\nStreaming frames...")
        if self.show_display:
            print("Press 'q' to quit")
        else:
            print("Running headless (--no-display). Press Ctrl+C to quit.")
            print(f"Color feed available on TCP {self.unity_ip}:{self.webcam_port}")

        self._start_tcp_server()
        self.running = True

        print("=" * 60)
        print()

        last_status_time = time.time()

        try:
            while self.running:
                frames = self.pipeline.wait_for_frames(timeout_ms=5000)

                ir1_frame = frames.get_infrared_frame(1)
                ir2_frame = frames.get_infrared_frame(2)
                color_frame = frames.get_color_frame()

                if not ir1_frame or not ir2_frame:
                    continue

                # Timestamp from hardware (ms → seconds)
                timestamp = ir1_frame.get_timestamp() / 1000.0

                if self.start_time is None:
                    self.start_time = timestamp

                left_img = self.save_stereo_frame(ir1_frame, ir2_frame, timestamp)

                if color_frame:
                    color_img = np.asanyarray(color_frame.get_data())
                    self._send_color_frame(color_img)

                current_time = time.time()
                wall_elapsed = current_time - (self.start_time if self.start_time else current_time)

                if self.show_display:
                    display = cv2.cvtColor(left_img, cv2.COLOR_GRAY2BGR)
                    cv2.putText(display, f"Frames: {self.frame_counter}",
                                (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
                    cv2.putText(display, f"IMU: {self._imu_count}",
                                (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
                    cv2.putText(display, "Press 'q' to quit",
                                (10, display.shape[0] - 10),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
                    cv2.imshow('D435i IR Left', display)

                    if cv2.waitKey(1) & 0xFF == ord('q'):
                        print("\n\nStopping...")
                        break

                if current_time - last_status_time >= 1.0:
                    hw_elapsed = timestamp - self.start_time if self.start_time else 0
                    fps_actual = self.frame_counter / hw_elapsed if hw_elapsed > 0 else 0
                    print(f"[{datetime.now().strftime('%H:%M:%S')}] "
                          f"Frames: {self.frame_counter} | "
                          f"IMU: {self._imu_count} | "
                          f"FPS: {fps_actual:.1f}", end='\r')
                    last_status_time = current_time

        except KeyboardInterrupt:
            print("\n\nStopping...")
        finally:
            self.stop()

    def stop(self):
        self.running = False

        if hasattr(self, '_motion_sensor') and self._motion_sensor:
            try:
                self._motion_sensor.stop()
                self._motion_sensor.close()
            except Exception:
                pass

        if self.pipeline:
            self.pipeline.stop()
        if self.show_display:
            cv2.destroyAllWindows()
        if self._tcp_client:
            self._tcp_client.close()
        if self._tcp_server:
            self._tcp_server.close()
        if self._imu_file:
            self._imu_file.close()

        print("\n" + "=" * 60)
        print("Streaming Complete".center(60))
        print("=" * 60)
        print(f"\nTotal IR frames captured: {self.frame_counter}")
        print(f"Total IMU samples: {self._imu_count}")
        print(f"\nLeft frames:  {self.left_dir}/")
        print(f"Right frames: {self.right_dir}/")
        print(f"Stereo index: {self.stereo_txt}")
        print(f"IMU data:     {self.imu_txt}")
        print()


def main():
    script_dir = os.path.dirname(os.path.abspath(__file__))
    project_root = os.path.dirname(script_dir)
    default_output = os.path.join(project_root, 'workspace', 'live_stream')

    parser = argparse.ArgumentParser(description='Stream D435i IR stereo + IMU + color for SLAM pipeline')
    parser.add_argument('--output', default=default_output)
    parser.add_argument('--width', type=int, default=640)
    parser.add_argument('--height', type=int, default=480)
    parser.add_argument('--fps', type=int, default=30)
    parser.add_argument('--max-frames', type=int, default=3000)
    parser.add_argument('--no-display', action='store_true')
    parser.add_argument('--unity-ip', default='0.0.0.0')
    parser.add_argument('--webcam-port', type=int, default=9996)

    args = parser.parse_args()

    streamer = RealSenseStreamer(
        output_dir=args.output,
        width=args.width,
        height=args.height,
        fps=args.fps,
        max_frames=args.max_frames,
        show_display=not args.no_display,
        unity_ip=args.unity_ip,
        webcam_port=args.webcam_port
    )

    streamer.stream()


if __name__ == "__main__":
    main()
