#!/usr/bin/env python3
"""Replay a recorded D435i session into workspace/live_stream/ at real-time rate."""
import os
import sys
import time
import argparse
import shutil
import socket
import cv2
import numpy as np
from datetime import datetime


class RealSenseReplay:
    def __init__(self, recording_dir, output_dir=None, speed=1.0,
                 unity_color=False, unity_ip="127.0.0.1", webcam_port=9996):
        self.recording_dir = recording_dir
        self.speed = speed
        self.unity_color = unity_color
        self.unity_ip = unity_ip
        self.webcam_port = webcam_port

        self.src_stereo_txt = os.path.join(recording_dir, 'stereo.txt')
        self.src_imu_txt = os.path.join(recording_dir, 'imu.txt')
        self.src_color_video = os.path.join(recording_dir, 'color.mp4')

        if output_dir is None:
            script_dir = os.path.dirname(os.path.abspath(__file__))
            project_root = os.path.dirname(script_dir)
            output_dir = os.path.join(project_root, 'workspace', 'live_stream')
        self.output_dir = output_dir
        self.dst_left_dir = os.path.join(output_dir, 'left')
        self.dst_right_dir = os.path.join(output_dir, 'right')
        self.dst_stereo_txt = os.path.join(output_dir, 'stereo.txt')
        self.dst_imu_txt = os.path.join(output_dir, 'imu.txt')

        self.frames_played = 0
        self.imu_played = 0

        self._tcp_server = None
        self._tcp_client = None

    def validate(self):
        if not os.path.isdir(self.recording_dir):
            print(f"ERROR: Recording directory not found: {self.recording_dir}")
            return False
        if not os.path.exists(self.src_stereo_txt):
            print(f"ERROR: stereo.txt not found in {self.recording_dir}")
            return False

        src_left = os.path.join(self.recording_dir, 'left')
        src_right = os.path.join(self.recording_dir, 'right')
        if not os.path.isdir(src_left) or not os.path.isdir(src_right):
            print(f"ERROR: left/ and right/ directories not found in {self.recording_dir}")
            return False

        return True

    def load_data(self):
        self.stereo_entries = []
        with open(self.src_stereo_txt, 'r') as f:
            for line in f:
                line = line.strip()
                if not line or line.startswith('#'):
                    continue
                parts = line.split()
                if len(parts) >= 3:
                    ts = float(parts[0])
                    left_path = os.path.join(self.recording_dir, parts[1])
                    right_path = os.path.join(self.recording_dir, parts[2])
                    self.stereo_entries.append((ts, left_path, right_path, parts[1], parts[2]))

        # imu.txt is optional — older recordings may not have it
        self.imu_entries = []
        if os.path.exists(self.src_imu_txt):
            with open(self.src_imu_txt, 'r') as f:
                for line in f:
                    line = line.strip()
                    if not line or line.startswith('#'):
                        continue
                    parts = line.split()
                    if len(parts) >= 7:
                        ts = float(parts[0])
                        self.imu_entries.append((ts, line))
        else:
            print("  (No imu.txt found — replaying stereo-only)")

        if not self.stereo_entries:
            print("ERROR: No stereo frames found in recording")
            return False

        first_ts = self.stereo_entries[0][0]
        last_ts = self.stereo_entries[-1][0]
        duration = last_ts - first_ts

        print(f"  Stereo frames: {len(self.stereo_entries)}")
        print(f"  IMU samples: {len(self.imu_entries)}")
        print(f"  Duration: {duration:.1f}s")
        print(f"  Time range: {first_ts:.3f} → {last_ts:.3f}")

        return True

    def setup_output(self):
        if os.path.exists(self.output_dir):
            shutil.rmtree(self.output_dir)

        os.makedirs(self.dst_left_dir, exist_ok=True)
        os.makedirs(self.dst_right_dir, exist_ok=True)

        with open(self.dst_stereo_txt, 'w') as f:
            f.write("# timestamp left_image right_image\n")

        with open(self.dst_imu_txt, 'w') as f:
            f.write("# timestamp gx gy gz ax ay az\n")

    def _start_tcp_server(self):
        self._tcp_server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._tcp_server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._tcp_server.bind((self.unity_ip, self.webcam_port))
        self._tcp_server.listen(1)
        self._tcp_server.setblocking(False)
        print(f"  Color TCP server on {self.unity_ip}:{self.webcam_port}")

    def _send_color_frame(self, frame):
        if self._tcp_client is None:
            try:
                self._tcp_client, addr = self._tcp_server.accept()
                self._tcp_client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                print(f"  Unity connected from {addr}")
            except BlockingIOError:
                return

        try:
            _, jpeg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
            data = jpeg.tobytes()
            header = len(data).to_bytes(4, byteorder='big')
            self._tcp_client.sendall(header + data)
        except (BrokenPipeError, ConnectionResetError, OSError):
            print("  Unity disconnected, waiting for reconnect...")
            self._tcp_client.close()
            self._tcp_client = None

    def replay(self):
        print("=" * 60)
        print("RealSense D435i Replay".center(60))
        print("=" * 60)
        print(f"\n  Recording: {self.recording_dir}")
        print(f"  Output:    {self.output_dir}")
        print(f"  Speed:     {self.speed}x")

        if not self.validate():
            return
        if not self.load_data():
            return

        self.setup_output()

        color_cap = None
        use_ir_as_color = False
        if self.unity_color:
            if os.path.exists(self.src_color_video):
                color_cap = cv2.VideoCapture(self.src_color_video)
                self._start_tcp_server()
                print(f"  Color replay: {self.src_color_video}")
            else:
                use_ir_as_color = True
                self._start_tcp_server()
                print(f"  No color.mp4 found — streaming left IR frames to Unity")

        print(f"\nReplaying {len(self.stereo_entries)} frames...")
        print("Press Ctrl+C to stop\n")
        print("=" * 60)

        first_frame_ts = self.stereo_entries[0][0]
        wall_start = time.time()
        imu_idx = 0
        last_status = wall_start

        imu_out = open(self.dst_imu_txt, 'a')

        try:
            for i, (ts, src_left, src_right, rel_left, rel_right) in enumerate(self.stereo_entries):
                frame_offset = (ts - first_frame_ts) / self.speed
                target_wall = wall_start + frame_offset

                while imu_idx < len(self.imu_entries) and self.imu_entries[imu_idx][0] <= ts:
                    imu_out.write(self.imu_entries[imu_idx][1] + "\n")
                    self.imu_played += 1
                    imu_idx += 1

                    if self.imu_played % 100 == 0:
                        imu_out.flush()

                now = time.time()
                sleep_time = target_wall - now
                if sleep_time > 0:
                    time.sleep(sleep_time)

                fname = f"{self.frames_played:06d}.png"

                left_img = cv2.imread(src_left, cv2.IMREAD_GRAYSCALE)
                right_img = cv2.imread(src_right, cv2.IMREAD_GRAYSCALE)

                if left_img is None or right_img is None:
                    continue

                cv2.imwrite(os.path.join(self.dst_left_dir, fname), left_img)
                cv2.imwrite(os.path.join(self.dst_right_dir, fname), right_img)

                with open(self.dst_stereo_txt, 'a') as f:
                    f.write(f"{ts:.6f} left/{fname} right/{fname}\n")

                self.frames_played += 1

                if color_cap and color_cap.isOpened():
                    ret, color_frame = color_cap.read()
                    if ret:
                        self._send_color_frame(color_frame)
                elif use_ir_as_color and left_img is not None:
                    color_frame = cv2.cvtColor(left_img, cv2.COLOR_GRAY2BGR)
                    self._send_color_frame(color_frame)

                now = time.time()
                if now - last_status >= 1.0:
                    elapsed = now - wall_start
                    pct = (i + 1) / len(self.stereo_entries) * 100
                    fps = self.frames_played / elapsed if elapsed > 0 else 0
                    print(f"[{pct:5.1f}%] Frames: {self.frames_played}/{len(self.stereo_entries)} | "
                          f"IMU: {self.imu_played} | "
                          f"FPS: {fps:.1f} | "
                          f"Elapsed: {elapsed:.1f}s", end='\r')
                    last_status = now

        except KeyboardInterrupt:
            print("\n\nReplay interrupted.")
        finally:
            while imu_idx < len(self.imu_entries):
                imu_out.write(self.imu_entries[imu_idx][1] + "\n")
                self.imu_played += 1
                imu_idx += 1
            imu_out.close()

            if color_cap:
                color_cap.release()
            if self._tcp_client:
                self._tcp_client.close()
            if self._tcp_server:
                self._tcp_server.close()

        elapsed = time.time() - wall_start

        print("\n\n" + "=" * 60)
        print("Replay Complete".center(60))
        print("=" * 60)
        print(f"\n  Frames replayed: {self.frames_played}/{len(self.stereo_entries)}")
        print(f"  IMU samples:     {self.imu_played}/{len(self.imu_entries)}")
        print(f"  Wall time:       {elapsed:.1f}s")
        print(f"  Effective FPS:   {self.frames_played / elapsed:.1f}" if elapsed > 0 else "")
        print(f"\n  Output in: {self.output_dir}/")
        print()


def main():
    script_dir = os.path.dirname(os.path.abspath(__file__))
    project_root = os.path.dirname(script_dir)
    default_output = os.path.join(project_root, 'workspace', 'live_stream')

    parser = argparse.ArgumentParser(description='Replay recorded D435i session through SLAM pipeline')
    parser.add_argument('recording_dir', help='Path to recorded session directory')
    parser.add_argument('--output', default=default_output)
    parser.add_argument('--speed', type=float, default=1.0)
    parser.add_argument('--unity', action='store_true', help='Stream color frames to Unity via TCP')
    parser.add_argument('--port', type=int, default=9996)
    parser.add_argument('--ip', default='0.0.0.0')

    args = parser.parse_args()

    replay = RealSenseReplay(
        recording_dir=args.recording_dir,
        output_dir=args.output,
        speed=args.speed,
        unity_color=args.unity,
        unity_ip=args.ip,
        webcam_port=args.port
    )
    replay.replay()


if __name__ == "__main__":
    main()
