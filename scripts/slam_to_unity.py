#!/usr/bin/env python3
"""
SLAM to Unity bridge.
  9999 UDP — camera pose (JSON: {x, y, z, qx, qy, qz, qw})
  9998 TCP — map points (JSON batches)
  9997 TCP — semantic labels (JSON)
"""
import socket
import json
import time
import os
import threading
import argparse
import math
from datetime import datetime

class SLAMToUnityBridge:
    def __init__(self, slam_file, unity_ip="127.0.0.1", unity_port=9999, replay_mode=False, replay_speed=1.0, scale=1.0):
        if not os.path.isabs(slam_file):
            project_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
            self.slam_file = os.path.join(project_root, slam_file)
        else:
            self.slam_file = slam_file

        self.unity_ip = unity_ip
        self.unity_port = unity_port
        self.replay_mode = replay_mode
        self.replay_speed = replay_speed
        self.scale = scale
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        self.last_size = 0
        self.last_line_count = 0
        self.last_sent_pose = None
        self.poses_sent = 0
        self.start_time = None

    @staticmethod
    def _quat_rotate(qx, qy, qz, qw, vx, vy, vz):
        # v' = q * v * q_conj  (Hamilton product)
        t0 = 2.0 * (qy * vz - qz * vy)
        t1 = 2.0 * (qz * vx - qx * vz)
        t2 = 2.0 * (qx * vy - qy * vx)
        rx = vx + qw * t0 + (qy * t2 - qz * t1)
        ry = vy + qw * t1 + (qz * t0 - qx * t2)
        rz = vz + qw * t2 + (qx * t1 - qy * t0)
        return rx, ry, rz

    def parse_slam_pose(self, line):
        try:
            parts = line.strip().split()
            if len(parts) < 8:
                return None

            timestamp = float(parts[0])
            tx, ty, tz = float(parts[1]), float(parts[2]), float(parts[3])
            qx, qy, qz, qw = float(parts[4]), float(parts[5]), float(parts[6]), float(parts[7])

            if tx == 0.0 and ty == 0.0 and tz == 0.0:
                return None

            # File contains Twc (camera-in-world) — PoseCreator handles RH→LH conversion
            pose = {
                "x": tx * self.scale,
                "y": ty * self.scale,
                "z": tz * self.scale,
                "qx": qx,
                "qy": qy,
                "qz": qz,
                "qw": qw
            }

            return pose

        except (ValueError, IndexError) as e:
            print(f"Error parsing line: {e}")
            return None

    def send_to_unity(self, pose):
        try:
            message = json.dumps(pose).encode('utf-8')
            self.sock.sendto(message, (self.unity_ip, self.unity_port))
            self.poses_sent += 1
            return True
        except Exception as e:
            print(f"Error sending to Unity: {e}")
            return False

    def replay_all_poses(self, map_streamer=None):
        print("="*60)
        print("SLAM to Unity Bridge - REPLAY MODE".center(60))
        print("="*60)
        print(f"\nReading poses from: {self.slam_file}")
        print(f"Sending to: {self.unity_ip}:{self.unity_port}")
        print(f"Replay speed: {self.replay_speed}x")
        print("="*60)

        while not os.path.exists(self.slam_file):
            print(f"Waiting for {self.slam_file}...")
            time.sleep(1)

        with open(self.slam_file, 'r') as f:
            lines = [line.strip() for line in f.readlines() if line.strip() and not line.strip().startswith('#')]

        if not lines:
            print("Error: No poses found in file")
            return

        all_map_points = []
        last_map_sent = 0
        if map_streamer:
            all_map_points = map_streamer._read_points()
            if all_map_points:
                print(f"Loaded {len(all_map_points)} map points (will appear progressively)")

        print(f"\nFound {len(lines)} poses")
        print(f"Replaying trajectory to Unity...\n")

        self.start_time = time.time()
        first_timestamp = None

        try:
            for i, line in enumerate(lines):
                parts = line.strip().split()
                try:
                    timestamp = float(parts[0])
                except (ValueError, IndexError):
                    continue

                if first_timestamp is None:
                    first_timestamp = timestamp
                    replay_start = time.time()

                target_time = replay_start + (timestamp - first_timestamp) / self.replay_speed
                current_time = time.time()

                if current_time < target_time:
                    time.sleep(target_time - current_time)

                if all_map_points and map_streamer:
                    progress_frac = (i + 1) / len(lines)
                    target_points = int(progress_frac * len(all_map_points))
                    if target_points > last_map_sent:
                        new_points = all_map_points[last_map_sent:target_points]
                        map_streamer._send_points_incremental(
                            new_points, target_points, len(all_map_points))
                        last_map_sent = target_points

                pose_data = self.parse_slam_pose(line)
                if not pose_data:
                    continue

                if self.send_to_unity(pose_data):
                    if self.poses_sent == 1 or self.poses_sent % 50 == 0:
                        progress = (i + 1) / len(lines) * 100
                        print(f"[{datetime.now().strftime('%H:%M:%S')}] "
                              f"Progress: {progress:.1f}% | "
                              f"Sent {self.poses_sent}/{len(lines)} poses | "
                              f"Latest: x={pose_data['x']:.2f}, y={pose_data['y']:.2f}, z={pose_data['z']:.2f}")

            print(f"\nReplay complete! Sent {self.poses_sent} poses")
            self.print_statistics()

        except KeyboardInterrupt:
            print("\n\nReplay interrupted")
            self.print_statistics()

    def monitor_and_stream(self):
        print("="*60)
        print("SLAM to Unity Bridge - REAL-TIME MODE".center(60))
        print("="*60)
        print(f"\nMonitoring: {self.slam_file}")
        print(f"Sending to: {self.unity_ip}:{self.unity_port}")
        print(f"\nWaiting for SLAM data...")
        print("="*60)

        self.start_time = time.time()

        while not os.path.exists(self.slam_file):
            print(f"[{datetime.now().strftime('%H:%M:%S')}] Waiting for {self.slam_file}...")
            time.sleep(1)

        print(f"\nFound {self.slam_file}")
        print("Streaming poses to Unity...\n")

        try:
            while True:
                try:
                    if not os.path.exists(self.slam_file):
                        time.sleep(0.1)
                        continue

                    current_size = os.path.getsize(self.slam_file)

                    if current_size != self.last_size:
                        try:
                            with open(self.slam_file, 'r') as f:
                                lines = [line.strip() for line in f.readlines() if line.strip() and not line.strip().startswith('#')]

                            if lines:
                                last_line = lines[-1]
                                pose = self.parse_slam_pose(last_line)

                                if pose:
                                    pose_changed = (
                                        self.last_sent_pose is None or
                                        abs(pose['x'] - self.last_sent_pose['x']) > 0.001 or
                                        abs(pose['y'] - self.last_sent_pose['y']) > 0.001 or
                                        abs(pose['z'] - self.last_sent_pose['z']) > 0.001
                                    )

                                    if pose_changed:
                                        if self.send_to_unity(pose):
                                            self.last_sent_pose = pose.copy()
                                            if self.poses_sent == 1 or self.poses_sent % 30 == 0:
                                                print(f"[{datetime.now().strftime('%H:%M:%S')}] "
                                                      f"Sent {self.poses_sent} poses | "
                                                      f"Latest: x={pose['x']:.2f}, y={pose['y']:.2f}, z={pose['z']:.2f}")

                            self.last_size = current_size
                            self.last_line_count = len(lines) if lines else 0

                        except IOError:
                            time.sleep(0.01)
                            continue

                    # Poll at ~100Hz
                    time.sleep(0.01)

                except FileNotFoundError:
                    print(f"File disappeared: {self.slam_file}")
                    time.sleep(1)
                except Exception as e:
                    print(f"Error: {e}")
                    time.sleep(1)

        except KeyboardInterrupt:
            self.print_statistics()

    def print_statistics(self):
        if self.start_time:
            uptime = time.time() - self.start_time
            print("\n\n" + "="*60)
            print("Session Statistics".center(60))
            print("="*60)
            print(f"  Poses sent: {self.poses_sent}")
            print(f"  Uptime: {uptime:.1f} seconds")
            if uptime > 0:
                print(f"  Rate: {self.poses_sent / uptime:.1f} poses/sec")
            print("="*60)


class MapPointsStreamer:
    """MapPoints.txt → Unity TCP (port 9998), batched JSON."""

    BATCH_SIZE = 100

    def __init__(self, map_file, unity_ip="127.0.0.1", unity_port=9998, scale=1.0):
        if not os.path.isabs(map_file):
            project_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
            self.map_file = os.path.join(project_root, map_file)
        else:
            self.map_file = map_file

        self.unity_ip = unity_ip
        self.unity_port = unity_port
        self.scale = scale
        self._stop_event = threading.Event()
        self._last_mtime = 0
        self.batches_sent = 0
        self._client = None
        self._client_lock = threading.Lock()

    def _read_points(self):
        points = []
        try:
            with open(self.map_file, 'r') as f:
                for line in f:
                    line = line.strip()
                    if not line or line.startswith('#'):
                        continue
                    parts = line.split()
                    if len(parts) >= 3:
                        try:
                            points.append([float(parts[0]) * self.scale, float(parts[1]) * self.scale, float(parts[2]) * self.scale])
                        except ValueError:
                            pass
        except IOError:
            pass
        return points

    def _send_tcp(self, payload_bytes):
        with self._client_lock:
            if self._client is None:
                return False
            try:
                header = len(payload_bytes).to_bytes(4, byteorder='big')
                self._client.sendall(header + payload_bytes)
                return True
            except (BrokenPipeError, ConnectionResetError, OSError):
                print("[MapPoints] Unity disconnected")
                self._client = None
                return False

    def _send_points(self, points):
        total = len(points)
        if total == 0:
            return

        print(f"\n[MapPoints] Streaming {total} points to Unity via TCP...")
        n_batches = (total + self.BATCH_SIZE - 1) // self.BATCH_SIZE

        for i in range(n_batches):
            batch = points[i * self.BATCH_SIZE:(i + 1) * self.BATCH_SIZE]
            payload = json.dumps({
                "type": "mappoints",
                "batch_idx": i,
                "total_batches": n_batches,
                "total_points": total,
                "is_last": (i == n_batches - 1),
                "points": batch
            }).encode('utf-8')

            if not self._send_tcp(payload):
                print(f"[MapPoints] Send failed at batch {i}/{n_batches}")
                return

            self.batches_sent += 1

        print(f"[MapPoints] Done - sent {n_batches} batches ({total} points)")

    def _send_points_incremental(self, new_points, total_so_far, total_overall, is_first_chunk=False):
        if not new_points:
            return

        total_batches_overall = (total_overall + self.BATCH_SIZE - 1) // self.BATCH_SIZE
        n_batches = (len(new_points) + self.BATCH_SIZE - 1) // self.BATCH_SIZE
        start_batch_idx = (total_so_far - len(new_points)) // self.BATCH_SIZE
        for i in range(n_batches):
            batch = new_points[i * self.BATCH_SIZE:(i + 1) * self.BATCH_SIZE]
            global_idx = start_batch_idx + i
            payload = json.dumps({
                "type": "mappoints",
                "batch_idx": global_idx,
                "total_batches": total_batches_overall,
                "total_points": total_overall,
                "is_last": (total_so_far == total_overall and i == n_batches - 1),
                "points": batch
            }).encode('utf-8')

            if not self._send_tcp(payload):
                return

            self.batches_sent += 1

        pct = total_so_far * 100 // total_overall
        prev_pct = (total_so_far - len(new_points)) * 100 // total_overall
        if pct != prev_pct or total_so_far == total_overall:
            print(f"[MapPoints] {total_so_far}/{total_overall} points ({pct}%)")

    def _server_loop(self):
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind(("0.0.0.0", self.unity_port))
        server.listen(1)
        server.settimeout(1.0)

        print(f"[MapPoints] TCP server on port {self.unity_port}, waiting for Unity...")

        while not self._stop_event.is_set():
            try:
                client, addr = server.accept()
                client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                with self._client_lock:
                    self._client = client
                print(f"[MapPoints] Unity connected from {addr}")

                if os.path.exists(self.map_file):
                    self._last_mtime = os.path.getmtime(self.map_file)
                    points = self._read_points()
                    if points:
                        self._send_points(points)

                while not self._stop_event.is_set():
                    with self._client_lock:
                        if self._client is None:
                            break
                    if os.path.exists(self.map_file):
                        try:
                            mtime = os.path.getmtime(self.map_file)
                            if mtime != self._last_mtime:
                                self._last_mtime = mtime
                                points = self._read_points()
                                if points:
                                    self._send_points(points)
                        except Exception as e:
                            print(f"[MapPoints] Error: {e}")
                    time.sleep(1.0)

            except socket.timeout:
                continue
            except Exception as e:
                if not self._stop_event.is_set():
                    print(f"[MapPoints] Server error: {e}")

        server.close()

    def start(self):
        t = threading.Thread(target=self._server_loop, daemon=True, name="MapPointsStreamer")
        t.start()

    def stop(self):
        self._stop_event.set()
        with self._client_lock:
            if self._client:
                self._client.close()
                self._client = None

class SemanticStreamer:
    """semantic_map.json → Unity TCP (port 9997), length-prefixed JSON."""

    def __init__(self, semantic_file, unity_ip="0.0.0.0", unity_port=9997, scale=1.0):
        if not os.path.isabs(semantic_file):
            project_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
            self.semantic_file = os.path.join(project_root, semantic_file)
        else:
            self.semantic_file = semantic_file

        self.unity_ip = unity_ip
        self.unity_port = unity_port
        self.scale = scale
        self._stop_event = threading.Event()
        self._payload = None

    def _build_payload(self):
        if not os.path.exists(self.semantic_file):
            print(f"[Semantic] File not found: {self.semantic_file}")
            return False

        with open(self.semantic_file, 'r') as f:
            data = json.load(f)

        objects = data.get('objects', [])
        if not objects:
            print("[Semantic] No objects to send")
            return False

        payload_objects = []
        for obj in objects:
            pos = obj['position']
            payload_objects.append({
                "label": obj['label'],
                "x": pos[0] * self.scale,
                "y": pos[1] * self.scale,
                "z": pos[2] * self.scale,
                "confidence": obj['avg_confidence'],
                "count": obj['detection_count']
            })

        self._payload = json.dumps({
            "type": "semantic",
            "total": len(payload_objects),
            "objects": payload_objects
        }).encode('utf-8')

        print(f"[Semantic] Loaded {len(payload_objects)} objects from {self.semantic_file}")
        for obj in payload_objects:
            print(f"  {obj['label']:20s} ({obj['x']:6.2f}, {obj['y']:6.2f}, {obj['z']:6.2f}) "
                  f"conf:{obj['confidence']:.2f} seen:{obj['count']}x")
        return True

    def _server_loop(self):
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind((self.unity_ip, self.unity_port))
        server.listen(1)
        server.settimeout(1.0)

        print(f"[Semantic] TCP server on port {self.unity_port}, waiting for Unity...")

        while not self._stop_event.is_set():
            try:
                client, addr = server.accept()
                client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                print(f"[Semantic] Unity connected from {addr}")

                import struct
                header = struct.pack('>I', len(self._payload))
                client.sendall(header + self._payload)
                print(f"[Semantic] Sent {len(self._payload)} bytes to Unity")

                client.close()
            except socket.timeout:
                continue
            except Exception as e:
                if not self._stop_event.is_set():
                    print(f"[Semantic] Error: {e}")

        server.close()

    def start(self):
        if not self._build_payload():
            return
        t = threading.Thread(target=self._server_loop, daemon=True, name="SemanticStreamer")
        t.start()

    def stop(self):
        self._stop_event.set()


def main():
    parser = argparse.ArgumentParser(description='Stream ORB-SLAM3 poses to Unity via UDP')

    parser.add_argument('--slam-file', default=None)
    parser.add_argument('--ip', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=9999)
    parser.add_argument('--replay', action='store_true', help='Replay all poses from file sequentially')
    parser.add_argument('--speed', type=float, default=1.0)
    parser.add_argument('--map-file', default=None)
    parser.add_argument('--map-port', type=int, default=9998)
    parser.add_argument('--scale', type=float, default=1.0)
    parser.add_argument('--no-map', action='store_true')
    parser.add_argument('--semantic-map', default=None)
    parser.add_argument('--semantic-port', type=int, default=9997)

    args = parser.parse_args()

    if args.slam_file is None:
        args.slam_file = 'workspace/universal_realtime_pose.txt'

    bridge = SLAMToUnityBridge(
        slam_file=args.slam_file,
        unity_ip=args.ip,
        unity_port=args.port,
        replay_mode=args.replay,
        replay_speed=args.speed,
        scale=args.scale
    )

    map_streamer = None
    if not args.no_map:
        map_file = args.map_file if args.map_file else 'workspace/MapPoints.txt'
        map_streamer = MapPointsStreamer(
            map_file=map_file,
            unity_ip=args.ip,
            unity_port=args.map_port,
            scale=args.scale
        )
        print(f"[MapPoints] Streaming enabled → {args.ip}:{args.map_port}")

    semantic = None
    if args.semantic_map:
        semantic = SemanticStreamer(
            semantic_file=args.semantic_map,
            unity_ip="0.0.0.0",
            unity_port=args.semantic_port,
            scale=args.scale
        )
        semantic.start()

    try:
        if args.replay:
            bridge.replay_all_poses(map_streamer=map_streamer)
        else:
            if map_streamer:
                map_streamer.start()
            bridge.monitor_and_stream()
    finally:
        if map_streamer:
            map_streamer.stop()
        if semantic:
            semantic.stop()

if __name__ == "__main__":
    main()
