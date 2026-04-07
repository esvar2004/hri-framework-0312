"""TCP client → Unity RobotCommandListener (port 9995). Protocol: [4-byte length][JSON]."""

import json
import socket
import struct
import threading
import time


class RobotCommander:

    def __init__(self, host="192.168.64.1", port=9995):
        self.host = host
        self.port = port
        self._stop_event = threading.Event()
        self._sock = None
        self._sock_lock = threading.Lock()
        self._status_callbacks = []
        self._connect_thread = None

    def _connect(self):
        while not self._stop_event.is_set():
            try:
                sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                sock.settimeout(5.0)
                sock.connect((self.host, self.port))
                sock.settimeout(None)
                with self._sock_lock:
                    self._sock = sock
                print(f"[RobotCmd] Connected to Unity at {self.host}:{self.port}")

                self._read_status(sock)

                with self._sock_lock:
                    self._sock = None
                print("[RobotCmd] Unity disconnected, reconnecting...")
            except (ConnectionRefusedError, OSError, socket.timeout):
                pass

            if not self._stop_event.is_set():
                time.sleep(2)

    def _send_tcp(self, payload_dict):
        data = json.dumps(payload_dict).encode('utf-8')
        with self._sock_lock:
            if self._sock is None:
                return False
            try:
                header = struct.pack('>I', len(data))
                self._sock.sendall(header + data)
                return True
            except (BrokenPipeError, ConnectionResetError, OSError):
                print("[RobotCmd] Send failed, Unity disconnected")
                self._sock = None
                return False

    def _read_status(self, sock):
        try:
            while not self._stop_event.is_set():
                header = self._read_exact(sock, 4)
                if header is None:
                    break
                length = struct.unpack('>I', header)[0]
                if length <= 0 or length > 1_000_000:
                    break
                data = self._read_exact(sock, length)
                if data is None:
                    break
                msg = json.loads(data.decode('utf-8'))
                for cb in self._status_callbacks:
                    cb(msg)
        except Exception:
            pass

    def _read_exact(self, sock, n):
        buf = b''
        while len(buf) < n:
            try:
                chunk = sock.recv(n - len(buf))
                if not chunk:
                    return None
                buf += chunk
            except (socket.timeout, OSError):
                return None
        return buf

    def on_status(self, callback):
        self._status_callbacks.append(callback)

    def send_command(self, command, **kwargs):
        msg = {"type": "robot_command", "command": command, **kwargs}
        ok = self._send_tcp(msg)
        if ok:
            print(f"[RobotCmd] Sent: {command} {kwargs}")
        else:
            print(f"[RobotCmd] Failed to send (no Unity connection): {command}")
        return ok

    def move_to(self, x, y, z, label=None):
        cmd = {"x": x, "y": y, "z": z}
        if label:
            cmd["label"] = label
        return self.send_command("move_to", **cmd)

    def look_at(self, x, y, z):
        return self.send_command("look_at", x=x, y=y, z=z)

    @property
    def is_connected(self):
        with self._sock_lock:
            return self._sock is not None

    def start(self):
        self._connect_thread = threading.Thread(
            target=self._connect, daemon=True, name="RobotCommander"
        )
        self._connect_thread.start()

    def stop(self):
        self._stop_event.set()
        with self._sock_lock:
            if self._sock:
                self._sock.close()
                self._sock = None
