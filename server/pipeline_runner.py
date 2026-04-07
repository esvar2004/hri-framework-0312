"""Subprocess manager for pipeline phases."""

import os
import signal
import subprocess
import threading
import time

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


class PipelineRunner:

    # States that don't block new pipeline actions (no subprocess running)
    NON_BLOCKING_STATES = {"idle", "robot_active"}

    def __init__(self):
        self.state = "idle"
        self.current_session = None
        self.current_process = None
        self.log_lines = []
        self._log_lock = threading.Lock()
        self.live_bridge_pid = None
        self.live_streamer_pid = None

    def _is_busy(self):
        return self.state not in self.NON_BLOCKING_STATES

    def _append_log(self, line):
        with self._log_lock:
            self.log_lines.append(line)
            # Keep last 500 lines
            if len(self.log_lines) > 500:
                self.log_lines = self.log_lines[-500:]

    def get_logs(self, since=0):
        with self._log_lock:
            return self.log_lines[since:]

    def clear_logs(self):
        with self._log_lock:
            self.log_lines = []

    def list_recordings(self):
        recordings_dir = os.path.join(PROJECT_ROOT, "workspace", "recordings")
        if not os.path.isdir(recordings_dir):
            return []

        sessions = []
        for name in sorted(os.listdir(recordings_dir), reverse=True):
            session_path = os.path.join(recordings_dir, name)
            if not os.path.isdir(session_path):
                continue
            # Skip export directories (e.g. session_XXXX_3dgs)
            if name.endswith('_3dgs'):
                continue

            info = {"name": name, "path": f"workspace/recordings/{name}"}

            # Check what files exist
            info["has_stereo"] = os.path.exists(os.path.join(session_path, "stereo.txt"))
            info["has_poses"] = os.path.exists(os.path.join(session_path, "universal_realtime_pose.txt"))
            info["has_map_points"] = os.path.exists(os.path.join(session_path, "MapPoints.txt"))
            info["has_osa"] = os.path.exists(os.path.join(session_path, "slam_map.osa"))
            info["has_semantic"] = os.path.exists(os.path.join(session_path, "semantic_map.json"))
            info["has_room_memory"] = os.path.exists(os.path.join(session_path, "room_memory.json"))
            # 3DGS export produces a _3dgs/ directory with transforms.json
            export_dir = session_path + "_3dgs"
            info["has_3dgs"] = os.path.exists(os.path.join(export_dir, "transforms.json"))

            sessions.append(info)
        return sessions

    def _run_subprocess(self, cmd, phase_name):
        # Remember if robot was active so we can restore after subprocess finishes
        restore_robot = self.state == "robot_active"
        self.clear_logs()
        self._append_log(f"--- {phase_name} started ---")
        self._append_log(f"Command: {' '.join(cmd)}")

        try:
            self.current_process = subprocess.Popen(
                cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                cwd=PROJECT_ROOT,
                preexec_fn=os.setsid
            )

            for line in self.current_process.stdout:
                self._append_log(line.rstrip())

            self.current_process.wait()
            rc = self.current_process.returncode
            self._append_log(f"--- {phase_name} finished (exit code {rc}) ---")
            return rc == 0

        except Exception as e:
            self._append_log(f"ERROR: {e}")
            return False
        finally:
            self.current_process = None
            self.state = "robot_active" if restore_robot else "idle"

    def start_recording(self, duration=60):
        if self._is_busy():
            return False, f"Pipeline busy: {self.state}"

        self.state = "recording"
        cmd = ["python3", "scripts/realsense_recorder.py", "--duration", str(duration)]

        def run():
            self._run_subprocess(cmd, "Recording")

        t = threading.Thread(target=run, daemon=True)
        t.start()
        return True, "Recording started"

    def build_map(self, session_dir, speed=1.0):
        if self._is_busy():
            return False, f"Pipeline busy: {self.state}"

        self.state = "building_map"
        self.current_session = session_dir
        cmd = ["bash", "scripts/launch_replay.sh", session_dir, "--speed", str(speed)]

        def run():
            self._run_subprocess(cmd, "Map Building")

        t = threading.Thread(target=run, daemon=True)
        t.start()
        return True, "Map building started"

    def detect_objects(self, session_dir, confidence=0.5, min_detections=5):
        if self._is_busy():
            return False, f"Pipeline busy: {self.state}"

        self.state = "detecting"
        self.current_session = session_dir
        cmd = [
            "python3", "scripts/label_map_points.py", session_dir,
            "--poses", os.path.join(session_dir, "universal_realtime_pose.txt"),
            "--map-points", os.path.join(session_dir, "MapPoints.txt"),
            "--confidence", str(confidence),
            "--min-detections", str(min_detections),
        ]

        def run():
            self._run_subprocess(cmd, "Object Detection")

        t = threading.Thread(target=run, daemon=True)
        t.start()
        return True, "Object detection started"

    def export_3dgs(self, session_dir, every=10):
        if self._is_busy():
            return False, f"Pipeline busy: {self.state}"

        self.state = "exporting_3dgs"
        self.current_session = session_dir
        cmd = [
            "python3", "scripts/export_for_3dgs.py", session_dir,
            "--poses", os.path.join(session_dir, "universal_realtime_pose.txt"),
            "--every", str(every),
        ]

        def run():
            self._run_subprocess(cmd, "3DGS Export")

        t = threading.Thread(target=run, daemon=True)
        t.start()
        return True, f"3DGS export started (every {every}th frame)"

    def go_live(self, session_dir, prime_skip=17, scale=1.0, unity_ip="192.168.64.1"):
        if self._is_busy():
            return False, f"Pipeline busy: {self.state}"

        self.state = "going_live"
        self.current_session = session_dir
        cmd = [
            "bash", "scripts/launch.sh", session_dir,
            "--prime-skip", str(prime_skip),
            "--scale", str(scale),
            "--unity-ip", unity_ip
        ]

        def run():
            self._run_subprocess(cmd, "Go Live")

        t = threading.Thread(target=run, daemon=True)
        t.start()
        return True, f"Going live with prime-skip={prime_skip}"

    def stop_live(self):
        self.stop_current()
        # Also kill any lingering processes
        subprocess.run(["pkill", "-9", "-f", "slam_to_unity"], capture_output=True)
        subprocess.run(["pkill", "-9", "-f", "realsense_streamer"], capture_output=True)
        subprocess.run(
            ["docker", "exec", "orbslam3-python", "bash", "-c",
             "pkill -f slam_processor_realsense || true"],
            capture_output=True
        )
        self._append_log("Live session stopped.")

    def stop_current(self):
        if self.current_process and self.current_process.poll() is None:
            try:
                os.killpg(os.getpgid(self.current_process.pid), signal.SIGTERM)
                self._append_log("--- Process terminated by user ---")
            except Exception:
                pass
        self.state = "idle"

    def get_status(self):
        return {
            "state": self.state,
            "session": self.current_session,
            "log_count": len(self.log_lines)
        }
