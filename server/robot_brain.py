import json
import math
import os
import re

import httpx


OLLAMA_URL = os.environ.get("OLLAMA_URL", "http://localhost:11434")
OLLAMA_MODEL = os.environ.get("OLLAMA_MODEL", "llama3.2:3b")

SYSTEM_PROMPT = """You are a friendly robot navigating a 3D-scanned room. You can see and move to objects that have been detected in the scene.

The room contains these objects with their 3D positions (in meters):
{room_memory}

Available actions you can take:
- "go_to" — Move to a specific object. Use the exact label from the object list.
- "look_at" — Rotate to face an object without moving.
- "describe" — Describe the room layout or a specific area. Use spatial reasoning based on coordinates.
- "list_objects" — List all objects you can see.

Rules:
- Always refer to objects from the list above. (e.g. "chair_1", not "chair").
- For spatial questions, reason about object positions: X is left/right, Y is up/down, Z is forward/back.
- Be conversational, concise (1-3 sentences), and helpful.
- If you can't understand the command, ask for clarification.

{operator_context}

You MUST respond with ONLY valid JSON, no other text before or after:
{{"speech": "Your response to the user", "action": "go_to" | "look_at" | "describe" | "list_objects" | null, "target": "object_label" | null}}"""


RE_COME_TO_ME = re.compile(
    r'\b(come\s+(to\s+me|here|over)|over\s+here|get\s+over\s+here)\b', re.I
)
RE_GAZE_OBJECT = re.compile(
    r'\b(go\s+to\s+what\s+i.?m\s+looking\s+at'
    r'|move\s+to\s+what\s+i.?m\s+looking\s+at'
    r'|what\s+i.?m\s+(facing|looking\s+at|staring\s+at)'
    r'|the\s+thing\s+i.?m\s+looking\s+at'
    r'|where\s+i.?m\s+looking\s+at'  # "go where I'm looking at" implies object
    r'|object\s+i.?m\s+looking\s+at)\b', re.I
)
RE_GAZE_POINT = re.compile(
    r'\b(go\s+where\s+i.?m\s+looking'
    r'|move\s+where\s+i.?m\s+looking'
    r'|where\s+i.?m\s+(pointing|facing|looking))\b', re.I
)
RE_LOOK_AT = re.compile(r'\b(look\s+at|face|turn\s+to)\b', re.I)


class RobotBrain:

    def __init__(self, room_memory_path):
        self.room_memory = {}
        self.conversation_history = []
        self.operator_pose = None
        self.session_dir = os.path.dirname(room_memory_path)
        self._pending_disambiguation = None

        if os.path.exists(room_memory_path):
            with open(room_memory_path, 'r') as f:
                self.room_memory = json.load(f)
            print(f"[Brain] Loaded {len(self.room_memory)} objects from {room_memory_path}")
        else:
            print(f"[Brain] WARNING: room_memory not found at {room_memory_path}")

        if self.room_memory:
            self._floor_y = min(c["y"] for c in self.room_memory.values())
        else:
            self._floor_y = 0.0

        self._type_to_labels = {}
        for label in self.room_memory:
            base = label.rsplit('_', 1)[0]
            self._type_to_labels.setdefault(base, []).append(label)

        print(f"[Brain] Using Ollama model: {OLLAMA_MODEL} at {OLLAMA_URL}")

    def _get_objects_in_view(self, pose, cone_dot=0.5):
        # cone_dot=0.5 → ~60-degree cone
        results = []
        for label, coords in self.room_memory.items():
            dx = coords["x"] - pose["x"]
            dy = coords["y"] - pose["y"]
            dz = coords["z"] - pose["z"]
            dist = math.sqrt(dx*dx + dy*dy + dz*dz)
            if dist < 0.1:
                continue
            dot = (dx * pose["fx"] + dy * pose["fy"] + dz * pose["fz"]) / dist
            if dot > cone_dot:
                results.append((label, dist, dot))
        results.sort(key=lambda x: -x[2])
        return results

    def _read_operator_pose(self):
        pose_file = os.path.join(self.session_dir, "live_pose.txt")
        if not os.path.exists(pose_file):
            return None
        try:
            with open(pose_file, 'r') as f:
                lines = [l.strip() for l in f.readlines() if l.strip() and not l.startswith('#')]
            if not lines:
                return None
            parts = lines[-1].split()
            if len(parts) < 7:
                return None
            tx, ty, tz = float(parts[1]), float(parts[2]), float(parts[3])
            qx, qy, qz, qw = float(parts[4]), float(parts[5]), float(parts[6]), float(parts[7])
            # Forward in world frame = rotation * (0, 0, -1)
            fx = -2.0 * (qx * qz + qw * qy)
            fy = -2.0 * (qy * qz - qw * qx)
            fz = -(1.0 - 2.0 * (qx * qx + qy * qy))
            return {"x": tx, "y": ty, "z": tz, "fx": fx, "fy": fy, "fz": fz}
        except Exception:
            return None

    def _get_operator_context(self):
        pose = self._read_operator_pose()
        if pose is None:
            return ""

        objects_in_view = self._get_objects_in_view(pose)

        if not objects_in_view:
            return f"Operator position: ({pose['x']:.2f}, {pose['y']:.2f}, {pose['z']:.2f}). No objects in operator's current view."

        view_list = ", ".join(f"{o[0]} ({o[1]:.1f}m away)" for o in objects_in_view[:5])
        return (
            f"Operator position: ({pose['x']:.2f}, {pose['y']:.2f}, {pose['z']:.2f}). "
            f"The operator is currently looking at: {view_list}. "
            f"The first object listed is most directly in their line of sight."
        )

    def _build_system_prompt(self):
        memory_str = json.dumps(self.room_memory, indent=2)
        operator_context = self._get_operator_context()
        return SYSTEM_PROMPT.format(room_memory=memory_str, operator_context=operator_context)

    def _nearest_neighbor(self, label):
        pos = self.room_memory[label]
        best_label, best_dist = None, float('inf')
        for other, opos in self.room_memory.items():
            if other == label:
                continue
            d = math.sqrt(
                (pos["x"] - opos["x"])**2 +
                (pos["y"] - opos["y"])**2 +
                (pos["z"] - opos["z"])**2
            )
            if d < best_dist:
                best_dist, best_label = d, other
        return best_label, best_dist

    def _describe_candidate(self, label):
        neighbor, dist = self._nearest_neighbor(label)
        if neighbor:
            return f"{label} (near {neighbor}, {dist:.1f}m away)"
        return label

    def _try_intercept(self, text):
        result = self._try_resolve_disambiguation(text)
        if result is not None:
            return result

        result = self._try_come_to_me(text)
        if result is not None:
            return result

        result = self._try_gaze_object(text)
        if result is not None:
            return result

        result = self._try_gaze_point(text)
        if result is not None:
            return result

        result = self._try_disambiguation(text)
        if result is not None:
            return result

        return None

    def _try_resolve_disambiguation(self, text):
        if self._pending_disambiguation is None:
            return None

        pending = self._pending_disambiguation
        candidates = pending["candidates"]
        action = pending["action"]
        text_lower = text.lower().strip()

        matched_label = None

        for label in candidates:
            if label.lower() in text_lower:
                matched_label = label
                break

        if not matched_label:
            ordinals = {"first": 0, "second": 1, "third": 2, "1": 0, "2": 1, "3": 2}
            for word, idx in ordinals.items():
                if word in text_lower and idx < len(candidates):
                    matched_label = candidates[idx]
                    break

        if not matched_label:
            for label in candidates:
                neighbor, _ = self._nearest_neighbor(label)
                if neighbor and neighbor.lower().replace('_', ' ') in text_lower:
                    matched_label = label
                    break
                # Also check base type of neighbor ("near the chair" matches "chair_1")
                if neighbor:
                    neighbor_base = neighbor.rsplit('_', 1)[0]
                    if neighbor_base in text_lower:
                        matched_label = label
                        break

        self._pending_disambiguation = None

        if matched_label:
            pos = self.room_memory[matched_label]
            return {
                "speech": f"Got it, heading to {matched_label}!",
                "action": action,
                "target": matched_label,
                "position": pos
            }

        return None

    def _try_disambiguation(self, text):
        text_lower = text.lower()

        action = "go_to"
        if RE_LOOK_AT.search(text):
            action = "look_at"

        for base_type, labels in self._type_to_labels.items():
            if len(labels) < 2:
                continue

            if not re.search(r'\b' + re.escape(base_type) + r'\b', text_lower):
                continue

            specific_mentioned = any(
                re.search(r'\b' + re.escape(l.lower()) + r'\b', text_lower)
                for l in labels
            )
            if specific_mentioned:
                continue

            sorted_labels = sorted(labels)
            descriptions = [
                f"  {i+1}. {self._describe_candidate(l)}"
                for i, l in enumerate(sorted_labels)
            ]
            desc_str = "\n".join(descriptions)
            speech = f"I see {len(sorted_labels)} {base_type}s:\n{desc_str}\nWhich one?"

            self._pending_disambiguation = {
                "candidates": sorted_labels,
                "action": action,
                "base_type": base_type
            }

            return {
                "speech": speech,
                "action": None,
                "target": None,
                "position": None
            }

        return None

    def _try_come_to_me(self, text):
        if not RE_COME_TO_ME.search(text):
            return None

        pose = self._read_operator_pose()
        if pose is None:
            return {
                "speech": "I can't find your position right now. Make sure live tracking is running.",
                "action": None, "target": None, "position": None
            }

        return {
            "speech": "On my way to you!",
            "action": "go_to",
            "target": "operator",
            "position": {"x": pose["x"], "y": pose["y"], "z": pose["z"]}
        }

    def _try_gaze_object(self, text):
        if not RE_GAZE_OBJECT.search(text):
            return None

        pose = self._read_operator_pose()
        if pose is None:
            return {
                "speech": "I can't determine where you're looking. Make sure live tracking is running.",
                "action": None, "target": None, "position": None
            }

        objects_in_view = self._get_objects_in_view(pose)
        if not objects_in_view:
            return {
                "speech": "I don't see any objects in the direction you're looking.",
                "action": None, "target": None, "position": None
            }

        label, dist, _ = objects_in_view[0]
        return {
            "speech": f"Going to {label}, the object you're looking at ({dist:.1f}m away)!",
            "action": "go_to",
            "target": label,
            "position": self.room_memory[label]
        }

    def _try_gaze_point(self, text):
        # Projects gaze ray onto floor plane (y = floor_y)
        if not RE_GAZE_POINT.search(text):
            return None

        pose = self._read_operator_pose()
        if pose is None:
            return {
                "speech": "I can't determine where you're looking. Make sure live tracking is running.",
                "action": None, "target": None, "position": None
            }

        fx, fy, fz = pose["fx"], pose["fy"], pose["fz"]
        px, py, pz = pose["x"], pose["y"], pose["z"]

        if abs(fy) > 1e-6:
            t = (self._floor_y - py) / fy
            if t > 0:
                gx = px + t * fx
                gz = pz + t * fz
                # Clamp to reasonable distance
                dist = math.sqrt((gx - px)**2 + (gz - pz)**2)
                if dist > 10.0:
                    scale = 10.0 / dist
                    gx = px + (gx - px) * scale
                    gz = pz + (gz - pz) * scale
                return {
                    "speech": f"Moving to the point you're looking at ({gx:.1f}, {self._floor_y:.1f}, {gz:.1f}).",
                    "action": "go_to",
                    "target": None,
                    "position": {"x": gx, "y": self._floor_y, "z": gz}
                }

        # fallback: project 3m forward
        gx = px + 3.0 * fx
        gz = pz + 3.0 * fz
        return {
            "speech": f"Moving to the point you're facing ({gx:.1f}, {py:.1f}, {gz:.1f}).",
            "action": "go_to",
            "target": None,
            "position": {"x": gx, "y": py, "z": gz}
        }

    def _extract_json(self, text):
        text = text.strip()

        try:
            return json.loads(text)
        except json.JSONDecodeError:
            pass

        match = re.search(r'\{[^{}]*"speech"[^{}]*\}', text, re.DOTALL)
        if match:
            try:
                return json.loads(match.group())
            except json.JSONDecodeError:
                pass

        match = re.search(r'\{.*\}', text, re.DOTALL)
        if match:
            try:
                return json.loads(match.group())
            except json.JSONDecodeError:
                pass

        return None

    def process(self, user_message):
        intercepted = self._try_intercept(user_message)
        if intercepted is not None:
            self.conversation_history.append({"role": "user", "content": user_message})
            self.conversation_history.append({"role": "assistant", "content": json.dumps(intercepted)})
            return intercepted

        self.conversation_history.append({
            "role": "user",
            "content": user_message
        })

        try:
            messages = [
                {"role": "system", "content": self._build_system_prompt()}
            ] + self.conversation_history

            response = httpx.post(
                f"{OLLAMA_URL}/api/chat",
                json={
                    "model": OLLAMA_MODEL,
                    "messages": messages,
                    "stream": False,
                    "options": {
                        "temperature": 0.3,
                        "num_predict": 300
                    },
                    "format": "json"
                },
                timeout=60.0
            )
            response.raise_for_status()

            reply_text = response.json()["message"]["content"].strip()

            result = self._extract_json(reply_text)

            if result is None:
                self.conversation_history.append({
                    "role": "assistant",
                    "content": reply_text
                })
                return {
                    "speech": reply_text,
                    "action": None,
                    "target": None,
                    "position": None
                }

            self.conversation_history.append({
                "role": "assistant",
                "content": json.dumps(result)
            })

            if result.get("target") and result["target"] in self.room_memory:
                result["position"] = self.room_memory[result["target"]]
            else:
                result["position"] = None

            return result

        except Exception as e:
            print(f"[Brain] Error: {e}")
            return {
                "speech": f"Sorry, I encountered an error: {str(e)}",
                "action": None,
                "target": None,
                "position": None
            }

    def reset_conversation(self):
        self.conversation_history = []
        self._pending_disambiguation = None
