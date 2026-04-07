"""
FastAPI server — unified control panel for SLAM pipeline + robot chat.
Run: uvicorn server.app:app --host 0.0.0.0 --port 8080
"""

import asyncio
import csv
import json
import os
import time
import uuid

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

from .robot_brain import RobotBrain
from .robot_commander import RobotCommander
from .pipeline_runner import PipelineRunner
from .mjpeg_server import router as mjpeg_router, start_receiver

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
STATIC_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "static")
LATENCY_LOG = os.path.join(PROJECT_ROOT, "workspace", "chat_latency.csv")

def _log_latency(session, message_id, action_type, target, latency_s):
    file_exists = os.path.exists(LATENCY_LOG)
    with open(LATENCY_LOG, "a", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["session", "message_id", "action_type", "target", "latency_s"])
        if not file_exists:
            w.writeheader()
        w.writerow({"session": session or "", "message_id": message_id,
                    "action_type": action_type or "none", "target": target or "",
                    "latency_s": round(latency_s, 4)})

app = FastAPI(title="SLAM Robot Control Panel")

pipeline = PipelineRunner()
commander = RobotCommander(host="192.168.64.1", port=9995)
brain = None  # initialized when a session is loaded
active_session = None

commander.start()
start_receiver()
app.include_router(mjpeg_router)


class RecordRequest(BaseModel):
    duration: int = 60

class BuildMapRequest(BaseModel):
    session: str
    speed: float = 1.0

class DetectRequest(BaseModel):
    session: str
    confidence: float = 0.5
    min_detections: int = 5

class Export3DGSRequest(BaseModel):
    session: str
    every: int = 10

class GoLiveRequest(BaseModel):
    session: str
    prime_skip: int = 17
    scale: float = 1.0

class LaunchRobotRequest(BaseModel):
    session: str

class ChatRequest(BaseModel):
    message: str


app.mount("/static", StaticFiles(directory=STATIC_DIR), name="static")

@app.get("/")
async def index():
    return FileResponse(os.path.join(STATIC_DIR, "index.html"))


@app.get("/api/recordings")
async def list_recordings():
    return pipeline.list_recordings()

@app.post("/api/pipeline/record")
async def start_recording(req: RecordRequest):
    ok, msg = pipeline.start_recording(req.duration)
    return {"ok": ok, "message": msg}

@app.post("/api/pipeline/build-map")
async def build_map(req: BuildMapRequest):
    ok, msg = pipeline.build_map(req.session, req.speed)
    return {"ok": ok, "message": msg}

@app.post("/api/pipeline/detect-objects")
async def detect_objects(req: DetectRequest):
    ok, msg = pipeline.detect_objects(req.session, req.confidence, req.min_detections)
    return {"ok": ok, "message": msg}

@app.post("/api/pipeline/export-3dgs")
async def export_3dgs(req: Export3DGSRequest):
    ok, msg = pipeline.export_3dgs(req.session, req.every)
    return {"ok": ok, "message": msg}

@app.post("/api/pipeline/go-live")
async def go_live(req: GoLiveRequest):
    ok, msg = pipeline.go_live(req.session, req.prime_skip, req.scale)
    return {"ok": ok, "message": msg}

@app.post("/api/pipeline/stop")
async def stop_pipeline():
    pipeline.stop_current()
    return {"ok": True, "message": "Stopped"}

@app.post("/api/pipeline/stop-live")
async def stop_live():
    pipeline.stop_live()
    return {"ok": True, "message": "Live session stopped"}

@app.get("/api/pipeline/status")
async def pipeline_status():
    status = pipeline.get_status()
    status["robot_connected"] = commander.is_connected
    return status

@app.get("/api/pipeline/logs")
async def pipeline_logs(since: int = 0):
    return {"lines": pipeline.get_logs(since)}


@app.post("/api/robot/launch")
async def launch_robot(req: LaunchRobotRequest):
    global brain, active_session

    session_path = os.path.join(PROJECT_ROOT, req.session)
    room_memory_path = os.path.join(session_path, "room_memory.json")

    if not os.path.exists(room_memory_path):
        return {"ok": False, "message": f"No room_memory.json in {req.session}. Run object detection first."}

    brain = RobotBrain(room_memory_path)
    active_session = req.session
    pipeline.state = "robot_active"
    pipeline.current_session = req.session

    return {
        "ok": True,
        "message": f"Robot brain loaded with {len(brain.room_memory)} objects",
        "objects": list(brain.room_memory.keys()),
        "connected": commander.is_connected
    }

@app.post("/api/chat")
async def chat(req: ChatRequest):
    if brain is None:
        return {"ok": False, "speech": "No session loaded. Launch the robot first."}

    t_in = time.time()
    message_id = str(uuid.uuid4())[:8]
    result = await asyncio.get_event_loop().run_in_executor(None, brain.process, req.message)

    # Execute action if any
    action = result.get("action")
    pos = result.get("position")

    if action == "go_to" and pos:
        t_exec = time.time()
        _log_latency(active_session, message_id, action, result.get("target"), t_exec - t_in)
        commander.move_to(pos["x"], pos["y"], pos["z"], label=result.get("target"))
    elif action == "look_at" and pos:
        t_exec = time.time()
        _log_latency(active_session, message_id, action, result.get("target"), t_exec - t_in)
        commander.look_at(pos["x"], pos["y"], pos["z"])
    elif action in ("come_to_me", "go_to_gaze_object", "go_to_gaze_point") and pos:
        t_exec = time.time()
        _log_latency(active_session, message_id, action, result.get("target"), t_exec - t_in)
        commander.move_to(pos["x"], pos["y"], pos["z"], label=result.get("target"))
    else:
        _log_latency(active_session, message_id, action, result.get("target"), time.time() - t_in)

    return {
        "ok": True,
        "speech": result.get("speech", ""),
        "action": action,
        "target": result.get("target"),
        "connected": commander.is_connected
    }


@app.websocket("/ws/chat")
async def websocket_chat(ws: WebSocket):
    await ws.accept()

    status_queue = asyncio.Queue()
    loop = asyncio.get_event_loop()

    def on_status(msg):
        loop.call_soon_threadsafe(status_queue.put_nowait, msg)

    commander.on_status(on_status)

    async def forward_status():
        while True:
            msg = await status_queue.get()
            try:
                await ws.send_json({"type": "robot_status", **msg})
            except Exception:
                break

    status_task = asyncio.create_task(forward_status())

    try:
        while True:
            data = await ws.receive_json()

            if data.get("type") == "user_message":
                text = data.get("text", "")

                if brain is None:
                    await ws.send_json({
                        "type": "robot_message",
                        "speech": "No session loaded. Launch the robot first."
                    })
                    continue

                # Send thinking indicator
                await ws.send_json({"type": "robot_thinking"})

                t_in = time.time()
                ws_message_id = str(uuid.uuid4())[:8]

                try:
                    result = await asyncio.wait_for(
                        asyncio.to_thread(brain.process, text),
                        timeout=60.0
                    )
                except asyncio.TimeoutError:
                    result = {"speech": "Sorry, I took too long to respond.", "action": None, "target": None}
                except Exception as e:
                    print(f"[WS] Brain error: {e}")
                    result = {"speech": f"Error: {e}", "action": None, "target": None}

                # Execute action
                action = result.get("action")
                pos = result.get("position")

                if action == "go_to" and pos:
                    t_exec = time.time()
                    _log_latency(active_session, ws_message_id, action, result.get("target"), t_exec - t_in)
                    commander.move_to(pos["x"], pos["y"], pos["z"], label=result.get("target"))
                elif action == "look_at" and pos:
                    t_exec = time.time()
                    _log_latency(active_session, ws_message_id, action, result.get("target"), t_exec - t_in)
                    commander.look_at(pos["x"], pos["y"], pos["z"])
                elif action in ("come_to_me", "go_to_gaze_object", "go_to_gaze_point") and pos:
                    t_exec = time.time()
                    _log_latency(active_session, ws_message_id, action, result.get("target"), t_exec - t_in)
                    commander.move_to(pos["x"], pos["y"], pos["z"], label=result.get("target"))
                else:
                    _log_latency(active_session, ws_message_id, action, result.get("target"), time.time() - t_in)

                await ws.send_json({
                    "type": "robot_message",
                    "speech": result.get("speech", ""),
                    "action": action,
                    "target": result.get("target")
                })

    except WebSocketDisconnect:
        pass
    except Exception as e:
        print(f"[WS] Unexpected error: {e}")
    finally:
        status_task.cancel()
        if on_status in commander._status_callbacks:
            commander._status_callbacks.remove(on_status)
