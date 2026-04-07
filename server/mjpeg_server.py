"""
MJPEG receiver (TCP 9994, Unity → server) + FastAPI stream endpoints.
Protocol per frame: [1 byte channel][4 bytes length][JPEG payload]
"""

import socket
import struct
import threading
import time

from fastapi import APIRouter
from fastapi.responses import StreamingResponse

router = APIRouter()

# Latest JPEG frame per channel, protected by lock
_frames = {0: None, 1: None}  # 0=operator, 1=robot
_frame_locks = {0: threading.Lock(), 1: threading.Lock()}
_frame_events = {0: threading.Event(), 1: threading.Event()}

CHANNEL_NAMES = {0: "operator", 1: "robot"}


def _read_exact(sock, n):
    buf = b""
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise ConnectionError("Socket closed")
        buf += chunk
    return buf


def _receiver_loop(host="0.0.0.0", port=9994):
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((host, port))
    srv.listen(1)
    print(f"[MJPEG] Listening on {host}:{port} for Unity camera feeds")

    while True:
        client, addr = srv.accept()
        client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        print(f"[MJPEG] Unity connected from {addr}")

        try:
            while True:
                # Read header: 1 byte channel + 4 bytes length
                header = _read_exact(client, 5)
                channel = header[0]
                length = struct.unpack(">I", header[1:5])[0]

                if length > 5_000_000:  # sanity check: max 5MB
                    print(f"[MJPEG] Frame too large ({length} bytes), dropping")
                    break

                jpeg_data = _read_exact(client, length)

                if channel in _frames:
                    with _frame_locks[channel]:
                        _frames[channel] = jpeg_data
                    _frame_events[channel].set()

        except (ConnectionError, OSError) as e:
            print(f"[MJPEG] Unity disconnected: {e}")
        finally:
            client.close()


def start_receiver(host="0.0.0.0", port=9994):
    t = threading.Thread(target=_receiver_loop, args=(host, port), daemon=True)
    t.start()
    return t


def _mjpeg_generator(channel, target_fps=15):
    interval = 1.0 / target_fps
    while True:
        # Wait for a new frame (with timeout so we don't hang forever)
        _frame_events[channel].wait(timeout=2.0)
        _frame_events[channel].clear()

        with _frame_locks[channel]:
            frame = _frames[channel]

        if frame is None:
            time.sleep(interval)
            continue

        yield (
            b"--frame\r\n"
            b"Content-Type: image/jpeg\r\n"
            b"Content-Length: " + str(len(frame)).encode() + b"\r\n"
            b"\r\n" + frame + b"\r\n"
        )


@router.get("/api/stream/operator")
async def stream_operator():
    return StreamingResponse(
        _mjpeg_generator(0),
        media_type="multipart/x-mixed-replace; boundary=frame"
    )


@router.get("/api/stream/robot")
async def stream_robot():
    return StreamingResponse(
        _mjpeg_generator(1),
        media_type="multipart/x-mixed-replace; boundary=frame"
    )
