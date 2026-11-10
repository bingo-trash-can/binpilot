"""Simulator stereo input and a JSON-lines Brain link (TCP or serial)."""
import json
import socket
import threading
import time
from collections import deque
from rig import load_rig, orient
from protocol import VERSION, packet as make_packet, decode, validate_reply
from http.client import parse_headers
from typing import NamedTuple
from urllib.request import urlopen

import cv2
import numpy as np
import serial


class Pair(NamedTuple):
    frame: int
    time: float
    left: np.ndarray
    right: np.ndarray
    received: float | None = None
    skew: float = 0.


class SimCameras:
    def __init__(self, url):
        self.url = url.rstrip("/")
        self.lock = threading.Condition()
        self.frames = {"left": {}, "right": {}}
        self.closed = False
        self.error = None
        self.reload()
        for eye in self.frames:
            threading.Thread(target=self.reader, args=(eye,), daemon=True).start()

    def reload(self):
        with urlopen(self.url + "/api/calibration", timeout=2) as response:
            self.calibration = json.load(response)

    def reader(self, eye):
        try:
            with urlopen(f"{self.url}/camera/{eye}.mjpg", timeout=2) as stream:
                while not self.closed:
                    boundary = stream.readline(128)
                    if not boundary:
                        raise EOFError("Camera stream closed")
                    if boundary.strip() != b"--frame":
                        continue
                    headers = parse_headers(stream)
                    size = int(headers["Content-Length"])
                    if not 0 < size <= 16_000_000:
                        raise ValueError("Invalid camera frame size")
                    data = stream.read(size)
                    if len(data) != size:
                        raise EOFError("Incomplete camera frame")
                    received = time.monotonic()
                    img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
                    if img is None:
                        raise ValueError("Invalid JPEG")
                    with self.lock:
                        buf = self.frames[eye]
                        buf[int(headers["X-Frame-Id"])] = float(headers["X-Sim-Time"]), img, received
                        while len(buf) > 6:
                            del buf[min(buf)]
                        self.lock.notify_all()
        except Exception as exc:
            with self.lock:
                self.error = exc
                self.lock.notify_all()

    def read_pair(self, timeout=.25):
        left, right = self.frames.values()
        with self.lock:
            self.lock.wait_for(lambda: self.error or left.keys() & right.keys(), timeout)
            if self.error:
                raise OSError("Stereo stream failed") from self.error
            common = left.keys() & right.keys()
            if not common:
                return None
            frame = max(common)
            stamp, a, at = left[frame]
            other_stamp, b, bt = right[frame]
            for buf in (left, right):
                for old in list(buf):
                    if old <= frame:
                        del buf[old]
            return Pair(frame, stamp, a, b, min(at, bt)) if stamp == other_stamp else None


class Brain:
    def __init__(self, host, port, device=None, journal=None):
        self.journal = journal
        self.sock = None
        if device:
            self.stream = serial.Serial(device, 115200, timeout=.4, write_timeout=.4)
        else:
            self.sock = socket.create_connection((host, port), timeout=.4)
            self.stream = self.sock.makefile("rwb")

    def request(self, kind, **fields):
        try:
            packet = make_packet(kind, fields)
            self.stream.write(json.dumps(packet, allow_nan=False).encode() + b"\n")
            self.stream.flush()
            if self.journal:
                self.journal.sent(packet)
            line = self.stream.readline(4096)
            if not line.endswith(b"\n"):
                raise OSError("Missing Brain acknowledgement")
            reply = validate_reply(decode(line))
        except (OSError, ValueError):
            self.close()  # An ambiguous reply invalidates this connection.
            raise
        return reply

    def close(self):
        self.stream.close()
        if self.sock:
            self.sock.close()


class UsbCameras:
    """Two USB readers matched by host delivery time. Each keeps one fresh frame."""
    def __init__(self, devices, calibration_path):
        self.calibration = load_rig(calibration_path)
        self.size = tuple(self.calibration["image_size"])
        self.lock = threading.Condition()
        self.latest = {}
        self.buffers = {0: deque(maxlen=8), 1: deque(maxlen=8)}
        self.stats = {"paired": 0, "timeouts": 0, "skew_ms": None}
        self.version = 0
        self.error = None
        self.closed = False
        self.number = 0
        for eye, device in enumerate(devices):
            threading.Thread(target=self.reader, args=(eye, device), daemon=True).start()

    def reader(self, eye, device):
        cap = cv2.VideoCapture(device)
        try:
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.size[0])
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.size[1])
            cap.set(cv2.CAP_PROP_FPS, self.calibration.get("fps", 30))
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            while not self.closed:
                ok, image = cap.read()
                at = time.monotonic()
                if not ok:
                    raise OSError(f"Camera {device} did not deliver a frame")
                if image.shape[1::-1] != self.size:
                    raise ValueError(f"Camera {device} resolution differs from calibration")
                with self.lock:
                    self.latest[eye] = at, image
                    self.buffers[eye].append((at, image))
                    self.lock.notify_all()
        except Exception as exc:
            with self.lock:
                self.error = exc
                self.lock.notify_all()
        finally:
            cap.release()

    def configure(self, calibration):
        with self.lock:
            self.calibration = calibration
            for buf in self.buffers.values():
                buf.clear()
            self.version += 1

    def images(self):
        with self.lock:
            return [orient(self.latest[i][1], self.calibration[name].get("rotation", 0))
                    for i, name in enumerate(("left", "right")) if i in self.latest]

    def read_pair(self, timeout=.25):
        deadline = time.monotonic() + timeout
        with self.lock:
            while True:
                if self.error:
                    raise self.error
                now = time.monotonic()
                for buf in self.buffers.values():
                    while buf and now - buf[0][0] > .15:
                        buf.popleft()
                left, right = self.buffers.values()
                delay = self.calibration.get("right_delay_ms", 0) / 1000
                tolerance = self.calibration.get("max_skew_ms", 18) / 1000
                if left and right:
                    # Prefer the newest acceptable pair, never reuse a frame.
                    choices = [(min(a[0], b[0]), abs(a[0] - (b[0]-delay)), i, j)
                               for i, a in enumerate(left) for j, b in enumerate(right)
                               if abs(a[0] - (b[0]-delay)) <= tolerance]
                    if choices:
                        _, skew, i, j = max(choices)
                        a, l = left[i]
                        b, r = right[j]
                        for _ in range(i + 1):
                            left.popleft()
                        for _ in range(j + 1):
                            right.popleft()
                        self.number += 1
                        self.stats.update(paired=self.stats["paired"]+1, skew_ms=round(skew*1000, 2))
                        return Pair(self.number, (a+b-delay)/2,
                                    orient(l, self.calibration["left"].get("rotation", 0)),
                                    orient(r, self.calibration["right"].get("rotation", 0)),
                                    min(a, b, b-delay), skew)
                remaining = deadline - now
                if remaining <= 0:
                    self.stats["timeouts"] += 1
                    return None
                self.lock.wait(remaining)


class CommandLog:
    """Show movement packets at changes/one-second intervals; optionally record every packet."""
    def __init__(self, path=None, show=False, dry=False):
        self.file = open(path, "a") if path else None
        self.show = show
        self.dry = dry
        self.last = None
        self.last_print = 0.
        self.recent = deque(maxlen=12)

    def sent(self, packet):
        now = time.monotonic()
        event = dict(time=now, mode="dry-run" if self.dry else "serial/tcp", packet=packet)
        if self.file:
            self.file.write(json.dumps(event, allow_nan=False) + "\n")
            self.file.flush()
        if packet["type"] != "state":
            self.recent.append(event)
            # Keep idle output quiet while making repeated stop traffic visible.
            if self.show and (packet["type"] != self.last or now-self.last_print >= 1):
                print(("WOULD SEND " if self.dry else "SENT ") + json.dumps(packet), flush=True)
                self.last_print = now
            self.last = packet["type"]

    def close(self):
        if self.file:
            self.file.close()


class DryBrain:
    """Stationary bench feedback. Never opens a motor connection."""
    def __init__(self, journal):
        self.journal = journal

    def request(self, kind, **fields):
        self.journal.sent(make_packet(kind, fields))
        return {"version": VERSION, "ok": True, "body_velocity": [0., 0.], "omega": 0.}

    def close(self):
        pass
