"""Regression checks for camera timing, tuning geometry, and the wire format."""
from collections import deque
import io
import json
import tempfile
import threading
import time
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from unittest.mock import patch

import cv2
import numpy as np

from adapters import Brain, CommandLog, DryBrain, Pair, UsbCameras
from binpilot import parse_args, run
from preview import Preview
from rig import build_rig, default_rig, load_rig, orient, save_rig
from tracking import Eye
from tuning import Tuner


class HardwareTest(unittest.TestCase):
    def cameras(self):
        cameras = UsbCameras.__new__(UsbCameras)
        cameras.calibration = default_rig()
        cameras.lock = threading.Condition()
        cameras.buffers = {0: deque(maxlen=8), 1: deque(maxlen=8)}
        cameras.error = None
        cameras.number = 0
        cameras.stats = {"paired": 0, "timeouts": 0, "skew_ms": None}
        return cameras

    def test_pairing_offsets_and_no_frame_reuse(self):
        cameras = self.cameras()
        cameras.calibration["right_delay_ms"] = 25.
        cameras.calibration["max_skew_ms"] = 5.
        now = time.monotonic()
        left = np.zeros((4, 6, 3), np.uint8)
        right = left + 40
        cameras.buffers[0].append((now-.04, left))
        cameras.buffers[1].append((now-.015, right))
        pair = cameras.read_pair(.001)
        self.assertAlmostEqual(pair.skew, 0)
        self.assertLessEqual(pair.received, now-.04)
        self.assertEqual(pair.right.mean(), 40)
        self.assertIsNone(cameras.read_pair(.001))
        # An old perfect match must not be used.
        for buf in cameras.buffers.values():
            buf.append((now-1., left))
        self.assertIsNone(cameras.read_pair(.001))

    def test_reject_excess_skew(self):
        cameras = self.cameras()
        now = time.monotonic()
        for eye, delay in ((0, .05), (1, 0)):
            cameras.buffers[eye].append((now-delay, np.zeros((2, 2, 3), np.uint8)))
        self.assertIsNone(cameras.read_pair(.001))

    def test_rotation_and_estimated_stereo(self):
        rig = default_rig()
        settings = rig["tuning"]
        settings.update(left_rotation=90, right_rotation=180)
        rig = build_rig(settings, rig)
        point = np.array([.1, 2., 1.2, 1.])
        eyes = [Eye(rig[name]) for name in ("left", "right")]
        pixels = []
        for eye in eyes:
            ray = eye.k @ eye.projection @ point
            pixels.append(eye.normalize(ray[:2]/ray[2]))
        recovered = cv2.triangulatePoints(eyes[0].projection, eyes[1].projection,
                                         pixels[0][:, None], pixels[1][:, None]).ravel()
        np.testing.assert_allclose(recovered/recovered[3], point, atol=1e-8)
        image = np.arange(18, dtype=np.uint8).reshape(2, 3, 3)
        rotated = orient(image, 90)
        np.testing.assert_array_equal(rotated[0, -1], image[0, 0])
        encoded = Preview.encode([rotated, image], [[], []], None, "TEST")
        self.assertIsNotNone(cv2.imdecode(np.frombuffer(encoded, np.uint8), 1))

    def test_tuning_save_and_reject_invalid(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/"rig.json"
            rig = default_rig()
            save_rig(path, rig)
            tuner = Tuner(path, rig)
            settings = tuner.settings()
            settings["baseline"] = .32
            tuner.update(settings)
            self.assertEqual(load_rig(path)["right"]["position_body"][0], .16)
            settings["baseline"] = float("nan")
            with self.assertRaises(ValueError):
                tuner.update(settings)
            self.assertEqual(load_rig(path)["right"]["position_body"][0], .16)

    def test_serial_lines_and_measured_reply(self):
        class Wire:
            def __init__(self):
                self.output = b""
            def write(self, data):
                self.output += data
            def flush(self):
                pass
            def readline(self, maximum):
                return b'{"version":1,"ok":true,"body_velocity":[0.2,-0.1],"omega":0}\n'
            def close(self):
                pass
        wire = Wire()
        with patch("adapters.serial.Serial", return_value=wire):
            brain = Brain("", 0, "/test")
            reply = brain.request("drive", frame="body", vx=.3, vy=-.4)
            self.assertEqual(wire.output.count(b"\n"), 1)
            self.assertEqual(json.loads(wire.output), dict(version=1,type="drive",frame="body",vx=.3,vy=-.4))
            self.assertEqual(reply["body_velocity"], [.2, -.1])
            brain.close()

    def test_dry_run_normal_entry_logs_drive_and_final_stop(self):
        # Known projected parabola exercises the same entry point as physical cameras.
        calibration = default_rig()
        class Cameras:
            closed = False
            def __init__(self, url):
                self.calibration = calibration
                self.i = -1
            def read_pair(self):
                self.i += 1
                if self.i > 8:
                    raise KeyboardInterrupt()
                t = self.i * .05
                images = []
                for name in ("left", "right"):
                    eye = Eye(calibration[name])
                    img = np.zeros((480, 640, 3), np.uint8)
                    if self.i:
                        point = np.array([.25, 2.0-3*t, 1.5+t-.5*9.81*t*t, 1.])
                        proj = eye.k @ eye.projection @ point
                        cv2.circle(img, tuple(np.rint(proj[:2]/proj[2]).astype(int)), 7, (220,220,220), -1)
                    images.append(img)
                return Pair(self.i, t, *images, time.monotonic())
        with tempfile.TemporaryDirectory() as folder:
            path = str(Path(folder)/"commands.jsonl")
            argv = ["binpilot.py", "--dry-run", "--preview-port", "0", "--command-log", path]
            with patch("sys.argv", argv), patch("binpilot.SimCameras", Cameras), patch("binpilot.Brain") as brain:
                with redirect_stdout(io.StringIO()):
                    with self.assertRaises(KeyboardInterrupt):
                        run(parse_args())
                brain.assert_not_called()
            events = [json.loads(line) for line in Path(path).read_text().splitlines()]
            types = [e["packet"]["type"] for e in events]
            self.assertIn("drive", types)
            self.assertEqual(types[0], "stop")
            self.assertEqual(types[-1], "stop")
            self.assertTrue(all(e["mode"] == "dry-run" for e in events))


    def test_single_camera_entry_emits_only_stop(self):
        class Camera:
            count = 0
            released = False
            def set(self, *args):
                pass
            def read(self):
                self.count += 1
                if self.count > 2:
                    raise KeyboardInterrupt()
                return True, np.zeros((480, 640, 3), np.uint8)
            def release(self):
                self.released = True
        camera = Camera()
        with tempfile.TemporaryDirectory() as folder:
            path = str(Path(folder)/"mono.jsonl")
            with patch("sys.argv", ["binpilot.py", "--webcam", "0", "--command-log", path]), \
                    patch("binpilot.cv2.VideoCapture", return_value=camera), \
                    patch("binpilot.Preview"), patch("binpilot.Brain") as brain:
                with redirect_stdout(io.StringIO()), self.assertRaises(KeyboardInterrupt):
                    run(parse_args())
                brain.assert_not_called()
            events = [json.loads(line) for line in Path(path).read_text().splitlines()]
            self.assertGreaterEqual(len(events), 4)
            self.assertTrue(all(e["packet"]["type"] in ("state", "stop") for e in events))
            self.assertEqual(events[-1]["packet"], {"version": 1, "type": "stop"})
            self.assertTrue(camera.released)


    def test_single_camera_connected_uses_real_feedback_and_stop(self):
        class Camera:
            def set(self, *args):
                pass
            def read(self):
                if getattr(self, "read_once", False):
                    raise KeyboardInterrupt()
                self.read_once = True
                return True, np.zeros((480, 640, 3), np.uint8)
            def release(self):
                pass
        with patch("sys.argv", ["binpilot.py", "--webcam", "0", "--serial", "/fake"]), \
                patch("binpilot.cv2.VideoCapture", return_value=Camera()), \
                patch("binpilot.Preview") as preview, patch("binpilot.Brain") as brain:
            brain.return_value.request.return_value = dict(version=1,ok=True,body_velocity=[.12,-.2],omega=3.)
            args = parse_args()
            self.assertFalse(args.dry_run)
            with self.assertRaises(KeyboardInterrupt):
                run(args)
            requests = [call.args[0] for call in brain.return_value.request.call_args_list]
            self.assertEqual(requests, ["stop", "state", "stop", "stop"])
            self.assertEqual(preview.return_value.status["measured_body_velocity"], [.12,-.2])
            self.assertEqual(preview.return_value.status["mode"], "single camera / connected")
            brain.return_value.close.assert_called_once()
