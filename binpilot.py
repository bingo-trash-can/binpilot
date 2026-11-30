"""BinPilot camera tracking, tuning, and chassis control."""
import argparse
from contextlib import suppress
import json
from pathlib import Path
import sys
import time

import cv2
import numpy as np

from adapters import Brain, CommandLog, DryBrain, SimCameras, UsbCameras
from tracking import MotionDetector, Tracker, command, rotation
from preview import Preview
from rig import default_rig, load_rig, orient, save_rig
from tuning import Tuner
from protocol import VERSION


def chassis_motion(state):
    """Hardware reports body velocity. Legacy simulators use world axes."""
    if "body_velocity" in state:
        raw = state["body_velocity"]
        if not isinstance(raw, list) or len(raw) != 2 or any(type(v) not in (int, float) for v in raw):
            raise ValueError("body_velocity must be two numeric components")
        velocity = np.asarray(raw, dtype=float)
    else:
        try:
            velocity = rotation(2, -state["heading"])[:2, :2] @ state["velocity"]
        except (KeyError, TypeError) as exc:
            raise ValueError("Missing measured body_velocity feedback") from exc
    if type(state.get("omega")) not in (int, float):
        raise ValueError("omega must be a numeric measured yaw rate")
    omega = float(state["omega"])
    if velocity.shape != (2,) or not np.isfinite(velocity).all() or not np.isfinite(omega):
        raise ValueError("Invalid measured chassis velocity")
    return velocity, omega


def mono_preview(args, monitor, tuner, brain, rig, controls=None):
    """Run one camera with motion boxes, live feedback and optional manual control; no depth prediction."""
    cap = cv2.VideoCapture(args.webcam)
    detector = MotionDetector()
    version = -1
    try:
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, rig["image_size"][0])
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, rig["image_size"][1])
        cap.set(cv2.CAP_PROP_FPS, rig.get("fps", 30))
        while not controls or not controls.shutdown.is_set():
            ok, image = cap.read()
            if not ok:
                raise OSError("No webcam frames. Check device index and camera permission.")
            if tuner and version != tuner.version:
                rig = tuner.calibration
                version = tuner.version
                detector.reset_background()
            image = orient(image, rig["left"].get("rotation", 0))
            serial_start = time.monotonic()
            state = brain.request("state")
            serial_ms = (time.monotonic()-serial_start)*1000
            velocity, omega = chassis_motion(state)
            packet = controls.select({'type': 'stop'}) if controls else {'type': 'stop'}
            reply = brain.request(packet['type'], **{k: v for k, v in packet.items() if k != 'type'})
            monitor.publish([image], [detector.candidates(image)], None, "Motion only | range unavailable")
            monitor.status = dict(mode="single camera / dry-run" if args.dry_run else "single camera / connected",
                                  measured_body_velocity=velocity.tolist(), measured_yaw_rate=omega, assumed_feedback=state.get("assumed_feedback", []),
                                  command=dict(version=VERSION, **packet), reply=reply,
                                  control_mode=controls.mode if controls else "observe",
                                  reason="Stereo depth required for interception",
                                  recent_commands=list(brain.journal.recent)[-4:])
    finally:
        cap.release()


def run(args, monitor=None, controls=None):
    """Own camera and Brain resources, process frames, select commands and stop in finally. A supplied monitor survives reconnects."""
    cv2.setNumThreads(1)
    owns_monitor = monitor is None
    cameras = brain = journal = None
    tuner = None
    rig = None
    try:
        if args.tune:
            if not Path(args.calibration).exists():
                save_rig(args.calibration, default_rig())
            rig = load_rig(args.calibration)
            tuner = Tuner(args.calibration, rig)
        elif args.calibration:
            rig = load_rig(args.calibration)
        if controls and rig and 'tuning' in rig:
            tuner = Tuner(args.calibration, rig)
        journal = CommandLog(args.command_log, args.show_commands or args.dry_run, args.dry_run)
        if owns_monitor:
            monitor = Preview(args.preview_port, tuner) if args.preview_port else None
        elif monitor:
            monitor.tuner = tuner
        if monitor:
            print(f"BinPilot vision  http://127.0.0.1:{args.preview_port}/", file=sys.stderr, flush=True)
        brain = DryBrain(journal) if args.dry_run else Brain(args.host, args.port, args.serial, journal, args.allow_missing_feedback)
        brain.request("stop")
        if args.allow_missing_feedback:
            print("Feedback fallback enabled: omitted/null motion is assumed zero; no visual odometry.", flush=True)
        if args.webcam is not None:
            return mono_preview(args, monitor, tuner, brain, rig or default_rig(), controls)
        cameras = UsbCameras(args.usb, args.calibration) if args.usb else SimCameras(args.camera_url)
        tracker = Tracker(cameras.calibration, args.rim, args.gravity)
        rate_start = time.monotonic()
        processed = 0
        processing_fps = 0.
        last = previous = None
        peak = 0.
        version = tuner.version if tuner else None
        if not args.jsonl:
            mode = "Dry run / stationary rig assumed" if args.dry_run else "Drive enabled"
            if args.observe:
                mode += " / stop-only observe"
            print(f"BinPilot  |  {mode}  |  Waiting for stereo frames", flush=True)
        while not controls or not controls.shutdown.is_set():
            cycle_start = time.monotonic()
            vision_ms = 0.
            if tracker.rim != args.rim:
                tracker = Tracker(cameras.calibration, args.rim, args.gravity)
            if tuner and version != tuner.version:
                cameras.configure(tuner.calibration)
                tracker = Tracker(cameras.calibration, args.rim, args.gravity)
                last = None
                version = tuner.version
            pair = cameras.read_pair()
            serial_start = time.monotonic()
            state = brain.request("state")
            serial_ms = (time.monotonic()-serial_start)*1000
            velocity, omega = chassis_motion(state)
            target = None
            reason = "camera stream interrupted or no pair within timing tolerance"
            if pair:
                age = time.monotonic() - pair.received
                if last is not None and pair.time < last and isinstance(cameras, SimCameras):
                    cameras.reload()
                if age > .15:
                    reason = "stale stereo frame"
                elif last is not None and not 0 < pair.time - last <= .25:
                    reason = "camera clock paused or restarted"
                else:
                    vision_start = time.monotonic()
                    target = tracker.observe(pair, velocity, omega, age)
                    vision_ms = (time.monotonic()-vision_start)*1000
                    processed += 1
                    reason = tracker.reason
                if reason in ("stale stereo frame", "camera clock paused or restarted"):
                    tracker = Tracker(cameras.calibration, args.rim, args.gravity)
            else:
                tracker = Tracker(cameras.calibration, args.rim, args.gravity)
            last = pair.time if pair else None
            speed = command(target, args.max_speed) if target else None
            unreachable = target is not None and np.linalg.norm(target[0]) > args.max_speed * target[1] + args.catch_margin
            packet = {"type": "stop"}
            if target and not args.observe and not unreachable:
                packet = dict(type="drive", vx=float(speed[0]), vy=float(speed[1]), frame="body")
            if controls:
                packet = controls.select(packet, fresh=bool(pair and age <= .15))
            serial_start = time.monotonic()
            reply = brain.request(packet["type"], **{key: value for key, value in packet.items() if key != "type"})
            serial_ms += (time.monotonic()-serial_start)*1000
            now = time.monotonic()
            if now-rate_start >= 1:
                processing_fps = processed/(now-rate_start)
                processed = 0
                rate_start = now
            status = ("PREDICT" if args.observe else "DRIVE") if target else "IDLE"
            if unreachable:
                status = "NO REACH"
            elif not target and reason in ("collecting stereo observations", "motion does not fit an incoming throw"):
                status = "TRACK"
            elif not target and ("camera" in reason or "stale" in reason):
                status = "HOLD"
            if controls:
                if controls.mode == 'manual':
                    status = 'MANUAL'
                elif target and not unreachable and controls.mode == 'observe':
                    status = 'PREDICT'
            if monitor:
                monitor.status = dict(mode="dry-run" if args.dry_run else "connected",
                                      state=status, reason=reason if not target else None,
                                      command=dict(version=VERSION, **packet), reply=reply,
                                      control_mode=controls.mode if controls else None,
                                      intercept=target[0].tolist() if target else None,
                                      seconds=target[1] if target else None, measured_body_velocity=velocity.tolist(),
                                      measured_yaw_rate=omega, assumed_feedback=state.get("assumed_feedback", []),
                                      performance=dict(processing_fps=round(processing_fps,1), vision_ms=round(vision_ms,1),
                                                       serial_ms=round(serial_ms,1), loop_ms=round((now-cycle_start)*1000,1),
                                                       frame_age_ms=round((now-pair.received)*1000,1) if pair else None),
                                      camera_timing=getattr(cameras, "stats", {}),
                                      calibration=cameras.calibration.get("calibration_kind", "supplied"),
                                      recent_commands=list(journal.recent)[-4:])
                if pair:
                    monitor.publish((pair.left, pair.right), tracker.boxes, tracker.match, status)
                elif tuner:
                    images = cameras.images()
                    if len(images) == 2:
                        monitor.publish(images, ([], []), None, "UNPAIRED | adjust timing")
                else:
                    monitor.latest = None
            if args.jsonl:
                print(json.dumps(dict(frame=pair.frame if pair else None, time=last,
                                      intercept=target[0].tolist() if target else None,
                                      seconds=target[1] if target else None, coordinates="body",
                                      velocity=speed.tolist() if target else None,
                                      reason="outside reach" if unreachable else (None if target else reason),
                                      action=packet["type"], telemetry=reply)), flush=True)
                continue
            if status != previous:
                if target:
                    offset, seconds = target
                    detail = (f"rim offset X {offset[0]:+.2f}, Y {offset[1]:+.2f} m"
                              f"  |  {seconds:.2f} s left  |  request {np.linalg.norm(speed):.2f} m/s")
                    if unreachable:
                        detail = f"rim offset {np.linalg.norm(offset):.2f} m  |  {seconds:.2f} s left  |  holding stopped"
                    peak = 0.
                else:
                    detail = reason
                    if previous == "DRIVE":
                        detail += f"  |  peak measured speed {peak:.2f} m/s"
                print(f"{status:<8}  {detail}", flush=True)
                previous = status
            if target:
                peak = max(peak, np.linalg.norm(velocity))
    finally:
        if brain:
            with suppress(OSError, ValueError):
                brain.request("stop")
            brain.close()
        if cameras:
            cameras.closed = True
            if isinstance(cameras, UsbCameras):
                cameras.close()
        if monitor and owns_monitor:
            monitor.close()
        if journal:
            journal.close()


def camera_device(value):
    """Convert a numeric camera index to int while preserving device-path strings."""
    return int(value) if value.isdecimal() else value


def parse_args(argv=None):
    """Parse CLI or supplied arguments and reject incompatible camera, transport and tuning modes."""
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--usb", nargs=2, type=camera_device, metavar=("LEFT", "RIGHT"))
    source.add_argument("--webcam", type=camera_device, help="One camera motion preview; --serial enables real feedback and stop commands")
    parser.add_argument("--calibration", help="Physical rig settings JSON")
    parser.add_argument("--tune", action="store_true", help="Browser camera tuning; always dry-run")
    parser.add_argument("--dry-run", action="store_true", help="Print commands with stationary feedback; no Brain connection")
    parser.add_argument("--show-commands", action="store_true", help="Print actual packets at changes and once a second")
    parser.add_argument("--command-log", help="Append every outgoing packet as JSONL, including state/stop")
    parser.add_argument("--preview-port", type=int, default=8767, help="Loopback monitor port, 0 disables")
    parser.add_argument("--camera-url", default="http://127.0.0.1:8765")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8766)
    parser.add_argument("--serial", metavar="DEVICE")
    parser.add_argument("--jsonl", action="store_true", help="Per-frame diagnostics")
    parser.add_argument("--observe", action="store_true", help="Predict but send stop")
    parser.add_argument("--rim", type=float, default=.70, help="Rim height above floor in metres")
    parser.add_argument("--catch-margin", type=float, default=.20, help="Usable rim clearance in metres")
    parser.add_argument("--allow-missing-feedback", action="store_true",
                        help="Use camera tracking with zero assumed motion for omitted/null VEX feedback; no visual odometry")
    parser.add_argument("--gravity", type=float, default=9.81)
    parser.add_argument("--max-speed", type=float, default=2.)
    args = parser.parse_args(argv)
    if (args.webcam is not None and not args.serial) or args.tune or (args.usb and args.observe and not args.serial):
        args.dry_run = True
    if args.dry_run and args.serial:
        parser.error("--dry-run and --tune cannot be combined with --serial")
    if args.tune:
        if not args.usb and args.webcam is None:
            parser.error("--tune requires --usb LEFT RIGHT or --webcam DEVICE")
        args.calibration = args.calibration or "rig.json"
    if args.usb and (args.usb[0] == args.usb[1] or not args.calibration or not (args.serial or args.dry_run)):
        parser.error("--usb requires distinct cameras, --calibration and either --serial or --dry-run")
    if (args.tune or args.webcam is not None) and not args.preview_port:
        parser.error("Tuning and webcam modes require the browser preview")
    if not all(0 < n < float("inf") for n in (args.rim, args.gravity, args.max_speed, args.catch_margin)):
        parser.error("rim, gravity, catch-margin and max-speed must be positive and finite")
    return args


if __name__ == "__main__":
    try:
        run(parse_args())
    except KeyboardInterrupt:
        pass
    except (OSError, ValueError) as exc:
        sys.exit(str(exc))
