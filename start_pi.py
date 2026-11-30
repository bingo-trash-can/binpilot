"""Start the no-auth LAN console: .venv/bin/python start_pi.py"""
import argparse
import glob
import json
import math
import os
from pathlib import Path
import threading
import time

import serial.tools.list_ports
from binpilot import parse_args, run
from control import Controls
from preview import Preview
from rig import default_rig, save_rig

PAGE = (Path(__file__).resolve().parent / 'web' / 'console.html').read_text()



class Console:
    """Manage one production-loop worker while keeping the web server available after device errors."""
    page = PAGE

    def __init__(self, config_path=None):
        """Initialize disconnected state and optional persistent device-selection storage."""
        self.config_path = Path(config_path) if config_path else None
        self.monitor = None
        self.worker = None
        self.args = None
        self.controls = None
        self.error = None
        self.selected = {}
        self.lock = threading.RLock()
        self.desired_running = False
        self.retry_at = 0.

    @staticmethod
    def devices():
        """List stable camera capture paths and serial-port descriptions without opening devices."""
        # Some identical cameras ship the same serial number: by-id aliases collide.
        # USB-port paths remain distinct, provided the cameras stay in the same ports.
        cameras = sorted(glob.glob('/dev/v4l/by-path/*usb*-video-index0'))
        if not cameras:
            cameras = sorted(glob.glob('/dev/v4l/by-id/*-video-index0'))
        if not cameras:
            cameras = sorted(glob.glob('/dev/video*'))
        # New kernels can expose usb and usbv2 aliases for the same capture node.
        cameras = list({os.path.realpath(path): path for path in reversed(cameras)}.values())[::-1]
        return dict(cameras=cameras, serial=[dict(device=p.device, description=p.description)
                    for p in serial.tools.list_ports.comports()])

    def status(self):
        """Expose worker liveness, last error and selected hardware for the monitor."""
        camera_devices = {eye: os.path.realpath('/dev/video'+str(value) if str(value).isdigit() else str(value))
                          for eye in ('left', 'right') if (value := self.selected.get(eye))}
        return dict(camera_devices=camera_devices, connection='running' if self.worker and self.worker.is_alive() else 'disconnected',
                    error=self.error, selected=self.selected, desired_running=self.desired_running)

    def stop_motion(self):
        """Disarm the browser intent; the sole I/O worker sends stop on its next cycle."""
        self.desired_running = False
        if self.controls:
            self.controls.update({'action': 'stop'})

    def handle(self, path, data):
        """Dispatch control actions or validate, save and start a hardware session; disconnect before reconfiguring."""
        if not isinstance(data, dict):
            raise ValueError('Expected a settings object')
        if path == '/start':
            return self.start(data)
        if path == '/control':
            if data.get('action') in ('stop', 'jog'):
                self.desired_running = False
            if not self.controls or not self.worker or not self.worker.is_alive():
                if data.get('action') in ('heartbeat', 'stop'):
                    return {'mode': 'disconnected'}
                raise ValueError('Connect cameras and VEX first')
            return self.controls.update(data)
        with self.lock:
            if path == '/limits':
                if self.args is None:
                    raise ValueError('Connect first, or use Connect to apply these initial limits')
                values = [data.get('rim'), data.get('speed')]
                if any(type(v) not in (int, float) or not math.isfinite(v) or v <= 0 for v in values):
                    raise ValueError('Rim height and speed must be positive finite numbers')
                self.stop_motion()
                updated = dict(self.selected, rim=values[0], speed=values[1])
                self.save_selection(updated)
                self.args.rim, self.args.max_speed = values
                self.selected = updated
                return {'message': 'Limits saved and applied. Movement is stopped; re-enable when ready.'}
            if path == '/disconnect':
                self.stop_motion()
                if self.controls:
                    self.controls.shutdown.set()
                if self.worker:
                    self.worker.join(timeout=2)
                if self.worker and self.worker.is_alive():
                    raise ValueError('Still shutting down; wait before reconnecting. VEX watchdog must stop motion.')
                self.monitor.tuner = None
                return {'message': 'Disconnected; stop requested'}
            if self.worker and self.worker.is_alive():
                raise ValueError('Disconnect before changing hardware')
            left, right = str(data.get('left', '')).strip(), str(data.get('right', '')).strip()
            port = str(data.get('serial', '')).strip()
            if not left:
                raise ValueError('Select a left camera')
            if right and os.path.realpath(left) == os.path.realpath(right):
                raise ValueError('Choose two different physical cameras')
            data = dict(data, dry=False, fallback=data.get('fallback', True))
            if type(data['fallback']) is not bool:
                raise ValueError('Select the feedback option')
            if not port:
                raise ValueError('Select the VEX User serial port')
            argv = ['--usb', left, right] if right else ['--webcam', left]
            argv += ['--calibration', 'rig.json', '--rim', str(data.get('rim', .7)),
                     '--max-speed', str(data.get('speed', .3)), '--command-log', 'vex-run.jsonl']
            argv += ['--serial', port]
            if data['fallback']:
                argv += ['--allow-missing-feedback']
            try:
                args = parse_args(argv)
            except SystemExit as exc:
                raise ValueError('Invalid camera or movement settings') from exc
            if not Path('rig.json').exists():
                save_rig('rig.json', default_rig())
            self.save_selection(data)
            self.args = args
            self.error = None
            self.selected = dict(data)
            self.monitor.status = {}
            self.monitor.latest = None
            self.controls = Controls(stereo=bool(right), autonomous=True)
            self.worker = threading.Thread(target=self.work, args=(args, self.controls), daemon=True)
            self.worker.start()
            return {'message': 'Starting in stopped observation mode'}

    def start(self, data=None):
        """Connect real hardware and arm automatic mode without a browser lease."""
        with self.lock:
            settings = dict(data or self.selected)
            if not (self.worker and self.worker.is_alive()):
                self.handle('/connect', settings)
            self.desired_running = True
            if self.controls.stereo:
                self.controls.update({'action': 'auto'})
            return {'message': 'Started automatic catching' if self.controls.stereo else 'One camera online; stereo is required for automatic catching'}

    def maintain(self):
        """Retry missing startup devices; never retry a deliberately stopped session."""
        if not self.desired_running or (self.worker and self.worker.is_alive()) or time.monotonic() < self.retry_at:
            return
        self.retry_at = time.monotonic() + 3
        try:
            self.start()
        except (ValueError, OSError) as exc:
            self.error = str(exc)

    def save_selection(self, data):
        """Atomically persist device selections and run limits, never motion intent."""
        if self.config_path:
            pending = self.config_path.with_suffix('.tmp')
            pending.write_text(json.dumps(data, indent=2) + '\n')
            pending.replace(self.config_path)

    def work(self, args, controls):
        """Run the shared production pipeline and surface failures without taking down the web UI."""
        try:
            run(args, self.monitor, controls)
        except Exception as exc:
            self.error = str(exc)
            if 'COMMAND_REJECTED' in self.error:
                self.desired_running = False
            if 'Movement feedback unavailable' in self.error:
                self.error += ' — VEX requires all four motors on ports 1, 2, 3 and 4 to be detected.'
        finally:
            controls.update({'action': 'stop'})
            self.monitor.latest = None
            self.monitor.status['control_mode'] = 'disconnected'


def main():
    """Serve on all IPv4 interfaces, start saved real hardware automatically and stop on SIGINT."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bind', default='0.0.0.0')
    parser.add_argument('--port', type=int, default=8767)
    args = parser.parse_args()
    os.chdir(Path(__file__).resolve().parent)
    console = Console("console.json")
    console.monitor = Preview(args.port, host=args.bind, console=console)
    if console.config_path.exists():
        try:
            console.selected = dict(json.loads(console.config_path.read_text()), dry=False)
            console.desired_running = True
            console.start()
        except (ValueError, OSError, TypeError) as exc:
            console.error = 'Saved connection could not start: ' + str(exc)
    print(f'BinPilot console: http://bingo01.local:{args.port}/ (no authentication)', flush=True)
    try:
        while True:
            console.maintain()
            time.sleep(.5)
    except KeyboardInterrupt:
        console.handle('/disconnect', {})
    finally:
        console.monitor.close()


if __name__ == '__main__':
    main()
