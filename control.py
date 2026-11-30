"""Browser intent only; the production loop remains the sole owner of VEX I/O."""
import math
import threading
import time


class Controls:
    """Thread-safe intent: autonomous service operation or leased manual control; no device I/O."""
    def __init__(self, stereo=False, autonomous=False):
        """Start disarmed; stereo controls whether automatic interception can be armed."""
        self.stereo = stereo
        self.autonomous = autonomous
        self.lock = threading.Lock()
        self.shutdown = threading.Event()
        self.mode = 'observe'
        self.deadline = 0.
        self.motion = [0., 0., 0.]
        self.owner = None

    def update(self, data):
        """Validate a browser action and update its lease. Other tabs cannot renew it."""
        with self.lock:
            action = data.get('action')
            if action == 'stop':
                self.mode = 'observe'
                self.deadline = 0.
            elif action == 'auto':
                if not self.stereo:
                    raise ValueError('Automatic catching requires two cameras')
                self.owner = data.get('client')
                self.mode = 'auto'
                self.deadline = time.monotonic() + .6
            elif action == 'heartbeat':
                # An expired lease must be explicitly re-armed, never resurrected.
                if data.get('client') == self.owner and time.monotonic() < self.deadline:
                    self.deadline = time.monotonic() + .6
            elif action == 'jog':
                values = [data.get(k, 0.) for k in ('vx', 'vy', 'omega')]
                if any(type(v) not in (int, float) or not math.isfinite(v) for v in values):
                    raise ValueError('Motion must be finite numbers')
                if math.hypot(*values[:2]) > .301 or abs(values[2]) > 30:
                    raise ValueError('Manual limit: 0.3 m/s translation, 30 degrees/s rotation')
                self.owner = data.get('client')
                self.motion = values
                self.mode = 'manual'
                self.deadline = time.monotonic() + .6
            else:
                raise ValueError('Unknown action')
            return {'mode': self.mode}

    def select(self, automatic, fresh=True):
        """Choose stop, bounded manual motion, or the supplied automatic packet for this frame."""
        with self.lock:
            if self.autonomous and self.mode == 'auto' and not self.shutdown.is_set():
                return automatic if fresh else {'type': 'stop'}
            if self.shutdown.is_set() or time.monotonic() >= self.deadline or not fresh:
                self.mode = 'observe'
            if self.mode == 'manual':
                x, y, yaw = self.motion
                return dict(type='drive', vx=x, vy=y, omega=yaw, frame='body')
            if self.mode == 'auto':
                return automatic
            return {'type': 'stop'}
