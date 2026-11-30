"""Pixel-only stereo measurements, local ballistic fit, and rim control."""
from collections import deque
from typing import NamedTuple
import math

import cv2
import numpy as np


def rotation(axis, degrees):
    """Return a 3x3 rotation matrix about axis 0/1/2 for an angle in degrees."""
    vector = np.zeros(3)
    vector[axis] = math.radians(degrees)
    return cv2.Rodrigues(vector)[0]


class Blob(NamedTuple):
    """Motion candidate: contour area in pixels, center (u,v), and bounding rectangle (x,y,w,h)."""
    area: float
    center: tuple
    box: tuple


class MotionDetector:
    """Find foreground motion using OpenCV MOG2; no semantic trash classifier or model weights."""
    def __init__(self):
        """Create a fresh background model."""
        self.reset_background()

    def reset_background(self):
        """Discard the learned scene; suppress candidates on the next warm-up frame."""
        self.model = cv2.createBackgroundSubtractorMOG2(detectShadows=False)
        self.ready = False

    def candidates(self, image):
        """Return up to ten compact foreground blobs after noise and shape filtering."""
        # Foreground modeling dominates Pi CPU time. Detect at reduced resolution,
        # then map pixel coordinates back before using the original calibration.
        scale = min(1., 320 / max(image.shape[:2]))
        small = cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA) if scale < 1 else image
        mask = self.model.apply(small, learningRate=.012)
        if not self.ready:
            self.ready = True
            return []
        mask = cv2.medianBlur(mask, 3)
        contours = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
        blobs = []
        for contour in contours:
            area = cv2.contourArea(contour)
            x, y, w, h = cv2.boundingRect(contour)
            if 5 * scale**2 <= area <= mask.size * .08 and max(w, h) < 4 * min(w, h):
                blobs.append(Blob(area / scale**2,
                                  ((x + w/2)/scale - .5, (y + h/2)/scale - .5),
                                  tuple(round(v/scale) for v in (x, y, w, h))))
        return sorted(blobs, reverse=True)[:10]

class Eye(MotionDetector):
    """A motion detector with lens intrinsics and a body-to-optical projection matrix."""
    def __init__(self, calibration):
        """Build projection from the camera mount pose and load lens calibration."""
        super().__init__()
        h, p, r = calibration["heading_pitch_roll"]
        mount = rotation(2, h) @ rotation(0, p) @ rotation(1, r)
        optical = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]])
        basis = optical @ mount.T
        self.projection = np.column_stack((basis, -basis @ np.array(calibration["position_body"])))
        self.k = np.array(calibration["K"], float)
        self.dist = np.array(calibration["distortion"], float)

    def normalize(self, xy):
        """Undistort a pixel center into normalized optical coordinates for triangulation."""
        return cv2.undistortPoints(np.array([[xy]], float), self.k, self.dist).reshape(2)


class Tracker:
    """Track one stereo object in a local motion-compensated frame and predict its rim crossing."""
    def __init__(self, calibration, rim=.70, gravity=9.81):
        """Initialize two eyes, an eight-observation history and an arbitrary local odometry origin."""
        self.eyes = [Eye(calibration[name]) for name in ("left", "right")]
        self.history = deque(maxlen=8)
        self.rim = rim
        self.g = gravity
        self.boxes = ([], [])
        self.match = None
        self.origin = np.zeros(2)
        self.yaw = 0.
        self.was_moving = False
        self.last_time = None
        self.reason = "waiting for motion"

    def observe(self, pair, body_velocity, yaw_rate, age=0.):
        """Consume a timestamped pair and body motion; return (body XY offset in metres, seconds remaining), or None."""
        left, right = self.eyes
        moving = np.linalg.norm(body_velocity) > .04 or abs(yaw_rate) > 2
        if self.was_moving and not moving and (not self.history or pair.time - self.history[-1][0] > .15):
            # Once the bin settles, learn the room from its new viewpoint.
            for eye in self.eyes:
                eye.reset_background()
            self.history.clear()
        self.was_moving = moving
        blobs = [eye.candidates(img) for eye, img in zip(self.eyes, pair[2:])]
        self.boxes = blobs
        self.match = None
        # Integrate measured chassis motion in axes fixed at startup. Only the
        # short displacement across a track affects the predicted offset.
        dt = 0. if self.last_time is None else pair.time - self.last_time
        self.last_time = pair.time
        middle = rotation(2, self.yaw + yaw_rate * dt / 2)[:2, :2]
        self.origin += middle @ body_velocity * dt
        self.yaw += yaw_rate * dt
        origin = self.origin
        heading = rotation(2, self.yaw)
        history = self.history
        if history and pair.time - history[-1][0] > .16:
            history.clear()
        best = None
        for left_blob in blobs[0]:
            area, xy, _ = left_blob
            a = left.normalize(xy)
            for right_blob in blobs[1]:
                size, uv, _ = right_blob
                ratio = max(area, size) / min(area, size)
                if ratio > 2.5:
                    continue
                b = right.normalize(uv)
                point = cv2.triangulatePoints(left.projection, right.projection, a[:, None], b[:, None]).ravel()
                if abs(point[3]) < 1e-8:
                    continue
                point /= point[3]
                error = 0.
                for eye, observed in ((left, a), (right, b)):
                    ray = eye.projection @ point
                    if ray[2] <= .05:
                        error = math.inf
                        break
                    error += np.linalg.norm(ray[:2]/ray[2] - observed) * eye.k[0, 0]
                world = heading @ point[:3] + np.r_[origin, 0.]
                if error > 3 or world[2] <= self.rim or np.linalg.norm(point[:3]) > 10:
                    continue
                score = error + math.log(ratio) - .25 * math.log(area)
                if history:
                    elapsed = pair.time - history[-1][0]
                    delta = world - history[-1][1]
                    if elapsed <= 0 or np.linalg.norm(delta) > 12 * elapsed + .05:
                        continue
                    if len(history) >= 2:
                        prev = (history[-1][1]-history[-2][1])/(history[-1][0]-history[-2][0])
                        score += 10 * np.linalg.norm(delta - prev * elapsed)
                    else:
                        score += 3 * np.linalg.norm(delta)
                if best is None or score < best[0]:
                    best = score, world
                    self.match = (left_blob, right_blob, float(np.linalg.norm(point[:3])))
        if best is None:
            self.reason = "no matching object above the rim" if all(blobs) else "waiting for stereo motion"
            return None
        history.append((pair.time, best[1]))
        if len(history) < 3:
            self.reason = "collecting stereo observations"
            return None
        times = np.array([t - pair.time for t, _ in history])
        points = np.array([p for _, p in history])
        points[:, 2] += .5 * self.g * times**2
        velocity, pos = np.polyfit(times, points, 1)
        residual = points - (pos + times[:, None] * velocity)
        toward = origin - pos[:2]
        # Three samples are enough from rest. When the rig moves, require
        # a longer track before acquiring a new moving background feature.
        if len(history) < 4 and np.linalg.norm(body_velocity) > .15:
            self.reason = "collecting stereo observations"
            return None
        self.reason = "motion does not fit an incoming throw"
        if (np.max(np.linalg.norm(residual, axis=1)) > .13 or
                np.dot(velocity[:2], toward) <= .35 * np.linalg.norm(toward)):
            return None
        disc = velocity[2]**2 + 2 * self.g * (pos[2] - self.rim)
        if disc <= 0:
            return None
        flight = (velocity[2] + math.sqrt(disc)) / self.g
        remaining = flight - age
        if not .015 < remaining < 2:
            return None
        offset = heading[:2, :2].T @ (pos[:2] + flight * velocity[:2] - origin)
        offset = rotation(2, -yaw_rate * age)[:2, :2] @ (offset - body_velocity * age)
        return offset, remaining


def command(target, limit):
    """Convert intercept displacement/time to XY speed, preserving direction while capping magnitude."""
    point, remaining = target
    velocity = point / remaining
    speed = np.linalg.norm(velocity)
    return velocity * min(1., limit / max(speed, 1e-9))
