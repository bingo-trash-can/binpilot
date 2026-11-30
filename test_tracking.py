"""Synthetic stereo flight tests with chassis motion; no physical-camera validation."""
import unittest

import cv2
import numpy as np

from adapters import Pair
from tracking import Tracker, command, rotation


class FlightTest(unittest.TestCase):
    def setUp(self):
        calib = {eye: dict(K=[[240, 0, 240], [0, 240, 160], [0, 0, 1]],
                           distortion=[0.] * 5, heading_pitch_roll=[yaw, 30, 0],
                           position_body=[x, .30, .755])
                 for eye, x, yaw in [('left', -.13, -2), ('right', .13, 2)]}
        self.tracker = Tracker(calib)

    def observation(self, t, incoming=True, blank=False):
        offset = np.array([.2*t, .1*t])
        yaw = 15.
        body_velocity = rotation(2, -yaw)[:2, :2] @ [.2, .1]
        y = 2.6 + (-3 if incoming else 3)*t
        point = np.array([.25, y, 1.5 + t - .5*9.81*t*t])
        point[:2] -= offset
        body = rotation(2, -yaw) @ point
        images = []
        for eye in self.tracker.eyes:
            img = np.zeros((320, 480, 3), np.uint8)
            if not blank:
                proj = eye.k @ eye.projection @ np.r_[body, 1.]
                xy = tuple(np.rint(proj[:2]/proj[2]).astype(int))
                cv2.circle(img, xy, 7, (220, 220, 220), -1)
            images.append(img)
        return self.tracker.observe(Pair(round(t*20), t, *images), body_velocity, 0.)

    def test_incoming_from_moving_rig(self):
        self.observation(0, blank=True)
        for t in (.05, .1, .15, .2, .25, .3):
            target = self.observation(t)
        self.assertIsNotNone(target)
        crossing = (1 + np.sqrt(1 + 2*9.81*.8))/9.81
        expected = rotation(2, -15)[:2, :2] @ np.array([.25-.06, 2.6-3*crossing-.03])
        np.testing.assert_allclose(target[0], expected, atol=.13)
        self.assertAlmostEqual(target[1], crossing-.3, delta=.04)
        self.assertLessEqual(np.linalg.norm(command(target, 1)), 1.00001)
        self.assertIsNone(self.observation(.35, blank=True))

    def test_outgoing(self):
        self.observation(0, blank=True)
        for t in (.05, .1, .15, .2, .25, .3):
            self.assertIsNone(self.observation(t, incoming=False))
