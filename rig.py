"""Physical camera settings and geometric approximations for bench tuning."""
import copy
import json
import math
from pathlib import Path

import cv2
import numpy as np


def default_rig():
    """Return approximate starter geometry; these dimensions must be measured on the physical bin."""
    return build_rig(dict(baseline=.26, height=.755, forward=.30, pitch=30.,
                          left_yaw=0., right_yaw=0., left_fov=70., right_fov=70.,
                          left_rotation=0, right_rotation=0, max_skew_ms=18.,
                          right_delay_ms=0.))


def build_rig(settings, original=None):
    """Validate tuning values and derive two pinhole camera models in chassis coordinates."""
    limits = dict(baseline=(.02, 2.), height=(.05, 3.), forward=(-2., 2.),
                  pitch=(-85., 85.), left_yaw=(-90., 90.), right_yaw=(-90., 90.),
                  left_fov=(20., 150.), right_fov=(20., 150.),
                  max_skew_ms=(1., 100.), right_delay_ms=(-100., 100.))
    for key, (low, high) in limits.items():
        value = float(settings[key])
        if not math.isfinite(value) or not low <= value <= high:
            raise ValueError(f"{key} must be between {low} and {high}")
        settings[key] = value
    for eye in ("left", "right"):
        key = eye + "_rotation"
        if settings[key] not in (0, 90, 180, 270):
            raise ValueError("Rotation must be 0, 90, 180 or 270 degrees clockwise")
    result = copy.deepcopy(original) if original else {"image_size": [640, 480], "fps": 30}
    result["tuning"] = dict(settings)
    result["max_skew_ms"] = settings["max_skew_ms"]
    result["right_delay_ms"] = settings["right_delay_ms"]
    width, height = result["image_size"]
    # Intrinsics refer to the delivered, oriented image. The estimate assumes
    # square pixels and zero distortion. Use measured calibration for accuracy.
    result["calibration_kind"] = "estimated from field of view"
    for name, sign in (("left", -1), ("right", 1)):
        angle = settings[name + "_rotation"]
        w, h = (height, width) if angle in (90, 270) else (width, height)
        focal = w / (2 * math.tan(math.radians(settings[name + "_fov"] / 2)))
        result[name] = dict(K=[[focal, 0, w/2], [0, focal, h/2], [0, 0, 1]],
                            distortion=[0.] * 5,
                            position_body=[sign * settings["baseline"]/2,
                                           settings["forward"], settings["height"]],
                            heading_pitch_roll=[settings[name + "_yaw"], settings["pitch"], 0.],
                            rotation=angle)
    return result


def load_rig(path):
    """Read calibration JSON and reject unsupported image sizes, matrices, rotations and timing bounds."""
    with open(path) as src:
        rig = json.load(src)
    size = rig["image_size"]
    if len(size) != 2 or any(type(n) is not int or not 1 <= n <= 4096 for n in size):
        raise ValueError("image_size must contain two positive integers up to 4096")
    for name in ("left", "right"):
        eye = rig[name]
        if np.asarray(eye["K"]).shape != (3, 3):
            raise ValueError("K must be 3 by 3")
        values = [*np.asarray(eye["K"]).ravel(), *eye["distortion"],
                  *eye["position_body"], *eye["heading_pitch_roll"]]
        if not np.isfinite(values).all() or eye.get("rotation", 0) not in (0, 90, 180, 270):
            raise ValueError("Invalid calibration or rotation")
    if not 1 <= float(rig.get("max_skew_ms", 18)) <= 100:
        raise ValueError("max_skew_ms must be between 1 and 100")
    if not -100 <= float(rig.get("right_delay_ms", 0)) <= 100:
        raise ValueError("right_delay_ms must be between -100 and 100")
    return rig


def save_rig(path, rig):
    """Atomically replace the calibration JSON via a temporary file in the same directory."""
    target = Path(path)
    temporary = target.with_suffix(target.suffix + ".tmp")
    temporary.write_text(json.dumps(rig, indent=2) + "\n")
    temporary.replace(target)


def orient(image, degrees):
    """Rotate a BGR image clockwise by a validated multiple of 90 degrees."""
    turns = {90: cv2.ROTATE_90_CLOCKWISE, 180: cv2.ROTATE_180,
             270: cv2.ROTATE_90_COUNTERCLOCKWISE}
    return cv2.rotate(image, turns[degrees]) if degrees else image
