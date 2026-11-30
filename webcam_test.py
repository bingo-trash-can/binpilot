"""Record a short annotated clip from one webcam using BinPilot's foreground detector."""
import argparse
import time

import cv2

from tracking import MotionDetector


def record(source, output, seconds):
    """Record an annotated single-camera MP4 for diagnostics; never opens a VEX connection."""
    camera = cv2.VideoCapture(source)
    writer = None
    detector = MotionDetector()
    try:
        if not camera.isOpened():
            raise SystemExit("Could not open the camera. Check camera permissions and --camera index.")
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            ok, image = camera.read()
            if not ok:
                raise SystemExit("Camera stopped delivering frames.")
            if writer is None:
                fps = camera.get(cv2.CAP_PROP_FPS)
                writer = cv2.VideoWriter(output, cv2.VideoWriter_fourcc(*"mp4v"),
                                         fps if 1 <= fps <= 120 else 30, image.shape[1::-1])
                if not writer.isOpened():
                    raise SystemExit("Could not open the output video.")
            for area, center, _ in detector.candidates(image):
                cv2.circle(image, tuple(round(x) for x in center), max(5, round(area**.5/2)),
                           (0, 255, 0), 2)
            writer.write(image)
    finally:
        camera.release()
        if writer is not None:
            writer.release()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera", type=int, default=0)
    parser.add_argument("--seconds", type=float, default=10)
    parser.add_argument("--output", default="webcam-test.mp4")
    args = parser.parse_args()
    if not 0 < args.seconds < float("inf"):
        parser.error("--seconds must be positive and finite")
    record(args.camera, args.output, args.seconds)
    print("Saved", args.output)
