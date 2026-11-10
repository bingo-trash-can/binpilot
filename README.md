# BinPilot

BinPilot steers a bin from two synchronized BGR camera images and bin odometry. It works with the sibling BinGo Simulator on a Mac. The controller never reads the configured throw, overview image, or score.

## First run

In the simulator folder, run `.venv/bin/python simulator.py --open`. Keep its terminal open. In a second terminal, from the BinPilot folder:

```sh
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python -m unittest -v
.venv/bin/python binpilot.py --observe
```

The console prints an IDLE line when stereo frames arrive and stays quiet until tracking changes. TRACK means a candidate is being checked. DRIVE or PREDICT shows the estimated rim offset relative to the bin (+X right, +Y forward), time remaining, and requested speed. NO REACH means the predicted offset exceeds top speed times remaining time plus usable rim clearance (default 0.20 m, adjustable with `--catch-margin`), so the bin stops. HOLD indicates a camera timing or stream problem. Use `--jsonl` for per-frame diagnostics. Launch paper from the dashboard. For a reproducible lateral throw use X **0.30 m**, Y **2.42 m**, with the other default studio settings. Observe mode holds the bin stopped.

Press Ctrl-C, reset the simulator, run `.venv/bin/python binpilot.py`, then repeat the same throw after a few idle frames. Look for DRIVE followed by the measured peak speed and check the dashboard outcome. Use one controller at a time. A harder throw can exceed the drivetrain’s acceleration or leave the camera view.

TCP is the default (HTTP 8765, Brain 8766). To exercise the virtual serial protocol instead, pass `--serial /dev/ttysNNN` using the actual device printed at simulator startup. Use `--help` for endpoint overrides. If you change bin height, gravity or speed limit in the dashboard, match them with `--rim`, `--gravity` and `--max-speed`. Restart the controller after changing settings or losing a connection.

## How it works

- **adapters.py** reads both MJPEG streams on separate threads and returns the newest matching frame ID and simulator timestamp. It also implements bounded request/reply communication over TCP or serial.
- **tracking.py** uses OpenCV's MOG2 foreground model to find moving regions regardless of object category. It compares candidate size and stereo reprojection error, triangulates with the calibrated camera mounts, and uses recent motion to associate observations. The tracker integrates measured body velocity and yaw rate between frames to account for camera motion. Its coordinate origin is arbitrary.
- The tracker fits horizontal velocity and a vertical parabola under known gravity. It requires motion toward the bin, checks fit residuals, and solves for the descending crossing of the rim plane. Drive velocity is the remaining horizontal displacement divided by time left, bounded by the configured speed. BinPilot requests stop on missing observations or an invalid prediction. The Brain watchdog covers connection loss.

The fit assumes a point object and ideal gravity. Real trash has size and drag. The simulator also models both, so its independently scored catch can differ from the predicted center crossing. Moving backgrounds or multiple moving objects can confuse the single-target foreground tracker.

## Raspberry Pi and VEX

Use [PI-SETUP.md](PI-SETUP.md) for installation, SSH port forwarding, one/two-camera tuning, image rotation, timing adjustment, dry-run packet logs and physical serial operation.

Share [VEX-TEAM.md](VEX-TEAM.md) with the drivetrain team for **Communication Format v1**, including mandatory version fields, units, request/reply validation and watchdog behavior. Restart both simulator and controller after updating; unversioned peers are rejected.

For local camera tuning, run `.venv/bin/python binpilot.py --usb 0 1 --tune --calibration rig.json` and open **http://127.0.0.1:8767/**. For one camera, replace `--usb 0 1` with `--webcam 0`. Tuning is always dry-run, with assumed zero chassis feedback. It saves estimated geometry, so physical range checks remain necessary.

For simulator testing, run BinPilot normally and open the same vision page. Refresh the simulator dashboard and use **BinPilot practice throw** for a throw relative to the current bin position. Normal Launch trash uses the form's configured coordinates. Use `--dry-run --command-log commands.jsonl` to inspect every requested drive and stop without connecting to the simulated Brain. Keep the bin stationary in that mode.
