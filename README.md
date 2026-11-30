# BinPilot

BinPilot uses two cameras to track a thrown object, predict where it crosses a bin's rim, and request chassis motion from a VEX V5 Brain. The Pi owns vision and prediction; VEX owns wheel control, encoder feedback and its independent stop watchdog.

## Run on the Pi

Copy this repository to the Pi, then run once as the normal SSH user:

```sh
bash install_pi.sh
```

Open **http://bingo01.local:8767/**, or use the Pi's IP. The installer enables the `binpilot` service at boot, listening on all IPv4 interfaces. There is no authentication; keep it on your trusted local network.

Select both physical cameras and the VEX **User** serial port under **Hardware and movement settings**. Save, then click **Start**. After configuration, subsequent boots connect real hardware and start automatic catching without a browser. **Stop** holds the chassis still while keeping cameras and feedback online. Settings changes also stop motion. Automatic operation resumes with Start; a later service restart starts it again.

The normal Pi UI has no dry-run switch. The CLI retains explicit `--dry-run` for development. Missing devices are retried every three seconds when automatic operation is requested; a VEX command rejection stops retries until the problem is corrected and Start is pressed.

**Manual motor test** provides hold-to-move controls. Releasing a button or losing its browser heartbeat stops manual motion. Automatic mode does not depend on the browser. VEX must enforce its own 500 ms watchdog.

## What the monitor means

- **Processing pairs/s** is the rate of stereo observations processed by the vision loop.
- **Vision / serial / frame age** separate computation, VEX round trips and host-delivery-to-command latency. Host delivery time is not the camera's exposure timestamp.
- **Browser refresh fps** measures displayed JPEG refreshes, which can include duplicate frames. Preview networking does not pace the vision loop.
- Amber boxes show moving candidates; green boxes identify a stereo match and estimated range. One camera supports preview/manual checks but cannot automatically intercept.

## Recognition and limits

OpenCV MOG2 detects motion; there is no YOLO model or semantic trash classifier. Candidates are associated across cameras and time, triangulated, compensated using reported chassis motion, then fitted to a gravity-based trajectory. NumPy solves the descending rim crossing; the Pi sends body-relative `vx`, `vy` and optional `omega` rather than individual wheel speeds.

Foreground detection uses a maximum 320-pixel image dimension for Pi performance, mapping results back to calibrated image coordinates. This trades small-object detail for speed. Capture stays at the calibrated resolution; preview JPEGs are separately resized/compressed. The model assumes ideal gravity, short tracks and accurate camera geometry. It does not guarantee catches or account fully for drag, occlusion, wheel slip or drivetrain acceleration.

## Development and simulator

All BinPilot-owned code is in this repository. Required libraries: Python 3.11+, NumPy, OpenCV and pyserial. The web UI uses local files only; no Node build or cloud service is required.

```sh
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python -m unittest -q
```

For the separate BinGo simulator, start its server, then run `.venv/bin/python binpilot.py --observe`. Remove `--observe` to enable simulated interception. Physical Pi operation does not require the simulator checkout.

Tests use synthetic frames, mocked hardware and a local HTTP server. They do not establish physical catch accuracy. The optional JavaScript syntax check runs when Node is installed. CI runs the suite on Linux. Generated calibration, device selections, logs, environments and recordings are ignored by Git; do not add local credentials.

## Documentation

- [First run](PI-FIRST-RUN.md): connect both cameras/VEX, tune, test, start and stop.
- [Pi setup and troubleshooting](PI-SETUP.md): deployment, service commands, timing and CLI options.
- [Code guide](CODE-GUIDE.md): module map, processing/control lifecycle and HTTP API.
- [Communication Format v1](VEX-TEAM.md): exact firmware contract.
- [VEX reference notes](vex/README.md): supplied firmware and known integration limitations.
