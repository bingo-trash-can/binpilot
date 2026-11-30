# BinPilot code guide

This folder contains all BinPilot-owned Python, browser JavaScript/HTML/CSS, installation code, tests and documentation. There are no imports from another checkout, downloads of application source at runtime, external web assets, YOLO weights or required cloud services. Standard Python libraries and installed OpenCV, NumPy and pyserial are dependencies, not copied application source. Raspberry Pi OS supplies camera/USB drivers and systemd. The VEX team's separately installed firmware is required to operate the motors.

## Entry points and deployment

- `start_pi.py`: the installed application's entry point. Creates one persistent web monitor and a `Console` that starts/stops the shared processing loop. Defaults to `0.0.0.0:8767`, without authentication. It loads the local `web/console.html` and `web/console.js` controls, status polling and manual-only heartbeat.
- `binpilot.py`: the same processing loop, also usable directly from the command line for physical hardware or the simulator. `parse_args()` supports either CLI arguments or the list built by the console. `run()` owns cameras, VEX, the log and cleanup. A console-supplied monitor stays alive across connection failures.
- `install_pi.sh`: run as the normal Pi user. Installs OS packages, creates `.venv`, runs tests and generates `/etc/systemd/system/binpilot.service`. The generated unit points to `start_pi.py` **inside this folder**. It runs as the installing user with video/dialout access, restarts on process failure and uses SIGINT for orderly stopping. There is no application code stored in `/tmp` or outside this folder by the installer; the system service registration necessarily lives under `/etc`.
- `webcam_test.py`: optional short MP4 recording utility using the same motion detector. It is not used by the installed service and cannot command motors.

## Runtime flow

```mermaid
flowchart TD
    Boot[systemd starts start_pi.py] --> UI[Persistent web console]
    UI --> Select[Select cameras and VEX; save console.json]
    Select --> Loop[binpilot.run in one worker thread]
    Loop --> Stop[Startup stop and versioned acknowledgement]
    Stop --> Capture[OpenCV camera readers]
    Capture --> Pair[Pair frames by corrected host delivery time]
    Pair --> Detect[MOG2 foreground blobs]
    Detect --> Stereo[Stereo association and triangulation]
    Stereo --> Fit[Motion compensation and ballistic fit]
    Fit --> Rim[Predict descending rim crossing]
    Rim --> Intent[Controls: observe, manual or automatic]
    UI --> Intent
    Intent --> Link[Brain serial request and validated reply]
    Link --> VEX[VEX firmware translates chassis velocity to wheel speeds]
    Link --> Loop
    Loop --> Preview[Boxes, range, timing, prediction and feedback]
    Preview --> UI
```

With one camera, the loop displays foreground boxes and supports console manual movement, but does not estimate range or automatically catch. The standalone one-camera command remains stop-only. With two cameras, observation and automatic modes share identical perception; only the final command selection changes.

## Files and responsibilities

| File | Main public interfaces | Responsibility |
|---|---|---|
| `control.py` | `Controls.update`, `Controls.select` | Thread-safe intent; no serial I/O. Automatic service mode is independent of the browser; manual control has an expiring lease. |
| `adapters.py` | `Pair`, `UsbCameras`, `SimCameras`, `Brain`, `DryBrain`, `CommandLog` | Hardware/simulator boundary, frame timing, transport and outgoing command records. |
| `tracking.py` | `MotionDetector`, `Eye`, `Tracker.observe`, `command` | Pixel motion, camera geometry, 3-D association, ballistic prediction and bounded XY target speeds. |
| `rig.py` | `default_rig`, `build_rig`, `load_rig`, `save_rig`, `orient` | Rig validation, approximate pinhole geometry, atomic settings writes and image rotation. |
| `protocol.py` | `packet`, `decode`, `validate_reply` | Communication Format v1 framing, type checks, version checks and optional missing-feedback assumptions. |
| `preview.py` | `Preview.publish`, `Preview.encode`, HTTP handlers | Live JPEG rendering and status/settings/control endpoints. Basic monitor HTML/CSS/JavaScript is embedded here. |
| `tuning.py` | `Tuner.settings`, `Tuner.update`, `FORM` | Embedded camera tuning form; locked updates and calibration version changes. |
| `start_pi.py` | `Console.devices`, `Console.handle`, `Console.work`, `main` | Device discovery, saved selection, worker lifecycle and persistent web service. |
| `binpilot.py` | `chassis_motion`, `mono_preview`, `run`, `parse_args` | Shared application orchestration, validation, command selection and stop/cleanup. |

Runtime classes and functions have inline docstrings describing contracts and units. Comments cover coordinate transforms, gravity correction, background resets, timing and browser lease ownership.

## How recognition and prediction work

There is no semantic trash classifier. OpenCV MOG2 learns the background and returns foreground motion. `MotionDetector.candidates()` suppresses its first frame, median-filters the mask and retains up to ten compact blobs after contour-area and shape checks. Amber rectangles show these candidates, which can include hands or other moving objects.

Foreground modeling runs at a maximum 320-pixel image dimension; blob area, centers and boxes are mapped back to capture coordinates. This reduces CPU cost but can lose detail on small/distant objects. Each `Eye` converts a candidate pixel center to an undistorted normalized ray. The stereo tracker tries candidate pairs, triangulates them and rejects inconsistent size, reprojection error, points behind a camera, points below the rim and implausible range/motion. Short track history favors the same moving object. Green rectangles identify the selected pair; distance is from the bin's coordinate origin.

The tracker integrates reported XY chassis speed and yaw rate into an arbitrary local frame. It stores up to eight observations. Given gravity `g`, adding `0.5*g*t²` to the observed height makes the ideal parabolic trajectory linear in time; NumPy fits velocity and position. Residual and incoming-motion checks reject poor tracks. Solving the height equation for the descending rim crossing produces a remaining time and XY offset, corrected for observation age.

`command()` divides displacement by remaining time and caps the velocity magnitude. The controller also rejects targets outside its speed/time/clearance reach estimate. This does not model a complete drivetrain acceleration profile or guarantee a physical catch. Camera calibration, blur, frame skew, drag, occlusion and missing chassis feedback all affect performance.

Camera discovery prefers `/dev/v4l/by-path/*usb*-video-index0`, since identical cameras can expose the same serial number and collide under `by-id`. Duplicate USB/USBv2 aliases are collapsed by their real capture node and internal codec nodes are excluded. Keep the physical USB-port assignment consistent with the saved left/right selection.

## Timing, threads and movement ownership

The HTTP server uses request threads. `Console` manages one production worker; that worker alone calls `Brain.request()`. Two-camera capture uses one OpenCV thread per camera with bounded frame buffers. Linux uses the V4L2 backend and requests MJPEG USB transport to reduce shared-hub bandwidth. Shutdown joins the capture threads so their camera handles are released before a new session opens them. Physical pairing uses the Pi's monotonic host-delivery timestamps, a configurable right-camera delay and skew tolerance, not synchronized camera exposures. Stereo observations older than 0.15 seconds are rejected by the processing loop. Simulator mode instead pairs rendered frame IDs and simulator timestamps received over HTTP; physical mode requires no simulator or absolute position.

Manual controls send a heartbeat every 200 ms and expire after 0.6 seconds without the owning browser. Manual translation is capped at 0.3 m/s and yaw at 30 degrees/s; buttons use 0.15 m/s and 15 degrees/s. Stop, disconnect and settings changes disarm movement. The next loop cycle sends stop; VEX must independently enforce its 500 ms watchdog if Python or serial I/O stalls.

The Pi service restores saved hardware selections and starts real automatic mode on boot. Old `dry` settings are migrated to false. Automatic mode continues without a browser; stale frames return stop but do not cancel automatic intent, allowing recovery when fresh frames resume. The supervisor retries startup/disconnection failures every three seconds while Start is requested. Explicit firmware rejection cancels that intent until the operator corrects it and presses Start. Startup and cleanup still request stop before any new drive decision. The CLI retains explicit dry-run for development.

Performance fields measure processed pairs/s, vision time, serial round-trip time and frame age at command completion. JPEG encoding occurs in the HTTP thread, is cached for each published frame, and resizes the combined preview to at most 960 pixels wide at quality 70. Browser refresh rate is measured separately and may include repeated images. `cv2.setNumThreads(1)` avoids oversubscribing Pi cores; capture threads remain independent.

## HTTP API and embedded frontend

All browser resources are served by this application; no CDN, frontend build or Node installation is required. The API is unauthenticated and intended for the local network. Mutation endpoints require `X-BinPilot: tuning` and a bounded JSON object; this header is not authentication. Responses are JSON except the page and JPEG.

| Method/path | Purpose |
|---|---|
| `GET /` | Embedded monitor, optional console and tuning form. |
| `GET /console.js` | Local control-panel JavaScript; no external assets. |
| `GET /devices` | Camera capture paths and serial descriptions; console only. |
| `GET /status` | Latest processing state, requested command, latest reply, feedback assumptions, timing, prediction and connection error. |
| `GET /frame.jpg` | Annotated camera tile(s); 503 when no sufficiently recent frame is available. |
| `GET /settings` | Current editable approximate camera geometry, once a tuner is available. |
| `POST /settings` | Validate, atomically save and apply rig settings; return controls to observe. |
| `POST /limits` | Validate and save rim height/max automatic speed without reconnecting; disarm movement and reset the trajectory if rim height changes. |
| `POST /start` | Connect saved real hardware if needed and arm autonomous stereo operation. |
| `POST /connect` | Save left/right camera, serial port, fallback flag, rim height and max automatic speed; reconnect stopped. Reject while a worker is running. |
| `POST /disconnect` | Disarm, request worker shutdown and wait briefly for cleanup. |
| `POST /control` | `action`: `stop`, `auto`, `jog` or `heartbeat`; jog includes `vx`, `vy`, `omega`; browser `client` identifies lease owner. |

The console persists `left`, `right`, `serial`, `fallback`, `rim`, `speed` and a compatibility `dry: false` field. `/control` changes intent, not motor state directly. A running worker and a successful VEX reply are distinct from proof of physical movement. The UI shows the latest reply and last command so the operator can compare them with the wheels.

## Communication and files on the Pi

`Brain` exchanges newline-terminated UTF-8 JSON over 115200-baud serial (or simulator TCP). Requests contain `version: 1`. Every request must receive an acknowledgement; missing/invalid responses close the link without replay. The complete contract, axes, units and watchdog rules are in [VEX-TEAM.md](VEX-TEAM.md).

`--allow-missing-feedback` accepts omitted/null motion in otherwise successful v1 replies and labels local zero assumptions. Other supplied values are still validated. It is a compatibility relaxation, not full v1 feedback compliance or visual odometry. VEX may derive motion from encoders; an IMU is not mandatory.

| Path | Contents |
|---|---|
| `.venv/` | Local Python environment using Pi OS-installed libraries. |
| `rig.json` | Saved geometry, rotations and frame timing. Created on first connection if absent. Defaults require physical measurement. |
| `console.json` | Saved device selections and run limits; the service automatically starts on each boot. |
| `vex-run.jsonl` | Outgoing command log, including state polls; rotates at 5 MiB with two backups. Not a recording of every reply. |
| systemd journal | Application output and service diagnostics, viewed with `journalctl -u binpilot`. |

The first three local state paths and command logs are not source files to share between unrelated rigs. The deployment command copies code/docs/scripts and preserves Pi state. For updates, disconnect from the UI, transfer the checkout and restart the service. A reflash removes the saved calibration unless it was backed up.

## Tests and evidence

Run `.venv/bin/python -m unittest -q` from this folder. The tests require a local loopback listener for the HTTP integration test. An additional embedded-JavaScript syntax test uses Node when present on the development machine; it is skipped on a Pi without Node, which is not an application dependency.

- `test_control.py`: all manual directions, limits, disarming, camera loss, browser lease expiry/ownership and a real local HTTP server connected to the production worker with fake camera/VEX objects.
- `test_hardware.py`: frame pairing/skew, calibration, rotation, settings writes, simulated serial exchanges and shared-loop startup/shutdown behavior.
- `test_protocol.py`: version mismatch, framing, duplicate keys, invalid numbers, transport closure and optional feedback fallback.
- `test_tracking.py`: synthetic stereo trajectories, moving-rig compensation and rejection of outgoing motion.

Passing tests demonstrates software behavior under these inputs. It does not establish physical stereo accuracy, VEX receiver compatibility, motor direction, braking or catch rate. Follow [PI-FIRST-RUN.md](PI-FIRST-RUN.md) for those checks.

The `vex/` directory contains the team-supplied firmware reference and integration notes; it is not executed by Python. The web UI reports underlying Linux capture nodes to help distinguish identical camera models.
