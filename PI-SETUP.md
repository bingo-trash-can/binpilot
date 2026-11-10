# BinPilot on a Raspberry Pi

Use Raspberry Pi OS Lite (64-bit), with SSH, a hostname, username and Wi-Fi configured in Raspberry Pi Imager. These instructions use hostname `binpilot.local` and username `robot`; replace them with yours. A Pi 4 or 5 is a practical starting point, but tracking rate must be measured on the actual cameras and Pi. The browser runs on your laptop. [Official headless installation guide](https://www.raspberrypi.com/documentation/computers/getting-started.html)

## 1. Install and copy the project

On the Pi over SSH:

```sh
ssh robot@binpilot.local
sudo apt update
sudo apt install -y python3-venv python3-numpy python3-opencv python3-serial v4l-utils rsync
sudo usermod -aG video,dialout "$USER"
mkdir -p ~/BinPilot
exit
```

The group change takes effect when you log in again. On your Mac, from the BinPilot folder:

```sh
rsync -av --exclude='.venv' --exclude='__pycache__' --exclude='.git' --exclude='*.mp4' --exclude='*.jsonl' ./ robot@binpilot.local:BinPilot/
ssh -L 8767:127.0.0.1:8767 robot@binpilot.local
cd ~/BinPilot
python3 -m venv --system-site-packages .venv
.venv/bin/python -m unittest -v
```

This environment uses the Pi OS OpenCV/NumPy/pyserial packages installed above. It needs no desktop or OpenCV GUI window. Keep the SSH session open and visit **http://127.0.0.1:8767/** on your Mac after starting a command below. If that local port is already occupied, use `ssh -L 8877:127.0.0.1:8767 robot@binpilot.local` and browse to port 8877. [Official remote access guide](https://www.raspberrypi.com/documentation/computers/remote-access.html)

## 2. Identify camera and VEX devices

On the Pi:

```sh
v4l2-ctl --list-devices
ls -l /dev/v4l/by-id/
python3 -m serial.tools.list_ports -v
```

The capture adapter supports USB/UVC cameras exposed through OpenCV VideoCapture. Identify the actual video capture nodes; one camera can expose multiple nodes, including metadata. Use two different physical cameras for stereo. Stable `/dev/v4l/by-id/...` paths work with `--usb` and `--webcam`, or use indices such as 0 and 2. CSI ribbon cameras requiring Picamera2 need a separate capture adapter.

The VEX receiver must first implement the [communication outline](VEX-TEAM.md). Use the user-data serial device verified by that team. The example `/dev/ttyACM0` below is a placeholder; enumeration alone does not establish that the V5 firmware understands the protocol.

## 3. Start with one camera

```sh
.venv/bin/python binpilot.py --webcam 0 --tune --calibration rig.json --command-log single-camera.jsonl
```

Open the browser page through the tunnel. Use **Left clockwise image rotation** to orient the feed, then **Apply and save**. The camera belongs in the left slot when testing singly. Settings save to `rig.json` on the Pi.

This mode displays motion boxes and WOULD SEND stop messages. One ordinary camera does not provide the stereo depth needed by this controller, so it always emits stop in dry-run. No VEX connection opens. Move a piece of paper across the view after an empty-background second. Press Ctrl-C to finish.

## 4. Tune two cameras

Mount both cameras rigidly, with their views overlapping, and run:

```sh
.venv/bin/python binpilot.py --usb 0 2 --tune --calibration rig.json --command-log tuning.jsonl
```

If your devices use different indices, substitute them. Tuning always runs in dry-run. Hold the rig stationary; its feedback is explicitly assumed to be zero.

In the browser:

1. Rotate each image until up is up and right is right. Select 0, 90, 180 or 270 degrees clockwise. Rotation affects both detection and geometry.
2. Measure lens-center spacing in metres. Enter lens height above the floor and forward distance from bin center. This tuning model assumes equal height/forward position for both cameras and places them symmetrically around the bin center.
3. Enter camera pitch up and each camera's yaw left in degrees. Parallel cameras use yaw zero. Measure these relative to the bin axes.
4. Enter each camera's horizontal field of view **after rotation**. A 90-degree rotation exchanges horizontal and vertical field of view. The generated model assumes square pixels, a centered optical axis and zero distortion.
5. Click **Apply and save**. The detector resets to the new geometry. Move a small object at several tape-measured positions. Green labels report 3D distance from the bin origin at floor height. Compare with that same origin, rather than distance from the lens.

The tuning file defaults to raw capture size 640×480 at requested 30 FPS. If your cameras require another mode, stop the program, edit `image_size` and `fps` in `rig.json`, and restart tuning. Apply once to regenerate intrinsics for the new size. Actual delivered resolution must match the configured size.

**Spacing alone is insufficient for accurate distance.** This built-in tool estimates lens intrinsics from field of view. For physical catching, validate ranges throughout the working volume. A measured OpenCV calibration can replace each eye's K and distortion plus its measured mount pose. Intrinsics must describe the already rotated image. A measured file can omit `tuning`; then ordinary stereo mode reads it, while `--tune` refuses to overwrite it with approximate geometry.

## 5. Handle unequal camera timing

Each camera has its own continuous reader and a bounded recent-frame queue. BinPilot selects the newest pair within **Maximum corrected delivery skew**, uses each frame once, and drops frames older than 150 ms. A missing pair triggers stop. The page shows pair count, pairing timeouts and accepted skew.

The default tolerance is **18 ms**, roughly half a 30 FPS frame period. Start there. If pairs are frequently rejected, inspect frame rates, lighting/exposure and USB load. Increase tolerance only after checking the distance error on moving objects. At 5 m/s, an exposure difference of 18 ms corresponds to 9 cm of object movement.

**Right delivery delay to subtract** corrects a measured consistent right-camera delay. For example, +10 ms treats a right frame received at 1.010 s as corresponding to 1.000 s. Use a visible flash or another common timed event to investigate lag. Do not adjust this merely to maximize pair count.

These are host delivery timestamps. Driver buffering, unequal exposure times and rolling shutter can still affect distance. The setting does not synchronize exposures. Hardware-synchronized stereo is the path to tighter timing if validation shows this is necessary.

## 6. See the complete commands without VEX

After tuning, keep both cameras stationary and run:

```sh
.venv/bin/python binpilot.py --usb 0 2 --calibration rig.json --dry-run --command-log commands.jsonl
```

Throw a soft object through the shared view, above the configured rim plane. The default rim height is 0.70 m; adjust with `--rim HEIGHT_METRES` to match your test. You will see packets such as:

```text
WOULD SEND {"version": 1, "type": "stop"}
WOULD SEND {"version": 1, "type": "drive", "vx": 0.3, "vy": 0.4, "frame": "body"}
WOULD SEND {"version": 1, "type": "stop"}
```

Drive values depend on the observed throw. The console shows command-type changes immediately and refreshes at most once per second while the type is unchanged. The browser shows current packets and recent traffic. `commands.jsonl` records **every** outgoing state/drive/stop packet with local monotonic time and dry-run/connected mode. Startup, target loss, timing failure and orderly shutdown all request stop. Ctrl-C also records a final stop. No motor link is opened in dry-run, and feedback remains zero, so keep the test rig stationary.

## 7. Connect VEX

Stop camera-only testing. With the VEX receiver ready, run the stop-only check first:

```sh
.venv/bin/python binpilot.py --usb 0 2 --calibration rig.json --serial /dev/ttyACM0 --observe --show-commands
```

Confirm that reported motion is near zero at rest and that the serial requests receive acknowledgements. The VEX team's bench test should confirm X/Y signs, actual speed feedback and the 500 ms local watchdog. Then enable drive with a small measured speed limit:

```sh
.venv/bin/python binpilot.py --usb 0 2 --calibration rig.json --serial /dev/ttyACM0 --max-speed 0.3 --show-commands --command-log vex-run.jsonl
```

Remove `--observe` to enable motion. Set rim height and speed limit to the real rig. A small limit will reject many throws as NO REACH; raise it only to a speed the drivetrain has demonstrated. BinPilot prints SENT after writing a packet; actual acceptance still depends on the VEX acknowledgement. On a communication timeout it exits. The Brain watchdog must independently stop the robot if the process or cable fails.

## Validation boundary

The tuning page, save/rotation controls, command logging, packet framing, synthetic stereo timing, and simulator regression can be checked on the Mac. Pi capture rate, lens calibration, exposure synchronization, V5 serial channel and physical motion must be checked on the installed hardware.
