# Pi installation and troubleshooting

For the normal operating sequence, use [PI-FIRST-RUN.md](PI-FIRST-RUN.md).

## Installation and updates

Use Raspberry Pi OS with SSH enabled. Copy this complete repository to the Pi; do not copy the Mac virtual environment. `bash install_pi.sh` installs `python3-venv`, `python3-numpy`, `python3-opencv`, `python3-serial` and `v4l-utils`, grants camera/serial group access, runs tests and installs the boot service. All application code remains in this folder; `/etc/systemd/system/binpilot.service` is only the generated service registration.

Example update from the local checkout:

```sh
rsync -av --exclude='.git/' --exclude='.venv*/' --exclude='__pycache__/' --exclude='rig*.json*' --exclude='console.json' --exclude='*.jsonl*' --exclude='*.mp4' ./ bingo@bingo01.local:bingo/binpilot/
ssh bingo@bingo01.local
cd ~/bingo/binpilot
.venv/bin/python -m unittest -q
sudo systemctl restart binpilot
```

Stop operation before updating. Restarting starts automatic operation again. Updates preserve the Pi's calibration and hardware selections. Do not run two controllers against the same cameras/serial port.

```sh
systemctl status binpilot --no-pager
journalctl -u binpilot -n 80 --no-pager
sudo systemctl stop binpilot
sudo systemctl start binpilot
```

The web Stop button stops robot motion, not the service. To run manually instead, stop the service and execute `.venv/bin/python start_pi.py`. It serves on all IPv4 interfaces by default; `--bind 127.0.0.1` restricts access to a local/SSH tunnel.

## Camera identity and timing

`v4l2-ctl --list-devices` and `ls -l /dev/v4l/by-path/` show the devices. The app prefers distinct USB-port capture paths, collapses aliases and excludes internal codec nodes. Keep cameras on their configured ports. Frame buffers are bounded; paired frames are consumed once, preferring fresh observations.

The cameras are not hardware synchronized. Each reader timestamps delivery to the Pi. The matcher subtracts **Right delivery delay** from the right timestamp and accepts pairs within **Maximum corrected delivery skew** (default 18 ms). Persistent mismatches may require a measured offset; increasing skew admits less simultaneous observations and can reduce depth accuracy. Frames older than 150 ms at the freshness check are rejected. Exposure/readout latency before USB delivery is not measured.

Linux capture uses V4L2 and requests MJPEG to reduce USB bandwidth. Poor lighting, long auto-exposure, shared-hub bandwidth and power problems can reduce camera rate. Fix these rather than widening timing limits indefinitely. Rotation and approximate geometry are saved in `rig.json`; back it up before reflashing.

## Performance and preview

The main loop and browser requests are separate. The UI reports processed stereo pairs/s, vision time, serial time and host-delivery frame age. Browser refresh fps can count repeated images. JPEGs are limited to 960 pixels wide at quality 70 and cached per published frame; slow clients do not create a video queue in the vision loop. Foreground modeling uses a 320-pixel maximum dimension, then maps detections back to original camera coordinates for stereo geometry.

A slow preview alone is not proof of slow perception. Low processing rate or high frame age is material: investigate the displayed vision/serial times, camera delivery rate and lighting. VEX reads/writes have 0.4-second timeouts; a stalled link fails the session rather than continuing on unacknowledged movement.

## VEX connection

Use `.venv/bin/python -m serial.tools.list_ports -v` and select the interface described as **VEX Robotics User Port**, not the Communications/Programming Port. Match [Communication Format v1](VEX-TEAM.md). The supplied firmware needs all motors on ports 1–4 and reports encoder-derived yaw, so an IMU is not required.

An error reply is not a successful command. `Movement feedback unavailable` comes from the receiver's motor checks; `Bumper pressed` comes from its stop input. Correct the cause, then Start. Disconnects/timeouts retry while automatic operation is requested; explicit firmware rejection does not repeatedly replay drive commands.

The optional missing-feedback setting accepts omitted/null velocity fields as labeled assumptions, but never ignores version mismatch, error replies or absent acknowledgements. It cannot compensate for actual camera movement without feedback.

## Development-only CLI

These remain available separately from the real-hardware web UI:

```sh
.venv/bin/python binpilot.py --webcam 0 --tune --calibration rig.json
.venv/bin/python binpilot.py --usb 0 2 --calibration rig.json --serial /dev/ttyACM1 --observe
.venv/bin/python binpilot.py --usb 0 2 --calibration rig.json --dry-run --show-commands
```

Run `.venv/bin/python binpilot.py --help` for all options. `--dry-run` never opens VEX. Camera/VEX errors and outgoing packets are inspectable in the UI and service journal. `vex-run.jsonl` rotates at 5 MiB with two backups; recordings, settings and logs stay out of Git.
