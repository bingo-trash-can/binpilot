# First run: cameras, VEX and the complete application

## 1. Install and open

Copy the **entire repository**, including `web/`, to `~/bingo/binpilot` on the Pi. As its normal user:

```sh
cd ~/bingo/binpilot
bash install_pi.sh
```

Open **http://bingo01.local:8767/** (or its IP). The service runs without SSH staying open and starts at boot on `0.0.0.0:8767`. It has no authentication. Once hardware selections are saved, **boot/service restart starts real automatic operation**, without a browser. Keep the test area clear when powering it on.

## 2. Connect both cameras and VEX

Plug both USB cameras into fixed ports with overlapping views. Connect the powered VEX Brain's Micro-B USB port to the Pi with a data cable, and run the team's receiver program.

Under **Hardware and movement settings**, refresh devices and choose Left, Right and the VEX **User Port**. Two nodes from one camera are not two cameras. Prefer the offered USB-port paths: these distinguish identical cameras with duplicate serial numbers. The last verified capture nodes were `/dev/video0` and `/dev/video2`; the User Port was `/dev/ttyACM1`. Verify the current list rather than assuming numbering stays fixed.

Click **Save hardware / reconnect stopped**. Confirm two live images and a successful version-1 reply. Briefly cover each lens to identify physical left/right; swap selections if necessary. One camera can preview and test manual motion, but automatic catching requires two.

## 3. Tune the physical rig

Open **Camera geometry and rotation**. Enter measured lens spacing, height, forward offset, pitch, field of view and image rotations. Apply and save. Then enter the measured rim height and an initial maximum automatic speed of **0.3 m/s**, and click **Apply limits**. Both actions stop movement; press Start when ready to resume.

Check displayed range with a tape measure and verify that **Pairs** increases. If pairing is intermittent, use the timing guidance in [PI-SETUP.md](PI-SETUP.md). The initial geometry is approximate and does not become physically calibrated merely because pictures appear.

## 4. Verify motors before catching

First support the chassis with wheels clear or use a clear test area. Open **Manual motor test** and hold each direction briefly. Buttons request 0.15 m/s translation or 15 degrees/s yaw. Release to stop; test the main Stop button too. Compare commands and encoder feedback with actual wheel movement.

The supplied firmware requires all four motors on **ports 1–4**. `Movement feedback unavailable` means at least one fails its installed check. A stop/state reply can succeed while drive is rejected. The firmware caps chassis requests at 0.60 m/s; increasing the Pi limit above that cannot make it faster and makes the reach estimate misleading.

VEX converts chassis requests to wheel speeds and must stop on its own 500 ms command-loss watchdog. Test that behavior on the supported chassis. A Pi stop button is not a substitute for the physical stop input.

## 5. Start the full loop

Click **Start**. With two cameras and working VEX, the existing vision loop now predicts incoming throws and requests movement. The browser can close; automatic catching continues. **Stop** disarms motion while preserving observation. Stale camera observations cause stop commands; automatic mode resumes when fresh observations return. A rejected command disarms the session and shows the error.

Watch processing pairs/s, frame age, prediction and feedback. `NO REACH` means the target exceeds the configured speed/time reach estimate. Faster preview pictures alone do not prove lower perception latency or a successful catch.

## Verified boundaries

On November 30, the Pi's boot service was enabled; the old saved dry-run setting explained why no real commands were sent. Direct VEX stop/state checks succeeded, but a zero-speed drive was rejected with `Movement feedback unavailable`, so the authorized nonzero motor test was not performed. Both cameras are distinct and have delivered paired images. Actual wheel direction, watchdog timing, physical calibration and catch rate still require bench validation.
