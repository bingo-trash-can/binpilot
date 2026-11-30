# Temporary partial-motor bench test

1. Replace the VEX project's main source with `receiver-bench.cpp`, build, upload and **run** it in VEXcode. This file has not been compiled against the VEX SDK here.
2. The assumed order is **front-left 20, front-right 11, rear-left 1, rear-right 10**. Correct the four declarations if the physical order differs.
3. In BinPilot, keep **Allow missing motion feedback** enabled. Click **Stop**, then use **Manual motor test**. Do not enable automatic catching with an incomplete/unverified drivetrain.
4. Hold each direction briefly. The receiver caps requests at 0.15 m/s and 15 deg/s. At least one motor must be detected; unavailable motors are skipped. Check signs and wiring before increasing limits.
5. The reply includes `motor_ports`, `motors_installed`, `bench_mode` and `feedback_valid`. With any motor absent, `body_velocity` and `omega` are null; BinPilot labels its fallback assumptions. Full-wheel feedback remains encoder-derived and assumes the configured wheel geometry.

The smaller motor's gearing, torque and physical drive arrangement are not established by this change. Port mapping, motor signs, equal wheel speeds and chassis feedback must be validated before enabling catching. The watchdog remains 500 ms, and the bumper stays latched until the VEX program restarts. The original source is retained in `receiver-reference.cpp`.
