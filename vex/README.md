# VEX receiver reference

`receiver-reference.cpp` is the unmodified VEXcode source supplied by the team on November 24, 2026. It is stored here for interface review; the Pi does not compile, upload or execute it.

The code maps chassis velocity to four X-drive motors on ports 1–4, uses wheel encoders for XY/yaw feedback, and checks a bumper on three-wire port A. It caps planar speed at 0.60 m/s, yaw at 90 degrees/s and motor speed at 200 RPM. `stop` and `state` replies can succeed even if a motor is absent; every `drive`, including zero velocity, is rejected with `Movement feedback unavailable` unless all four motors report installed. This rejection was observed on the connected Brain. Check power, cables, port numbers and the installed motors before trying movement.

The bumper sets a latched `emergencyStop` flag which this source does not clear. Its drive handler also calls `updateMotors()` directly, so bumper-latch behavior needs review by the firmware team; the Pi UI cannot reset that flag. The parser stores decoded strings and numeric tokens in the same string representation, so it does not strictly distinguish quoted numbers from JSON numbers. Shared `volatile` targets are assigned separately, not as an atomic three-value update. These are firmware review observations, not changes applied to the Brain.

Validated from the Pi: version-1 stop and state replies. Physical wheel directions, watchdog timing and actual chassis speed remain bench checks. Protocol definition: ../VEX-TEAM.md.
