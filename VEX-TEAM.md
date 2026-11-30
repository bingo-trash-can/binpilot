# Communication Format v1

**BinGo Raspberry Pi–VEX V5 Control Protocol**  
**Status:** Project protocol specification  
**Protocol version:** 1  
**Specification date:** 10 November 2026  
**Transport profile:** UTF-8 JSON Lines over bidirectional serial  
**Implementations:** BinPilot client and BinGo simulated Brain. Physical V5 receiver implementation is assigned to the VEX team.

## 1. Purpose and scope

This specification defines how the Raspberry Pi requests movement of the complete BinGo chassis and how the VEX V5 Brain reports its current measured movement.

The Pi receives camera images, estimates an incoming object's trajectory, predicts its crossing of the bin's rim, and selects a desired chassis velocity. The Brain converts that velocity into commands for the installed wheels and motors. The Brain returns measured chassis motion so the Pi can account for camera movement while updating the trajectory.

A successful exchange means that a request was accepted and current feedback was returned. Catching an object additionally depends on perception, calibration, available time, traction and drivetrain performance.

Camera images, target coordinates, absolute position and individual wheel commands are outside this protocol. Each team is responsible for the conversion between its own internal representation and the messages defined here.

## 2. Conformance language

**MUST** and **MUST NOT** identify mandatory requirements. **SHOULD** identifies a recommendation whose omission requires an understood engineering reason. **MAY** identifies optional behavior.

A conforming v1 implementation MUST satisfy the requirements applicable to its role. An implementation MUST NOT claim v1 compatibility merely because it accepts JSON or exposes a serial port.

## 3. Roles and responsibilities

### 3.1. Raspberry Pi — client

The Pi MUST initiate all request/reply exchanges. It MUST select a desired chassis velocity, transmit it in the robot-relative coordinates defined below, and validate the reply before sending another request.

The Pi MUST use measured feedback when compensating for chassis motion. It MUST request stop when it cannot produce a usable interception command, including missing or stale camera observations. It MUST request stop at startup and during orderly shutdown.

### 3.2. VEX V5 Brain — receiver

The Brain MUST parse and validate each request before applying it. It MUST translate desired chassis motion into the appropriate wheel directions and speeds for the installed drivetrain.

The VEX implementation owns wheel geometry, motor port assignments, gearing, wheel diameter, motor control loops, acceleration limits and local speed limits. It MUST estimate actual chassis velocity from its sensors and drivetrain model.

The Brain MUST enforce its own communication-loss watchdog, independently of the Pi and independently of blocking serial operations.

### 3.3. Required drivetrain capability

The drive command specifies simultaneous planar X and Y translation. The physical drivetrain MUST support the requested motion components. If it cannot execute a request, the receiver MUST reject it rather than acknowledge a different movement. Normal saturation against configured limits is permitted under Section 8.2.

## 4. Coordinates and quantities

Coordinates are attached to the chassis. The reference orientation is the robot's designated forward direction.

| Quantity | Positive direction | Negative direction | Unit |
| --- | --- | --- | --- |
| X velocity | Right | Left | Metres per second |
| Y velocity | Forward | Backward | Metres per second |
| Angular velocity | Turn left, counterclockwise viewed from above | Turn right, clockwise viewed from above | Degrees per second |

Values apply simultaneously. For example, vx = 0.30 and vy = 0.40 requests forward-right motion with speed sqrt(0.30² + 0.40²) = 0.50 m/s. Components MUST NOT be interpreted as percentages, motor RPM, distances or separate sequential movements.

The body frame rotates with the chassis. A stored body-frame target continues to mean the same right/forward components relative to the current chassis orientation. The Brain MUST NOT require an absolute heading to interpret a body-frame request.

## 5. Transport and framing

### 5.1. Serial profile

The physical link MUST provide bidirectional ordered bytes with these settings:

| Setting | Required value |
| --- | --- |
| Baud rate | 115200 |
| Data bits | 8 |
| Parity | None |
| Stop bits | 1 |
| Hardware flow control | Disabled |
| Software flow control | Disabled |

The VEX team MUST establish a user-data channel supported by its selected V5 programming environment. A USB cable or enumerated device alone does not implement this protocol. Port names are deployment configuration and MUST NOT be embedded as universal constants.

The simulator also provides TCP on loopback port 8766. TCP uses the same message bytes. Its HTTP dashboard API is a separate interface.

### 5.2. Message boundary

Each message MUST contain exactly one JSON object encoded as UTF-8, followed by one LF byte, hexadecimal 0A. Senders MUST NOT include a byte-order mark or pretty-print a message across multiple lines. An escaped newline within a JSON string is allowed.

A message, including its terminating LF, MUST NOT exceed 4096 bytes. Receivers MUST buffer partial reads until LF. A single transport read may contain part of a message, one message or multiple messages. Receivers MUST process complete messages in order.

Receivers MAY accept CR immediately before LF as JSON whitespace. Senders MUST emit LF only. Blank lines are invalid requests.

When the size limit is exceeded, the receiver MUST NOT execute any part of the oversized line. It MAY close the connection. If it keeps the connection open, it MUST discard through the next LF before accepting another message. The watchdog remains active throughout.

### 5.3. JSON rules

Object member order and insignificant JSON whitespace have no meaning. Member names and string values are case-sensitive. Duplicate object member names MUST be rejected.

Numbers MUST be finite JSON numbers. NaN, Infinity, numeric strings, null and booleans MUST NOT be accepted in numeric fields. Missing required members MUST be rejected. Unknown members MAY be included as optional metadata and MUST be ignored. A new mandatory behavior or changed interpretation requires a new protocol version.

Debug output and unsolicited telemetry MUST NOT be written to the protocol channel.

## 6. Version identification and mismatch handling

Every request and every reply, including errors, MUST contain the member:

```json
"version": 1
```

The value MUST be the JSON integer token 1. The values "1", 1.0, true and null are invalid version identifiers.

The receiver MUST validate version before interpreting a command. A missing, invalid or unsupported version MUST cause rejection with VERSION_MISMATCH. It MUST NOT apply the request or refresh the drive watchdog. The error reply MUST identify the receiver's implemented version, which is 1 for this specification.

```json
{"version":1,"ok":false,"error_code":"VERSION_MISMATCH","error":"Expected integer version 1"}
```

The Pi MUST reject a reply with a missing or unsupported version before using any feedback in it. It MUST end that session and report the mismatch. It MUST NOT silently retry using unversioned messages or automatically negotiate a downgrade.

Version checking is performed on every exchange. There is no separate handshake command. The initial stop exchange establishes compatibility while requesting zero motor targets. A mismatch leaves an earlier accepted target subject to the normal watchdog expiry.

## 7. Exchange ordering and timing

The Pi MUST keep at most one request outstanding. The Brain MUST return exactly one reply per complete, size-valid request line. Replies correspond to requests by order. v1 has no request identifiers and no unsolicited messages.

The normal processing sequence is:

1. Pi sends state and receives measured motion.
2. Pi processes a fresh camera pair and selects drive or stop.
3. Pi sends that movement request and receives its acknowledgement and feedback.
4. Pi repeats while the session remains healthy.

The nominal cycle rate is 20–30 Hz, depending on camera and processing rate. The Brain SHOULD return a reply within 10 ms using its latest available motion estimate. It MUST NOT wait for the robot to attain the requested speed before replying.

BinPilot uses a 400 ms read timeout and a 400 ms write timeout. On timeout, malformed reply or negative acknowledgement, the Pi MUST stop issuing drive requests on that session and close it. After an ambiguous transport failure, it MUST NOT replay an old drive command automatically. A later restart begins with a new stop exchange.

## 8. Requests

All request objects require version and type. type MUST be one of state, drive or stop.

### 8.1. State request

```json
{"version":1,"type":"state"}
```

The Brain MUST return the current measured motion. It MUST NOT change motor targets or refresh the drive watchdog.

### 8.2. Drive request

```json
{"version":1,"type":"drive","frame":"body","vx":0.30,"vy":0.40}
```

| Member | Required | Type and permitted value | Meaning |
| --- | --- | --- | --- |
| version | Yes | Integer 1 | Protocol identifier |
| type | Yes | String drive | Set chassis velocity target |
| frame | Yes | String body | Robot-relative axes |
| vx | Yes | Finite number from −100 to +100 | Desired rightward speed in m/s |
| vy | Yes | Finite number from −100 to +100 | Desired forward speed in m/s |
| omega | No | Finite number from −1440 to +1440 | Desired leftward yaw rate in degrees/s; default zero |

The numeric ranges are protocol validation limits. Actual permitted robot speeds MUST be constrained by locally configured drivetrain limits. BinPilot currently omits omega and therefore requests zero angular velocity.

A valid drive request atomically replaces all three target components, including the default zero omega when it is omitted. It MUST refresh the drive watchdog. A zero-velocity drive is valid.

If planar speed exceeds the configured maximum, the Brain MUST scale both components by the same factor to preserve direction. Angular speed MAY be clamped independently. Acceleration and braking limits apply when moving toward the target.

The Brain MUST reply after accepting the target. Acceptance does not mean the target speed has been reached. v1 does not include a separate report of the saturated target; the teams MUST configure compatible limits and evaluate returned measured feedback.

### 8.3. Stop request

```json
{"version":1,"type":"stop"}
```

The Brain MUST set all translation and rotation targets to zero before acknowledging. It MUST brake according to the established drivetrain stop behavior. It MUST NOT wait for physical speed to reach zero before replying.

Repeated stop requests are valid. The returned measured motion may be nonzero during braking. Stop cancels the previously requested movement; a later valid drive request is needed to resume movement.

## 9. Replies and measured feedback

### 9.1. Successful reply

Every successful request, including drive and stop, MUST receive:

```json
{"version":1,"ok":true,"body_velocity":[0.12,0.31],"omega":-4.5}
```

| Member | Required | Type | Meaning |
| --- | --- | --- | --- |
| version | Yes | Integer 1 | Reply protocol |
| ok | Yes | Boolean true | Request accepted |
| body_velocity | Yes | Array of exactly two finite numbers | Current measured [X velocity, Y velocity], m/s |
| omega | Yes | Finite number | Current measured yaw rate, degrees/s |

The example reports 0.12 m/s rightward, 0.31 m/s forward and a right turn at 4.5 degrees/s.

The receiver MUST report the latest available sensor-derived chassis estimate. It MUST NOT substitute desired setpoints or raw wheel RPM. Encoder-derived estimates MUST include wheel diameter, gearing, directions and drivetrain geometry. The receiver SHOULD update estimates at least as frequently as the nominal request cycle and SHOULD sample the three values consistently.

If usable feedback is unavailable, the receiver MUST reject the request with COMMAND_REJECTED and MUST NOT initiate new movement for that request. It MUST NOT represent unavailable feedback as measured zero.

v1 contains no measurement timestamp or feedback-age field. Consequently, the Pi cannot independently establish sensor freshness from the message. Maintaining fresh feedback is a receiver obligation. At rest, zero values are valid measured feedback. The Pi uses its own camera timing and requires no synchronized Brain clock.

### 9.2. Error reply

```json
{"version":1,"ok":false,"error_code":"INVALID_REQUEST","error":"Invalid vx"}
```

version, ok, error_code and error are required. error_code MUST be one of:

| Code | Meaning |
| --- | --- |
| VERSION_MISMATCH | Missing, malformed or unsupported version |
| INVALID_REQUEST | Invalid JSON, duplicate members, invalid type, missing required fields, invalid frame or out-of-range/nonfinite command value |
| COMMAND_REJECTED | A structurally valid request cannot be accepted in the current operating state |

error MUST be a human-readable string explaining the failure. Feedback members are optional in an error and MUST NOT be used by the Pi as successful feedback. Rejected requests MUST NOT refresh the watchdog or change the previous target. Independent local protective stopping remains permitted.

## 10. Startup, watchdog and shutdown

The Brain MUST initialize motor targets to zero at boot. The Pi MUST start every connection by sending stop and receiving a valid v1 success reply before issuing drive.

The Brain MUST track the age of the most recent accepted drive using a local monotonic clock. If that age reaches 500 ms while a nonzero movement target remains active, it MUST set all motor targets to zero. It MUST check this deadline independently of incoming reads, partial lines, JSON parsing and Pi operation.

State requests, invalid requests and version mismatches MUST NOT extend movement permission. A valid stop cancels movement immediately. Physical deceleration can continue after zero targets are selected.

The Pi SHOULD perform orderly shutdown by requesting stop and waiting for its reply. Process termination, a disconnected cable or a failed reply can prevent that exchange. The Brain watchdog MUST therefore enforce stopping without relying on shutdown delivery.

## 11. Complete example

The following shows separate messages in order. Each object is followed on the wire by LF.

| Step | Sender | Message |
| --- | --- | --- |
| 1 | Pi | `{"version":1,"type":"stop"}` |
| 2 | VEX | `{"version":1,"ok":true,"body_velocity":[0.0,0.0],"omega":0.0}` |
| 3 | Pi | `{"version":1,"type":"state"}` |
| 4 | VEX | `{"version":1,"ok":true,"body_velocity":[0.0,0.0],"omega":0.0}` |
| 5 | Pi | `{"version":1,"type":"drive","frame":"body","vx":0.30,"vy":0.40}` |
| 6 | VEX | `{"version":1,"ok":true,"body_velocity":[0.02,0.03],"omega":0.0}` |
| 7 | Pi | `{"version":1,"type":"stop"}` |
| 8 | VEX | `{"version":1,"ok":true,"body_velocity":[0.08,0.11],"omega":0.0}` |

Step 6 acknowledges the target while the chassis is accelerating. Step 8 acknowledges zero targets while the chassis is still braking. The Pi continues requesting state and issuing movement decisions during normal operation.

## 12. Receiver acceptance tests

The VEX team MUST verify the following before declaring its receiver compatible:

1. Fragment one request across multiple reads; receive one reply only after LF.
2. Deliver several complete lines together; receive one ordered reply per line.
3. Confirm positive and negative X/Y wheel behavior and the yaw-rate sign convention.
4. Confirm feedback follows measured acceleration and braking rather than setpoints.
5. Reject missing version, version 2, string "1", decimal 1.0 and boolean true without applying motion.
6. Reject duplicate members, nonfinite numbers and malformed drive fields.
7. Stop after loss of drive refresh, including cable removal, state-only traffic and an unterminated line.
8. Verify stop resets all targets before its acknowledgement, including while accelerating.
9. Verify startup and reconnection both require the Pi's initial stop exchange.
10. Verify oversized input cannot cause a trailing fragment to become an executable command.

## 13. Implementation and migration notes

BinPilot's serial/TCP client, dry-run packet log and simulated Brain implement the version field. Unversioned earlier receivers and clients are incompatible and MUST be upgraded together. Restart running simulator and controller processes after updating their code.

The simulator retains additional diagnostic fields in successful replies. Clients ignore those optional members. Its virtual serial device and TCP listener exercise application framing. Simulator physics timing, virtual sensors and synthetic images do not establish physical USB behavior, actual sensor accuracy or drivetrain performance.

The physical V5 receiver remains the VEX team's implementation responsibility. A shared version identifier establishes format compatibility, while the acceptance tests establish the behavior required for integration.


## Implementation note: optional Pi compatibility mode

The Pi option `--allow-missing-feedback` is a deliberate relaxation of this specification, not a change to Communication Format v1 compliance. It accepts omitted or JSON `null` `body_velocity` and/or `omega` in otherwise successful version 1 replies. Each unavailable quantity is locally assumed zero and labeled as assumed in the monitor. Supplied values must still pass the normal validation. The Pi uses all valid supplied feedback. Without the option, the requirements above remain enforced.

For compatibility mode only, the minimum successful response is `{"version":1,"ok":true}` followed by LF. Every request still requires an acknowledgement; errors and version mismatches are never ignored. The VEX watchdog, stop handling and drive semantics are unchanged. Firmware must omit unavailable measurements or send null, rather than fabricate measured zeros. An IMU is not required: wheel encoders may provide chassis velocity and yaw rate.

This fallback uses camera object observations without compensation for missing chassis motion; it does not implement visual odometry. Accuracy during movement can therefore be reduced. Full measured feedback remains the target interface for the robot.
