# auv_control

PID control loops and thruster allocation — takes the vehicle's current state (from `auv_localization`) and a desired state (from mission logic or manual testing), and turns the difference into actual thruster commands.

## What's in this package

| File | Role |
|---|---|
| `auv_control/pid.py` | Generic, reusable PID controller class. See `docs/concepts/pid-control.md` for what each term does. |
| `auv_control/pid_control_node.py` | Runs all 6 PID loops (roll, pitch, yaw, depth, altitude, surge). Reads `/odometry/filtered` + `/ping1d/range` + `/auv/setpoint`, publishes `/auv/wrench`. |
| `auv_control/thruster_allocator_node.py` | Converts a `Wrench` into 8 individual thruster angle commands, based on confirmed thruster positions. Reads `/auv/wrench`, publishes `/auv/thruster_commands`. |
| `auv_control/thruster_interface_node.py` | The only node that actually talks to hardware — drives the PCA9685 servo/ESC board. Reads `/auv/thruster_commands`. |
| `config/pid_gains.yaml` | All tunable PID gains. Edit this to tune, not the Python code. |
| `launch/control.launch.py` | Starts the PID controller with `pid_gains.yaml`, the allocator and the thruster interface. |

## Thruster layout

Confirmed physical positions (sitting in the vehicle facing forward):

**Horizontal (surge/yaw):**
```
A1 = bottom back-left    A4 = bottom front-left
M1 = bottom back-right   M4 = bottom front-right
```

**Vertical (heave/roll/pitch):**
```
A3 = top front-left   A2 = top back-left
M3 = top front-right  M2 = top back-right
```

A-side and M-side thrusters are mounted with mirrored prop orientation — this is why `SURGE_SIGN` in the allocator gives A and M thrusters opposite signs for the same commanded surge, even though they're both just "moving forward."

## Degrees of freedom: what actually works right now

| DOF | Sensor feedback | Actuation | Status |
|---|---|---|---|
| Yaw | Real (VN-100 → EKF) | Real, structure known | Unverified |
| Altitude | Real (Ping Sonar, direct — not via EKF) | Real (heave group) | Unverified |
| Roll | Real (VN-100 → EKF) | Real, structure known | Unverified |
| Pitch | Real (VN-100 → EKF) | Real, structure known | Unverified |
| Depth | **Not yet** — no pressure sensor wired into the EKF | Real (heave group, shared with altitude) | Not usable until pressure sensor exists |
| Surge | **Not yet** — no DVL fused into the EKF | Real | Only open-loop possible until DVL exists |
| Sway | N/A | **Not physically possible** with this thruster layout | Not implemented |


## Running it

Before starting any configuration, check `ros2 node list` and stop any existing
`thruster_interface_node` and its parent launch process. For the full stack
with sensors, run this command once.

```bash
ros2 launch auv_bringup bringup.launch.py
```

Bringup already includes `auv_control/launch/control.launch.py`. **Only one
`thruster_interface_node` may access the PCA9685.** Never start a second
interface or launch control separately while bringup is running. A second
ServoKit instance can reset the board and interrupt all thruster signals.

For control alone, stop bringup first, then run `ros2 launch auv_control control.launch.py`.
Both launch files start the PID controller. For direct wrench testing, use the
isolated setup below instead.

`thruster_interface_node` will attempt to arm the ESCs on startup — listen for two beeps, same as the original hardcoded script.

## Setpoint watchdog

The PID node waits for a valid `/auv/setpoint` and publishes **zero force and
torque on all axes at 20 Hz** while waiting. Only a valid setpoint refreshes
the deadline. Repeating an identical target is expected. Odometry and sonar
traffic have no effect on freshness.

- `setpoint_timeout_s` defaults to **1.0 second**. Set a finite positive double
  at startup, for example `--ros-args -p setpoint_timeout_s:=1.5` on the PID
  executable. The parameter is read-only while running. Keep the publication
  interval well below the timeout.
- The subscriber keeps one pending message. The controller checks finite
  position Z and linear velocity X, the altitude selection flag and a unit
  orientation quaternion. It normalizes rounding errors within 0.001 of unit
  length. A zero quaternion is invalid. Use (0, 0, 0, 1) for identity.
- Invalid input immediately disables the target. The loop checks elapsed
  steady time before every PID calculation and expires the target at or
  beyond the deadline. A late callback cannot reuse expired PID history.
  Both faults reset all six PIDs. While inactive the loop skips PID updates
  and keeps publishing zero wrench. No automatic surfacing is commanded.
- **Recovery is automatic.** A fresh valid setpoint resets PID history and
  restarts the ROS timestep from receipt. Fault and recovery logs appear
  once per transition. A steady timer keeps running if simulated time pauses.
  PID calculations use ROS elapsed time. A stationary or backward ROS clock
  produces zero wrench for that tick without advancing the integrators.

With a healthy control chain, the allocator converts each zero wrench to
eight 90° commands. This keeps the separate thruster watchdog supplied with
neutral traffic. A PID or allocator outage can still latch that watchdog.
A new setpoint cannot clear a downstream latch. Follow the [thruster recovery
procedure](#recovery) with neutral commands before requesting motion.

### Publisher compatibility and limits

The [manual publisher](#manual-pid-test) is the only setpoint publisher on
`main`. One-shot and short-burst publishers lose control after the timeout.
The separate `mission-december-try` branch publishes at 10 Hz by default and
sets a yaw quaternion. Its ROS-time timer can pause in simulation, causing
the steady watchdog to expire. Its repeated targets, including those in
waiting or terminal states, continue to count as fresh while published.

Receipt time measures traffic. **A publisher repeatedly sending an outdated
target can keep it active indefinitely.** The message has no source timestamp.
Queue depth one reduces backlog but cannot identify a delayed message or
verify sensor health. Scheduling and transport delays can postpone the stop
beyond the nominal 50 ms control tick. Zero wrench does not guarantee that
the vehicle holds position or depth.

## Thruster command watchdog

The interface starts at 90° on all eight channels and waits for its first valid
`/auv/thruster_commands` message. The first valid message can request motion.
Each message must contain eight finite angles in the inclusive range 60°–120°.
The node checks the entire frame before applying any requested angle. Identical
valid frames refresh the deadline even when no PWM writes are needed. Gripper
messages never refresh it.

`command_timeout_s` defaults to **0.5 seconds** (ten periods at 20 Hz). Set it
at startup with a positive finite double, for example by adding
`-p command_timeout_s:=0.75` after `--ros-args` when running the interface
alone. It is read-only while running. Allow margin for scheduling and transport
jitter. A 50 Hz timer and receipt timestamps use the same monotonic steady clock,
including when ROS simulated time is paused. Late frames are checked against the
previous deadline before acceptance.

A timeout, invalid frame or PWM fault latches the watchdog and requests 90° on
all eight channels. The node logs the transition once. Failed writes invalidate
the channel cache. The timer retries unknown outputs while latched and suppresses
repeated errors for a continuously failing channel. Healthy gripper operation
remains independent.

### Recovery

1. Identify and correct the fault. Ensure only the intended publisher is active.
2. Keep publishing valid frames with **all eight values exactly 90.0**. The latest
   frame must be neutral, received after the fault and younger than the timeout.
   A non-neutral or invalid frame cancels eligibility.
3. Once safe to enable motion, call
   `ros2 service call /auv/rearm_thrusters std_srvs/srv/Trigger "{}"`.
   Check for `success: true`. The service rewrites all eight neutral outputs
   and stays latched on failure. It does not extend the command deadline.
4. Continue neutral traffic until ready. Only a subsequent valid frame can
   request motion. Loss of traffic latches the watchdog again.

### Remote tests

From the repository root, run
`python3 -m unittest discover -s auv_control/test -v`. The suite replaces ROS,
ServoKit and the clock before loading the interface. No board is opened.
All 27 tests passed locally. The 14 setpoint tests use nonzero gains in memory,
independent clocks and a mocked board. They cover a five-second stream, invalid
targets, timeout boundaries, PID resets and recovery, sensor isolation, paused
time, late callbacks, and the manual publisher. The integration test connects
the PID, allocator and interface callbacks and checks that neutral traffic
continues after expiry without latching the thruster watchdog.

The 13 thruster tests cover startup and channel mapping, 20 Hz traffic,
timeout boundaries and delayed callbacks, invalid frames, repeated ticks,
recovery and stale rearm requests, timeout overrides, PWM faults and retries,
gripper isolation and shutdown. Real ROS scheduling and board behavior remain
unverified.

### Limits and bench validation

- The timer normally detects expiry within one additional 20 ms tick. Executor
  delays and sequential I2C writes add latency. A successful write is not physical
  confirmation. A failed channel may retain thrust, and a stalled bus, blocked
  executor or dead process can prevent any stop. Use an independent hardware
  cutoff. The latch is in memory and resets on process restart.
- The subscription keeps the newest pending frame. Messages have no source
  timestamp. Delayed frames and a controller continuously republishing stale
  intent can still appear valid. See the [setpoint watchdog](#setpoint-watchdog) for upstream coverage.

Before powered testing, isolate propulsion power, secure the vehicle and verify
the independent cutoff. Use a logic analyzer on the controller outputs with
the ESCs disconnected. Run a single interface instance.

1. Verify neutral on channels 12–15 (A1–A4) and 8–11 (M1–M4) before traffic.
   Check channel 0 separately for the gripper.
2. Feed a controlled 20 Hz test stream. Stop the publisher, then repeat with
   the PID and allocator stopped individually and simulated time paused.
   Measure last receipt to neutral on every channel under load. Record latency
   against the configured deadline and check for a single activation log.
3. Inject an invalid last field and verify no partial requested frame. Restore
   traffic and verify motion remains blocked. Test stale and non-neutral rearm
   rejection, then the recovery sequence above. Repeat with gripper traffic.
4. With propulsion still isolated, simulate a write error using a test driver.
   Verify other channels stop, retries occur and recovery requires rearming.
   Check orderly shutdown returns neutral and requests gripper open.
5. After signal checks pass, confirm actual neutral and stopping behavior in
   a supervised, restrained water test with an operator at the cutoff. Do not
   infer a physical stop from ROS logs alone.

## Tuning

Edit `config/pid_gains.yaml`, then restart `pid_control_node` — no rebuild needed for a YAML-only change. Full step-by-step tuning procedure, safety checklist, and unit gotchas (radians for angles, meters for altitude) are written up separately — ask whoever ran the last tuning session, or check the relevant sensor doc's tuning log (`docs/sensors/vn100.md`, `docs/sensors/ping-sonar.md`) for prior results before starting from scratch.

## Manual testing without a mission running

### Direct wrench test

Stop bringup and any standalone control nodes first. Disable competing publishers,
including the PID controller, mission nodes and previous CLI publishers. With
propulsion power isolated, run only these two nodes, each in its own terminal.

```bash
ros2 run auv_control thruster_allocator_node
```

```bash
ros2 run auv_control thruster_interface_node
```

Before publishing, use `ros2 node list` to confirm a single thruster interface.
Check `ros2 topic info /auv/wrench --verbose` for zero publishers and
`ros2 topic info /auv/thruster_commands --verbose` for exactly one publisher,
the allocator. Stop if another source is present. Competing commands can
override the test or keep the watchdog alive after the test publisher stops.

The allocator publishes one thruster frame per wrench. **Sustained movement
requires continuous publishing.** A single `--once` message can start motion,
then the watchdog requests neutral and latches after 0.5 seconds by default.
For a supervised signal test, publish at 20 Hz from a third terminal.

```bash
ros2 topic pub --rate 20 /auv/wrench geometry_msgs/msg/Wrench "{force: {x: 0.5}}"
```

Ctrl+C stops the publisher. Allow for the watchdog delay and verify all eight
outputs return to neutral. Restarting the publisher cannot clear the latch.
For [recovery](#recovery), keep a zero wrench streaming with
`ros2 topic pub --rate 20 /auv/wrench geometry_msgs/msg/Wrench "{}"` while
calling the rearm service. Never overlap the zero and motion publishers.

### Manual PID test

Stop the manual publisher and both standalone nodes before starting bringup
once. Leave the PID controller as the only wrench publisher and disable any
other setpoint publishers.

With propulsion isolated, choose `roll`, `pitch` or `yaw`, an offset in degrees
and a required finite positive duration in seconds. For example, request a
10-degree yaw offset for five seconds.

```bash
ros2 run auv_control publish_setpoint yaw 10 5
```

The tool waits for filtered odometry, calculates the target orientation once
and publishes it at 10 Hz for the specified wall-clock duration. It requests
zero surge velocity and Z = 0 in depth mode. Stopping the publisher, including
with Ctrl+C, lets the last setpoint expire. **Output can continue until the
timeout** measured from the last receipt.

For ROS verification, observe `/auv/setpoint`, `/auv/wrench` and
`/auv/thruster_commands` with `ros2 topic echo`. Check the fixed orientation,
then all-zero wrench and eight neutral angles after expiry. Use `ros2 topic hz`
to check the 10 Hz input and continued 20 Hz output. Repeat with simulated
time paused and confirm fresh traffic restores control after time resumes.
The checked-in gains are zero, so use isolated simulation with temporary
nonzero test gains to distinguish active PID output from the failsafe.

## Safety notes

- Secure the vehicle in a bench/stand before ever running real thruster commands — every DOF above except depth/surge is either untested or only partially verified.
- Keep hands clear of all 8 thrusters once `thruster_interface_node` is running and armed.
- Orderly shutdown (including handled Ctrl+C) attempts neutral on all channels and opens the gripper. Keep an independent power cutoff accessible.
- The allocator clamps every output to 60°-120° (`clamp_angle`) — a conservative range matching prior tested-safe values, not derived from a thruster spec sheet. Widen deliberately, not by accident.

## Known limitations


- Depth and surge have no real sensor feedback yet (pressure sensor and DVL respectively, neither wired into the EKF as of this writing).
- Sway is not achievable with the current thruster layout — see `docs/issues/` for the team's mounting/vectored-thruster discussion if this becomes a priority.
- `auv_msgs/Setpoint`'s `use_altitude_hold` flag repurposes `desired_pose.position.z` to mean "desired altitude" rather than "desired depth" when set — a slightly unusual overload worth remembering rather than assuming based on the field name alone.
