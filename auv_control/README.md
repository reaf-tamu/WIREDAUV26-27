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
| `launch/control.launch.py` | Launches `pid_control_node` with `pid_gains.yaml` loaded. |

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

Full stack (with sensors):
```bash
ros2 launch auv_bringup bringup.launch.py
```
Then, in a separate terminal (not yet folded into `bringup.launch.py`):
```bash
ros2 launch auv_control control.launch.py
```

`thruster_interface_node` will attempt to arm the ESCs on startup — listen for two beeps, same as the original hardcoded script.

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
All 13 tests passed locally, covering startup and channel mapping, 20 Hz traffic,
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
  intent can still appear valid. A separate setpoint watchdog remains future work.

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

Publish a wrench directly to test the allocator/thrusters in isolation (no sensors/PID needed):
```bash
ros2 topic pub /auv/wrench geometry_msgs/msg/Wrench "{force: {x: 0.5}}" --once
```

Publish a Setpoint offset from the current orientation for manual PID testing:
```bash
ros2 run auv_control publish_setpoint <roll|pitch|yaw> <degrees offset>
```

## Safety notes

- Secure the vehicle in a bench/stand before ever running real thruster commands — every DOF above except depth/surge is either untested or only partially verified.
- Keep hands clear of all 8 thrusters once `thruster_interface_node` is running and armed.
- Orderly shutdown (including handled Ctrl+C) attempts neutral on all channels and opens the gripper. Keep an independent power cutoff accessible.
- The allocator clamps every output to 60°-120° (`clamp_angle`) — a conservative range matching prior tested-safe values, not derived from a thruster spec sheet. Widen deliberately, not by accident.

## Known limitations


- Depth and surge have no real sensor feedback yet (pressure sensor and DVL respectively, neither wired into the EKF as of this writing).
- Sway is not achievable with the current thruster layout — see `docs/issues/` for the team's mounting/vectored-thruster discussion if this becomes a priority.
- `auv_msgs/Setpoint`'s `use_altitude_hold` flag repurposes `desired_pose.position.z` to mean "desired altitude" rather than "desired depth" when set — a slightly unusual overload worth remembering rather than assuming based on the field name alone.
