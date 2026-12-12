# auv_control

PID control loops and thruster allocation — takes the vehicle's current state (from `auv_localization`) and a desired state (from mission logic or manual testing), and turns the difference into actual thruster commands.

## What's in this package

| File | Role |
|---|---|
| `auv_control/pid.py` | Generic, reusable PID controller class. See `docs/concepts/pid-control.md` for what each term does. |
| `auv_control/pid_control_node.py` | Runs all 6 PID loops (roll, pitch, yaw, depth, altitude, surge). Reads `/odometry/filtered` + `/ping1d/range` + `/auv/setpoint`, publishes `/auv/wrench`. |
| `auv_control/rates.py` | Works out how fast each measurement is changing, per incoming sample, for the PID derivative terms. No ROS. |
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

### Derivative (D) term

Every loop's D term reacts to how fast the vehicle is moving, not how fast the
error changes, so a setpoint jump (a dive step, or a mission turn that arrives in
3° steps) can't spike it. It is also low-pass filtered, because differencing noisy
samples amplifies the noise. Three settings in `pid_gains.yaml` control it:

| Parameter | Default | What it does |
|---|---|---|
| `<axis>_d_tau` | 0.1 s | Filter time constant per axis. 0 = no filtering. Larger cuts more noise but reacts later. |
| `use_gyro_for_derivative` | false | Roll/pitch/yaw D from the gyro (EKF angular velocity) instead of differencing the orientation. Bench-check the gyro sign first. |
| `derivative_max_gap_s` | 0.2 s | No new sample for this long and the rate counts as zero, so D fades out. |

Why, the numbers behind the defaults and how they were tested:
[`docs/references/derivative-filtering.md`](../docs/references/derivative-filtering.md).
Unit tests: `python3 -m unittest discover -s auv_control/test -v` from the
repository root (`test_pid.py`, `test_rates.py`, no ROS needed).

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
