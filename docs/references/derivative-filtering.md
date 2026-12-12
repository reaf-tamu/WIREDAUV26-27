# Derivative filtering in the PID controller

**Status: in progress.** The code exists and passes its tests, and it has been
run in the Python simulation. It is not merged, has not been run under real
ROS 2, and has not run on a robot. (December 12, 2026)

**Changed:** `auv_control/pid.py`, `auv_control/pid_control_node.py`,
`auv_control/config/pid_gains.yaml`, the new `auv_control/rates.py`, and two
new test files.

## Summary

- The derivative (D) term now reacts to how fast the **vehicle is moving**,
  not how fast the error changes. A setpoint jump can no longer spike it.
- The D term is now **low-pass filtered** (`<axis>_d_tau`, default 0.1 s),
  because differencing noisy samples amplifies the noise.
- In a simulation of the pre-qual mission, this cut the time the vertical
  thrusters spent at full command from **23% to 3%**, and yaw command chatter
  during turns from **0.18 to 0.03**. The mission still finished, 2 s slower.
- The change does **not** fix the robot sitting about 0.11 m shallow while it
  drives. That is a separate problem (see "What this does not fix").

## The problem

`pid.py` used to compute D as `kd * (error - previous error) / dt` on every
control tick, with no filtering. That caused four problems.

1. **Noise.** Differencing two noisy samples and dividing by 0.05 s multiplies
   the noise by about 28. With 1 cm of depth noise and `depth_kd = 1.0`, the D
   term alone was 0.28 RMS of the full ±1 command.
2. **Derivative kick.** A setpoint jump changes the error instantly, so D
   spikes for one tick. The mission node runs at 10 Hz and the controller at
   20 Hz, so a 30°/s turn reaches the controller as a 3° step every other
   tick, and each step made the yaw D term spike.
3. **The node hid the real angle from the PID.** Angles are passed in as
   `setpoint=0, measurement=-error`, so changing `pid.py` alone could not
   separate vehicle motion from setpoint motion. The node now passes the rate
   separately.
4. **Mismatched sample rates.** The EKF publishes at 30 Hz and the sonar at
   10 Hz, but the control loop runs at 20 Hz. Differencing at control ticks
   sees the same sonar reading twice (a rate of 0), then a jump (twice the
   real rate).

### Baseline: the old code on the pre-qual mission

Simulation setup is under "How the numbers were made". The old code is used
in all three columns.

| Old code | Mission at 20 Hz (what the sim did) | Mission at 10 Hz (the robot) | 10 Hz, no sensor noise |
|---|---|---|---|
| Result | done, 257 s | done, 257 s | done, 257 s |
| Depth D term, RMS | 0.279 | 0.279 | 0.017 |
| Vertical command at its ±1 limit | 23.2% | 23.3% | 0.0% |
| Vertical command chatter, RMS | 0.409 | 0.409 | 0.003 |
| Max depth error in drives | 0.134 m | 0.133 m | 0.111 m |
| Yaw D term, peak in turns | 0.264 | 0.362 | 0.211 |
| Yaw command chatter in turns, RMS | 0.093 | 0.179 | 0.148 |

What it shows:

- About **94% of the depth D term was sensor noise** (0.279 with noise,
  0.017 without). It pushed the vertical command to its limit almost a
  quarter of the time while the robot was meant to be holding depth.
- The **10 Hz mission rate doubles yaw chatter in turns**, and the old sim
  hid this because it ticked the mission at 20 Hz. Even with no noise, the
  turn steps alone made a 0.21 kick.
- The big **depth kick on a dive step didn't matter**. On a 1.5 m step the P
  term already saturates the command by itself (3.0 × 1.5 m = 4.5), so the
  extra D spike changes nothing. For depth, the problem is noise.

## What changed

**`pid.py`**
- D is computed as `kd * (setpoint_rate - measurement_rate)`.
- `measurement_rate` is either passed in by the caller, or, if left out,
  worked out by differencing the measurement.
- `setpoint_rate` defaults to 0. It exists so that a mission that publishes
  its turn rate can stop D braking against a commanded turn later.
- D then goes through a first-order low-pass filter with time constant
  `d_tau`. The filter uses the real `dt`, so it behaves the same if the loop
  rate changes.
- With a still setpoint this equals the old textbook D. It only differs at a
  setpoint jump.

**`rates.py` (new, no ROS)**
- `SampledRate` works out a rate from each incoming sample and that sample's
  own time spacing, not from control ticks. Angles wrap, so −179° to +179° is
  a 2° move.
- After a gap, or with no new sample for `derivative_max_gap_s`, the rate
  counts as 0, so D fades out instead of acting on an old rate.
- `body_to_euler_rates` converts the gyro's body rates into roll, pitch and
  yaw rates, which differ once the vehicle is tilted.

**`pid_control_node.py`** passes each loop the right rate:

| Loop | Where its D-term rate comes from |
|---|---|
| Roll, pitch, yaw | Differenced EKF orientation, wrapped at ±180°. With `use_gyro_for_derivative`, the EKF's angular velocity (VN-100 gyro) instead. |
| Depth | Differenced EKF z. The EKF's own z velocity is in the body frame and means nothing until the pressure sensor is fused. |
| Altitude | Differenced sonar readings, as they arrive. |
| Surge | The PID differences the measurement itself. `surge_kd` stays 0 while the DVL is not in the EKF. |

### Settings (`pid_gains.yaml`)

| Parameter | Default | What it does |
|---|---|---|
| `roll_d_tau` … `surge_d_tau` | 0.1 s | Filter time constant for each axis. 0.0 = no filter. |
| `use_gyro_for_derivative` | false | Gyro rate for the roll, pitch and yaw D terms. Turn on only after the bench sign check below. |
| `derivative_max_gap_s` | 0.2 s | No new sample for this long and the rate counts as 0. |

## Results in simulation

Same mission, same seed and same sensor noise in every run. The mission runs
at 10 Hz, as on the robot.

| | Old code | New, `d_tau` 0 | 0.05 | **0.1 (default)** | 0.2 | 0.3 |
|---|---|---|---|---|---|---|
| Result | 257 s | 259 s | 259 s | 259 s | 259 s | 259 s |
| Dive step time | 16.2 s | 16.2 s | 16.2 s | 16.2 s | 16.2 s | 16.2 s |
| Mean turn step time | 7.2 s | 7.5 s | 7.6 s | 7.6 s | 7.6 s | 7.6 s |
| Max depth error in drives | 0.133 m | 0.134 m | 0.114 m | 0.112 m | 0.113 m | 0.113 m |
| Max depth error in turns | 0.124 m | 0.126 m | 0.111 m | 0.111 m | 0.111 m | 0.111 m |
| Depth D term, RMS | 0.279 | 0.279 | 0.116 | 0.075 | 0.045 | 0.034 |
| Vertical command at its limit | 23.3% | 23.0% | 7.7% | 3.1% | 0.6% | 0.2% |
| Vertical command chatter, RMS | 0.409 | 0.408 | 0.204 | 0.147 | 0.103 | 0.084 |
| Yaw D term, RMS in drives | 0.050 | 0.050 | 0.021 | 0.014 | 0.010 | 0.008 |
| Yaw D term, peak in turns | 0.362 | 0.221 | 0.152 | 0.131 | 0.116 | 0.109 |
| Yaw command chatter in turns, RMS | 0.179 | 0.093 | 0.044 | 0.034 | 0.027 | 0.025 |

- **The derivative of the measurement on its own** (`d_tau` 0) halves yaw
  chatter in turns, because the turn-step kick is gone. Depth is unchanged,
  as expected, since depth's problem is noise.
- **Adding the filter** removes most of the noise. At 0.1 s, depth error also
  drops to the no-noise level (0.112 m against 0.111 m).
- **Choosing 0.1 s.** Above 0.1 s the gains are smaller and come with more
  filter lag. The simulated vehicle is a guess, and real tuned gains will be
  higher, so lag will matter more on the robot than in this sim. 0.1 s is the
  starting value, and 0.2 s also looked fine. Set the final values from
  measured sensor noise (see "Before the robot").

**Gyro rate for yaw** (`d_tau` 0.1 in both columns):

| | Differenced orientation | Gyro |
|---|---|---|
| Yaw D term, RMS in drives | 0.014 | 0.006 |
| Yaw D term, peak in turns | 0.131 | 0.100 |
| Yaw command chatter in turns, RMS | 0.034 | 0.021 |

This is a modest extra gain, because the filter already removes most of the
yaw noise. It stays off by default until the bench sign check.

**No sensor noise.** This checks whether the change alters the vehicle's
motion at all:

| | Old code | New, `d_tau` 0.1 |
|---|---|---|
| Result | 257 s | 259 s |
| Dive step time | 16.0 s | 16.0 s |
| Mean turn step time | 7.3 s | 7.6 s |
| Max depth error in drives and turns | 0.111 m | 0.111 m |
| Yaw command chatter in turns, RMS | 0.148 | 0.018 |

Depth behaves the same. Turns take about 0.4 s longer each (see below).

## What this does not fix, and what it costs

- **The robot runs about 0.11 m shallow while driving**, even with no noise.
  This matches the "0.12 m shallower while driving" in the mission plan. It
  is probably forward thrust pulling the vehicle up, or the depth integral
  being too slow. It is the number that eats into clearance under the gate's
  bar, so it needs its own task.
- **Turns are about 0.4 s slower each** (2 s over the pre-qual). The old D
  term on the error got a small push from each turn step. The new one only
  brakes real motion, so the vehicle trails the moving heading target
  slightly. A turn still ends when the heading is within 6° of the final
  target, so this costs time, not accuracy. The fix is for the mission to
  publish its turn rate (see "Follow-ups").
- **The simulation can't see the main benefit.** Every run finishes. The sim
  doesn't model thruster heating, current draw or ESC wear, so judge this
  change on the saturation and chatter numbers.

## Tests

**Unit tests, no ROS.** Run from the repository root:

```bash
python3 -m unittest discover -s auv_control/test -v
```

- `test_pid.py`:
  - no kick on a setpoint step
  - D opposes motion
  - matches the old D while the setpoint is still
  - the filter settles on the true rate, and cuts noise by more than 3 times
  - a passed-in rate replaces differencing
  - `setpoint_rate` cancels braking
  - `reset()` clears D
  - zero `dt`, and output clamping
- `test_rates.py`:
  - rates use each sample's own spacing
  - wrap at ±180°
  - no rate across a gap
  - the rate counts as 0 once samples stop
  - duplicate messages are ignored
  - gyro pass-through and reset
  - body-to-Euler rate conversion
- All 34 tests in `auv_control/test` pass. That's these 21 plus the 13 thruster
  watchdog tests.

### How the numbers were made

- **Harness:** the team's Python simulation (`wired-sim-mission`, kept outside
  this repo). It runs the real `mission_node`, `pid_control_node` and
  thruster allocator against a 6-DOF vehicle model. ROS is replaced by stand-in
  modules.
- **Mission:** pre-qual v1 (`config/prequal_v1.yaml`, dive to 1.5 m), with
  `distance_source: time`, since the DVL is not in the EKF yet.
- **Gains:** the sim's gains (yaw kp 0.8, kd 0.2; depth kp 3.0, ki 0.5,
  kd 1.0). `pid_gains.yaml` on `main` is still all zeros.
- **Noise:** the sim's sensor noise: depth 1 cm, yaw 0.5°, gyro 0.005 rad/s.
  These are guesses, not measurements.
- **Measurements:**
  - "Chatter" is the RMS change in command from one control tick to the next.
  - "At its limit" is the share of control ticks in drive and turn steps where
    the command is at ±1.
- **Code used:** the mission files come from `mission-sequencer.patch`, which
  is not merged yet. The base was the `mission-december-try` branch plus that
  patch. Its `auv_control` files are identical to `main`'s.
- **Scripts:** `dterm_baseline.py` (old code, mission at 20 Hz vs 10 Hz) and
  `dterm_compare.py` (old vs new, and the `d_tau` sweep), both in the sim's
  `sim/` folder:

  ```bash
  export BEFORE_REPO=<checkout with the old pid.py + mission-sequencer.patch>
  export AFTER_REPO=<checkout with this branch's auv_control files + the patch>
  WIRED_REPO=$BEFORE_REPO python3 dterm_compare.py
  ```

## Before the robot

1. **Build and launch under ROS 2** on the Jetson. Confirm `pid_control_node`
   starts with the new parameters and still publishes `/auv/wrench` at 20 Hz.
2. **Measure the sensor noise.** On the bench, with the vehicle still, record
   `/odometry/filtered` for a minute. Compare the depth and yaw noise with the
   sim's guesses (1 cm, 0.5°). If they are larger, raise `d_tau` toward 0.2 s.
3. **Check the gyro sign before turning on `use_gyro_for_derivative`.** Rotate
   the vehicle by hand and check that `twist.angular.z` in `/odometry/filtered`
   has the same sign as the change in yaw from the orientation. Both should be
   positive turning left if yaw is counter-clockwise positive. With a flipped
   sign, the D term pushes the wrong way and the vehicle oscillates instead of
   settling.
4. **Pool hold test** (mission plan stage 4): hold depth and heading with no
   drive, to the PDR thresholds of ±10 cm and ±5°.

## Follow-ups

- **Turn-rate feed-forward.** The sequencer could add a `yaw_rate` field to
  its command and put it in `desired_velocity.angular.z`. The controller
  would then pass it as `setpoint_rate`. That removes the 0.4 s per turn. It
  needs a small mission change, so it was left out of this PR.
- **The 0.11 m depth offset while driving.** This is its own investigation.
- **A debug topic with each loop's P, I and D terms,** so pool rosbags can
  tell sensor noise apart from bad tuning. Not in this PR.
- **Final `d_tau` values** from the bench noise measurement.
