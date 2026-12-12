# Derivative filtering in the PID controller

**Status:** In progress. The code and unit tests are done and it has been run in
the Python sim. It isn't merged, and it hasn't run under ROS 2 or on the robot yet.
**Last updated:** 2026-12-12

---

## Why we changed it

The D term used to be `kd * (error - last error) / dt`, worked out every control
tick with no filtering. In the pre-qual sim that caused two real problems.

The first is noise. Taking the difference of two noisy samples and dividing by
0.05 s makes the noise about 28 times bigger. With the sim's 1 cm of depth noise
and `depth_kd = 1.0`, the depth D term alone was 0.28 RMS of full command, and
the vertical thrusters sat at their ±1 limit about 23% of the time while the
robot was supposed to be holding still at depth.

The second is derivative kick. Because D was taken on the error, any jump in the
setpoint spiked it for a tick. The mission node runs at 10 Hz and the controller
at 20 Hz, so a 30°/s turn reaches the controller as a 3° step every other tick,
and every one of those steps kicked the yaw command. (A dive step kicks too, but
on a 1.5 m step the P term already maxes out the command, so it makes no
difference there.)

Two smaller things had to be fixed along the way. The node hands angles to the
PID as `setpoint=0, measurement=-error`, so the PID couldn't tell the vehicle
turning apart from the setpoint moving. And the sonar (10 Hz) and EKF (30 Hz)
don't line up with the 20 Hz loop, so differencing at control ticks gives a rate
that jumps between zero and double the real value.

The sim's scenario file mentions an earlier controls patch,
`wired-controls-fixes.patch`, with a `use_gyro_for_derivative` option. We
couldn't find it, so this was written from scratch. If anyone still has that
patch it's worth comparing against.

## What changed

`pid.py` now works out D from how fast the measurement is changing instead of
the error, and runs it through a first-order low-pass filter with time constant
`d_tau`. With the setpoint holding still this gives the same D as before. It only
differs when the setpoint jumps. `update()` also takes an optional
`measurement_rate` (a rate the caller already knows, like the gyro) and
`setpoint_rate` (how fast the target is meant to move, 0 by default).

`rates.py` is new and has no ROS in it. It works out each rate from the
incoming samples and their own timing, wraps angles so -179° to +179° counts as
2°, and treats the rate as zero after a gap so D fades out instead of acting on
old data. It also converts gyro body rates into roll, pitch and yaw rates.

`pid_control_node.py` gives each loop its rate:

| Loop | D-term rate |
|---|---|
| Roll, pitch, yaw | Differenced EKF orientation, wrapped at ±180°. Or the gyro (EKF angular velocity) with `use_gyro_for_derivative`. |
| Depth | Differenced EKF z. The EKF's own z velocity is in the body frame and means nothing until the pressure sensor is fused. |
| Altitude | Differenced sonar readings, as they come in. |
| Surge | The PID differences it itself. `surge_kd` stays 0 while the DVL isn't in the EKF. |

New settings in `pid_gains.yaml`:

| Parameter | Default | What it does |
|---|---|---|
| `<axis>_d_tau` | 0.1 s | Filter time constant for that axis. 0.0 means no filter. |
| `use_gyro_for_derivative` | false | Use the gyro for the roll, pitch and yaw D terms. Check the gyro sign on the bench first. |
| `derivative_max_gap_s` | 0.2 s | If no new sample comes in for this long, the rate counts as zero. |

## Results on the pre-qual mission (sim)

These are the pre-qual v1 mission with the sim's gains (yaw kd 0.2, depth kd 1.0),
the mission at 10 Hz like the robot, and the same sensor noise in every run.

| | Old code | New, `d_tau` 0 | New, 0.1 (default) | New, 0.2 |
|---|---|---|---|---|
| Finished | 257 s | 259 s | 259 s | 259 s |
| Depth D term, RMS | 0.279 | 0.279 | 0.075 | 0.045 |
| Vertical command at its limit | 23.3% | 23.0% | 3.1% | 0.6% |
| Vertical command chatter | 0.409 | 0.408 | 0.147 | 0.103 |
| Max depth error in drives | 0.133 m | 0.134 m | 0.112 m | 0.113 m |
| Yaw command chatter in turns | 0.179 | 0.093 | 0.034 | 0.027 |
| Average turn step | 7.2 s | 7.5 s | 7.6 s | 7.6 s |

Switching D to the measurement on its own (`d_tau` 0) halves the yaw chatter in
turns because the turn-step kicks are gone. It doesn't change depth, since
depth's problem is noise. Adding the filter takes care of the noise. We went with
0.1 s because past that the gains get small and the filter adds more delay, and
real tuned gains will be higher than the sim's, which makes delay matter more.
0.2 s also looked fine. The final numbers should come from bench noise
measurements.

Using the gyro for yaw only helped a little at these gains (yaw chatter in turns
went from 0.034 to 0.021), since the filter already removes most of the yaw noise.

## Stronger gains, and the thruster dead band

We also reran the sim's s5 checks with its stronger starting gains (yaw kp 2.0,
kd 1.2; depth kp 1.5, kd 1.5): a 15° heading step, and holding 1 m depth while
1% buoyant.

| | Old code | New, `d_tau` 0.1 | New + gyro |
|---|---|---|---|
| Depth hold error | -1.7 cm | -0.1 cm | -0.1 cm |
| Depth command noise, RMS | 0.442 | 0.136 | 0.136 |
| Depth command at its limit | 8.5% | 0% | 0% |
| Heading step overshoot | 27% | 57% | 62% |
| Yaw command noise while holding, RMS | 0.324 | 0.097 | 0.040 |

Depth gets a lot better. The heading step looks worse, but the old code isn't
actually better. With sensor noise turned off, the old code overshoots 62% too.
What was happening is that the noisy old D term kept jiggling the thrusters back
and forth, and that pushed them through the T200's dead band (the range of small
commands that make no thrust). Once the noise is filtered out, small yaw
commands land inside the dead band, so the robot coasts past the target and only
creeps back.

The fix for that is dead-band compensation in the thruster allocator, which
neither `main` nor the mission branch has right now. The earlier controls patch
had a `deadband_deg` setting. With that plus its other yaw changes (gyro D, a yaw
rate limit, a yaw integral limit), its s5 result was 10% overshoot and a 2.5 s
settle. Until that exists, we shouldn't count on sensor noise doing the job, and
we shouldn't tune yaw gains up much. At the gentler pre-qual gains the turns were
fine.

## What this doesn't fix

- The robot runs about 0.11 m shallow while driving, even with no noise at all.
  That's the same "0.12 m shallower while driving" from the mission plan. It's
  probably forward thrust pulling the robot up, or the depth integral being too
  slow, and it needs its own task since it eats into the clearance under the
  gate's bar.
- Turns are about 0.4 s slower each (2 s over the whole pre-qual), because D now
  brakes against the turn instead of getting a push from each turn step. It costs
  time, not accuracy. The fix is for the mission to send its turn rate (see
  follow-ups).
- The sim can't show the main benefit. Every run finishes either way, and the sim
  doesn't model thruster heating or wear.

## Tests

Unit tests, no ROS, from the repo root:

```bash
python3 -m unittest discover -s auv_control/test -v
```

`test_pid.py` checks that a setpoint step doesn't kick D, D pushes against
motion, it matches the old D when the setpoint is still, the filter settles on
the true rate and cuts noise by more than 3x, a passed-in rate replaces
differencing, `setpoint_rate` cancels the braking, and `reset()` clears it.
`test_rates.py` checks sample timing, the ±180° wrap, gaps, stale data,
duplicate messages and the gyro rate conversion. All 34 tests in
`auv_control/test` pass (these 21 plus the 13 watchdog tests).

The sim numbers come from the team's Python sim (`wired-sim-mission`, outside
this repo), which runs the real mission node, PID node and allocator against a
vehicle model. The sensor noise in it (depth 1 cm, yaw 0.5°, gyro 0.005 rad/s)
is a guess. The pre-qual runs need `mission-sequencer.patch`, which isn't merged
yet, so they were run on `mission-december-try` plus that patch. Its
`auv_control` files match `main`. The scripts are in the sim's `sim/` folder:
`dterm_baseline.py` (old code, mission at 20 vs 10 Hz), `dterm_compare.py`
(old vs new and the `d_tau` sweep), and `dterm_s5.py` / `dterm_s5_diag.py`
(stronger gains and the dead-band check).

## Before the robot

1. Build and launch on the Jetson. Check `pid_control_node` starts with the new
   parameters and still publishes `/auv/wrench` at 20 Hz.
2. With the robot sitting still on the bench, record `/odometry/filtered` for a
   minute and compare the depth and yaw noise with the sim's guesses. If it's
   noisier, move `d_tau` toward 0.2 s.
3. Before turning on `use_gyro_for_derivative`, rotate the robot by hand and
   check that `twist.angular.z` has the same sign as the change in yaw. If the
   sign is flipped, D pushes the wrong way and the robot oscillates.
4. Pool hold test (mission plan stage 4): hold depth and heading with no driving,
   within ±10 cm and ±5° (PDR thresholds).

## Follow-ups

- Thruster dead-band compensation in the allocator, before raising yaw gains.
- Have the mission send its turn rate in `desired_velocity.angular.z` and pass it
  in as `setpoint_rate`. That takes back the 0.4 s per turn. It's a small
  mission change so it was left out of this PR.
- Look into the 0.11 m depth offset while driving.
- A debug topic with each loop's P, I and D terms, so pool rosbags can tell
  noise apart from bad tuning.
- Final `d_tau` values from the bench noise measurements.
