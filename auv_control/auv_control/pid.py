"""Minimal, self-contained PID controller.

See docs/concepts/pid-control.md for what each term does conceptually.
Includes integral clamping (anti-windup) since that's a known real risk
once a loop saturates against thruster limits.

Derivative term (see docs/references/derivative-filtering.md for the numbers):
  - It acts on how fast the MEASUREMENT changes, not the error. A setpoint
    change (a dive step, or a mission turn that arrives in 3 deg steps) then
    can't spike it; only real motion does.
  - It is low-pass filtered with time constant d_tau, because a raw
    difference of noisy samples turns 1 cm of depth noise into a D term that
    hits the output limit about a quarter of the time.
  - The caller can pass a measured rate (measurement_rate), e.g. from the
    gyro, instead of letting the PID difference the measurement itself.
"""


class PID:
    def __init__(self, kp, ki, kd, output_limits=(-1.0, 1.0), integral_limits=None, d_tau=0.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.output_min, self.output_max = output_limits
        if integral_limits is None:
            integral_limits = output_limits
        self.integral_min, self.integral_max = integral_limits
        self.d_tau = d_tau  # seconds; 0 = no filtering

        self._integral = 0.0
        self._prev_measurement = None
        self._d_filtered = 0.0

    def reset(self):
        """Call when a setpoint changes abruptly or the loop re-enables --
        prevents a stale integral/derivative from causing a sudden kick."""
        self._integral = 0.0
        self._prev_measurement = None
        self._d_filtered = 0.0

    def update(self, setpoint, measurement, dt, measurement_rate=None, setpoint_rate=0.0):
        """One control step. Returns the output, clamped to output_limits.

        measurement_rate  how fast the measurement is changing (units/s), if the
                          caller knows it. None = difference the measurement here.
        setpoint_rate     how fast the setpoint is meant to move (units/s), so the
                          D term doesn't brake against a commanded motion. 0 = none.
        """
        if dt <= 0.0:
            return 0.0

        error = setpoint - measurement

        p_term = self.kp * error # react to how wrong right now

        self._integral += error * dt # react to how wrong we've been (error over time)
        # integral can become huge if far from target for extended time
        # accumulated sum doesn't vanish, can cause overshoot past the target
        # fix by clamping integral term to max magnitude(called anti-windup) so don't have unreasonably large correction
        self._integral = max(self.integral_min, min(self.integral_max, self._integral))
        i_term = self.ki * self._integral

        # acts as break, damping overshoot/oscillation that P and I cause
        # con: amplifies noise badly!! -- hence the filter below
        if measurement_rate is None:
            if self._prev_measurement is None:
                measurement_rate = 0.0   # first step after start/reset: no rate yet
            else:
                measurement_rate = (measurement - self._prev_measurement) / dt
        self._prev_measurement = measurement
        # With a constant setpoint, the error changes at -measurement_rate, so this
        # matches the textbook derivative everywhere except at a setpoint jump.
        raw_d = setpoint_rate - measurement_rate
        # First-order low-pass: each step moves the filtered value a fraction
        # alpha of the way toward the raw one. alpha uses the real dt, so the
        # filter behaves the same if the loop rate changes. d_tau = 0 gives alpha = 1.
        alpha = dt / (self.d_tau + dt)
        self._d_filtered += alpha * (raw_d - self._d_filtered)
        d_term = self.kd * self._d_filtered

        output = p_term + i_term + d_term
        return max(self.output_min, min(self.output_max, output))
