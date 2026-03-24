"""
pid_controller.py — Professional PID controller for underwater ROV control systems.

Key design challenges in underwater PID control
------------------------------------------------
1. Sensor noise amplification: The derivative term computes a finite-difference
   approximation of rate-of-change. Without filtering, any high-frequency noise
   in depth/IMU sensors gets multiplied by 1/dt — at 100 Hz, a 1 mm depth noise
   spike becomes a 100 mm/s derivative spike, saturating the thrusters.

2. Integral windup: When a thruster is already at maximum thrust, the error
   doesn't shrink. If the integrator keeps accumulating, it builds up a large
   "debt" that must be worked off before the controller can reduce output — this
   causes overshoot and sluggish response when the vehicle finally reaches the
   target depth.

3. Derivative kick: A sudden setpoint change (e.g. command new depth) produces
   an instantaneous step in the error signal. d(error)/dt spikes to infinity for
   one sample, producing a large, unwanted thruster pulse.

4. Variable dt: At 10–100 Hz, OS scheduling jitter makes dt inconsistent.
   Gains must be applied per-sample using the actual elapsed time, not assumed
   to be constant.

5. Heading wrap-around: Heading error must be wrapped to [−π, π] to avoid
   spinning the long way around (e.g. going from 350° to 10° should give an
   error of +20°, not −340°).

Solutions implemented here
--------------------------
- Derivative-on-measurement solves the derivative kick problem.
- Conditional anti-windup solves integral windup.
- First-order low-pass filter (tunable cutoff N rad/s) solves noise amplification.
- All integration uses actual dt passed by the caller.
- Optional angular error wrapping for heading controllers.
"""

import numpy as np
from typing import Optional


class PIDController:
    """
    PID controller with anti-windup and derivative filtering.

    Transfer function (continuous domain, derivative-on-measurement form):

        u(s) = Kp·e(s)  +  Ki/s · e(s)  +  Kd · N/(s+N) · (−y(s))

    where e(s) = r(s) − y(s), r = setpoint, y = measurement, N = filter cutoff.

    The derivative acts on −y (measurement negated) rather than on e, which
    avoids the "derivative kick" when r changes abruptly. Because r is usually
    piecewise-constant, d(e)/dt = −d(y)/dt when r is constant — the signs work.

    Discretisation uses forward Euler for the integrator and a bilinear-inspired
    step for the low-pass filter, giving acceptable accuracy at 10–100 Hz.
    """

    def __init__(
        self,
        kp: float,
        ki: float,
        kd: float,
        output_min: float,
        output_max: float,
        derivative_filter_coeff: float = 10.0,
        integral_limit: Optional[float] = None,
        angular_error: bool = False,
    ) -> None:
        """
        Initialise the PID controller.

        Args:
            kp: Proportional gain. Scales the instant response to current error.
                Too high → oscillation. Too low → sluggish.

            ki: Integral gain. Eliminates steady-state error over time.
                Too high → overshoot / windup. Too low → persistent offset.

            kd: Derivative gain. Adds damping by responding to rate of change.
                Too high → noise amplification. Too low → underdamped response.

            output_min: Lower saturation limit for the output signal.
                Example: −1.0 for normalised thruster commands.

            output_max: Upper saturation limit for the output signal.
                Example: +1.0 for normalised thruster commands.

            derivative_filter_coeff: First-order low-pass cutoff N in rad/s.
                The derivative filter is H(s) = N / (s + N).
                - N = 5  → heavy filtering, −3 dB at ≈ 0.8 Hz  (very noisy sensors)
                - N = 10 → moderate filtering, −3 dB at ≈ 1.6 Hz (good default)
                - N = 20 → light filtering,  −3 dB at ≈ 3.2 Hz  (clean sensors)
                Rule of thumb: set N ≈ 5–10× the bandwidth of your control loop.

            integral_limit: Absolute cap on the raw integral accumulator
                (units: error × seconds). Acts as a secondary windup guard on top
                of conditional integration. If None, the cap is derived from the
                output range and ki so that the integral term alone cannot exceed
                the output limits.

            angular_error: Set True for heading/yaw controllers. Wraps the
                computed error to [−π, π] rad before processing, preventing the
                controller from commanding a 340° turn when a 20° turn suffices.
        """
        if output_min >= output_max:
            raise ValueError(
                f"output_min ({output_min}) must be strictly less than output_max ({output_max})"
            )
        if derivative_filter_coeff <= 0.0:
            raise ValueError(
                f"derivative_filter_coeff must be positive, got {derivative_filter_coeff}"
            )

        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.output_min = output_min
        self.output_max = output_max
        self.derivative_filter_coeff = derivative_filter_coeff
        self.angular_error = angular_error

        # Determine the cap on the raw integral accumulator.
        # We want: |ki × integral| ≤ output_max  (so the I-term can't saturate alone)
        if integral_limit is not None:
            self._integral_limit: float = abs(integral_limit)
        elif abs(ki) > 1e-12:
            self._integral_limit = abs(output_max / ki)
        else:
            # ki ≈ 0: integral contributes nothing, limit doesn't matter
            self._integral_limit = float("inf")

        # Internal state — reset() sets these too
        self._integral: float = 0.0
        self._filtered_derivative: float = 0.0
        self._prev_measurement: Optional[float] = None

    # ------------------------------------------------------------------
    # Core API
    # ------------------------------------------------------------------

    def reset(self) -> None:
        """
        Reset all controller state to zero.

        Call this when:
        - Re-enabling the controller after it was idle (avoids a stale
          measurement causing a large derivative spike on the first tick).
        - Changing the setpoint by a large amount where accumulated integral
          from the old regime is no longer valid.
        - Switching between autonomous and manual control.
        """
        self._integral = 0.0
        self._filtered_derivative = 0.0
        self._prev_measurement = None

    def compute(self, setpoint: float, measurement: float, dt: float) -> float:
        """
        Run one iteration of the PID loop and return the control output.

        Must be called at a consistent rate (10–100 Hz). The caller is
        responsible for measuring the actual elapsed time and passing it as dt.

        Args:
            setpoint:    Desired state (e.g. target depth in metres, or target
                         heading in radians).
            measurement: Current sensor reading (same units as setpoint).
            dt:          Elapsed time since the previous call, in seconds.
                         Must be > 0. On the first call, pass the nominal period
                         (e.g. 0.02 for 50 Hz).

        Returns:
            Control signal clamped to [output_min, output_max].

        Raises:
            ValueError: If dt ≤ 0.
        """
        if dt <= 0.0:
            raise ValueError(f"dt must be positive, got {dt:.6f} s")

        # ── 1. Error ───────────────────────────────────────────────────────
        error = setpoint - measurement

        if self.angular_error:
            # Wrap to (−π, π] so we always take the shortest angular path.
            # Example: setpoint=10°, measurement=350° → error=20°, not −340°.
            error = (error + np.pi) % (2.0 * np.pi) - np.pi

        # ── 2. Proportional term ───────────────────────────────────────────
        p_term = self.kp * error

        # ── 3. Derivative term (on measurement to prevent setpoint kick) ───
        #
        # Raw finite-difference derivative of the measurement:
        #   d(y)/dt ≈ (y[k] − y[k−1]) / dt
        #
        # We negate it to get d(e)/dt = −d(y)/dt (valid when setpoint is const).
        # On the very first call there is no previous sample, so we use 0,
        # which avoids an unbounded spike.
        if self._prev_measurement is None:
            raw_derivative = 0.0
        else:
            raw_derivative = -(measurement - self._prev_measurement) / dt

        # First-order low-pass filter on the derivative:
        #   H(s) = N / (s + N)
        # Discretised with forward Euler (s → (z−1)/dt):
        #   α = N·dt / (1 + N·dt)
        #   d_filt[k] = α · d_raw[k] + (1−α) · d_filt[k−1]
        #
        # Intuition: α → 1 means "trust the new sample fully" (no filtering);
        # α → 0 means "barely move from the previous filtered value" (heavy filtering).
        # At fixed N, faster loops (smaller dt) → smaller α → more filtering per
        # sample, but the cutoff frequency in Hz stays the same — as desired.
        n = self.derivative_filter_coeff
        alpha = (n * dt) / (1.0 + n * dt)
        self._filtered_derivative = (
            alpha * raw_derivative + (1.0 - alpha) * self._filtered_derivative
        )
        d_term = self.kd * self._filtered_derivative

        # ── 4. Anti-windup: conditional integration ────────────────────────
        #
        # The idea: only accumulate the integral when doing so is useful.
        # "Useful" means: the output is not already pegged at a limit in the
        # same direction as the current error.
        #
        # Scenario where we BLOCK integration:
        #   - output is hitting output_max (thruster at full forward)  AND
        #   - error > 0 (we still want to go faster / higher)
        # Adding more integral here would just dig us deeper into saturation
        # with no benefit — and we'd have to "unwind" it later.
        #
        # Scenario where we ALLOW integration even at saturation:
        #   - output_max is hit BUT error < 0 (we've overshot and need to
        #     reduce output) — integrating in the right direction helps escape.
        i_term = self.ki * self._integral
        output_preview = p_term + i_term + d_term

        saturating_high = (output_preview >= self.output_max) and (error > 0.0)
        saturating_low  = (output_preview <= self.output_min) and (error < 0.0)

        if not (saturating_high or saturating_low):
            self._integral += error * dt
            # Secondary guard: cap the raw accumulator so the integral term
            # alone cannot exceed the output range (handles very slow, large
            # steady-state errors that would otherwise drift the integral).
            self._integral = float(
                np.clip(self._integral, -self._integral_limit, self._integral_limit)
            )

        # ── 5. Final output ────────────────────────────────────────────────
        i_term = self.ki * self._integral
        output = float(np.clip(p_term + i_term + d_term, self.output_min, self.output_max))

        # Save measurement for the next derivative calculation
        self._prev_measurement = measurement

        return output

    # ------------------------------------------------------------------
    # Runtime gain updates (e.g. for gain scheduling by depth/speed)
    # ------------------------------------------------------------------

    def set_gains(self, kp: float, ki: float, kd: float) -> None:
        """
        Update PID gains without resetting integrator state.

        Useful for gain scheduling — switching gain sets based on operating
        conditions (e.g. different gains near the surface vs. deep water).

        Args:
            kp: New proportional gain.
            ki: New integral gain.
            kd: New derivative gain.
        """
        self.kp = kp
        self.ki = ki
        self.kd = kd
        # Recompute the integral limit for the new ki
        if abs(ki) > 1e-12:
            self._integral_limit = abs(self.output_max / ki)

    # ------------------------------------------------------------------
    # Read-only state properties (for logging, dashboards, auto-tuners)
    # ------------------------------------------------------------------

    @property
    def integral(self) -> float:
        """Raw integral accumulator value (error × seconds)."""
        return self._integral

    @property
    def integral_term(self) -> float:
        """Current contribution of the integral to the output (ki × integral)."""
        return self.ki * self._integral

    @property
    def filtered_derivative(self) -> float:
        """Current low-pass-filtered derivative of the measurement."""
        return self._filtered_derivative

    def __repr__(self) -> str:
        return (
            f"PIDController(kp={self.kp}, ki={self.ki}, kd={self.kd}, "
            f"output=[{self.output_min}, {self.output_max}], "
            f"N={self.derivative_filter_coeff}, angular={self.angular_error})"
        )


# ===========================================================================
# Usage example — simulated depth and heading control
# ===========================================================================

def _simulate_depth_system(
    thrust: float,
    depth: float,
    velocity: float,
    dt: float,
    buoyancy_bias: float = 0.05,
) -> tuple[float, float]:
    """
    Simple 1-DOF depth plant model (for demonstration only).

    Models a slightly positive-buoyancy ROV in water:
        mass·a = thrust − drag·v + buoyancy
    Integrated with forward Euler. Not physics-accurate; just enough to
    show the controller responding to a real dynamic system.

    Args:
        thrust:         Thruster force in normalised units [−1, 1].
        depth:          Current depth in metres (positive = deeper).
        velocity:       Current vertical velocity in m/s (positive = sinking).
        dt:             Time step in seconds.
        buoyancy_bias:  Upward force from positive buoyancy (normalised).

    Returns:
        (new_depth, new_velocity)
    """
    mass = 1.0
    drag = 2.0
    # Net force: thruster pushes down (positive thrust → sink), drag opposes motion,
    # buoyancy pushes up (always negative/upward).
    acceleration = (thrust - drag * velocity - buoyancy_bias) / mass
    velocity += acceleration * dt
    depth += velocity * dt
    return depth, velocity


def _add_sensor_noise(value: float, std: float, rng: np.random.Generator) -> float:
    """Add zero-mean Gaussian noise to simulate sensor imperfection."""
    return value + rng.normal(0.0, std)


def run_depth_example() -> None:
    """
    Demonstrate depth hold with a step setpoint change.

    Scenario: ROV starts at 0 m, commanded to hold 2 m depth.
    Shows anti-windup handling (slightly buoyant ROV requires sustained thrust)
    and smooth behaviour despite sensor noise.

    Tuning rationale:
        Kp = 0.8   Starting point: set Kp until you get a reasonably fast
                   response without oscillation. For a slow, heavy system start
                   lower (0.3–0.5). For a fast, light one go higher (1.0–2.0).
        Ki = 0.15  Add integral to remove the steady-state offset caused by
                   buoyancy. Increase slowly — too much causes overshoot.
        Kd = 0.4   Add damping to prevent the oscillation that Kp introduces.
                   Set to roughly 0.5× Kp as a starting guess, then tune.
        N  = 8     Low-ish cutoff because depth sensors are relatively noisy.
    """
    print("=" * 60)
    print("DEPTH HOLD EXAMPLE")
    print("=" * 60)

    pid = PIDController(
        kp=0.8,
        ki=0.15,
        kd=0.4,
        output_min=-1.0,
        output_max=1.0,
        derivative_filter_coeff=8.0,
    )

    rng = np.random.default_rng(42)
    dt = 0.02           # 50 Hz control loop
    depth = 0.0         # Start at surface
    velocity = 0.0
    target_depth = 2.0  # Commanded depth in metres

    print(f"{'Time':>6}  {'Target':>7}  {'Depth':>7}  {'Thrust':>7}  {'I-term':>8}")
    print("-" * 50)

    for step in range(250):
        t = step * dt

        # Sensor reading with realistic noise (±2 cm std for a depth sensor)
        noisy_depth = _add_sensor_noise(depth, std=0.02, rng=rng)

        # PID computes thruster command
        thrust = pid.compute(setpoint=target_depth, measurement=noisy_depth, dt=dt)

        # Plant simulation
        depth, velocity = _simulate_depth_system(thrust, depth, velocity, dt)

        # Print every 0.5 s
        if step % 25 == 0:
            print(
                f"{t:6.2f}s  {target_depth:7.3f}m  {depth:7.3f}m  "
                f"{thrust:+7.3f}   {pid.integral_term:+8.4f}"
            )

    print(f"\nFinal depth: {depth:.4f} m  (target: {target_depth} m)")
    print(f"Steady-state integral term: {pid.integral_term:+.4f} (offsets buoyancy)\n")


def run_heading_example() -> None:
    """
    Demonstrate heading control with angular wrap-around.

    Scenario: ROV heading is 350° (just short of North), commanded to turn
    to 10°. Correct behaviour is a +20° right turn, NOT a −340° left turn.

    Tuning rationale:
        Kp = 1.5   Heading responds quickly (low inertia relative to depth).
        Ki = 0.05  Small integral — mainly for trim correction.
        Kd = 0.8   Strong damping to prevent overshoot on heading changes.
        N  = 15    Heading sensors (compass/IMU) are less noisy; lighter filter.
    """
    print("=" * 60)
    print("HEADING CONTROL EXAMPLE (with angular wrap-around)")
    print("=" * 60)

    pid = PIDController(
        kp=1.5,
        ki=0.05,
        kd=0.8,
        output_min=-1.0,
        output_max=1.0,
        derivative_filter_coeff=15.0,
        angular_error=True,   # <-- enables ±180° wrap-around
    )

    rng = np.random.default_rng(7)
    dt = 0.02
    heading_rad = np.deg2rad(350.0)   # Start near North (350°)
    angular_velocity = 0.0
    target_rad = np.deg2rad(10.0)     # Target: 10°

    # Simple rotational plant: I·α = torque − drag·ω
    inertia = 1.0
    drag = 1.5

    print(f"Initial heading : {np.rad2deg(heading_rad):.1f}°")
    print(f"Target heading  : {np.rad2deg(target_rad):.1f}°")
    print(f"Shortest path   : {np.rad2deg(target_rad - heading_rad + 2*np.pi if target_rad < heading_rad else target_rad - heading_rad):.1f}°\n")
    print(f"{'Time':>6}  {'Target°':>8}  {'Heading°':>9}  {'Torque':>7}  {'Error°':>8}")
    print("-" * 55)

    for step in range(300):
        t = step * dt
        noisy_heading = _add_sensor_noise(heading_rad, std=np.deg2rad(0.5), rng=rng)

        torque = pid.compute(setpoint=target_rad, measurement=noisy_heading, dt=dt)

        acceleration = (torque - drag * angular_velocity) / inertia
        angular_velocity += acceleration * dt
        heading_rad += angular_velocity * dt
        # Keep heading in [0, 2π] for display clarity
        heading_rad = heading_rad % (2.0 * np.pi)

        if step % 30 == 0:
            error_deg = np.rad2deg(
                (target_rad - heading_rad + np.pi) % (2.0 * np.pi) - np.pi
            )
            print(
                f"{t:6.2f}s  {np.rad2deg(target_rad):8.1f}°  "
                f"{np.rad2deg(heading_rad):9.1f}°  {torque:+7.3f}  {error_deg:+8.2f}°"
            )

    final_error = np.rad2deg(
        (target_rad - heading_rad + np.pi) % (2.0 * np.pi) - np.pi
    )
    print(f"\nFinal heading: {np.rad2deg(heading_rad):.2f}°  (error: {final_error:+.2f}°)\n")


def run_antiwindup_demo() -> None:
    """
    Show anti-windup protecting against integrator saturation.

    Scenario: setpoint is far away and thrusters saturate for several seconds.
    With anti-windup OFF, the integrator would massively overshoot.
    With anti-windup ON, the response is clean.
    """
    print("=" * 60)
    print("ANTI-WINDUP DEMONSTRATION")
    print("=" * 60)
    print(f"{'Time':>6}  {'Depth':>7}  {'Output':>7}  {'I-term':>9}  {'Note'}")
    print("-" * 60)

    pid = PIDController(kp=1.0, ki=0.5, kd=0.0, output_min=-1.0, output_max=1.0)
    dt = 0.1
    depth, velocity = 0.0, 0.0
    target = 5.0  # Large step — will saturate thrusters initially

    for step in range(80):
        t = step * dt
        thrust = pid.compute(setpoint=target, measurement=depth, dt=dt)
        depth, velocity = _simulate_depth_system(thrust, depth, velocity, dt)

        saturated = abs(thrust) >= 0.999
        note = "SATURATED (anti-windup active)" if saturated else ""
        if step % 8 == 0:
            print(
                f"{t:6.1f}s  {depth:7.3f}m  {thrust:+7.3f}  "
                f"{pid.integral_term:+9.4f}  {note}"
            )


if __name__ == "__main__":
    run_depth_example()
    run_heading_example()
    run_antiwindup_demo()
