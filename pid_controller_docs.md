# PID Controller — Complete Reference Documentation

**File:** `pid_controller.py`
**Purpose:** Professional-grade PID controller for underwater ROV depth and heading control.
**Dependencies:** Python 3.10+, NumPy

---

## Table of Contents

1. [High-Level Overview](#1-high-level-overview)
2. [Why These Design Choices?](#2-why-these-design-choices)
3. [Class: `PIDController`](#3-class-pidcontroller)
   - [`__init__`](#31-__init__)
   - [`compute`](#32-compute)
   - [`reset`](#33-reset)
   - [`set_gains`](#34-set_gains)
   - [Properties](#35-properties)
   - [`__repr__`](#36-__repr__)
4. [Internal State Reference](#4-internal-state-reference)
5. [Helper Functions](#5-helper-functions)
   - [`_simulate_depth_system`](#51-_simulate_depth_system)
   - [`_add_sensor_noise`](#52-_add_sensor_noise)
6. [Example / Demo Functions](#6-example--demo-functions)
   - [`run_depth_example`](#61-run_depth_example)
   - [`run_heading_example`](#62-run_heading_example)
   - [`run_antiwindup_demo`](#63-run_antiwindup_demo)
7. [Mathematics Reference](#7-mathematics-reference)
8. [Tuning Guide](#8-tuning-guide)
9. [Error Reference](#9-error-reference)

---

## 1. High-Level Overview

A **PID controller** computes a corrective output signal by looking at three things simultaneously:

| Term | Looks at | Effect |
|---|---|---|
| **P** (Proportional) | How far off are we right now? | Fast, immediate response |
| **I** (Integral) | How long have we been off? | Eliminates steady-state error |
| **D** (Derivative) | How fast is the error changing? | Damping, prevents overshoot |

In the context of the ROV:

- **Depth control:** the error is `target_depth − measured_depth`. The output is a normalised thruster command (`−1.0` to `+1.0`). A positive error (too shallow) produces positive thrust (sink). The integral removes the persistent offset caused by the ROV's natural buoyancy.
- **Heading control:** the error is `target_heading − measured_heading`, wrapped to `[−π, π]` so the ROV always turns the short way. The output is a normalised yaw torque command.

The control loop runs at **10–100 Hz**. On every tick, the caller reads a sensor, calls `compute()`, and sends the returned value to the thrusters/actuators.

```
┌─────────────────────────────────────────────────────┐
│                   Control Loop Tick                  │
│                                                      │
│  Sensor ──► compute(setpoint, measurement, dt) ──►  │
│                        │                            │
│              ┌─────────▼──────────┐                 │
│              │  1. Error          │                 │
│              │  2. P term         │                 │
│              │  3. D term (filt.) │                 │
│              │  4. Anti-windup    │                 │
│              │  5. I term         │                 │
│              │  6. Clamp output   │                 │
│              └─────────┬──────────┘                 │
│                        │                            │
│              Thruster command ◄──────────────────── │
└─────────────────────────────────────────────────────┘
```

---

## 2. Why These Design Choices?

### Derivative-on-Measurement (not on Error)

**Problem:** When the setpoint changes abruptly (e.g. new depth commanded), the error jumps by a large amount in a single sample. `d(error)/dt` is enormous for one tick, sending a large unwanted pulse to the thrusters — the "derivative kick."

**Solution:** Differentiate the raw sensor measurement instead. Since `error = setpoint − measurement` and the setpoint is usually constant between changes, `d(error)/dt = −d(measurement)/dt`. The sign is handled, and because the measurement changes smoothly (it's a physical quantity), the derivative is always finite.

### Conditional Anti-Windup

**Problem:** If the ROV is commanded to a depth far away, the thrusters saturate at full power. The error doesn't shrink fast. If the integrator keeps accumulating this error, it builds up a large "debt." When the ROV finally reaches the target, the integrator is still large and positive — the controller keeps pushing past the target, causing overshoot. This is called **integral windup**.

**Solution:** Only accumulate the integral when it is useful. It is *not* useful when:
- Output is already at its maximum limit AND error is positive (pushing harder achieves nothing).
- Output is already at its minimum limit AND error is negative.

Integration resumes immediately when the output is no longer clamped, or when the error reverses (meaning we can start unwinding in the right direction).

### Derivative Low-Pass Filter

**Problem:** A finite-difference derivative (`Δy / Δt`) amplifies high-frequency noise. At 100 Hz, a 1 mm depth sensor noise spike becomes a 100 mm/s derivative spike, which translates directly into a large, noisy thruster command.

**Solution:** Pass the raw derivative through a first-order low-pass filter with a configurable cutoff frequency `N` (in rad/s). This attenuates noise above the cutoff while preserving the slower derivative signals the controller actually needs.

### Variable `dt`

**Problem:** OS scheduling means the actual gap between control loop ticks is not perfectly uniform. Fixed-gain integration (not accounting for variable `dt`) will drift — faster loops integrate less than they should; slower ticks integrate too much.

**Solution:** Every integration and filter step uses the actual elapsed `dt` passed by the caller. Gains `kp`, `ki`, `kd` are true time-domain values, not sample-rate-dependent constants.

---

## 3. Class: `PIDController`

The single class in this module. It is stateful — it holds the integral accumulator, the filtered derivative, and the previous measurement between calls.

**One controller instance = one control axis.** Use separate instances for depth and heading.

---

### 3.1 `__init__`

```python
PIDController(
    kp: float,
    ki: float,
    kd: float,
    output_min: float,
    output_max: float,
    derivative_filter_coeff: float = 10.0,
    integral_limit: Optional[float] = None,
    angular_error: bool = False,
) -> None
```

Constructs and initialises the controller. All internal state is zeroed. No computation is performed.

#### Parameters

| Parameter | Type | Required | Description |
|---|---|---|---|
| `kp` | `float` | Yes | Proportional gain. Multiplies the raw error. Larger → faster response, more oscillation risk. |
| `ki` | `float` | Yes | Integral gain. Multiplies the accumulated error over time. Larger → removes offset faster, more windup/overshoot risk. |
| `kd` | `float` | Yes | Derivative gain. Multiplies the filtered rate-of-change of the measurement. Larger → more damping, more noise sensitivity. |
| `output_min` | `float` | Yes | Hard lower bound on the returned control signal. E.g. `−1.0` for a normalised thruster. Must be strictly less than `output_max`. |
| `output_max` | `float` | Yes | Hard upper bound on the returned control signal. E.g. `+1.0` for a normalised thruster. |
| `derivative_filter_coeff` | `float` | No (default `10.0`) | The filter cutoff `N` in rad/s. See table below. |
| `integral_limit` | `float \| None` | No (default `None`) | Absolute cap on the raw integral accumulator in units of `error × seconds`. `None` = auto-derive from `output_max / ki`. |
| `angular_error` | `bool` | No (default `False`) | If `True`, wraps the computed error to `[−π, π]` radians. **Use for heading/yaw controllers only.** |

#### `derivative_filter_coeff` (N) selection guide

| N value | Cutoff frequency | When to use |
|---|---|---|
| 5 | ≈ 0.8 Hz | Very noisy sensors (e.g. raw accelerometer) |
| 10 | ≈ 1.6 Hz | Good default — most depth/pressure sensors |
| 15 | ≈ 2.4 Hz | Moderately clean sensors |
| 20 | ≈ 3.2 Hz | Clean sensors (e.g. filtered IMU output) |

Rule of thumb: N should be 5–10× your control loop bandwidth in rad/s.

#### `integral_limit` detail

Stores internally as `_integral_limit` in units of `error × seconds` (the raw accumulator). The constraint enforced is:

```
|ki × _integral| ≤ output_max
```

If you pass `integral_limit=5.0`, the raw accumulator is clipped to `[−5.0, +5.0]`.
If `None` and `ki ≠ 0`, auto-sets to `output_max / ki` so the integral term alone can never saturate the output.
If `ki ≈ 0`, set to `inf` (doesn't matter — integral has no effect).

#### Raises

| Exception | Condition |
|---|---|
| `ValueError` | `output_min >= output_max` |
| `ValueError` | `derivative_filter_coeff <= 0` |

#### What it stores

After `__init__` the controller holds:

| Attribute | Initial value | Description |
|---|---|---|
| `self.kp` | as provided | Proportional gain |
| `self.ki` | as provided | Integral gain |
| `self.kd` | as provided | Derivative gain |
| `self.output_min` | as provided | Lower clamp limit |
| `self.output_max` | as provided | Upper clamp limit |
| `self.derivative_filter_coeff` | as provided | Filter cutoff N |
| `self.angular_error` | as provided | Whether to wrap error |
| `self._integral_limit` | derived or provided | Cap on raw accumulator |
| `self._integral` | `0.0` | Integral accumulator |
| `self._filtered_derivative` | `0.0` | Last filtered derivative |
| `self._prev_measurement` | `None` | Previous sensor reading |

---

### 3.2 `compute`

```python
def compute(self, setpoint: float, measurement: float, dt: float) -> float
```

**The main control loop method.** Call this once per control loop tick with the latest sensor reading and elapsed time. It updates all internal state and returns the actuator command.

#### Parameters

| Parameter | Type | Description |
|---|---|---|
| `setpoint` | `float` | The desired value. E.g. target depth in metres, or target heading in radians. |
| `measurement` | `float` | The current sensor reading. Must be in the same units as `setpoint`. |
| `dt` | `float` | Elapsed time in **seconds** since the last call. Must be `> 0`. On the very first call, pass the nominal loop period (e.g. `0.02` for 50 Hz). |

#### Returns

`float` — the control signal, guaranteed to be in `[output_min, output_max]`.

#### Raises

| Exception | Condition |
|---|---|
| `ValueError` | `dt <= 0` |

#### Step-by-step internal execution

**Step 1 — Compute error**

```python
error = setpoint - measurement
# If angular_error=True:
error = (error + π) % (2π) - π   # wraps to (-π, π]
```

The raw signed difference between target and actual. For heading, the modular arithmetic ensures we always get the shortest angular path. For example:
- `setpoint = 10° = 0.175 rad`, `measurement = 350° = 6.109 rad`
- Raw error = `0.175 − 6.109 = −5.934 rad` (the long way around)
- After wrapping: `(−5.934 + π) % 2π − π = +0.349 rad = +20°` (correct short path)

**Step 2 — Proportional term**

```python
p_term = kp × error
```

Immediate, linear response to current error. This is the dominant term during fast transients.

**Step 3 — Derivative term (on measurement)**

```python
# First call: raw_derivative = 0  (no previous sample)
# Subsequent calls:
raw_derivative = -(measurement - prev_measurement) / dt

# Low-pass filter:
alpha = (N × dt) / (1 + N × dt)
filtered_derivative = alpha × raw_derivative + (1 - alpha) × filtered_derivative

d_term = kd × filtered_derivative
```

*Why negate?* We differentiate the measurement, not the error. Since `error = setpoint − measurement`, and setpoint is constant, `d(error)/dt = −d(measurement)/dt`. Negating aligns the sign convention.

*Why filter?* The finite-difference `Δy/Δt` amplifies any noise by `1/dt`. At 100 Hz that's a 100× amplification. The low-pass filter attenuates frequencies above `N/(2π)` Hz. Alpha is the exponential smoothing factor:
- `alpha → 1` (large N or large dt): trusts the new raw sample heavily, minimal filtering.
- `alpha → 0` (small N or small dt): barely moves from the previous filtered value, heavy filtering.

The cutoff frequency in Hz is `N / (2π)` — it stays constant regardless of the loop rate, because alpha scales with `dt`.

**Step 4 — Anti-windup decision**

```python
i_term = ki × integral
output_preview = p_term + i_term + d_term

saturating_high = (output_preview >= output_max) AND (error > 0)
saturating_low  = (output_preview <= output_min) AND (error < 0)

if NOT (saturating_high OR saturating_low):
    integral += error × dt
    integral = clip(integral, -integral_limit, +integral_limit)
```

`output_preview` is what the output *would be* with the current (not yet updated) integral. This preview is used to detect saturation *before* committing to integration.

The two saturation conditions:
- `saturating_high`: output is at the ceiling AND the error is still positive. Adding more integral here makes the windup worse with no benefit — the actuator is already maxed out.
- `saturating_low`: symmetric for the floor.

If neither condition holds, integration proceeds normally. The secondary clip is a hard backstop in case the error has been positive for a very long time without saturating the output.

**Step 5 — Final output**

```python
i_term = ki × integral   # recompute with updated integral
output = clip(p_term + i_term + d_term, output_min, output_max)
```

Sum all three terms, then hard-clamp. The integral is recomputed here (not reused from step 4) so the output reflects the freshly updated accumulator.

**Step 6 — State update**

```python
prev_measurement = measurement
```

Stores the current measurement for the derivative calculation on the next call.

#### State changes per call

| State variable | How it changes |
|---|---|
| `_prev_measurement` | Set to `measurement` |
| `_filtered_derivative` | Exponential update toward `raw_derivative` |
| `_integral` | Incremented by `error × dt`, unless anti-windup blocked it |

---

### 3.3 `reset`

```python
def reset(self) -> None
```

Zeros all internal state. The controller behaves as if freshly constructed (no derivative spike, no integral carryover).

#### What it resets

| Variable | Reset to |
|---|---|
| `_integral` | `0.0` |
| `_filtered_derivative` | `0.0` |
| `_prev_measurement` | `None` (triggers zero-derivative on next call) |

#### When to call it

| Situation | Why reset helps |
|---|---|
| Controller was paused/disabled for >1 loop period | Prevents a large derivative spike from the stale `prev_measurement` |
| Large setpoint change (e.g. switching mission waypoints) | Clears integral that was valid for the old setpoint |
| Switching from manual to autonomous mode | Avoids integral carryover from a different operating state |
| After a fault/recovery | Ensures clean state before resuming control |

#### Returns

`None`

---

### 3.4 `set_gains`

```python
def set_gains(self, kp: float, ki: float, kd: float) -> None
```

Updates the three PID gains at runtime **without** resetting the integrator or derivative filter. Also recomputes `_integral_limit` to match the new `ki`.

#### Parameters

| Parameter | Type | Description |
|---|---|---|
| `kp` | `float` | New proportional gain |
| `ki` | `float` | New integral gain |
| `kd` | `float` | New derivative gain |

#### Returns

`None`

#### Use case: gain scheduling

Different operating conditions may need different gains. Example for an ROV:

```python
if depth < 1.0:
    # Near surface: more drag from waves, slower response needed
    pid.set_gains(kp=0.5, ki=0.1, kd=0.3)
else:
    # Deep water: calmer, can be more aggressive
    pid.set_gains(kp=0.8, ki=0.15, kd=0.4)
```

The integral is **not** reset because the accumulated error from the previous gain set is still physically meaningful — the ROV was still in the wrong place. Discarding it would cause a transient.

#### Side effects

When `ki > 1e-12`, recomputes:
```python
_integral_limit = abs(output_max / ki)
```
This keeps the integral cap consistent with the new integral gain.

---

### 3.5 Properties

These are read-only attributes (Python `@property`). They expose internal state for logging, dashboards, or auto-tuners — but cannot be set directly.

---

#### `integral`

```python
@property
def integral(self) -> float
```

**Returns:** The raw integral accumulator value in units of `error × seconds`.

This is the sum `Σ(error × dt)` over all active integration steps. It is the internal variable before multiplying by `ki`.

**When it's useful:** Monitoring integrator health. A large, growing value may indicate the vehicle is fighting a persistent disturbance (e.g. heavy buoyancy bias). If it hits `_integral_limit`, the secondary clip is active.

---

#### `integral_term`

```python
@property
def integral_term(self) -> float
```

**Returns:** `ki × integral` — the actual contribution of the integral to the output signal, in the same units as the output.

**When it's useful:** More interpretable than `integral` alone. If `integral_term = 0.05` and `output_max = 1.0`, the integral is contributing 5% of full thruster power to offset a steady-state disturbance (e.g. buoyancy).

---

#### `filtered_derivative`

```python
@property
def filtered_derivative(self) -> float
```

**Returns:** The current low-pass-filtered derivative of the measurement, in units of `measurement_units / second`.

**When it's useful:** Verifying the filter is working. In normal operation this should be a smooth signal. Large spikes here indicate `N` is too high (not enough filtering) or the sensor is extremely noisy.

---

### 3.6 `__repr__`

```python
def __repr__(self) -> str
```

**Returns:** A human-readable string summarising the controller configuration. Does not show internal state.

**Example output:**
```
PIDController(kp=0.8, ki=0.15, kd=0.4, output=[-1.0, 1.0], N=8.0, angular=False)
```

---

## 4. Internal State Reference

These private attributes are not part of the public API. They are documented here for debugging and understanding.

| Attribute | Type | Description |
|---|---|---|
| `_integral` | `float` | Raw integral accumulator in `error × s`. Updated each tick unless anti-windup blocks it. Capped at `±_integral_limit`. |
| `_filtered_derivative` | `float` | Running exponential average of the raw measurement derivative. Persists between calls. Initialised to `0.0` and reset by `reset()`. |
| `_prev_measurement` | `float \| None` | The sensor value from the previous tick, used to compute the finite-difference derivative. `None` on first call (and after reset), causing `raw_derivative = 0`. |
| `_integral_limit` | `float` | Maximum absolute value of `_integral`. Set in `__init__` and updated in `set_gains`. |

---

## 5. Helper Functions

These are module-level functions used only by the demo/example functions. They are prefixed with `_` to indicate they are internal and not part of the public API.

---

### 5.1 `_simulate_depth_system`

```python
def _simulate_depth_system(
    thrust: float,
    depth: float,
    velocity: float,
    dt: float,
    buoyancy_bias: float = 0.05,
) -> tuple[float, float]
```

A simplified physics simulation of a 1-DOF vertical axis of an ROV in water. Used only in demos to create a feedback loop without real hardware.

#### Physics model

```
mass × acceleration = thrust − drag × velocity − buoyancy_bias
velocity[k+1] = velocity[k] + acceleration × dt
depth[k+1]    = depth[k]    + velocity[k+1] × dt
```

Integrated with **forward Euler** — stable for demonstration purposes at small `dt`, but not suitable for accurate simulation.

#### Parameters

| Parameter | Type | Default | Description |
|---|---|---|---|
| `thrust` | `float` | — | Thruster force, normalised `[−1, 1]`. Positive = pushing down (sinking). |
| `depth` | `float` | — | Current depth in metres. Positive = deeper. |
| `velocity` | `float` | — | Current vertical velocity in m/s. Positive = sinking. |
| `dt` | `float` | — | Time step in seconds. |
| `buoyancy_bias` | `float` | `0.05` | Constant upward force representing net positive buoyancy. Creates the steady-state error that the integral term must cancel. |

#### Returns

`tuple[float, float]` — `(new_depth, new_velocity)` after one integration step.

#### Hardcoded parameters

| Parameter | Value | Meaning |
|---|---|---|
| `mass` | `1.0` | Normalised vehicle mass |
| `drag` | `2.0` | Linear drag coefficient (opposes velocity) |

#### Limitations

This is a linear, 1-DOF, forward-Euler model. It does not represent real ROV hydrodynamics. It exists only to give the PID controller something realistic to close the loop on in the demos.

---

### 5.2 `_add_sensor_noise`

```python
def _add_sensor_noise(value: float, std: float, rng: np.random.Generator) -> float
```

Adds zero-mean Gaussian noise to a sensor value to simulate real-world measurement imperfection.

#### Parameters

| Parameter | Type | Description |
|---|---|---|
| `value` | `float` | The true (noiseless) value to corrupt. |
| `std` | `float` | Standard deviation of the noise in the same units as `value`. |
| `rng` | `np.random.Generator` | NumPy random generator (created with `np.random.default_rng(seed)`). Using a seeded generator makes demos reproducible. |

#### Returns

`float` — `value + N(0, std²)` — the noisy sensor reading.

#### Example noise levels used in demos

| Sensor | `std` value | Real-world analogy |
|---|---|---|
| Depth sensor | `0.02 m` | 2 cm RMS noise — typical for a pressure-based depth sensor |
| Heading sensor | `0.5° = 0.00873 rad` | 0.5° RMS — typical for a magnetometer/IMU fusion |

---

## 6. Example / Demo Functions

These three functions are called when `pid_controller.py` is run directly (`python pid_controller.py`). They are self-contained demonstrations of the controller in closed-loop operation.

---

### 6.1 `run_depth_example`

```python
def run_depth_example() -> None
```

**Demonstrates:** Depth hold with step setpoint, sensor noise, and buoyancy disturbance.

**Scenario:**
- ROV starts at 0 m depth.
- Setpoint: 2.0 m.
- Depth sensor has ±2 cm Gaussian noise.
- Vehicle is slightly positively buoyant (`buoyancy_bias = 0.05`), so it naturally floats up. The integral must learn to counteract this.

**What to observe:**
- Output starts at +1.0 (thrusters saturated, anti-windup active).
- Depth rises toward 2.0 m over several seconds.
- `I-term` column shows the integral slowly building to offset buoyancy.
- Final `I-term` should be close to `0.05 / 0.15 ≈ 0.33` (the steady-state integral needed to cancel buoyancy).

**Gains used:**

| Gain | Value | Rationale |
|---|---|---|
| `kp` | 0.8 | Medium response — depth is a slow, heavy system |
| `ki` | 0.15 | Small — buoyancy offset is constant and predictable |
| `kd` | 0.4 | Moderate damping, ≈ 0.5 × kp |
| `N` | 8.0 | Lower cutoff for noisier depth sensor |

**Output:** Prints a table every 0.5 s for 5 s total, then final depth and steady-state integral.

**Returns:** `None`

---

### 6.2 `run_heading_example`

```python
def run_heading_example() -> None
```

**Demonstrates:** Heading control with angular wrap-around handling.

**Scenario:**
- ROV heading starts at 350° (near North, just short of 360°/0°).
- Setpoint: 10°.
- Without angular wrapping, raw error = `10° − 350° = −340°`, commanding a 340° left turn.
- With `angular_error=True`, wrapped error = `+20°`, commanding the correct 20° right turn.

**What to observe:**
- Initial error column shows `+20°`, not `−340°`.
- Heading moves from 350° toward 10° via the short path (through 360°/0°).
- The wrap-around is exercised because the heading crosses the 0°/360° boundary.

**Gains used:**

| Gain | Value | Rationale |
|---|---|---|
| `kp` | 1.5 | Higher than depth — heading is faster and lighter |
| `ki` | 0.05 | Very small — mainly for trim bias correction |
| `kd` | 0.8 | Strong damping to prevent heading overshoot |
| `N` | 15.0 | Higher cutoff — IMU heading is cleaner than depth |

**Output:** Prints initial/target heading, shortest path distance, then a table every 0.6 s for 6 s total.

**Returns:** `None`

---

### 6.3 `run_antiwindup_demo`

```python
def run_antiwindup_demo() -> None
```

**Demonstrates:** Anti-windup preventing integrator saturation during a large step command.

**Scenario:**
- Setpoint is a large step to 5.0 m from 0 m.
- `kp = 1.0`, `ki = 0.5` — aggressive enough to show windup clearly if unguarded.
- `kd = 0` to isolate the P+I behaviour.

**What to observe:**
- Initially, output is saturated at +1.0 (thruster at max). The "SATURATED (anti-windup active)" note shows.
- During saturation, `I-term` stays bounded — the conditional integration is blocking accumulation.
- Once depth approaches 5.0 m and the output drops below saturation, integration resumes.
- Response stays clean with minimal overshoot because the integrator was never allowed to wind up.

**Returns:** `None`

---

## 7. Mathematics Reference

### PID transfer function (continuous domain)

```
u(s) = Kp × e(s)  +  Ki/s × e(s)  +  Kd × N/(s+N) × (−y(s))
```

Where:
- `u(s)` = control output
- `e(s) = r(s) − y(s)` = error (setpoint minus measurement)
- `r(s)` = setpoint (reference)
- `y(s)` = measurement
- `N` = derivative filter cutoff in rad/s

### Discrete-time equations (per tick)

**Error:**
```
e[k] = r[k] − y[k]
```

**Proportional:**
```
P[k] = Kp × e[k]
```

**Raw derivative (on measurement):**
```
d_raw[k] = −(y[k] − y[k−1]) / dt
```

**Filtered derivative:**
```
α = (N × dt) / (1 + N × dt)
d_filt[k] = α × d_raw[k] + (1 − α) × d_filt[k−1]
D[k] = Kd × d_filt[k]
```

**Anti-windup gate:**
```
block = (P[k] + Ki×I[k-1] + D[k] ≥ u_max AND e[k] > 0)
     OR (P[k] + Ki×I[k-1] + D[k] ≤ u_min AND e[k] < 0)

if NOT block:
    I[k] = clip(I[k−1] + e[k] × dt,  −I_lim, +I_lim)
else:
    I[k] = I[k−1]
```

**Output:**
```
u[k] = clip(P[k] + Ki×I[k] + D[k],  u_min, u_max)
```

### Filter cutoff frequency

The filter `H(s) = N / (s + N)` has its −3 dB point at `ω = N rad/s`, which corresponds to:
```
f_cutoff = N / (2π)  Hz
```

---

## 8. Tuning Guide

### Step-by-step tuning procedure

1. **Start with all gains zero.** `kp=0, ki=0, kd=0`. Output will be zero.

2. **Tune Kp first.**
   - Increase Kp until the system responds acceptably fast.
   - Stop before it starts oscillating (ringing) around the setpoint.
   - Typical starting range for a slow underwater system: `0.3–1.5`.

3. **Add Kd to damp oscillation.**
   - If step 2 oscillates, add Kd to damp it.
   - Start at `Kd ≈ 0.5 × Kp` as a rough guess.
   - Increase Kd until oscillation is gone; if thruster chatter appears, reduce Kd or reduce N.

4. **Add Ki to remove steady-state error.**
   - With only P+D, the controller will usually leave a small persistent error (especially under constant disturbances like buoyancy).
   - Start at `Ki ≈ 0.1 × Kp`.
   - Increase slowly — too much Ki causes slow overshoot and oscillation.

5. **Tune N (derivative filter).**
   - If thruster output is noisy/chattering, reduce N (more filtering).
   - If the derivative response feels sluggish, increase N (less filtering).
   - Keep N such that the filter cutoff is safely below your main disturbance frequency.

### Recommended starting values for ROV

| Axis | Kp | Ki | Kd | N |
|---|---|---|---|---|
| Depth hold | 0.6–1.0 | 0.1–0.2 | 0.3–0.5 | 8–12 |
| Heading hold | 1.2–2.0 | 0.02–0.08 | 0.6–1.0 | 12–18 |

### Common symptoms and fixes

| Symptom | Likely cause | Fix |
|---|---|---|
| Slow response, large overshoot | Kp too low | Increase Kp |
| Fast oscillation around setpoint | Kp too high | Reduce Kp or increase Kd |
| Slow overshoot that takes seconds to settle | Ki too high | Reduce Ki |
| Persistent offset (never reaches setpoint) | Ki too low or zero | Increase Ki |
| Thruster chattering at high frequency | N too high / Kd too high | Reduce N or Kd |
| Large overshoot only after long saturation | Integral windup | Verify anti-windup logic is engaged; reduce Ki |
| ROV turns the long way for heading changes | `angular_error=False` | Set `angular_error=True` on heading controller |

---

## 9. Error Reference

| Exception | Raised by | Condition | How to fix |
|---|---|---|---|
| `ValueError: output_min must be strictly less than output_max` | `__init__` | `output_min >= output_max` | Ensure output bounds form a valid range, e.g. `(−1.0, +1.0)` |
| `ValueError: derivative_filter_coeff must be positive` | `__init__` | `derivative_filter_coeff <= 0` | Use a positive N, e.g. `10.0` |
| `ValueError: dt must be positive` | `compute` | `dt <= 0` | Ensure elapsed time is measured correctly; never pass `0` or negative `dt` |
