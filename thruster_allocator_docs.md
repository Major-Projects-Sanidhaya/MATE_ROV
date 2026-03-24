# Thruster Allocator — Complete Reference Documentation

**File:** `thruster_allocator.py`
**Purpose:** Convert 6-DOF motion commands (surge/sway/heave/roll/pitch/yaw) into individual thruster PWM commands using the Moore-Penrose pseudoinverse.
**Dependencies:** Python 3.10+, NumPy, loguru

---

## Table of Contents

1. [High-Level Overview](#1-high-level-overview)
2. [Coordinate System and Conventions](#2-coordinate-system-and-conventions)
3. [Thruster Layout and Geometry](#3-thruster-layout-and-geometry)
4. [Mathematics: From Geometry to Pseudoinverse](#4-mathematics-from-geometry-to-pseudoinverse)
   - [Building the Allocation Matrix B](#41-building-the-allocation-matrix-b)
   - [The Moore-Penrose Pseudoinverse](#42-the-moore-penrose-pseudoinverse)
   - [Saturation and Proportional Scaling](#43-saturation-and-proportional-scaling)
   - [Uncontrollable DOFs (Pitch)](#44-uncontrollable-dofs-pitch)
5. [Module Constants](#5-module-constants)
6. [Data Structures](#6-data-structures)
   - [`MotionCommand`](#61-motioncommand)
   - [`AllocationResult`](#62-allocationresult)
7. [Class: `ThrusterAllocator`](#7-class-thrusterallocator)
   - [`__init__`](#71-__init__)
   - [`allocate`](#72-allocate)
   - [`allocate_wrench`](#73-allocate_wrench)
   - [`visualize`](#74-visualize)
   - [`visualize_layout`](#75-visualize_layout)
   - [`wrench_from_thrusts`](#76-wrench_from_thrusts)
   - [`max_wrench_in_dof`](#77-max_wrench_in_dof)
   - [Properties](#78-properties)
   - [`__repr__`](#79-__repr__)
8. [Internal Methods](#8-internal-methods)
   - [`_build_allocation_matrix`](#81-_build_allocation_matrix)
   - [`_normalise_thrusts`](#82-_normalise_thrusts)
   - [`_compute_controllable_dofs`](#83-_compute_controllable_dofs)
9. [Example Functions](#9-example-functions)
10. [Allocation Matrix: Numerical Values](#10-allocation-matrix-numerical-values)
11. [Maneuver Analysis](#11-maneuver-analysis)
12. [Tuning and Extension Guide](#12-tuning-and-extension-guide)

---

## 1. High-Level Overview

The thruster allocator is the mathematical bridge between **what the ROV should do** (expressed as six motion components) and **how each thruster should spin** to achieve it.

```
Motion commands              Allocation                Thruster hardware
──────────────────           ─────────────────────     ─────────────────
surge  = +0.8  ──►           T_raw = B⁺ × W       ──►  T0: +0.566
sway   =  0.0                Normalise if          ──►  T1: +0.566
heave  =  0.0                max|T| > 1.0          ──►  T2: +0.566
roll   =  0.0                                      ──►  T3: +0.566
pitch  =  0.0                                      ──►  T4: 0.000
yaw    =  0.0                                      ──►  T5: 0.000
```

The system works in three steps:
1. **Build B** — Encode the physical geometry (thruster positions and thrust directions) into the 6×6 allocation matrix B.
2. **Invert B** — Compute the Moore-Penrose pseudoinverse B⁺, which maps from desired wrench to minimum-effort thruster commands.
3. **Normalise** — If any thruster exceeds ±1.0, scale all down proportionally so the highest-demand thruster is exactly ±1.0.

---

## 2. Coordinate System and Conventions

The driver uses a **right-hand coordinate system** fixed to the ROV body:

```
            +X (BOW / FORWARD / SURGE)
             ^
             |
 +Y ─────────+────────── -Y
(PORT/LEFT)  |       (STARBOARD/RIGHT)
             |
             v
            -X (STERN)

+Z = UP (HEAVE)
```

| DOF | Axis | Positive direction | Physical meaning |
|---|---|---|---|
| Surge | X | +X = forward | Moving toward the bow |
| Sway | Y | +Y = port (left) | Moving to the left |
| Heave | Z | +Z = up | Rising |
| Roll | X (rotation) | +τx = port rises | Port side going up, starboard down |
| Pitch | Y (rotation) | +τy = bow rises | Bow going up, stern down |
| Yaw | Z (rotation) | +τz = CCW from above | Turning left |

The right-hand rule for torques: wrap the right hand around the positive axis with fingers curling in the positive rotation direction. Thumb points along positive axis.

---

## 3. Thruster Layout and Geometry

### Top view (horizontal thrusters)

```
                +X  BOW / FORWARD
                 ^
                 |
     T1 ↗        |        ↖ T0
  (front-left)   |   (front-right)
                 |
  +Y (port) <----+----> -Y (starboard)
                 |
     T3 ↘        |        ↙ T2
  (rear-left)    |   (rear-right)
                 |
                 v  -X  STERN
```

Arrows show the direction of **positive thrust force on the ROV body**:
- ↗ = force toward (+X, +Y) = forward and port
- ↖ = force toward (+X, -Y) = forward and starboard
- ↘ = force toward (-X, -Y) = backward and starboard
- ↙ = force toward (-X, +Y) = backward and port

Wait — T2 (↙) and T3 (↘) look like they push backward. This is intentional: when these thrusters receive a **negative command**, they push backward, contributing to reverse surge. The X-configuration achieves surge by running T0 and T1 at their natural positive direction. Let's clarify:

**Positive command effects:**

| Thruster | Position | Force direction | Surge | Sway | Yaw torque |
|---|---|---|---|---|---|
| T0 front-right | (+Lh, -Lh, 0) | (+s, +s, 0) | +s | +s | +L |
| T1 front-left | (+Lh, +Lh, 0) | (+s, -s, 0) | +s | -s | -L |
| T2 rear-right | (-Lh, -Lh, 0) | (+s, -s, 0) | +s | -s | +L |
| T3 rear-left | (-Lh, +Lh, 0) | (+s, +s, 0) | +s | +s | -L |

where s = √2/2 ≈ 0.707, L = arm_length = 0.15 m.

**Key result:** All 4 horizontal thrusters contribute **positively to surge** when all receive positive commands. The X-configuration makes this possible by choosing thrust angles that cancel sway contributions while adding surge contributions.

### Front view (vertical thrusters)

```
         +Z  UP
          ^
   T5 ↑  |  ↑ T4
(left)    |     (right)
          |
+Y <------+------> -Y
```

| Thruster | Position | Force direction | Heave | Roll torque |
|---|---|---|---|---|
| T4 vert-right | (0, -Lv, 0) | (0, 0, +1) | +1 | -L |
| T5 vert-left | (0, +Lv, 0) | (0, 0, +1) | +1 | +L |

Both contribute equally to heave. Differential control (T4=-1, T5=+1) produces roll torque.

### Horizontal thruster position formula

The thrusters are placed at 45° diagonals from the centre. With `arm_length = L`:
```
Position of T0: (+Lh, -Lh, 0)  where Lh = L / √2

Distance from CoM = √(Lh² + Lh²) = √(2Lh²) = Lh√2 = (L/√2)×√2 = L ✓
```

This ensures the Euclidean distance from CoM to each thruster equals `arm_length` exactly.

---

## 4. Mathematics: From Geometry to Pseudoinverse

### 4.1 Building the Allocation Matrix B

For a rigid body, the wrench W at the centre of mass produced by thruster j with command cⱼ is:

```
W_j = cⱼ × [dⱼ; rⱼ × dⱼ]

where:
  dⱼ = thrust direction unit vector (3-component)
  rⱼ = position of thruster j relative to CoM (3-component)
  rⱼ × dⱼ = cross product = torque per unit command
```

The full wrench from all thrusters is:

```
W = Σⱼ cⱼ × [dⱼ; rⱼ × dⱼ] = B × c

where B is the 6×N allocation matrix (N = number of thrusters)
and   c is the N-vector of thruster commands.
```

For this ROV (L = arm_length = 0.15 m, s = √2/2):

```
B = [  s    s    s    s   0   0  ]   ← Surge (Fx)
    [  s   -s   -s    s   0   0  ]   ← Sway  (Fy)
    [  0    0    0    0   1   1  ]   ← Heave (Fz)
    [  0    0    0    0  -L   L  ]   ← Roll  (τx)
    [  0    0    0    0   0   0  ]   ← Pitch (τy)  ← zero row!
    [  L   -L    L   -L   0   0  ]   ← Yaw   (τz)
```

**Derivation of the yaw row entry for T0:**
```
r_T0 = (+Lh, -Lh, 0),   d_T0 = (+s, +s, 0)

τ = r × d = |  i    j    k  |
             | +Lh  -Lh   0 |
             | +s   +s    0 |

τ_z = (+Lh)(+s) - (-Lh)(+s) = Lh×s + Lh×s = 2×Lh×s = 2×(L/√2)×(√2/2) = L ✓
```

The simplification works out because the 45° positioning and 45° thrust direction cancel the √2 factors, leaving exactly `L` (the arm length).

### 4.2 The Moore-Penrose Pseudoinverse

Given the desired wrench W, we want to find thruster commands T that satisfy:

```
B × T = W
```

When B is a 6×6 square matrix (as here), the pseudoinverse handles both under-determined cases (rank < 6, like pitch) and the nominal case (rank = 5).

The pseudoinverse `B⁺ = numpy.linalg.pinv(B)` is computed via SVD:

```
B = U × Σ × Vᵀ

B⁺ = V × Σ⁺ × Uᵀ

where Σ⁺ is formed by taking the reciprocal of each non-zero singular value,
leaving zero singular values as zero.
```

Properties of the pseudoinverse solution T = B⁺ × W:

1. **Minimum-norm**: Among all thruster command vectors that produce W, T has the smallest 2-norm (smallest Euclidean length). This minimises total squared thruster effort.

2. **Zero for uncontrollable DOFs**: If a row of B is all zeros (pitch here), the corresponding entry of W has no effect on T. A pitch command produces zero allocation.

3. **Least-squares for over-specified systems**: If B has rank < 6, T minimises the error ||B×T - W||² when W cannot be exactly achieved.

4. **Computed once**: `B⁺` is computed in `__init__` and stored. Each `allocate()` call is a single matrix-vector multiply: O(N²) time.

### 4.3 Saturation and Proportional Scaling

The pseudoinverse gives unconstrained `T_raw`. Physical thrusters are limited to [-1, 1]. Two strategies exist:

**Clipping (do NOT use):**
```
T = clip(T_raw, -1, 1)
```
Problems: Changes thruster ratios → the ROV heads in a different direction than commanded. E.g. if T0 clips at 1.0 but T1 is at 0.5, the ratio changes and the yaw/surge balance is wrong.

**Proportional scaling (used here):**
```
max_val = max(|T_raw|)
if max_val > 1.0:
    T = T_raw / max_val
    scale = 1 / max_val
```
Properties:
- Preserves the ratio between all thruster commands.
- The resulting wrench is `W × scale` — same direction, smaller magnitude.
- The highest-demand thruster is exactly ±1.0 (maximum possible magnitude).
- The achieved wrench is the **largest wrench in the commanded direction** that is physically achievable.

**Example:**
```
T_raw = [1.5, 1.5, 0.5, 0.5, 0.0, 0.0]
max_val = 1.5
T     = [1.0, 1.0, 0.333, 0.333, 0.0, 0.0]  ← ratios preserved
```

If the commanded wrench required T0=1.5, the ROV can only produce 2/3 of the commanded magnitude in that direction.

### 4.4 Uncontrollable DOFs (Pitch)

With both vertical thrusters at x=0, the cross products give:

```
T4 at (0, -Lv, 0), force (0, 0, +1):
  τ_y = pz × Fx - px × Fz = 0×0 - 0×1 = 0

T5 at (0, +Lv, 0), force (0, 0, +1):
  τ_y = 0×0 - 0×1 = 0
```

No thruster produces any pitch torque (τ_y). The entire pitch row of B is zero. Rank(B) = 5.

The pseudoinverse maps any pitch command to zero allocation. The ROV cannot pitch with this configuration.

**To enable pitch control:** Move one or both vertical thrusters off-centre in X. For example:
```python
# Modified positions for pitch control:
pos[4] = [+Lp, -Lv, 0]   # T4: forward-right vertical
pos[5] = [-Lp, +Lv, 0]   # T5: rear-left vertical
```
This adds pitch torque entries in B[4, :] and enables pitch control at the cost of coupling between roll and pitch.

---

## 5. Module Constants

| Constant | Value | Description |
|---|---|---|
| `NUM_THRUSTERS` | `6` | Number of thrusters. Dimension of the thruster command vector. |
| `NUM_DOF` | `6` | Degrees of freedom. Dimension of the wrench/command vector. |
| `THRUSTER_LABELS` | list[str] | Human-readable names for T0–T5. Used in `visualize()` output. |
| `DOF_LABELS` | list[str] | Human-readable names for the 6 DOFs. Index-aligned with wrench arrays. |

---

## 6. Data Structures

### 6.1 `MotionCommand`

```python
@dataclass
class MotionCommand:
    surge: float = 0.0    # [-1, 1]
    sway:  float = 0.0    # [-1, 1]
    heave: float = 0.0    # [-1, 1]
    roll:  float = 0.0    # [-1, 1]
    pitch: float = 0.0    # [-1, 1]  (zero output with current config)
    yaw:   float = 0.0    # [-1, 1]
```

Represents one complete 6-DOF motion intention. All values must be in [-1.0, 1.0].

#### `__post_init__`

Called automatically by the dataclass machinery after construction. Validates all 6 fields are within [-1.0, 1.0]. Raises `ValueError` with the field name and value if any is out of range.

#### `as_array() -> np.ndarray`

Returns the 6-component numpy array `[surge, sway, heave, roll, pitch, yaw]`. This is the wrench vector W passed to `allocate_wrench()`.

#### `is_zero() -> bool`

Returns True if all 6 components are exactly 0.0. Used by `allocate_wrench()` for the early-exit optimisation (avoids floating-point noise in the output).

#### `__repr__`

Shows only non-zero components for readability:
```python
MotionCommand(surge=+0.800, yaw=+0.300)
# instead of showing all 6 fields
```

### 6.2 `AllocationResult`

```python
@dataclass
class AllocationResult:
    thrusts:          np.ndarray   # shape (6,)
    was_saturated:    bool
    saturation_scale: float
    achieved_wrench:  np.ndarray   # shape (6,)
    requested_wrench: np.ndarray   # shape (6,)
```

#### Field details

**`thrusts`:** Shape-(6,) array of final thruster commands, each in [-1.0, 1.0]. Index mapping:
| Index | Thruster | Position | Thrust direction |
|---|---|---|---|
| 0 | T0 | Front-right | (+X, +Y) forward-port |
| 1 | T1 | Front-left | (+X, -Y) forward-starboard |
| 2 | T2 | Rear-right | (+X, -Y) forward-starboard |
| 3 | T3 | Rear-left | (+X, +Y) forward-port |
| 4 | T4 | Vert-right | (+Z) up |
| 5 | T5 | Vert-left | (+Z) up |

**`was_saturated`:** True if any raw thrust exceeded ±1.0 before normalisation. Indicates that the requested wrench was beyond the physical capability of the thruster system. The returned wrench is the maximum achievable in the commanded direction.

**`saturation_scale`:** The multiplier applied to raw thrusts: `thrusts = raw × scale`. When not saturated: `scale = 1.0`. When saturated: `scale = 1 / max(|raw|) < 1.0`. The achieved wrench magnitude = requested magnitude × scale.

**`achieved_wrench`:** The wrench that `thrusts` actually produces: `B @ thrusts`. If no saturation, this equals the requested wrench (to floating-point precision). If saturated, this is proportionally smaller but in the same direction.

**`requested_wrench`:** The input wrench vector, stored for comparison and debugging.

#### `max_thrust` property

```python
@property
def max_thrust(self) -> float:
```

Returns `max(|thrusts|)`. When saturated, this is always 1.0. When unsaturated, this is < 1.0.

---

## 7. Class: `ThrusterAllocator`

### 7.1 `__init__`

```python
ThrusterAllocator(arm_length: float = 0.15) -> None
```

Constructs the allocation matrix and pseudoinverse. All heavy computation happens here. `allocate()` calls are then just a matrix multiply.

#### Parameters

| Parameter | Type | Default | Description |
|---|---|---|---|
| `arm_length` | `float` | `0.15` | Distance from CoM to each thruster in metres. Sets both `Lh = L/√2` (horizontal thruster per-axis offset) and `Lv = L` (vertical thruster Y-offset). All 6 thrusters are equidistant from CoM. |

#### What it does

1. Stores `arm_length`.
2. Calls `_build_allocation_matrix()` → stores as `_B` (shape 6×6).
3. Calls `np.linalg.pinv(_B)` → stores as `_B_pinv` (shape 6×6). This is the only expensive operation.
4. Calls `np.linalg.matrix_rank(_B)` → stores as `_rank`.
5. Calls `_compute_controllable_dofs()` → stores as `_controllable_dofs`.

#### Raises

| Exception | Condition |
|---|---|
| `ValueError` | `arm_length <= 0` |

---

### 7.2 `allocate`

```python
def allocate(self, command: MotionCommand) -> AllocationResult
```

Convert a `MotionCommand` to thruster outputs. Thin wrapper around `allocate_wrench()`.

#### What it does

1. Calls `command.as_array()` to get the 6-vector.
2. Calls `allocate_wrench(wrench)`.
3. Returns the result.

#### Raises

None (validation already happened in `MotionCommand.__post_init__`).

---

### 7.3 `allocate_wrench`

```python
def allocate_wrench(self, wrench: np.ndarray) -> AllocationResult
```

Core allocation computation. Accepts a raw 6-vector without validation (use `allocate()` for a validated interface).

#### Parameters

| Parameter | Type | Description |
|---|---|---|
| `wrench` | `np.ndarray` | Shape-(6,) array [surge, sway, heave, roll, pitch, yaw], each in [-1.0, 1.0]. Coerced to float64. |

#### What it does, step by step

**Step 1 — Early exit for zero command**
```python
if np.allclose(wrench, 0.0):
    return AllocationResult(thrusts=zeros, ...)
```
Avoids floating-point noise when the ROV is commanded to hold position. The pseudoinverse of a near-zero vector might produce tiny but non-zero thrusts due to floating-point rounding. The explicit zero check returns exact zeros.

**Step 2 — Pseudoinverse multiply**
```python
raw_thrusts = self._B_pinv @ wrench
```
Matrix-vector multiply: shape `(6×6) @ (6,) → (6,)`. This is O(36) multiplications and additions — extremely fast. The result is the minimum-norm thruster command vector that produces `wrench`.

**Step 3 — Normalise if saturated**
```python
thrusts, was_saturated, scale = self._normalise_thrusts(raw_thrusts)
```
Calls `_normalise_thrusts()`. See [section 8.2](#82-_normalise_thrusts).

**Step 4 — Compute achieved wrench**
```python
achieved_wrench = self._B @ thrusts
```
Forward multiply to determine the actual wrench the normalised thrusts produce. If not saturated, this equals `wrench` to floating-point precision.

**Step 5 — Return AllocationResult**

#### Raises

| Exception | Condition |
|---|---|
| `ValueError` | `wrench.shape != (6,)` |

---

### 7.4 `visualize`

```python
def visualize(self, result: AllocationResult, bar_width: int = 20) -> str
```

Render an ASCII bar chart of thruster commands and achieved wrench.

#### Parameters

| Parameter | Type | Default | Description |
|---|---|---|---|
| `result` | `AllocationResult` | — | Output from `allocate()` or `allocate_wrench()`. |
| `bar_width` | `int` | `20` | Total character width of each bar. `half = bar_width // 2`. Positive thrust fills to the right of centre, negative to the left. |

#### Output format

```
  T0 front-right (horiz)    : [          ████████░░] +0.800
  T1 front-left  (horiz)    : [          ████████░░] +0.800
  T2 rear-right  (horiz)    : [          ████████░░] +0.800
  T3 rear-left   (horiz)    : [          ████████░░] +0.800
  T4 vert-right             : [          ░░░░░░░░░░] +0.000
  T5 vert-left              : [          ░░░░░░░░░░] +0.000
  Saturation: NO
  Achieved: Surge(Fx)=+0.566 Sway(Fy)=+0.000 ...
```

The bar characters:
- `█` = filled (active thrust in this direction)
- `░` = empty (remaining capacity)
- Centre of bar = zero thrust

For negative thrust, the bar fills leftward:
```
  T0: [░░░░██████          ] -0.500
```

Only non-zero DOFs are shown in the "Achieved" line.

#### Returns

Multi-line string. Pass to `print()` or `logger.info()`.

---

### 7.5 `visualize_layout`

```python
def visualize_layout(self) -> str
```

ASCII diagram of the thruster positions and arrow directions, annotated with the configured `arm_length`.

#### Returns

Multi-line string with top-view and front-view diagrams.

---

### 7.6 `wrench_from_thrusts`

```python
def wrench_from_thrusts(self, thrusts: np.ndarray) -> np.ndarray
```

Forward model: compute the wrench that a given set of thruster commands produces.

**Formula:** `W = B × T`

This is the reverse direction from `allocate_wrench()`. Use it to:
- Verify an `AllocationResult`: `wrench_from_thrusts(result.thrusts)` should equal `result.achieved_wrench`.
- Analyse what a manually specified thruster set produces.
- Debug: compute what the ROV actually does vs what was commanded.

#### Parameters

| Parameter | Type | Description |
|---|---|---|
| `thrusts` | `np.ndarray` | Shape-(6,) thruster commands. Values outside [-1, 1] are allowed (useful for analysis). |

#### Returns

Shape-(6,) wrench vector `[Fx, Fy, Fz, τx, τy, τz]`.

---

### 7.7 `max_wrench_in_dof`

```python
def max_wrench_in_dof(self, dof_index: int) -> float
```

Compute the maximum achievable wrench magnitude in one DOF when all thrusters are used optimally.

**Method:** Allocate a unit command in the requested DOF, read back the achieved wrench in that DOF.

This is the "effective authority" — how much force/torque the ROV can generate in each direction. Useful for:
- Comparing ROV configurations (does adding a thruster increase yaw authority?)
- Normalising commands by physical capability
- Diagnosing if a DOF is uncontrollable (returns 0.0)

#### Parameters

| Parameter | Type | Description |
|---|---|---|
| `dof_index` | `int` | 0=surge, 1=sway, 2=heave, 3=roll, 4=pitch, 5=yaw |

#### Returns

`float` — Maximum achievable wrench in that DOF (per-unit, normalised to max thruster = 1.0). Returns 0.0 for uncontrollable DOFs.

---

### 7.8 Properties

#### `allocation_matrix`

```python
@property
def allocation_matrix(self) -> np.ndarray
```

Returns a **copy** of the 6×6 allocation matrix B.

```
Shape: (6, 6)
B[i, j] = force/torque contribution of thruster j to DOF i
           per unit (normalised) thruster command

Rows: [Surge, Sway, Heave, Roll, Pitch, Yaw]
Cols: [T0, T1, T2, T3, T4, T5]
```

Modifying the returned array has no effect on the allocator's internal state.

#### `pseudoinverse`

```python
@property
def pseudoinverse(self) -> np.ndarray
```

Returns a **copy** of the 6×6 Moore-Penrose pseudoinverse B⁺.

```
Shape: (6, 6)
B_pinv[j, i] = how much thruster j is commanded per unit of DOF i input
```

Row j of B⁺ shows how the allocation for thruster j changes as each DOF command varies. The magnitude of each element reflects how much that thruster contributes to satisfying each DOF.

#### `matrix_rank`

```python
@property
def matrix_rank(self) -> int
```

Rank of B. Equals the number of independently controllable DOFs.

With the standard 6-thruster layout (vertical thrusters at x=0): rank = **5**.
If both vertical thrusters were repositioned to have x-offsets: rank = **6** (all DOFs controllable).

Maximum possible: 6.

#### `controllable_dofs`

```python
@property
def controllable_dofs(self) -> list[str]
```

List of DOF label strings corresponding to rows of B that have at least one non-zero entry.

Standard output: `['Surge(Fx)', 'Sway(Fy)', 'Heave(Fz)', 'Roll(τx)', 'Yaw(τz)']`
(Pitch is absent because its row in B is all zeros.)

---

### 7.9 `__repr__`

```python
def __repr__(self) -> str
```

**Example:**
```
ThrusterAllocator(arm_length=0.15m, rank=5/6, controllable=[Surge(Fx), Sway(Fy), Heave(Fz), Roll(τx), Yaw(τz)])
```

---

## 8. Internal Methods

### 8.1 `_build_allocation_matrix`

```python
def _build_allocation_matrix(self) -> np.ndarray
```

Constructs B from the thruster positions and thrust directions using the cross product formula for torques.

#### Thruster positions

```python
Lh = arm_length / sqrt(2)   # per-axis position offset for horizontal thrusters
Lv = arm_length              # Y-offset for vertical thrusters

pos = [
    (+Lh, -Lh,  0),    # T0: front-right
    (+Lh, +Lh,  0),    # T1: front-left
    (-Lh, -Lh,  0),    # T2: rear-right
    (-Lh, +Lh,  0),    # T3: rear-left
    (  0, -Lv,  0),    # T4: vert-right
    (  0, +Lv,  0),    # T5: vert-left
]
```

#### Thrust directions

```python
s = sqrt(2) / 2   # = 0.7071 = sin(45°) = cos(45°)

dirs = [
    (+s, +s, 0),   # T0: forward-port    (45° from +X, toward +Y)
    (+s, -s, 0),   # T1: forward-stbd    (45° from +X, toward -Y)
    (+s, -s, 0),   # T2: forward-stbd    (same as T1)
    (+s, +s, 0),   # T3: forward-port    (same as T0)
    ( 0,  0, 1),   # T4: straight up
    ( 0,  0, 1),   # T5: straight up
]
```

#### Cross product computation

For each thruster j:
```python
tau = np.cross(pos[j], dirs[j])    # = [τx, τy, τz]
B[0, j] = dirs[j][0]               # Fx = thrust_x
B[1, j] = dirs[j][1]               # Fy = thrust_y
B[2, j] = dirs[j][2]               # Fz = thrust_z
B[3, j] = tau[0]                   # τx = roll
B[4, j] = tau[1]                   # τy = pitch
B[5, j] = tau[2]                   # τz = yaw
```

This loop makes the code general: changing the `pos` or `dirs` arrays automatically updates the matrix for any thruster configuration.

---

### 8.2 `_normalise_thrusts`

```python
def _normalise_thrusts(
    self, raw_thrusts: np.ndarray
) -> tuple[np.ndarray, bool, float]
```

Proportionally scale thruster commands to [-1.0, 1.0] if any exceed the limit.

#### Algorithm

```python
max_val = max(|raw_thrusts|)   # = max(abs(raw_thrusts))

if max_val > 1.0:
    return raw_thrusts / max_val, True,  1.0 / max_val
else:
    return raw_thrusts.copy(),   False,  1.0
```

#### Why proportional scaling is correct

Consider commands for combined surge=0.7 + yaw=0.7. The pseudoinverse might give:
```
T_raw = [1.2, 0.0, 1.2, 0.0, 0.0, 0.0]   (saturated: T0 and T2 at 1.2)
```

**After proportional scaling:**
```
T = [1.0, 0.0, 1.0, 0.0, 0.0, 0.0]   (scale = 1/1.2 = 0.833)
Achieved wrench = original × 0.833    (direction preserved)
```

**After clipping (WRONG):**
```
T = [1.0, 0.0, 1.0, 0.0, 0.0, 0.0]   (same result here by coincidence)
```

The difference appears when asymmetric saturation occurs:
```
T_raw = [1.5, -0.3, 0.9, 0.2, 0.0, 0.0]

Proportional: T = [1.0, -0.2, 0.6, 0.133, ...]   ratios preserved ✓
Clipping:     T = [1.0, -0.3, 0.9, 0.2, ...]      ratio T0:T1 changed ✗
```

Clipping changes the relative thruster commands, distorting the resulting wrench direction.

#### Returns

`(thrusts, was_saturated, scale_factor)` — a tuple, not an `AllocationResult`.

---

### 8.3 `_compute_controllable_dofs`

```python
def _compute_controllable_dofs(self) -> list[str]
```

Checks each row of B. If any element in a row has magnitude > 1e-10, that DOF is considered controllable.

Called once in `__init__`. The result is cached in `_controllable_dofs`.

---

## 9. Example Functions

### `example_print_matrix(allocator)`

Prints B in a formatted table with DOF labels on rows and thruster labels on columns. Also prints:
- Matrix rank
- Controllable DOFs list
- Bar chart of maximum authority per DOF (from `max_wrench_in_dof()`)

Useful to verify the matrix is correct after modifying thruster geometry.

### `example_common_maneuvers(allocator)`

Runs `allocate()` for 9 standard maneuvers and prints the `visualize()` output for each:
1. Full forward surge
2. Full port sway
3. Full ascent
4. Full left yaw
5. Full port-up roll
6. Pitch up (expected: zero output)
7. Combined surge + yaw
8. Combined sway + heave
9. All axes simultaneously (saturated)

Shows the saturation behaviour on case 9.

### `example_saturation_demo(allocator)`

Specifically demonstrates and verifies the proportional scaling:
1. Runs `MotionCommand(surge=0.9, yaw=0.9)` which causes saturation.
2. Prints the scale factor and before/after wrench.
3. Computes cosine similarity between requested and achieved wrench to verify direction is preserved (should be 1.0).

### `example_allocator_report(allocator)`

Runs all three above examples in sequence, preceded by `visualize_layout()`. Complete diagnostic output.

---

## 10. Allocation Matrix: Numerical Values

With default `arm_length = 0.15 m`, s = √2/2 ≈ 0.7071:

```
B =
         T0      T1      T2      T3      T4      T5
Surge  [+0.707  +0.707  +0.707  +0.707  +0.000  +0.000]
Sway   [+0.707  -0.707  -0.707  +0.707  +0.000  +0.000]
Heave  [+0.000  +0.000  +0.000  +0.000  +1.000  +1.000]
Roll   [+0.000  +0.000  +0.000  +0.000  -0.150  +0.150]
Pitch  [+0.000  +0.000  +0.000  +0.000  +0.000  +0.000]  ← zero row
Yaw    [+0.150  -0.150  +0.150  -0.150  +0.000  +0.000]
```

**Key observations:**
1. Surge and sway rows are identical in magnitude but differ in sign pattern — this is the orthogonality of surge/sway in the X-config.
2. The yaw entries are exactly ±0.15 (= arm_length) — the simplification from the 45° geometry.
3. Heave is decoupled from horizontal thrusters (column zeros in rows 2).
4. Roll uses only the vertical thrusters.
5. Pitch row is all zeros.

**Effective authority per DOF** (with all thrusters at maximum):

| DOF | Authority | How computed |
|---|---|---|
| Surge | 4 × 0.707 / max_T | Divide by normalisation factor after pseudoinverse |
| Sway | 4 × 0.707 / max_T | Same |
| Heave | 2 × 1.0 / max_T | Both vertical at max |
| Roll | 2 × 0.15 / max_T | Differential vertical |
| Pitch | 0 | Uncontrollable |
| Yaw | 4 × 0.15 / max_T | All horizontal differential |

The `max_wrench_in_dof()` method gives the exact achievable value after pseudoinverse and normalisation.

---

## 11. Maneuver Analysis

### Pure surge (forward)

Command: `MotionCommand(surge=1.0)`

```
T_raw = B⁺ × [1, 0, 0, 0, 0, 0]
```

Result: T0=T1=T2=T3 equal positive values. T4=T5=0.
- All horizontal thrusters contribute equally to surge.
- No vertical thrust needed.
- No yaw or sway torque (symmetry cancels them).

### Pure yaw (turn left)

Command: `MotionCommand(yaw=1.0)`

```
T_raw = B⁺ × [0, 0, 0, 0, 0, 1]
```

Result: T0=T2=+val, T1=T3=-val, T4=T5=0.
- Front-right and rear-right thrusters push in one rotational direction.
- Front-left and rear-left push in the opposite direction.
- Differential creates the yaw torque. No net surge or sway.

### Combined surge + yaw

Command: `MotionCommand(surge=0.7, yaw=0.7)`

The pseudoinverse finds the optimal mix:
- T0 and T2 (which contribute positively to both surge and yaw) receive higher commands.
- T1 and T3 (which contribute to surge but negative yaw) receive lower/negative commands.
- If the sum of surge and yaw demands exceeds unit thrust: saturation scaling reduces both proportionally.

### Why the X-configuration is efficient

In a cross (+ shaped) configuration, each thruster handles only one axis (surge OR sway, not both). The X-configuration has each thruster handle both simultaneously at √2/2 efficiency per axis, but gains:
1. **Redundancy**: 2 thrusters can be used for sway instead of dedicated sway thrusters.
2. **No perpendicular force waste**: In the X-config, generating sway doesn't require overcoming the perpendicular components of other thrusters.
3. **Mechanical simplicity**: All 4 horizontal thrusters are identical and identically mounted.

---

## 12. Tuning and Extension Guide

### Changing arm_length

```python
# Shorter arms (more compact, less torque authority)
allocator = ThrusterAllocator(arm_length=0.10)

# Longer arms (more torque, wider ROV)
allocator = ThrusterAllocator(arm_length=0.20)
```

Increasing `arm_length` improves yaw and roll authority (torque = force × arm). Does not affect surge, sway, or heave authority.

### Adding pitch control

Modify `_build_allocation_matrix()` to offset vertical thrusters in X:

```python
# Replace vertical thruster positions:
Lp = 0.10   # fore-aft offset
pos[4] = [+Lp, -Lv, 0]   # T4: forward-right
pos[5] = [-Lp, +Lv, 0]   # T5: rear-left

# This creates pitch torque entries:
# T4: τ_y = pz*Fx - px*Fz = 0 - (+Lp)(1) = -Lp
# T5: τ_y = 0 - (-Lp)(1) = +Lp
```

This changes B[4, 4] = -Lp and B[4, 5] = +Lp, enabling pitch control at the cost of coupling roll with pitch.

### Different thruster count

The architecture generalises to any N thrusters with M DOFs:
- B has shape (M, N)
- B⁺ has shape (N, M)
- For N > M: over-actuated (redundant thrusters) — pseudoinverse still gives minimum-norm solution
- For N < M: under-actuated (fewer thrusters than DOFs) — pseudoinverse gives least-squares best effort

### Adding DOF weighting

To prioritise some DOFs over others in the pseudoinverse solution, use the weighted pseudoinverse:

```python
# W_dof = diagonal weighting matrix (higher = more important)
W_dof = np.diag([2.0, 2.0, 1.5, 1.0, 0.0, 1.0])   # prioritise surge/sway
W_thr = np.eye(6)                                     # equal thruster weighting

B_weighted = W_dof @ self._B
self._B_pinv = np.linalg.pinv(B_weighted)
```

This makes the pseudoinverse try harder to achieve the high-weighted DOFs when saturation forces a trade-off.

### Integration with ThrusterController

```python
from thruster_controller import ThrusterController
from thruster_allocator import ThrusterAllocator, MotionCommand

allocator  = ThrusterAllocator(arm_length=0.15)
controller = ThrusterController(port='/dev/ttyUSB0', num_thrusters=6)

with controller:
    controller.arm()

    # Control loop
    command = MotionCommand(surge=0.5, yaw=0.3)
    result  = allocator.allocate(command)

    # result.thrusts is shape-(6,) in [-1, 1], exactly what ThrusterController expects
    controller.set_all_thrust(result.thrusts.tolist())
```

### Integration with PIDController

```python
from pid_controller import PIDController
from thruster_allocator import ThrusterAllocator, MotionCommand

depth_pid   = PIDController(kp=0.8, ki=0.15, kd=0.4, output_min=-1.0, output_max=1.0)
heading_pid = PIDController(kp=1.5, ki=0.05, kd=0.8, output_min=-1.0, output_max=1.0,
                             angular_error=True)
allocator   = ThrusterAllocator(arm_length=0.15)

# In the control loop:
heave_cmd = depth_pid.compute(setpoint=target_depth,   measurement=current_depth,   dt=dt)
yaw_cmd   = heading_pid.compute(setpoint=target_heading, measurement=current_heading, dt=dt)

result = allocator.allocate(MotionCommand(heave=heave_cmd, yaw=yaw_cmd))
controller.set_all_thrust(result.thrusts.tolist())
```
