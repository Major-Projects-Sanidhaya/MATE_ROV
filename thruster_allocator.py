"""
thruster_allocator.py — 6-DOF thruster allocation for underwater ROV.

COORDINATE SYSTEM (right-hand rule):
    +X = forward  (bow, surge positive)
    +Y = port/left (sway positive = move left)
    +Z = up       (heave positive = rise)
    Roll  = rotation about X (positive = port side rises)
    Pitch = rotation about Y (positive = bow rises)
    Yaw   = rotation about Z (positive = turn left / CCW from above)

THRUSTER LAYOUT — top view (+X up on page, +Y left on page):

                    +X  BOW / FORWARD
                     ^
                     |
         T1 ↗        |        ↖ T0
      (front-left)   |   (front-right)
                     |
    +Y (port) <------+------> -Y (starboard)
                     |
         T3 ↘        |        ↙ T2
      (rear-left)    |    (rear-right)
                     |
                     v  -X  STERN

    Arrows (↗↖↘↙) show direction of POSITIVE THRUST FORCE on the ROV.
    T0 (front-right)  at (+Lh, -Lh): positive thrust → (+X, +Y) = forward-port
    T1 (front-left)   at (+Lh, +Lh): positive thrust → (+X, -Y) = forward-starboard
    T2 (rear-right)   at (-Lh, -Lh): positive thrust → (+X, -Y) = forward-starboard
    T3 (rear-left)    at (-Lh, +Lh): positive thrust → (+X, +Y) = forward-port

THRUSTER LAYOUT — front view (looking aft, +Y left on page, +Z up):

                    +Z  UP
                     ^
              T5 ↑   |   ↑ T4
          (left vert) |  (right vert)
                     |
    +Y (port) <------+------> -Y (starboard)

    T4 (vert-right) at (0, -Lv): positive thrust → +Z (up)
    T5 (vert-left)  at (0, +Lv): positive thrust → +Z (up)

ALLOCATION MATRIX derivation
------------------------------
For each thruster j, its contribution to the wrench vector W is:

    W_j = [F_x, F_y, F_z, τ_x, τ_y, τ_z]ᵀ

where F = force contribution (thrust direction unit vector × command)
      τ = torque = position × force  (cross product)

The full allocation matrix B (shape 6×6) stacks these column-wise:
    B = [W_0 | W_1 | W_2 | W_3 | W_4 | W_5]

To allocate a desired wrench W_desired, solve:
    T = B⁺ W_desired   (Moore-Penrose pseudoinverse, minimum-norm solution)

NOTE: Pitch (τ_y) is UNCONTROLLABLE with this configuration.
Both vertical thrusters are at x=0, generating zero pitch torque. The
pseudoinverse will correctly allocate zero thrust for pitch commands.
If pitch control is needed, offset the vertical thrusters along X.
"""

import numpy as np
from dataclasses import dataclass
from typing import Optional
from loguru import logger


# ── Constants ─────────────────────────────────────────────────────────────────

NUM_THRUSTERS = 6
NUM_DOF       = 6

THRUSTER_LABELS = [
    "T0 front-right (horiz)",
    "T1 front-left  (horiz)",
    "T2 rear-right  (horiz)",
    "T3 rear-left   (horiz)",
    "T4 vert-right",
    "T5 vert-left",
]

DOF_LABELS = ["Surge(Fx)", "Sway(Fy)", "Heave(Fz)", "Roll(τx)", "Pitch(τy)", "Yaw(τz)"]


# ── Data structures ────────────────────────────────────────────────────────────

@dataclass
class MotionCommand:
    """
    Normalised 6-DOF motion command. All components in [-1.0, 1.0].

    The physical meaning of each component:
        surge  +1.0 = full forward,       -1.0 = full reverse
        sway   +1.0 = full port (left),   -1.0 = full starboard (right)
        heave  +1.0 = full ascent (up),   -1.0 = full descent (down)
        roll   +1.0 = port side rises,    -1.0 = starboard side rises
        pitch  +1.0 = bow rises,          -1.0 = bow drops
                      (NOTE: zero with 2 vertical thrusters at x=0)
        yaw    +1.0 = turn left (CCW),    -1.0 = turn right (CW)
    """
    surge: float = 0.0
    sway:  float = 0.0
    heave: float = 0.0
    roll:  float = 0.0
    pitch: float = 0.0
    yaw:   float = 0.0

    def __post_init__(self) -> None:
        for name, value in self._fields():
            if not (-1.0 <= value <= 1.0):
                raise ValueError(
                    f"MotionCommand.{name} = {value:.4f} is outside [-1.0, 1.0]"
                )

    def _fields(self) -> list[tuple[str, float]]:
        return [
            ("surge", self.surge), ("sway",  self.sway),
            ("heave", self.heave), ("roll",  self.roll),
            ("pitch", self.pitch), ("yaw",   self.yaw),
        ]

    def as_array(self) -> np.ndarray:
        """Return as a shape-(6,) numpy array: [surge, sway, heave, roll, pitch, yaw]."""
        return np.array([self.surge, self.sway, self.heave,
                         self.roll,  self.pitch, self.yaw])

    def is_zero(self) -> bool:
        """True if all components are exactly zero."""
        return self.as_array() @ self.as_array() == 0.0

    def __repr__(self) -> str:
        f = self._fields()
        active = [(n, v) for n, v in f if v != 0.0]
        if not active:
            return "MotionCommand(zero)"
        parts = ", ".join(f"{n}={v:+.3f}" for n, v in active)
        return f"MotionCommand({parts})"


@dataclass
class AllocationResult:
    """
    Output of one allocation computation.

    thrusts:          Shape-(6,) array of normalised thruster commands, each in
                      [-1.0, 1.0]. Index 0-5 maps to T0-T5 (see module diagram).

    was_saturated:    True if any computed thrust magnitude exceeded 1.0 before
                      normalisation. When True, all commands are scaled down
                      proportionally so the highest-demand thruster is exactly ±1.0.

    saturation_scale: The scale factor applied to de-saturate. When not saturated,
                      this is 1.0. When saturated, scale = 1 / max(|raw_thrusts|).
                      The effective wrench magnitude = requested_magnitude × scale.

    achieved_wrench:  The wrench actually delivered: B @ thrusts. If saturation
                      occurred, this will be smaller than requested_wrench by the
                      saturation_scale factor. Direction is preserved.

    requested_wrench: The wrench that was requested before allocation.
    """
    thrusts:          np.ndarray   # shape (6,)
    was_saturated:    bool
    saturation_scale: float
    achieved_wrench:  np.ndarray   # shape (6,)
    requested_wrench: np.ndarray   # shape (6,)

    @property
    def max_thrust(self) -> float:
        """Largest absolute thruster command value."""
        return float(np.max(np.abs(self.thrusts)))

    def __repr__(self) -> str:
        sat = f"SATURATED (scale={self.saturation_scale:.3f})" if self.was_saturated else "OK"
        vals = "  ".join(f"T{i}:{v:+.3f}" for i, v in enumerate(self.thrusts))
        return f"AllocationResult({sat})\n  [{vals}]"


# ── Allocator ──────────────────────────────────────────────────────────────────

class ThrusterAllocator:
    """
    Converts 6-DOF wrench commands into individual thruster commands using the
    Moore-Penrose pseudoinverse of the thruster allocation matrix.

    The allocation matrix B encodes the physical relationship between thruster
    forces and the resulting forces and torques on the ROV body. The pseudoinverse
    B⁺ gives the minimum-norm (smallest total thruster effort) solution for any
    desired wrench.

    Configuration: 6-thruster X-layout (4 horizontal + 2 vertical).

    Usage:
        allocator = ThrusterAllocator(arm_length=0.15)
        cmd = MotionCommand(surge=0.8, yaw=0.3)
        result = allocator.allocate(cmd)
        # result.thrusts is shape-(6,) array for T0-T5
        print(allocator.visualize(result))
    """

    def __init__(self, arm_length: float = 0.15) -> None:
        """
        Build the allocation matrix and precompute its pseudoinverse.

        Args:
            arm_length: Distance from the centre of mass to each thruster, in
                        metres. All thrusters are assumed equidistant from the
                        CoM. Default 0.15 m (15 cm, as per ROV spec).
                        Horizontal thrusters are placed at (±L/√2, ±L/√2, 0)
                        so that the total distance from CoM = L.
                        Vertical thrusters are placed at (0, ±L, 0).
        """
        if arm_length <= 0:
            raise ValueError(f"arm_length must be positive, got {arm_length}")

        self.arm_length = arm_length

        # Build the 6×6 allocation matrix from geometry
        self._B     = self._build_allocation_matrix()

        # Moore-Penrose pseudoinverse — computed once, reused on every allocate() call
        self._B_pinv = np.linalg.pinv(self._B)

        # Cache controllability information
        self._rank             = int(np.linalg.matrix_rank(self._B))
        self._controllable_dofs = self._compute_controllable_dofs()

        logger.info(
            "ThrusterAllocator ready: arm={arm}m, rank={rank}/6, "
            "controllable DOFs: {dofs}",
            arm=arm_length,
            rank=self._rank,
            dofs=", ".join(self._controllable_dofs),
        )

    # ── Allocation ────────────────────────────────────────────────────────────

    def allocate(self, command: MotionCommand) -> AllocationResult:
        """
        Convert a 6-DOF MotionCommand to individual thruster outputs.

        Args:
            command: Normalised MotionCommand with all components in [-1.0, 1.0].

        Returns:
            AllocationResult containing normalised thruster commands and metadata.
        """
        wrench = command.as_array()
        return self.allocate_wrench(wrench)

    def allocate_wrench(self, wrench: np.ndarray) -> AllocationResult:
        """
        Convert a 6-element wrench vector to individual thruster outputs.

        This is the core computation:
            1. Multiply by pseudoinverse:  T_raw = B⁺ × W
            2. Normalise if saturated:     T = T_raw / max(|T_raw|)   if max > 1

        The pseudoinverse gives the MINIMUM-NORM solution: among all thruster
        combinations that produce the desired wrench, it finds the one with the
        smallest sum of squared thruster commands. This minimises power consumption
        and heat generation.

        For uncontrollable DOFs (pitch in this configuration), the pseudoinverse
        allocates zero thrust — the closest achievable approximation to the command.

        Args:
            wrench: Shape-(6,) array [surge, sway, heave, roll, pitch, yaw],
                    each component in [-1.0, 1.0].

        Returns:
            AllocationResult. See class docstring for field descriptions.

        Raises:
            ValueError: If wrench is not shape (6,).
        """
        wrench = np.asarray(wrench, dtype=float)
        if wrench.shape != (NUM_DOF,):
            raise ValueError(f"wrench must be shape ({NUM_DOF},), got {wrench.shape}")

        # Early exit for zero command — avoids floating-point noise in output
        if np.allclose(wrench, 0.0):
            return AllocationResult(
                thrusts          = np.zeros(NUM_THRUSTERS),
                was_saturated    = False,
                saturation_scale = 1.0,
                achieved_wrench  = np.zeros(NUM_DOF),
                requested_wrench = wrench.copy(),
            )

        # ── Core computation: pseudoinverse multiply ───────────────────────────
        # T_raw = B⁺ × W
        # Shape: (6×6) @ (6,) → (6,)
        # This is a matrix-vector multiply: the pseudoinverse maps from wrench
        # space (forces/torques) back to thruster command space.
        raw_thrusts = self._B_pinv @ wrench

        # ── Saturation handling ────────────────────────────────────────────────
        thrusts, was_saturated, scale = self._normalise_thrusts(raw_thrusts)

        # ── Achieved wrench ────────────────────────────────────────────────────
        # What wrench does the final (possibly scaled) thruster set actually produce?
        # If saturated: achieved_wrench = wrench × scale (direction preserved).
        # If not: achieved_wrench ≈ wrench (small floating-point error only).
        achieved_wrench = self._B @ thrusts

        if was_saturated:
            logger.debug(
                "Saturation: scale={s:.3f}, max_thrust={m:.3f}",
                s=scale, m=float(np.max(np.abs(raw_thrusts))),
            )

        logger.debug(
            "Allocated: {thrusts}",
            thrusts="  ".join(f"T{i}:{v:+.3f}" for i, v in enumerate(thrusts)),
        )

        return AllocationResult(
            thrusts          = thrusts,
            was_saturated    = was_saturated,
            saturation_scale = scale,
            achieved_wrench  = achieved_wrench,
            requested_wrench = wrench.copy(),
        )

    # ── Visualisation ─────────────────────────────────────────────────────────

    def visualize(self, result: AllocationResult, bar_width: int = 20) -> str:
        """
        Render an ASCII visualisation of an AllocationResult.

        Shows a bar chart for each thruster and a summary of the achieved wrench.
        Positive thrust = ████ to the right of centre.
        Negative thrust = ████ to the left  of centre.

        Example output:
            T0 front-right (horiz): [          ████████░░] +0.80
            T1 front-left  (horiz): [          ████████░░] +0.80
            T2 rear-right  (horiz): [          ████████░░] +0.80
            T3 rear-left   (horiz): [          ████████░░] +0.80
            T4 vert-right        : [          ░░░░░░░░░░] +0.00
            T5 vert-left         : [          ░░░░░░░░░░] +0.00
            Saturation: NO   Scale: 1.000
            Achieved: Surge=+0.566 Sway=+0.000 Heave=+0.000 Roll=+0.000 ...

        Args:
            result:    AllocationResult from allocate() or allocate_wrench().
            bar_width: Total width of each bar in characters. Default 20.

        Returns:
            Multi-line string ready for print() or logger.info().
        """
        lines = []
        half  = bar_width // 2

        for i, (label, thrust) in enumerate(zip(THRUSTER_LABELS, result.thrusts)):
            filled = int(abs(thrust) * half)
            if thrust >= 0:
                bar = " " * half + "█" * filled + "░" * (half - filled)
            else:
                bar = " " * (half - filled) + "█" * filled + "░" * half

            lines.append(f"  {label:<26}: [{bar}] {thrust:+.3f}")

        sat_str   = f"YES (scale={result.saturation_scale:.3f})" if result.was_saturated else "NO"
        lines.append(f"  Saturation: {sat_str}")

        ach = result.achieved_wrench
        ach_str = "  ".join(
            f"{lbl}={v:+.3f}" for lbl, v in zip(DOF_LABELS, ach) if abs(v) > 1e-6
        )
        lines.append(f"  Achieved: {ach_str or '(zero)'}")

        return "\n".join(lines)

    def visualize_layout(self) -> str:
        """
        Render a top-down ASCII diagram of the thruster layout with current
        arm_length annotation.

        Returns:
            Multi-line string showing thruster positions and thrust directions.
        """
        L = self.arm_length
        return (
            f"\n  Thruster layout (arm_length = {L:.3f} m)\n"
            f"\n"
            f"              +X  BOW\n"
            f"               ^\n"
            f"               |\n"
            f"     T1 ↗      |      ↖ T0\n"
            f"(front-left)   |  (front-right)\n"
            f"               |\n"
            f"  +Y (port) <--+---> -Y (stbd)\n"
            f"               |\n"
            f"     T3 ↘      |      ↙ T2\n"
            f" (rear-left)   |  (rear-right)\n"
            f"               |\n"
            f"               v  -X  STERN\n"
            f"\n"
            f"  Vertical (front view):\n"
            f"       T5↑  T4↑\n"
            f"  +Y <--+----+---> -Y\n"
            f"  (left)     (right)\n"
        )

    # ── Matrix algebra helpers ────────────────────────────────────────────────

    def wrench_from_thrusts(self, thrusts: np.ndarray) -> np.ndarray:
        """
        Compute the wrench produced by a given set of thruster commands.

        This is the forward model:  W = B × T
        Useful for verifying that an AllocationResult produces the intended wrench.

        Args:
            thrusts: Shape-(6,) array of thruster commands, each in [-1.0, 1.0].

        Returns:
            Shape-(6,) wrench vector [Fx, Fy, Fz, τx, τy, τz].
        """
        return self._B @ np.asarray(thrusts, dtype=float)

    def max_wrench_in_dof(self, dof_index: int) -> float:
        """
        Compute the maximum wrench achievable in one DOF when all thrusters are
        used optimally (pseudoinverse solution, normalised to max thruster = 1.0).

        This is the "effective authority" in each degree of freedom.
        Uncontrollable DOFs (e.g. pitch in this config) return 0.0.

        Args:
            dof_index: Index 0–5 (surge=0, sway=1, heave=2, roll=3, pitch=4, yaw=5).

        Returns:
            Maximum wrench magnitude in that DOF, in per-unit (normalised) scale.
        """
        unit_command = np.zeros(NUM_DOF)
        unit_command[dof_index] = 1.0
        result = self.allocate_wrench(unit_command)
        return float(np.abs(result.achieved_wrench[dof_index]))

    # ── Properties ────────────────────────────────────────────────────────────

    @property
    def allocation_matrix(self) -> np.ndarray:
        """
        The 6×6 allocation matrix B (read-only copy).

        Rows: [Surge, Sway, Heave, Roll, Pitch, Yaw]
        Cols: [T0, T1, T2, T3, T4, T5]
        B[i, j] = contribution of thruster j to DOF i per unit command.
        """
        return self._B.copy()

    @property
    def pseudoinverse(self) -> np.ndarray:
        """
        The 6×6 Moore-Penrose pseudoinverse B⁺ (read-only copy).
        B_pinv[j, i] = how much thruster j is commanded per unit of DOF i.
        """
        return self._B_pinv.copy()

    @property
    def matrix_rank(self) -> int:
        """
        Rank of the allocation matrix. Equal to the number of independently
        controllable degrees of freedom. Maximum possible = 6.
        With 2 vertical thrusters at x=0, pitch is uncontrollable → rank = 5.
        """
        return self._rank

    @property
    def controllable_dofs(self) -> list[str]:
        """List of DOF names that are controllable with this thruster configuration."""
        return list(self._controllable_dofs)

    # ── Internal helpers ───────────────────────────────────────────────────────

    def _build_allocation_matrix(self) -> np.ndarray:
        """
        Construct the 6×6 thruster allocation matrix from thruster geometry.

        For each thruster j, compute the 6-element wrench contribution:
            [Fx, Fy, Fz, τx, τy, τz]ᵀ

        where F = thrust_direction (unit vector)
        and   τ = position × thrust_direction  (cross product)

        These 6-vectors become the columns of B. The resulting matrix B has:
            shape: (6 DOFs × 6 thrusters)

        Horizontal thruster positions use Lh = arm_length / √2 on each axis so
        that the Euclidean distance from CoM to thruster = arm_length:
            ||( Lh,  Lh, 0)|| = ||( Lh, -Lh, 0)|| = Lh × √2 = arm_length ✓

        The resulting yaw torque arm simplifies to exactly arm_length:
            τ_z for T0 = (+Lh)(s) - (-Lh)(s) = 2Lh × s = 2(L/√2)(√2/2) = L ✓

        Returns:
            ndarray of shape (6, 6).
        """
        L  = self.arm_length
        Lh = L / np.sqrt(2)   # per-axis position offset for horizontal thrusters
        Lv = L                 # Y-axis position offset for vertical thrusters
        s  = np.sqrt(2) / 2   # sin(45°) = cos(45°) ≈ 0.7071

        # ── Thruster positions (CoM = origin) ──────────────────────────────
        #                x      y     z
        pos = np.array([
            [ Lh,  -Lh,   0],   # T0: front-right
            [ Lh,   Lh,   0],   # T1: front-left
            [-Lh,  -Lh,   0],   # T2: rear-right
            [-Lh,   Lh,   0],   # T3: rear-left
            [  0,   -Lv,  0],   # T4: vert-right
            [  0,    Lv,  0],   # T5: vert-left
        ])  # shape (6, 3)

        # ── Thruster thrust directions (unit vectors, force on ROV body) ────
        # Horizontal thrusters at 45°: the X-configuration means each thruster
        # thrusts at 45° to the fore-aft axis. The diagonal arrangement ensures
        # surge and sway are both achievable with full authority.
        #
        # T0 (front-right) thrusts toward (+X, +Y) = forward-port:
        #   When T0 spins "forward", the ROV is pushed forward-LEFT because
        #   the thruster body points toward starboard-aft (reaction force = port-fwd).
        #
        # T1 (front-left)  thrusts toward (+X, -Y) = forward-starboard.
        # T2 (rear-right)  thrusts toward (+X, -Y) = forward-starboard.
        # T3 (rear-left)   thrusts toward (+X, +Y) = forward-port.
        #
        # This arrangement means:
        #   All = +1 → net surge (forward), no sway (X-components add, Y cancel)
        #   T0=T3=+1, T1=T2=-1 → net sway (port), no surge
        #   T0=T2=+1, T1=T3=-1 → net yaw (CCW/left), no surge/sway
        #
        #            x    y    z
        dirs = np.array([
            [ s,   s,   0],   # T0: forward-port    (+X +Y)
            [ s,  -s,   0],   # T1: forward-stbd    (+X -Y)
            [ s,  -s,   0],   # T2: forward-stbd    (+X -Y)
            [ s,   s,   0],   # T3: forward-port    (+X +Y)
            [ 0,   0,   1],   # T4: up              (+Z)
            [ 0,   0,   1],   # T5: up              (+Z)
        ])  # shape (6, 3)

        # ── Build B column by column ────────────────────────────────────────
        # B[:, j] = [F_x, F_y, F_z, τ_x, τ_y, τ_z] for thruster j
        B = np.zeros((NUM_DOF, NUM_THRUSTERS))

        for j in range(NUM_THRUSTERS):
            p = pos[j]      # position vector (3,)
            d = dirs[j]     # thrust direction (3,)

            # Force contribution = thrust direction
            B[0, j] = d[0]   # Fx (surge)
            B[1, j] = d[1]   # Fy (sway)
            B[2, j] = d[2]   # Fz (heave)

            # Torque contribution = r × F  (cross product)
            # [τx, τy, τz] = [py*Fz - pz*Fy,  pz*Fx - px*Fz,  px*Fy - py*Fx]
            tau = np.cross(p, d)
            B[3, j] = tau[0]  # τx (roll)
            B[4, j] = tau[1]  # τy (pitch)
            B[5, j] = tau[2]  # τz (yaw)

        logger.debug("Allocation matrix B:\n{B}", B=np.array2string(B, precision=4, suppress_small=True))
        return B

    def _normalise_thrusts(
        self, raw_thrusts: np.ndarray
    ) -> tuple[np.ndarray, bool, float]:
        """
        Proportionally scale thruster commands to [-1.0, 1.0].

        If any command exceeds ±1.0, all commands are divided by the maximum
        absolute value. This preserves the DIRECTION of the wrench (relative
        thruster ratios are unchanged) while scaling down the MAGNITUDE.

        Proportional scaling is preferred over clipping individual thrusters
        because clipping changes the wrench direction — the ROV would deviate
        from the commanded heading. Proportional scaling gives the maximum
        achievable fraction of the commanded wrench.

        Example:
            raw = [1.5, -1.2, 0.8, ...]
            max_val = 1.5
            scaled = [1.0, -0.8, 0.533, ...]   ← ratios preserved, max = 1.0

        Args:
            raw_thrusts: Shape-(6,) array of unconstrained thruster commands.

        Returns:
            (thrusts, was_saturated, scale_factor)
            scale_factor = 1 / max_val if saturated, else 1.0
        """
        max_val = float(np.max(np.abs(raw_thrusts)))

        if max_val > 1.0:
            scale = 1.0 / max_val
            return raw_thrusts * scale, True, scale
        else:
            return raw_thrusts.copy(), False, 1.0

    def _compute_controllable_dofs(self) -> list[str]:
        """
        Determine which DOFs have non-zero entries in the allocation matrix.

        A DOF is considered controllable if at least one thruster contributes
        a non-zero force or torque in that DOF. Uncontrollable DOFs will always
        receive zero allocation from the pseudoinverse.

        Returns:
            List of controllable DOF label strings.
        """
        controllable = []
        for i, label in enumerate(DOF_LABELS):
            if np.any(np.abs(self._B[i, :]) > 1e-10):
                controllable.append(label)
        return controllable

    def __repr__(self) -> str:
        return (
            f"ThrusterAllocator(arm_length={self.arm_length}m, "
            f"rank={self._rank}/6, "
            f"controllable=[{', '.join(self._controllable_dofs)}])"
        )


# ── Example / demo functions ───────────────────────────────────────────────────

def example_print_matrix(allocator: ThrusterAllocator) -> None:
    """
    Print the allocation matrix B and its pseudoinverse B⁺ in a readable format.
    Shows how each thruster contributes to each DOF and vice versa.
    """
    print("\n=== Allocation Matrix B (rows=DOF, cols=thrusters) ===")
    print(f"{'':>12}", end="")
    for label in THRUSTER_LABELS:
        print(f"  {label[:6]:>8}", end="")
    print()
    for i, dof_label in enumerate(DOF_LABELS):
        print(f"{dof_label:>12}", end="")
        for j in range(NUM_THRUSTERS):
            print(f"  {allocator.allocation_matrix[i, j]:+8.4f}", end="")
        print()

    print(f"\n  Matrix rank: {allocator.matrix_rank}/6")
    print(f"  Controllable DOFs: {', '.join(allocator.controllable_dofs)}")

    print("\n  Max achievable wrench per unit command:")
    for i, label in enumerate(DOF_LABELS):
        authority = allocator.max_wrench_in_dof(i)
        bar = "█" * int(authority * 10)
        print(f"  {label:>12}: {bar:<20} {authority:.4f}")


def example_common_maneuvers(allocator: ThrusterAllocator) -> None:
    """
    Demonstrate allocation for common ROV maneuvers.
    Shows thruster commands for: forward, strafe, ascend, yaw, combined.
    """
    maneuvers = [
        ("Full forward",          MotionCommand(surge=1.0)),
        ("Full strafe port",      MotionCommand(sway=1.0)),
        ("Full ascent",           MotionCommand(heave=1.0)),
        ("Full yaw left",         MotionCommand(yaw=1.0)),
        ("Full roll port up",     MotionCommand(roll=1.0)),
        ("Pitch up (expect zero)", MotionCommand(pitch=1.0)),
        ("Forward + yaw left",    MotionCommand(surge=0.7, yaw=0.7)),
        ("Strafe + ascend",       MotionCommand(sway=0.5, heave=0.8)),
        ("All axes at once",      MotionCommand(surge=1.0, sway=1.0, heave=1.0,
                                                roll=1.0, yaw=1.0)),
    ]

    print("\n=== Common Maneuver Allocations ===")
    for name, cmd in maneuvers:
        result = allocator.allocate(cmd)
        print(f"\n  [{name}]  {cmd}")
        print(allocator.visualize(result))


def example_saturation_demo(allocator: ThrusterAllocator) -> None:
    """
    Show how proportional saturation scaling works vs. clipping.
    Demonstrates that scaling preserves wrench direction while reducing magnitude.
    """
    print("\n=== Saturation Demo ===")

    # Command that will saturate (surge+yaw combined pushes T0/T2 beyond 1.0)
    cmd = MotionCommand(surge=0.9, yaw=0.9)
    result = allocator.allocate(cmd)

    print(f"\n  Command: {cmd}")
    print(f"  Saturation occurred: {result.was_saturated}")
    print(f"  Scale applied:       {result.saturation_scale:.4f}")
    print(f"  Requested wrench:    {result.requested_wrench.round(4)}")
    print(f"  Achieved wrench:     {result.achieved_wrench.round(4)}")

    # Show that direction is preserved: achieved/requested should be collinear
    req_norm = np.linalg.norm(result.requested_wrench)
    ach_norm = np.linalg.norm(result.achieved_wrench)
    if req_norm > 0:
        cosine = (result.requested_wrench @ result.achieved_wrench) / (req_norm * ach_norm)
        print(f"  Wrench direction preserved: cosine similarity = {cosine:.6f} (1.0 = perfect)")

    print(allocator.visualize(result))


def example_allocator_report(allocator: ThrusterAllocator) -> None:
    """
    Print a complete diagnostic report: matrix, pseudoinverse, authority per DOF,
    and thruster layout diagram.
    """
    print(allocator.visualize_layout())
    example_print_matrix(allocator)
    example_saturation_demo(allocator)
    example_common_maneuvers(allocator)


if __name__ == "__main__":
    logger.remove()
    logger.add(
        sink=lambda msg: print(msg, end=""),
        format="<green>{time:HH:mm:ss.SSS}</green> | <level>{level:<8}</level> | {message}",
        level="DEBUG",
    )

    allocator = ThrusterAllocator(arm_length=0.15)
    example_allocator_report(allocator)
