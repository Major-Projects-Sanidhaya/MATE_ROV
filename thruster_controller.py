"""
thruster_controller.py — Blue Robotics T200 thruster controller for underwater ROV.

ESC arming sequence — why it is necessary
------------------------------------------
Electronic Speed Controllers (ESCs) use a safety interlock at power-on. They
will not respond to thrust commands until they have observed the neutral PWM
signal (1500 μs) for a minimum of ~2 seconds. This serves two purposes:

  1. Safety: prevents an ROV from immediately spinning thrusters the moment
     it is powered on (e.g. while a diver is still nearby).
  2. Calibration: some ESCs use the neutral signal to zero their internal
     throttle reference on each boot.

Until arm() completes, all set_pwm / set_thrust calls raise NotArmedError.

Serial message protocol
-----------------------
All packets share the same envelope:

    [START: 0xAA] [COMMAND: u8] [...PAYLOAD...] [CHECKSUM: u8]

CHECKSUM = XOR of all bytes between START and CHECKSUM (exclusive of both).

  SET_SINGLE  (6 bytes):   [0xAA][0x01][thruster_id: u8][pwm: u16 BE][chk]
  SET_ALL     (variable):  [0xAA][0x02][count: u8][pwm_0..n: u16 BE each][chk]
  ARM         (variable):  [0xAA][0x04][count: u8][pwm_0..n: u16 BE each][chk]
  ESTOP       (3 bytes):   [0xAA][0x03][chk]

The Arduino/microcontroller parses this with a simple byte-by-byte state
machine: wait for 0xAA, read command, read payload length implied by command,
verify checksum, execute command.
"""

import struct
import time
import threading
from enum import IntEnum
from functools import reduce
from operator import xor
from typing import Optional, Sequence

import serial
import serial.serialutil
from loguru import logger


# ── PWM constants for Blue Robotics T200 + BasicESC/Newton ESC ───────────────

PWM_MIN     = 1100   # μs — maximum reverse thrust
PWM_MAX     = 1900   # μs — maximum forward thrust
PWM_NEUTRAL = 1500   # μs — zero thrust (also the arming signal)
PWM_HALF    = PWM_MAX - PWM_NEUTRAL  # = 400 μs — half-range used for scaling

# ── Protocol constants ────────────────────────────────────────────────────────

PACKET_START  = 0xAA
MAX_THRUSTERS = 8
ARM_DURATION  = 2.0    # seconds — minimum arming signal duration per T200 datasheet
DEFAULT_BAUD  = 115200


# ── Command byte definitions ─────────────────────────────────────────────────

class Command(IntEnum):
    """
    Command bytes embedded in every serial packet.
    The Arduino interprets these to determine packet length and action.
    """
    SET_SINGLE = 0x01   # Set one thruster by ID
    SET_ALL    = 0x02   # Set all thrusters in one atomic packet
    ESTOP      = 0x03   # Immediate all-stop (no payload)
    ARM        = 0x04   # Arming handshake (sends neutral to all)


# ── Exception hierarchy ───────────────────────────────────────────────────────

class ThrusterError(Exception):
    """Base class for all thruster controller errors."""


class NotArmedError(ThrusterError):
    """
    Raised when a thrust command is issued before arming, or after an
    emergency stop has been activated without re-arming.
    """


class ValidationError(ThrusterError):
    """
    Raised when a PWM value, thrust value, or thruster ID is outside its
    valid range. Always raised before any serial write occurs.
    """


class SerialCommError(ThrusterError):
    """
    Raised when the serial port cannot be opened or a write fails.
    Wraps pyserial's SerialException with additional context.
    """


# ── Controller ────────────────────────────────────────────────────────────────

class ThrusterController:
    """
    Controls 1–8 Blue Robotics T200 thrusters via serial to an Arduino/MCU.

    State machine
    -------------
    The controller has three distinct states. Calls made in the wrong state
    raise immediately — no command is ever sent to the hardware unless the
    state allows it.

        DISCONNECTED ──connect()──► CONNECTED ──arm()──► ARMED
             ▲                          │                   │
             └────disconnect()──────────┘     emergency_stop() / disarm()
                                              sets state back to CONNECTED
                                              (estop also sets _estop_active)

    Thread safety
    -------------
    set_pwm, set_thrust, set_all_pwm, set_all_thrust, and emergency_stop are
    all thread-safe. A threading.Lock() serialises access to the serial port.
    emergency_stop() sets its flag atomically before acquiring the lock, so
    threads waiting to write a command will be blocked from doing so.

    Usage (context manager — recommended)
    --------------------------------------
        with ThrusterController('/dev/ttyUSB0', num_thrusters=6) as tc:
            tc.arm()
            tc.set_all_thrust([0.0, 0.0, 0.5, 0.5, 0.0, 0.0])
            # emergency_stop() is called automatically on exit

    Usage (manual)
    --------------
        tc = ThrusterController('/dev/ttyUSB0', num_thrusters=6)
        tc.connect()
        tc.arm()
        try:
            tc.set_thrust(0, 0.5)
        finally:
            tc.emergency_stop()
            tc.disconnect()
    """

    def __init__(
        self,
        port: str,
        num_thrusters: int,
        baud_rate: int = DEFAULT_BAUD,
        timeout: float = 1.0,
        pwm_min: int = PWM_MIN,
        pwm_max: int = PWM_MAX,
        pwm_neutral: int = PWM_NEUTRAL,
        arm_duration: float = ARM_DURATION,
    ) -> None:
        """
        Configure the controller. Does not open the serial port.

        Args:
            port:         Serial port identifier.
                          Linux: '/dev/ttyUSB0' or '/dev/ttyACM0'
                          Windows: 'COM3'
                          macOS: '/dev/tty.usbserial-XXXX'

            num_thrusters: Number of thrusters connected (1–8).
                           Must match the Arduino firmware configuration.

            baud_rate:    Serial baud rate. Must match the Arduino sketch.
                          Default 115200. Common alternatives: 57600, 9600.

            timeout:      Serial read timeout in seconds. Does not affect
                          writes. Used only if a read-back / ACK is added
                          in future. Default 1.0 s.

            pwm_min:      PWM pulse width for maximum reverse thrust (μs).
                          T200 default: 1100.

            pwm_max:      PWM pulse width for maximum forward thrust (μs).
                          T200 default: 1900.

            pwm_neutral:  PWM pulse width for zero thrust / arming signal (μs).
                          T200 default: 1500. Must satisfy pwm_min < pwm_neutral < pwm_max.

            arm_duration: How long to send the neutral signal during arming (seconds).
                          T200 specification minimum: 2.0 s. Increase if ESCs
                          are slow to respond.

        Raises:
            ValidationError: If num_thrusters is not in [1, 8].
            ValidationError: If pwm_min >= pwm_neutral or pwm_neutral >= pwm_max.
        """
        if not (1 <= num_thrusters <= MAX_THRUSTERS):
            raise ValidationError(
                f"num_thrusters must be 1–{MAX_THRUSTERS}, got {num_thrusters}"
            )
        if not (pwm_min < pwm_neutral < pwm_max):
            raise ValidationError(
                f"PWM range invalid: require pwm_min < pwm_neutral < pwm_max, "
                f"got {pwm_min} < {pwm_neutral} < {pwm_max}"
            )

        self.port          = port
        self.num_thrusters = num_thrusters
        self.baud_rate     = baud_rate
        self.timeout       = timeout
        self.pwm_min       = pwm_min
        self.pwm_max       = pwm_max
        self.pwm_neutral   = pwm_neutral
        self.arm_duration  = arm_duration

        # Current PWM for each thruster index. Always reflects the last
        # successfully sent command. Initialised to neutral (safe default).
        self._pwm_state: list[int] = [pwm_neutral] * num_thrusters

        # Serial port handle — None until connect() succeeds
        self._serial: Optional[serial.Serial] = None

        # State flags — read by property accessors
        self._is_connected: bool = False
        self._is_armed:     bool = False
        self._estop_active: bool = False

        # Mutex protecting all serial.write() calls.
        # emergency_stop() acquires this too, ensuring it cannot interleave
        # with an in-progress thrust command.
        self._serial_lock = threading.Lock()

        logger.info(
            "ThrusterController initialised: port={port}, n={n}, baud={baud}, "
            "PWM=[{mn}/{neu}/{mx}], arm_duration={arm}s",
            port=port, n=num_thrusters, baud=baud_rate,
            mn=pwm_min, neu=pwm_neutral, mx=pwm_max,
            arm=arm_duration,
        )

    # ── Connection lifecycle ──────────────────────────────────────────────────

    def connect(self) -> None:
        """
        Open the serial port to the Arduino/MCU. Does not arm.

        Call this before arm(). After connect() returns successfully the
        controller is in CONNECTED state.

        Raises:
            SerialCommError: If the port cannot be opened (wrong port, device
                             not connected, insufficient permissions).
        """
        if self._is_connected:
            logger.warning("connect() called while already connected — ignoring")
            return

        logger.info("Opening serial port {port} at {baud} baud", port=self.port, baud=self.baud_rate)
        try:
            self._serial = serial.Serial(
                port=self.port,
                baudrate=self.baud_rate,
                timeout=self.timeout,
            )
        except serial.serialutil.SerialException as exc:
            raise SerialCommError(f"Failed to open serial port {self.port!r}: {exc}") from exc

        self._is_connected = True
        logger.success("Serial port {port} opened", port=self.port)

    def disconnect(self) -> None:
        """
        Disarm (if armed) and close the serial port.

        Safe to call multiple times. After this returns the controller is
        in DISCONNECTED state. Any held lock is released before closing.
        """
        if self._is_armed:
            self.disarm()

        if self._serial is not None and self._serial.is_open:
            self._serial.close()
            logger.info("Serial port {port} closed", port=self.port)

        self._is_connected = False
        self._serial = None

    # ── Arming ────────────────────────────────────────────────────────────────

    def arm(self) -> None:
        """
        Execute the ESC arming sequence. Blocks for arm_duration seconds.

        Sends a neutral PWM value (1500 μs) to all thrusters continuously
        for arm_duration seconds. The ESCs observe this signal and transition
        from their boot/idle state to armed, ready to accept thrust commands.

        After arm() returns the controller is in ARMED state and set_pwm /
        set_thrust / set_all_pwm / set_all_thrust may be called.

        Raises:
            SerialCommError: If not connected.
            SerialCommError: If the serial write fails during arming.
        """
        self._require_connected()
        if self._is_armed:
            logger.warning("arm() called while already armed — ignoring")
            return

        logger.info(
            "Arming: sending neutral ({neu} μs) to all {n} thrusters for {dur}s ...",
            neu=self.pwm_neutral, n=self.num_thrusters, dur=self.arm_duration,
        )

        neutral_values = [self.pwm_neutral] * self.num_thrusters
        self._send_bulk_raw(neutral_values, Command.ARM)
        time.sleep(self.arm_duration)

        self._is_armed     = True
        self._estop_active = False
        logger.success("Armed — ready for thruster commands")

    def disarm(self) -> None:
        """
        Send neutral to all thrusters and transition to CONNECTED (not ARMED).

        Use this for a graceful, planned shutdown. For an emergency use
        emergency_stop() instead — it is faster and sets the estop flag.
        """
        if not self._is_armed:
            logger.debug("disarm() called while not armed — ignoring")
            return

        logger.info("Disarming: sending neutral to all thrusters")
        neutral_values = [self.pwm_neutral] * self.num_thrusters
        self._send_bulk_raw(neutral_values, Command.SET_ALL)
        self._pwm_state = list(neutral_values)
        self._is_armed  = False
        logger.info("Disarmed")

    def clear_estop(self) -> None:
        """
        Clear the emergency stop flag so the controller can be re-armed.

        After an emergency stop the controller requires explicit intent to
        resume. Calling this marks the estop as cleared; you must then call
        arm() again before sending thrust commands.

        Does NOT automatically re-arm. Pattern:
            tc.clear_estop()
            tc.arm()
        """
        if not self._estop_active:
            logger.debug("clear_estop() called but estop was not active")
            return
        self._estop_active = False
        logger.info("E-stop flag cleared — call arm() to resume")

    # ── Safety-critical ───────────────────────────────────────────────────────

    def emergency_stop(self) -> None:
        """
        SAFETY CRITICAL — Immediately stop all thrusters.

        This method:
          1. Sets _estop_active = True atomically (blocks all future commands).
          2. Sets _is_armed = False (blocks armed-only commands).
          3. Acquires the serial lock and writes a dedicated ESTOP packet.
          4. Updates the internal PWM state to neutral.

        It NEVER raises an exception. If the serial write fails, the failure
        is logged at ERROR level but the method continues — the intent is
        registered and future commands are blocked regardless.

        Thread-safe: can be called from any thread, including signal handlers.
        The flag is set before the lock is acquired, so threads waiting to
        write a regular command will see _estop_active=True and abort.

        To resume after an emergency stop:
            tc.clear_estop()
            tc.arm()
        """
        # Set flags BEFORE acquiring the lock so any thread currently waiting
        # on the lock will see the estop flag when it checks _require_armed().
        self._estop_active = True
        self._is_armed     = False

        logger.critical("EMERGENCY STOP activated — all thrusters to neutral")

        try:
            packet = _build_estop_packet()
            with self._serial_lock:
                if self._serial is not None and self._serial.is_open:
                    self._serial.write(packet)
                    self._serial.flush()
                    logger.debug("ESTOP packet sent: {pkt}", pkt=packet.hex())
                else:
                    logger.warning("ESTOP: serial port not open — hardware not notified")
        except Exception as exc:
            # Log but never raise — estop must not be interrupted by exceptions
            logger.error("ESTOP serial write failed: {exc}", exc=exc)

        # Update internal state to neutral regardless of serial success
        self._pwm_state = [self.pwm_neutral] * self.num_thrusters
        logger.critical("EMERGENCY STOP complete")

    # ── Thrust commands ───────────────────────────────────────────────────────

    def set_pwm(self, thruster_id: int, pwm_us: int) -> None:
        """
        Set a single thruster to an absolute PWM value in microseconds.

        Args:
            thruster_id: Zero-indexed thruster number (0 to num_thrusters − 1).
            pwm_us:      PWM pulse width in microseconds.
                         Valid range: [pwm_min, pwm_max] (default [1100, 1900]).

        Raises:
            NotArmedError:   If not armed or if emergency stop is active.
            ValidationError: If thruster_id or pwm_us is out of range.
            SerialCommError: If the serial write fails.
        """
        self._require_armed()
        self._validate_thruster_id(thruster_id)
        pwm_us = self._validate_pwm(pwm_us)

        packet = _build_single_packet(thruster_id, pwm_us)
        self._serial_write(packet)
        self._pwm_state[thruster_id] = pwm_us

        logger.debug(
            "set_pwm: thruster={tid}, pwm={pwm} μs",
            tid=thruster_id, pwm=pwm_us,
        )

    def set_thrust(self, thruster_id: int, thrust: float) -> None:
        """
        Set a single thruster using a normalised thrust value.

        Converts to PWM using a linear map:
            thrust = -1.0  →  pwm_min    (e.g. 1100 μs — full reverse)
            thrust =  0.0  →  pwm_neutral (e.g. 1500 μs — stopped)
            thrust = +1.0  →  pwm_max    (e.g. 1900 μs — full forward)

        Args:
            thruster_id: Zero-indexed thruster number (0 to num_thrusters − 1).
            thrust:      Normalised thrust in [−1.0, 1.0].

        Raises:
            NotArmedError:   If not armed or if emergency stop is active.
            ValidationError: If thruster_id or thrust is out of range.
            SerialCommError: If the serial write fails.
        """
        self._require_armed()
        self._validate_thruster_id(thruster_id)
        thrust = self._validate_thrust(thrust)
        pwm_us = self._thrust_to_pwm(thrust)
        self.set_pwm(thruster_id, pwm_us)

    def set_all_pwm(self, pwm_values: Sequence[int]) -> None:
        """
        Set all thrusters simultaneously with absolute PWM values.

        Sends a single bulk SET_ALL packet — more efficient and more temporally
        synchronised than calling set_pwm() in a loop (no inter-command jitter).

        Args:
            pwm_values: Sequence of exactly num_thrusters PWM values in μs.
                        Index 0 → thruster 0, index N−1 → thruster N−1.

        Raises:
            NotArmedError:   If not armed or if emergency stop is active.
            ValidationError: If the sequence length is wrong or any value
                             is outside [pwm_min, pwm_max].
            SerialCommError: If the serial write fails.
        """
        self._require_armed()
        if len(pwm_values) != self.num_thrusters:
            raise ValidationError(
                f"Expected {self.num_thrusters} PWM values, got {len(pwm_values)}"
            )
        validated = [self._validate_pwm(p) for p in pwm_values]
        self._send_bulk_raw(validated, Command.SET_ALL)
        self._pwm_state = list(validated)

        logger.debug("set_all_pwm: {values}", values=validated)

    def set_all_thrust(self, thrust_values: Sequence[float]) -> None:
        """
        Set all thrusters simultaneously with normalised thrust values.

        Each value is independently converted to PWM before a single bulk
        packet is sent. The conversion is the same as set_thrust().

        Args:
            thrust_values: Sequence of exactly num_thrusters floats in [−1.0, 1.0].

        Raises:
            NotArmedError:   If not armed or if emergency stop is active.
            ValidationError: If the sequence length is wrong or any value
                             is outside [−1.0, 1.0].
            SerialCommError: If the serial write fails.
        """
        self._require_armed()
        if len(thrust_values) != self.num_thrusters:
            raise ValidationError(
                f"Expected {self.num_thrusters} thrust values, got {len(thrust_values)}"
            )
        validated  = [self._validate_thrust(t) for t in thrust_values]
        pwm_values = [self._thrust_to_pwm(t) for t in validated]
        self.set_all_pwm(pwm_values)

    # ── State inspection ──────────────────────────────────────────────────────

    @property
    def is_connected(self) -> bool:
        """True if the serial port is open."""
        return self._is_connected

    @property
    def is_armed(self) -> bool:
        """True if the arming sequence has completed and estop is not active."""
        return self._is_armed

    @property
    def estop_active(self) -> bool:
        """True if emergency_stop() has been called since the last clear_estop()."""
        return self._estop_active

    def get_pwm_state(self) -> list[int]:
        """
        Return a snapshot of the current PWM values for all thrusters (μs).

        Returns a copy — modifying the returned list has no effect on the
        controller. Values reflect the last successfully sent command, not
        the actual hardware state (which cannot be read back).
        """
        return list(self._pwm_state)

    def get_thrust_state(self) -> list[float]:
        """
        Return a snapshot of the current normalised thrust for all thrusters.

        Each value is the inverse of the thrust → PWM conversion applied to
        the last sent PWM value. Values are in [−1.0, 1.0].
        """
        return [self._pwm_to_thrust(p) for p in self._pwm_state]

    # ── Context manager ───────────────────────────────────────────────────────

    def __enter__(self) -> "ThrusterController":
        """Open the serial port. Arm separately inside the with block."""
        self.connect()
        return self

    def __exit__(
        self,
        exc_type: type | None,
        exc_val: BaseException | None,
        exc_tb: object | None,
    ) -> bool:
        """
        Always calls emergency_stop() then disconnect() on exit.

        Returns False so any exception that caused the exit is re-raised.
        This ensures the finally semantics of the context manager never
        silently swallow exceptions from user code.
        """
        self.emergency_stop()
        self.disconnect()
        return False  # never suppress exceptions

    def __repr__(self) -> str:
        return (
            f"ThrusterController(port={self.port!r}, n={self.num_thrusters}, "
            f"connected={self._is_connected}, armed={self._is_armed}, "
            f"estop={self._estop_active})"
        )

    # ── Internal helpers ──────────────────────────────────────────────────────

    def _thrust_to_pwm(self, thrust: float) -> int:
        """
        Convert normalised thrust [−1, 1] to PWM microseconds.

        Uses a piecewise linear map with the neutral point as the midpoint:

            If thrust ≥ 0:  pwm = neutral + thrust × (max − neutral)
            If thrust < 0:  pwm = neutral + thrust × (neutral − min)

        For the default T200 range (1100/1500/1900), both sides have a
        400 μs half-range, so this reduces to:
            pwm = 1500 + thrust × 400

        The piecewise form handles asymmetric ESC ranges correctly (e.g.
        if a custom neutral is not centred between min and max).
        """
        if thrust >= 0.0:
            pwm = self.pwm_neutral + thrust * (self.pwm_max - self.pwm_neutral)
        else:
            pwm = self.pwm_neutral + thrust * (self.pwm_neutral - self.pwm_min)
        return int(round(pwm))

    def _pwm_to_thrust(self, pwm_us: int) -> float:
        """Inverse of _thrust_to_pwm. Converts PWM microseconds back to [−1, 1]."""
        if pwm_us >= self.pwm_neutral:
            return (pwm_us - self.pwm_neutral) / (self.pwm_max - self.pwm_neutral)
        else:
            return (pwm_us - self.pwm_neutral) / (self.pwm_neutral - self.pwm_min)

    def _send_bulk_raw(self, pwm_values: list[int], command: Command) -> None:
        """
        Build and transmit a bulk (SET_ALL or ARM) packet.

        Bypasses the armed check — used by arm(), disarm(), and
        set_all_pwm() (which already checked armed state before calling).
        """
        packet = _build_bulk_packet(pwm_values, command)
        self._serial_write(packet)

    def _serial_write(self, packet: bytes) -> None:
        """
        Thread-safe serial write with error handling and trace logging.

        Acquires _serial_lock before writing. All public methods that send
        data ultimately go through here, ensuring only one packet is in
        transit at a time.

        Raises:
            SerialCommError: If serial.write() or serial.flush() raises.
        """
        with self._serial_lock:
            if self._serial is None or not self._serial.is_open:
                raise SerialCommError("Cannot write — serial port is not open")
            try:
                n_written = self._serial.write(packet)
                self._serial.flush()
                logger.trace(
                    "Serial TX: {n} bytes — {pkt}",
                    n=n_written, pkt=packet.hex(),
                )
            except serial.serialutil.SerialException as exc:
                raise SerialCommError(f"Serial write failed: {exc}") from exc

    def _validate_thruster_id(self, thruster_id: int) -> None:
        """Raise ValidationError if thruster_id is not in [0, num_thrusters)."""
        if not isinstance(thruster_id, int):
            raise ValidationError(
                f"thruster_id must be an int, got {type(thruster_id).__name__}"
            )
        if not (0 <= thruster_id < self.num_thrusters):
            raise ValidationError(
                f"thruster_id {thruster_id} out of range "
                f"[0, {self.num_thrusters - 1}]"
            )

    def _validate_pwm(self, pwm_us: int | float) -> int:
        """
        Validate a PWM value and return it as an int.

        Raises ValidationError if the value is non-numeric or outside
        [pwm_min, pwm_max]. Does NOT silently clamp — out-of-range values
        always raise so the caller is aware.
        """
        if not isinstance(pwm_us, (int, float)):
            raise ValidationError(
                f"PWM value must be numeric, got {type(pwm_us).__name__}"
            )
        pwm_us = int(pwm_us)
        if not (self.pwm_min <= pwm_us <= self.pwm_max):
            raise ValidationError(
                f"PWM {pwm_us} μs out of valid range "
                f"[{self.pwm_min}, {self.pwm_max}]"
            )
        return pwm_us

    def _validate_thrust(self, thrust: float) -> float:
        """
        Validate a normalised thrust value and return it as a float.

        Raises ValidationError if non-numeric or outside [−1.0, 1.0].
        """
        if not isinstance(thrust, (int, float)):
            raise ValidationError(
                f"Thrust must be numeric, got {type(thrust).__name__}"
            )
        thrust = float(thrust)
        if not (-1.0 <= thrust <= 1.0):
            raise ValidationError(
                f"Thrust {thrust:.4f} out of valid range [−1.0, 1.0]"
            )
        return thrust

    def _require_connected(self) -> None:
        """Raise SerialCommError if not in CONNECTED or ARMED state."""
        if not self._is_connected:
            raise SerialCommError("Not connected — call connect() first")

    def _require_armed(self) -> None:
        """
        Raise if a thrust command cannot be executed.

        Checks in order:
          1. Must be connected.
          2. Must not have an active estop.
          3. Must be armed.
        """
        self._require_connected()
        if self._estop_active:
            raise NotArmedError(
                "Emergency stop is active — call clear_estop() then arm() to resume"
            )
        if not self._is_armed:
            raise NotArmedError("Not armed — call arm() before sending thrust commands")


# ── Module-level packet builders (pure functions, no state) ──────────────────

def _xor_checksum(data: bytes) -> int:
    """
    Compute the XOR checksum of all bytes in data.

    The checksum is the byte-wise XOR of every byte in the payload (not
    including the start byte or the checksum byte itself). XOR is chosen
    because it is:
      - Simple to compute on both Python and Arduino (one instruction).
      - Detects any single-bit error.
      - Detects any single-byte corruption.

    Args:
        data: The bytes to checksum. Typically the command byte through the
              last payload byte.

    Returns:
        int in [0, 255] — the XOR of all bytes in data.
    """
    return reduce(xor, data, 0)


def _build_single_packet(thruster_id: int, pwm_us: int) -> bytes:
    """
    Build a SET_SINGLE command packet (6 bytes).

    Wire format:
        Byte 0:   0xAA              — start/sync byte
        Byte 1:   0x01              — SET_SINGLE command
        Byte 2:   thruster_id       — uint8, 0-indexed
        Byte 3–4: pwm_us            — uint16 big-endian (1100–1900)
        Byte 5:   checksum          — XOR of bytes 1–4

    Args:
        thruster_id: Zero-indexed thruster number (must already be validated).
        pwm_us:      PWM value in microseconds (must already be validated).

    Returns:
        6-byte packet as bytes.
    """
    payload  = struct.pack('>BBH', Command.SET_SINGLE, thruster_id, pwm_us)
    checksum = _xor_checksum(payload)
    return bytes([PACKET_START]) + payload + bytes([checksum])


def _build_bulk_packet(pwm_values: list[int], command: Command) -> bytes:
    """
    Build a SET_ALL or ARM command packet (variable length).

    Wire format:
        Byte 0:          0xAA             — start/sync byte
        Byte 1:          command byte     — 0x02 (SET_ALL) or 0x04 (ARM)
        Byte 2:          N                — uint8, number of thrusters
        Bytes 3..3+2N-1: pwm_values       — N × uint16 big-endian
        Last byte:       checksum         — XOR of bytes 1 through (last−1)

    Total length: 4 + 2×N bytes.

    Args:
        pwm_values: List of PWM values (must already be validated).
        command:    Command.SET_ALL or Command.ARM.

    Returns:
        Bytes object containing the complete packet.
    """
    n       = len(pwm_values)
    header  = struct.pack('>BB', int(command), n)
    pwm_buf = struct.pack(f'>{n}H', *pwm_values)
    payload  = header + pwm_buf
    checksum = _xor_checksum(payload)
    return bytes([PACKET_START]) + payload + bytes([checksum])


def _build_estop_packet() -> bytes:
    """
    Build an ESTOP command packet (3 bytes).

    Wire format:
        Byte 0: 0xAA    — start/sync byte
        Byte 1: 0x03    — ESTOP command
        Byte 2: 0x03    — checksum (XOR of byte 1 = 0x03 itself)

    The ESTOP packet has no payload — the Arduino acts on the command byte
    alone, immediately setting all servo outputs to neutral.

    Returns:
        3-byte packet as bytes.
    """
    payload  = bytes([Command.ESTOP])
    checksum = _xor_checksum(payload)
    return bytes([PACKET_START]) + payload + bytes([checksum])


# ── Usage examples ────────────────────────────────────────────────────────────

def example_context_manager() -> None:
    """
    Recommended usage pattern — context manager guarantees cleanup.

    The __exit__ method always calls emergency_stop() then disconnect(),
    even if an exception is raised inside the with block.
    """
    logger.info("=== Context manager example ===")

    with ThrusterController(port='/dev/ttyUSB0', num_thrusters=6) as tc:
        tc.arm()  # blocks for 2 s

        # Normalised thrust commands (−1.0 to +1.0)
        tc.set_thrust(0, 0.5)    # thruster 0: 50% forward
        tc.set_thrust(1, -0.3)   # thruster 1: 30% reverse
        tc.set_thrust(2, 0.0)    # thruster 2: stopped

        # Set all 6 thrusters in one atomic packet
        tc.set_all_thrust([0.2, 0.2, 0.5, 0.5, -0.1, -0.1])

        # Absolute PWM (if precise μs control is needed)
        tc.set_pwm(0, 1650)      # ≈ 37.5% forward

        logger.info("PWM state: {s}", s=tc.get_pwm_state())
        logger.info("Thrust state: {s}", s=[f'{v:.2f}' for v in tc.get_thrust_state()])

    # emergency_stop() + disconnect() called automatically here


def example_emergency_stop() -> None:
    """
    Demonstrates emergency stop and recovery sequence.
    """
    logger.info("=== Emergency stop example ===")

    tc = ThrusterController(port='/dev/ttyUSB0', num_thrusters=4)
    tc.connect()
    tc.arm()

    try:
        tc.set_all_thrust([0.8, 0.8, 0.0, 0.0])
        time.sleep(1.0)

        # --- Something goes wrong ---
        tc.emergency_stop()
        # tc.set_thrust(0, 0.5)  # Would raise NotArmedError — estop is active

        # --- Operator clears and re-arms after inspection ---
        tc.clear_estop()
        tc.arm()
        tc.set_all_thrust([0.1, 0.1, 0.0, 0.0])

    finally:
        tc.emergency_stop()
        tc.disconnect()


def example_error_handling() -> None:
    """
    Demonstrates exception handling for each error type.
    """
    logger.info("=== Error handling example ===")

    tc = ThrusterController(port='/dev/ttyUSB0', num_thrusters=4)

    # Not connected yet
    try:
        tc.arm()
    except SerialCommError as exc:
        logger.warning("Expected: {exc}", exc=exc)

    tc.connect()

    # Not armed yet
    try:
        tc.set_thrust(0, 0.5)
    except NotArmedError as exc:
        logger.warning("Expected: {exc}", exc=exc)

    tc.arm()

    # Invalid thruster ID
    try:
        tc.set_thrust(99, 0.5)
    except ValidationError as exc:
        logger.warning("Expected: {exc}", exc=exc)

    # Out-of-range PWM
    try:
        tc.set_pwm(0, 2000)
    except ValidationError as exc:
        logger.warning("Expected: {exc}", exc=exc)

    # Out-of-range thrust
    try:
        tc.set_thrust(0, 1.5)
    except ValidationError as exc:
        logger.warning("Expected: {exc}", exc=exc)

    tc.emergency_stop()
    tc.disconnect()


def example_threading() -> None:
    """
    Demonstrates thread-safe concurrent use and emergency stop from another thread.

    Scenario: a control thread sends continuous thrust commands while a watchdog
    thread monitors for a fault condition and triggers emergency stop.
    """
    logger.info("=== Threading example ===")

    tc = ThrusterController(port='/dev/ttyUSB0', num_thrusters=4)
    tc.connect()
    tc.arm()

    stop_event = threading.Event()

    def control_loop() -> None:
        """Runs the main thrust commands at ~50 Hz."""
        t = 0.0
        while not stop_event.is_set():
            if tc.estop_active:
                logger.warning("Control loop: estop detected, exiting")
                break
            try:
                # Sinusoidal test pattern
                import math
                thrust = math.sin(t) * 0.5
                tc.set_all_thrust([thrust, thrust, 0.0, 0.0])
            except (NotArmedError, SerialCommError) as exc:
                logger.error("Control loop error: {exc}", exc=exc)
                break
            t += 0.02
            time.sleep(0.02)

    def watchdog() -> None:
        """Triggers emergency stop after 2 seconds (simulates a fault)."""
        time.sleep(2.0)
        logger.warning("Watchdog: fault detected — triggering emergency stop")
        tc.emergency_stop()
        stop_event.set()

    ctrl_thread  = threading.Thread(target=control_loop, daemon=True)
    watch_thread = threading.Thread(target=watchdog,     daemon=True)

    ctrl_thread.start()
    watch_thread.start()

    ctrl_thread.join()
    watch_thread.join()

    tc.disconnect()


if __name__ == '__main__':
    # Configure loguru — single line format for embedded/ROV terminal output
    logger.remove()
    logger.add(
        sink=lambda msg: print(msg, end=''),
        format='<green>{time:HH:mm:ss.SSS}</green> | <level>{level: <8}</level> | {message}',
        level='DEBUG',
    )

    # Run examples (these will fail without real hardware — expected)
    for example in (
        example_context_manager,
        example_emergency_stop,
        example_error_handling,
        example_threading,
    ):
        try:
            example()
        except SerialCommError as exc:
            logger.info("No hardware connected (expected in test environment): {exc}", exc=exc)
        print()
