# Thruster Controller — Complete Reference Documentation

**File:** `thruster_controller.py`
**Purpose:** Controls 1–8 Blue Robotics T200 thrusters via serial to an Arduino/MCU.
**Dependencies:** Python 3.10+, pyserial, loguru

---

## Table of Contents

1. [High-Level Overview](#1-high-level-overview)
2. [Hardware Background](#2-hardware-background)
   - [T200 Thruster + ESC](#21-t200-thruster--esc)
   - [ESC Arming Sequence](#22-esc-arming-sequence)
   - [PWM Signal Explained](#23-pwm-signal-explained)
3. [Serial Protocol](#3-serial-protocol)
   - [Packet Envelope](#31-packet-envelope)
   - [Packet Types](#32-packet-types)
   - [XOR Checksum](#33-xor-checksum)
4. [Module Constants](#4-module-constants)
5. [Exception Hierarchy](#5-exception-hierarchy)
6. [Enum: `Command`](#6-enum-command)
7. [Class: `ThrusterController`](#7-class-thrustercontroller)
   - [State Machine](#71-state-machine)
   - [`__init__`](#72-__init__)
   - [`connect`](#73-connect)
   - [`disconnect`](#74-disconnect)
   - [`arm`](#75-arm)
   - [`disarm`](#76-disarm)
   - [`clear_estop`](#77-clear_estop)
   - [`emergency_stop`](#78-emergency_stop)
   - [`set_pwm`](#79-set_pwm)
   - [`set_thrust`](#710-set_thrust)
   - [`set_all_pwm`](#711-set_all_pwm)
   - [`set_all_thrust`](#712-set_all_thrust)
   - [Properties](#713-properties)
   - [`get_pwm_state`](#714-get_pwm_state)
   - [`get_thrust_state`](#715-get_thrust_state)
   - [Context Manager](#716-context-manager)
   - [`__repr__`](#717-__repr__)
8. [Internal Methods](#8-internal-methods)
   - [`_thrust_to_pwm`](#81-_thrust_to_pwm)
   - [`_pwm_to_thrust`](#82-_pwm_to_thrust)
   - [`_send_bulk_raw`](#83-_send_bulk_raw)
   - [`_serial_write`](#84-_serial_write)
   - [`_validate_thruster_id`](#85-_validate_thruster_id)
   - [`_validate_pwm`](#86-_validate_pwm)
   - [`_validate_thrust`](#87-_validate_thrust)
   - [`_require_connected`](#88-_require_connected)
   - [`_require_armed`](#89-_require_armed)
9. [Module-Level Functions](#9-module-level-functions)
   - [`_xor_checksum`](#91-_xor_checksum)
   - [`_build_single_packet`](#92-_build_single_packet)
   - [`_build_bulk_packet`](#93-_build_bulk_packet)
   - [`_build_estop_packet`](#94-_build_estop_packet)
10. [Example Functions](#10-example-functions)
    - [`example_context_manager`](#101-example_context_manager)
    - [`example_emergency_stop`](#102-example_emergency_stop)
    - [`example_error_handling`](#103-example_error_handling)
    - [`example_threading`](#104-example_threading)
11. [Internal State Reference](#11-internal-state-reference)
12. [Threading Model](#12-threading-model)
13. [Error Reference](#13-error-reference)
14. [Wiring and Setup Notes](#14-wiring-and-setup-notes)

---

## 1. High-Level Overview

This module provides a single class, `ThrusterController`, that acts as the software interface between your Python ROV code and the physical thrusters.

```
Python code                 Arduino/MCU               Thruster hardware
───────────────             ───────────────           ──────────────────
ThrusterController          Reads serial packets      ESC generates PWM
  .set_all_thrust()  ──►    Parses command       ──►  T200 spins motor
  .emergency_stop()  ──►    Sets all servos to        ESC stops output
                            neutral immediately
```

The controller sits between your high-level ROV mission code and the hardware. It:

- **Translates** human-readable thrust commands (−1 to +1) into hardware PWM values (1100–1900 μs).
- **Validates** every input before it touches the serial port.
- **Enforces** the arming state machine — commands cannot be sent until the ESC arming sequence completes.
- **Provides** a non-raising emergency stop that can be called from any thread, including signal handlers.
- **Logs** every command and error through loguru for post-dive debugging.

---

## 2. Hardware Background

### 2.1 T200 Thruster + ESC

The Blue Robotics T200 is a brushless DC motor designed for underwater use. It is driven by an **Electronic Speed Controller (ESC)**, which is a separate PCB that:

1. Receives a PWM signal from the Arduino (the "throttle input").
2. Generates the 3-phase AC waveform needed to spin the brushless motor.
3. Handles direction reversal (no separate direction pin — the PWM value determines direction).

The Python code on your surface computer → serial → Arduino → PWM signal → ESC → T200.

### 2.2 ESC Arming Sequence

**Why arming is mandatory:** When an ESC powers up, it does not know the throttle range of the transmitter/controller connected to it. It waits for the neutral signal to:

1. **Confirm** the controller is connected and alive.
2. **Calibrate** its zero-throttle reference (important for direction accuracy).
3. **Release** its safety interlock — without this, the motor will not spin even if a valid thrust signal is sent.

**What happens without it:** The ESC ignores all PWM commands. From software's perspective, you will send commands, no error is returned (serial write succeeds), but the thruster does nothing.

**The sequence:**
1. Call `connect()` to open serial to the Arduino.
2. Call `arm()`, which sends neutral PWM (1500 μs) continuously for `arm_duration` seconds (default 2.0 s).
3. The ESCs beep or flash an LED (hardware indicator of successful arming).
4. The controller sets `_is_armed = True`.
5. Thrust commands can now be sent.

### 2.3 PWM Signal Explained

PWM (Pulse Width Modulation) encodes the throttle command as the width of a digital pulse that repeats at ~50 Hz:

```
1500 μs pulse → neutral (stopped)
1100 μs pulse → full reverse
1900 μs pulse → full forward

   ┌──────┐                          ┌──────┐
   │      │                          │      │
───┘      └──────────────────────────┘      └─── ...
   ←1500μs→                          ← period ~20ms →

   ┌────────────┐                    ┌────────────┐
   │            │                    │            │
───┘            └────────────────────┘            └─ ...
   ←──1900μs──→
```

The Arduino uses its servo library to generate these signals on separate output pins, one per ESC.

---

## 3. Serial Protocol

The Python controller talks to the Arduino via a binary serial protocol. All communication is **one-directional: Python → Arduino** (no acknowledgement or feedback in this version).

### 3.1 Packet Envelope

Every packet has the same outer structure:

```
[START: 0xAA] [COMMAND: u8] [...PAYLOAD BYTES...] [CHECKSUM: u8]
```

| Field | Size | Value | Description |
|---|---|---|---|
| START | 1 byte | `0xAA` | Fixed sync/start byte. Arduino waits for this before reading. |
| COMMAND | 1 byte | `Command` enum | Identifies packet type and implied payload length. |
| PAYLOAD | variable | — | Command-specific data (see below). |
| CHECKSUM | 1 byte | XOR of COMMAND + PAYLOAD | Error detection. Arduino discards packet if mismatch. |

### 3.2 Packet Types

#### SET_SINGLE — 6 bytes

Set one thruster by ID.

```
Byte 0:   0xAA              — start
Byte 1:   0x01              — SET_SINGLE command
Byte 2:   thruster_id       — uint8, 0-indexed (0–7)
Byte 3:   pwm_high          — high byte of uint16 PWM value
Byte 4:   pwm_low           — low byte of uint16 PWM value
Byte 5:   checksum          — XOR(bytes 1..4)
```

**Example:** Set thruster 2 to 1650 μs
```
0xAA 0x01 0x02 0x06 0x72 0x75
             id    ←1650→   chk
```

#### SET_ALL — 4 + 2×N bytes

Set all N thrusters in a single atomic packet.

```
Byte 0:          0xAA              — start
Byte 1:          0x02              — SET_ALL command
Byte 2:          N                 — number of thrusters (uint8)
Bytes 3..3+2N-1: pwm_0..pwm_N-1   — uint16 big-endian each
Last byte:       checksum          — XOR(bytes 1 to last-1)
```

**Example:** Set 3 thrusters to [1500, 1650, 1350]
```
0xAA 0x02 0x03  05 DC  06 72  05 46  chk
          N=3   1500    1650   1350
```

#### ARM — same format as SET_ALL

Command byte is `0x04` instead of `0x02`. The Arduino should treat this identically to SET_ALL at the hardware level, but can use it to trigger any additional arming indicators (LED, buzzer). The payload is all-neutral (1500 μs × N).

#### ESTOP — 3 bytes

Immediate all-stop. No payload. Arduino sets all ESC outputs to neutral immediately on receipt, without waiting to parse further bytes.

```
Byte 0: 0xAA    — start
Byte 1: 0x03    — ESTOP command
Byte 2: 0x03    — checksum (XOR of 0x03 = 0x03)
```

### 3.3 XOR Checksum

The checksum byte is the XOR of all bytes in the packet between (exclusive) the start byte and the checksum byte:

```
checksum = COMMAND ^ PAYLOAD[0] ^ PAYLOAD[1] ^ ... ^ PAYLOAD[N-1]
```

**Properties:**
- Detects any single-byte corruption.
- Detects any single-bit error.
- Zero computational cost on both Python and Arduino (one XOR per byte).
- Does NOT protect against two-byte errors that cancel out (acceptable for a wired USB link).

**On the Arduino side:**
```cpp
uint8_t chk = 0;
for (int i = 1; i < packet_length - 1; i++) chk ^= buf[i];
if (chk != buf[packet_length - 1]) { /* discard */ }
```

---

## 4. Module Constants

| Constant | Value | Description |
|---|---|---|
| `PWM_MIN` | `1100` | Minimum valid PWM in μs (full reverse for T200). |
| `PWM_MAX` | `1900` | Maximum valid PWM in μs (full forward for T200). |
| `PWM_NEUTRAL` | `1500` | Zero-thrust PWM in μs. Also the arming signal. |
| `PWM_HALF` | `400` | Half the PWM range (`PWM_MAX − PWM_NEUTRAL`). Useful for scaling calculations. |
| `PACKET_START` | `0xAA` | Start/sync byte prepended to every packet. |
| `MAX_THRUSTERS` | `8` | Maximum number of thrusters the controller supports. |
| `ARM_DURATION` | `2.0` | Default arming signal duration in seconds (T200 specification minimum). |
| `DEFAULT_BAUD` | `115200` | Default serial baud rate. Must match the Arduino sketch. |

---

## 5. Exception Hierarchy

```
ThrusterError (base)
├── NotArmedError       — thrust command rejected due to arming state
├── ValidationError     — input value out of valid range
└── SerialCommError     — serial port error (connection or write failure)
```

All three inherit from `ThrusterError`, so you can catch the base class if you want to handle all thruster errors uniformly:

```python
try:
    tc.set_thrust(0, 0.5)
except ThrusterError as exc:
    logger.error("Thruster error: {}", exc)
```

Or handle each specifically:

```python
try:
    tc.set_pwm(0, 1650)
except NotArmedError:
    # need to arm first
except ValidationError:
    # bad input — log and skip
except SerialCommError:
    # hardware issue — escalate
```

---

## 6. Enum: `Command`

```python
class Command(IntEnum):
    SET_SINGLE = 0x01
    SET_ALL    = 0x02
    ESTOP      = 0x03
    ARM        = 0x04
```

These integer values are embedded directly into the serial packet as the command byte. The Arduino firmware must use the same values. `IntEnum` is used (not plain `Enum`) so values can be used directly in `struct.pack` without explicit casting.

| Member | Value | Packet use |
|---|---|---|
| `SET_SINGLE` | `0x01` | Single-thruster SET_SINGLE packets |
| `SET_ALL` | `0x02` | Bulk SET_ALL packets |
| `ESTOP` | `0x03` | 3-byte ESTOP packet (no payload) |
| `ARM` | `0x04` | Bulk ARM packets (same layout as SET_ALL, separate command so Arduino can distinguish) |

---

## 7. Class: `ThrusterController`

### 7.1 State Machine

The controller enforces a strict state machine. Calling methods in the wrong state raises immediately — no partial execution, no hardware command sent.

```
┌──────────────┐
│ DISCONNECTED │  ◄─── initial state after __init__()
└──────┬───────┘
       │ connect()
       ▼
┌──────────────┐
│  CONNECTED   │  ◄─── serial port open, ESCs not armed
└──────┬───────┘
       │ arm()  (blocks arm_duration seconds)
       ▼
┌──────────────┐
│    ARMED     │  ◄─── thrust commands accepted
└──────┬───────┘
       │
       ├─── disarm() ──────────────────────────────► CONNECTED
       │
       └─── emergency_stop() ──► sets _estop_active=True
                                 sets _is_armed=False
                                 (state is CONNECTED but blocked by estop flag)
                                         │
                                         │ clear_estop() + arm()
                                         ▼
                                       ARMED
```

**Valid call sequences:**

| Sequence | Result |
|---|---|
| `__init__` → `connect` → `arm` → `set_thrust` | Normal operation |
| `__init__` → `set_thrust` | `SerialCommError` (not connected) |
| `__init__` → `connect` → `set_thrust` | `NotArmedError` (not armed) |
| any state → `emergency_stop` | Always executes (no raises, no state check) |
| after `emergency_stop` → `set_thrust` | `NotArmedError` (estop active) |
| after `emergency_stop` → `clear_estop` → `arm` → `set_thrust` | Normal operation |

---

### 7.2 `__init__`

```python
ThrusterController(
    port: str,
    num_thrusters: int,
    baud_rate: int = 115200,
    timeout: float = 1.0,
    pwm_min: int = 1100,
    pwm_max: int = 1900,
    pwm_neutral: int = 1500,
    arm_duration: float = 2.0,
) -> None
```

Configures the controller. Does **not** open the serial port or touch any hardware.

#### Parameters

| Parameter | Type | Required | Description |
|---|---|---|---|
| `port` | `str` | Yes | Serial port path. Linux: `'/dev/ttyUSB0'` or `'/dev/ttyACM0'`. Windows: `'COM3'`. macOS: `'/dev/tty.usbserial-XXXX'`. |
| `num_thrusters` | `int` | Yes | Number of thrusters wired to the Arduino (1–8). Must match firmware. |
| `baud_rate` | `int` | No (115200) | Bits per second. Must exactly match the `Serial.begin()` call in the Arduino sketch. Mismatched baud = garbled data. |
| `timeout` | `float` | No (1.0) | Read timeout in seconds. Only relevant if read-back / ACK is added. Does not affect writes. |
| `pwm_min` | `int` | No (1100) | PWM value for maximum reverse thrust (μs). T200 default: 1100. |
| `pwm_max` | `int` | No (1900) | PWM value for maximum forward thrust (μs). T200 default: 1900. |
| `pwm_neutral` | `int` | No (1500) | PWM value for zero thrust and the arming signal (μs). T200 default: 1500. |
| `arm_duration` | `float` | No (2.0) | How many seconds to send the neutral signal during arming. T200 ESC minimum: 2.0 s. |

#### Validation on construction

| Condition | Exception |
|---|---|
| `num_thrusters < 1` or `> 8` | `ValidationError` |
| `pwm_min >= pwm_neutral` | `ValidationError` |
| `pwm_neutral >= pwm_max` | `ValidationError` |

#### What it initialises

| Attribute | Initial value |
|---|---|
| `_pwm_state` | `[pwm_neutral] * num_thrusters` |
| `_serial` | `None` |
| `_is_connected` | `False` |
| `_is_armed` | `False` |
| `_estop_active` | `False` |
| `_serial_lock` | New `threading.Lock()` |

---

### 7.3 `connect`

```python
def connect(self) -> None
```

Opens the serial port to the Arduino.

#### What it does

1. Checks if already connected — if so, logs a warning and returns immediately (idempotent).
2. Calls `serial.Serial(port, baudrate, timeout)`.
3. Sets `_is_connected = True`.

#### State transition

`DISCONNECTED → CONNECTED`

#### Raises

| Exception | Condition |
|---|---|
| `SerialCommError` | Port not found, device not plugged in, permissions denied (`/dev/ttyUSB0` requires `dialout` group on Linux). Wraps `serial.serialutil.SerialException`. |

#### Notes

- On first connection, the Arduino typically resets due to DTR toggling on the USB serial chip. Allow ~1–2 seconds for it to reboot before calling `arm()`.
- Does NOT flush any buffers — if the Arduino sends startup messages, they will be in the receive buffer but will not interfere with writes.

---

### 7.4 `disconnect`

```python
def disconnect(self) -> None
```

Disarms (if armed) and closes the serial port.

#### What it does

1. Calls `disarm()` if `_is_armed` is True.
2. Closes the serial port if open.
3. Sets `_is_connected = False`, `_serial = None`.

#### State transition

`ARMED → CONNECTED → DISCONNECTED`
or `CONNECTED → DISCONNECTED`

#### Returns

`None`. Never raises.

#### Notes

Safe to call multiple times. If already disconnected, returns immediately.

---

### 7.5 `arm`

```python
def arm(self) -> None
```

Execute the ESC arming sequence. **Blocks the calling thread for `arm_duration` seconds.**

#### What it does

1. Calls `_require_connected()` — raises if not connected.
2. If already armed: logs warning and returns early.
3. Builds an ARM packet containing `[pwm_neutral] × num_thrusters`.
4. Sends the ARM packet via `_send_bulk_raw()`.
5. Calls `time.sleep(arm_duration)` — the neutral signal must be sustained.
6. Sets `_is_armed = True`, `_estop_active = False`.

#### State transition

`CONNECTED → ARMED`

#### Raises

| Exception | Condition |
|---|---|
| `SerialCommError` | Not connected, or serial write fails during arming. |

#### Important timing note

`time.sleep(arm_duration)` blocks the calling thread. In a multithreaded application, arm on a dedicated setup thread before starting the control loop thread. Do not call `arm()` from a real-time control loop.

---

### 7.6 `disarm`

```python
def disarm(self) -> None
```

Send neutral PWM to all thrusters and transition back to CONNECTED state.

#### What it does

1. If not armed: logs debug message and returns (idempotent).
2. Sends a SET_ALL packet with all values set to `pwm_neutral`.
3. Updates `_pwm_state` to neutral.
4. Sets `_is_armed = False`.

#### State transition

`ARMED → CONNECTED`

#### Use vs `emergency_stop`

| `disarm()` | `emergency_stop()` |
|---|---|
| Graceful, planned shutdown | Emergency, fault response |
| Does not set estop flag | Sets `_estop_active = True` |
| Re-arm by calling `arm()` | Must call `clear_estop()` then `arm()` |
| Can raise `SerialCommError` | Never raises |

---

### 7.7 `clear_estop`

```python
def clear_estop(self) -> None
```

Clear the emergency stop flag so the controller can be re-armed.

#### What it does

1. If estop is not active: logs debug and returns.
2. Sets `_estop_active = False`.
3. Does NOT call `arm()` — the operator must do that explicitly.

#### State effect

Clears the `_estop_active` flag. Controller goes from "CONNECTED (blocked)" to "CONNECTED (armable)".

#### Intended pattern

```python
# Something went wrong
tc.emergency_stop()

# Operator inspects the vehicle, confirms safe to resume
tc.clear_estop()
tc.arm()       # operator explicitly re-initiates arming
tc.set_all_thrust([0.0] * n)  # resume
```

The two-step `clear_estop()` + `arm()` sequence is intentional. It prevents accidental automatic re-arming after a safety stop.

---

### 7.8 `emergency_stop`

```python
def emergency_stop(self) -> None
```

**SAFETY CRITICAL.** Immediately stops all thrusters. Never raises.

#### What it does, step by step

1. **`_estop_active = True`** — set immediately (visible to all threads before the lock is acquired). Any thread waiting to call a thrust command will see this flag when it calls `_require_armed()` after getting the lock, and will raise `NotArmedError` instead of sending a command.

2. **`_is_armed = False`** — blocks all armed-only methods.

3. **Acquires `_serial_lock`** — ensures no partially-sent command is in transit.

4. **Writes the ESTOP packet** (`0xAA 0x03 0x03`) — the Arduino parses this and immediately sets all ESC outputs to neutral. The ESTOP packet is the shortest possible (3 bytes) to minimise latency.

5. **Calls `_serial.flush()`** — ensures the OS sends the bytes immediately, not buffered.

6. **Updates `_pwm_state`** to all-neutral — even if the serial write fails, internal state is correct.

7. **Catches all exceptions** — logs at ERROR level, continues. The flag is already set so future commands are blocked regardless.

#### Thread safety

`_estop_active = True` is a Python assignment to a bool — the GIL ensures this is atomic. The flag is set *before* the lock is acquired, so the worst case is:

- Thread A holds the lock, writing a thrust command.
- Thread B calls `emergency_stop()`, sets the flag, then waits for the lock.
- Thread A finishes writing, releases the lock.
- Thread B acquires the lock, writes the ESTOP packet.

The one in-flight command from Thread A may or may not be executed by the Arduino (depends on whether it arrived before or after ESTOP). The ESTOP packet will always follow.

#### After emergency stop

Thrust commands raise `NotArmedError` until `clear_estop()` and `arm()` are called.

---

### 7.9 `set_pwm`

```python
def set_pwm(self, thruster_id: int, pwm_us: int) -> None
```

Set one thruster to an absolute PWM value in microseconds.

#### Parameters

| Parameter | Type | Description |
|---|---|---|
| `thruster_id` | `int` | Zero-indexed thruster number. Valid range: `[0, num_thrusters − 1]`. |
| `pwm_us` | `int` | PWM pulse width in μs. Valid range: `[pwm_min, pwm_max]` (default `[1100, 1900]`). |

#### What it does

1. `_require_armed()` — raises if estop active, not armed, or not connected.
2. `_validate_thruster_id(thruster_id)` — raises `ValidationError` if out of range.
3. `_validate_pwm(pwm_us)` — raises `ValidationError` if out of range.
4. `_build_single_packet(thruster_id, pwm_us)` — constructs 6-byte packet.
5. `_serial_write(packet)` — sends via locked serial write.
6. `_pwm_state[thruster_id] = pwm_us` — updates internal state.

#### Returns

`None`

#### Raises

| Exception | Condition |
|---|---|
| `NotArmedError` | Estop active, or not armed |
| `ValidationError` | `thruster_id` out of `[0, n−1]` or `pwm_us` out of `[min, max]` |
| `SerialCommError` | Serial write fails |

#### When to use vs `set_thrust`

Use `set_pwm` when you need precise control over the exact μs value, for example when using a PWM lookup table to linearise the T200's thrust curve. For general use, `set_thrust` is more readable.

---

### 7.10 `set_thrust`

```python
def set_thrust(self, thruster_id: int, thrust: float) -> None
```

Set one thruster using a normalised thrust value.

#### Parameters

| Parameter | Type | Description |
|---|---|---|
| `thruster_id` | `int` | Zero-indexed thruster number. |
| `thrust` | `float` | Normalised thrust in `[−1.0, 1.0]`. `−1.0` = full reverse, `0.0` = stopped, `+1.0` = full forward. |

#### Conversion formula

Piecewise linear, with `pwm_neutral` (1500) as the midpoint:

```
If thrust ≥ 0:  pwm = pwm_neutral + thrust × (pwm_max − pwm_neutral)
If thrust < 0:  pwm = pwm_neutral + thrust × (pwm_neutral − pwm_min)
```

For default T200 values (1100/1500/1900), both sides use a 400 μs range:
```
pwm = 1500 + thrust × 400
```

Examples:
| `thrust` | `pwm_us` |
|---|---|
| −1.0 | 1100 |
| −0.5 | 1300 |
|  0.0 | 1500 |
| +0.5 | 1700 |
| +1.0 | 1900 |

#### What it does

1. Validates state and inputs.
2. Calls `_thrust_to_pwm(thrust)` to convert.
3. Calls `set_pwm(thruster_id, pwm_us)` — full validation and send.

#### Raises

Same as `set_pwm`, plus: `ValidationError` if `thrust` is outside `[−1.0, 1.0]`.

---

### 7.11 `set_all_pwm`

```python
def set_all_pwm(self, pwm_values: Sequence[int]) -> None
```

Set all thrusters simultaneously with a single bulk packet.

#### Parameters

| Parameter | Type | Description |
|---|---|---|
| `pwm_values` | `Sequence[int]` | Exactly `num_thrusters` PWM values in μs. Index 0 → thruster 0. |

#### What it does

1. `_require_armed()`.
2. Checks `len(pwm_values) == num_thrusters` — raises `ValidationError` if not.
3. Validates every value in the sequence with `_validate_pwm()`.
4. Builds a SET_ALL packet via `_build_bulk_packet()`.
5. Sends via `_serial_write()` — **one packet, one serial.write() call**.
6. Updates `_pwm_state` with the validated values.

#### Advantages over calling `set_pwm` in a loop

| `set_pwm` × N | `set_all_pwm` once |
|---|---|
| N separate serial.write() calls | 1 serial.write() call |
| Inter-command latency (OS scheduling, serial buffering) | Single atomic packet, Arduino applies all values simultaneously |
| N separate log lines | 1 log line |

Use `set_all_pwm` (or `set_all_thrust`) for any coordinated multi-thruster command.

#### Raises

| Exception | Condition |
|---|---|
| `NotArmedError` | Not armed / estop active |
| `ValidationError` | Wrong sequence length or any value out of range |
| `SerialCommError` | Serial write fails |

---

### 7.12 `set_all_thrust`

```python
def set_all_thrust(self, thrust_values: Sequence[float]) -> None
```

Set all thrusters simultaneously with normalised thrust values.

#### Parameters

| Parameter | Type | Description |
|---|---|---|
| `thrust_values` | `Sequence[float]` | Exactly `num_thrusters` floats in `[−1.0, 1.0]`. |

#### What it does

1. `_require_armed()`.
2. Validates sequence length.
3. Validates and converts every thrust value to a float.
4. Converts all to PWM via `_thrust_to_pwm()`.
5. Calls `set_all_pwm(pwm_values)` — which does the actual send.

#### Raises

Same as `set_all_pwm`, plus `ValidationError` for thrust values outside `[−1.0, 1.0]`.

---

### 7.13 Properties

Read-only state accessors. Cannot be set externally.

#### `is_connected`

```python
@property
def is_connected(self) -> bool
```

`True` if `connect()` has succeeded and `disconnect()` has not been called. Reflects whether the serial port is open.

#### `is_armed`

```python
@property
def is_armed(self) -> bool
```

`True` if `arm()` has completed successfully, estop is not active, and `disarm()` has not been called. This is the gate for all thrust commands.

#### `estop_active`

```python
@property
def estop_active(self) -> bool
```

`True` if `emergency_stop()` has been called and `clear_estop()` has not yet been called. When `True`, all thrust commands raise `NotArmedError`.

---

### 7.14 `get_pwm_state`

```python
def get_pwm_state(self) -> list[int]
```

**Returns:** A copy of `_pwm_state` — the last successfully commanded PWM value for each thruster in μs.

- Returns a **copy** — mutating the returned list has no effect.
- Reflects the last commanded value, not the actual hardware state (no read-back).
- Initialised to `[pwm_neutral] * num_thrusters` at construction.

**Use case:** Logging, debugging, feeding into a telemetry stream.

---

### 7.15 `get_thrust_state`

```python
def get_thrust_state(self) -> list[float]
```

**Returns:** The last commanded PWM values converted back to normalised thrust `[−1.0, 1.0]` via `_pwm_to_thrust()`.

**Use case:** More human-readable telemetry than raw μs values.

---

### 7.16 Context Manager

```python
def __enter__(self) -> ThrusterController
def __exit__(self, exc_type, exc_val, exc_tb) -> bool
```

Enables `with` statement usage.

#### `__enter__`

Calls `connect()` and returns `self`. Arming must be done explicitly inside the `with` block.

#### `__exit__`

Always calls `emergency_stop()` then `disconnect()`, regardless of whether an exception occurred. Returns `False` — exceptions are not suppressed.

**Guarantee:** No matter how the `with` block exits (normal return, exception, `sys.exit()`), the thrusters will be stopped and the serial port will be closed.

```python
with ThrusterController('/dev/ttyUSB0', num_thrusters=6) as tc:
    tc.arm()
    tc.set_all_thrust([0.5] * 6)
    raise RuntimeError("something went wrong")
# emergency_stop() + disconnect() are still called here
```

---

### 7.17 `__repr__`

```python
def __repr__(self) -> str
```

**Returns:** A summary string showing port, thruster count, and current state flags.

**Example:**
```
ThrusterController(port='/dev/ttyUSB0', n=6, connected=True, armed=True, estop=False)
```

---

## 8. Internal Methods

These are prefixed with `_` and are not part of the public API. Documented here for contributors and debugging.

---

### 8.1 `_thrust_to_pwm`

```python
def _thrust_to_pwm(self, thrust: float) -> int
```

Converts normalised thrust to PWM microseconds. Pure calculation — no side effects, no I/O.

**Formula:**
```python
if thrust >= 0:
    pwm = pwm_neutral + thrust * (pwm_max - pwm_neutral)
else:
    pwm = pwm_neutral + thrust * (pwm_neutral - pwm_min)
return int(round(pwm))
```

The piecewise form handles asymmetric ESC ranges. For the symmetric T200 range (400 μs either side), this simplifies to `1500 + thrust × 400`.

`round()` is used (not `int()`) to avoid systematic bias — truncation would bias all fractional values toward neutral.

---

### 8.2 `_pwm_to_thrust`

```python
def _pwm_to_thrust(self, pwm_us: int) -> float
```

Inverse of `_thrust_to_pwm`. Converts a PWM value back to `[−1.0, 1.0]`.

Used by `get_thrust_state()` to provide human-readable state.

---

### 8.3 `_send_bulk_raw`

```python
def _send_bulk_raw(self, pwm_values: list[int], command: Command) -> None
```

Build and transmit a bulk packet without checking the armed state.

**Why it exists:** `arm()`, `disarm()`, and `set_all_pwm()` all need to send bulk packets, but `arm()` and `disarm()` cannot call `_require_armed()` (they run before/after arming). This method is the shared implementation that all three delegate to.

---

### 8.4 `_serial_write`

```python
def _serial_write(self, packet: bytes) -> None
```

Thread-safe serial write. Every public method that sends data calls this.

**What it does:**
1. Acquires `_serial_lock`.
2. Checks `_serial` is not None and port is open.
3. Calls `_serial.write(packet)`.
4. Calls `_serial.flush()` to bypass OS buffering.
5. Logs at TRACE level (very verbose — shows hex dump of every packet).
6. Releases lock.

**Why `flush()`:** Without it, the OS may buffer small writes and delay them up to the serial FIFO fill threshold. At 115200 baud, a 6-byte packet takes ~520 μs to transmit. Buffering can add >1 ms of jitter, which matters at 100 Hz control loops.

**Raises:** `SerialCommError` wrapping `serial.SerialException`.

---

### 8.5 `_validate_thruster_id`

```python
def _validate_thruster_id(self, thruster_id: int) -> None
```

Raises `ValidationError` if:
- `thruster_id` is not an `int`.
- `thruster_id` is outside `[0, num_thrusters − 1]`.

---

### 8.6 `_validate_pwm`

```python
def _validate_pwm(self, pwm_us: int | float) -> int
```

**Returns:** `pwm_us` cast to `int`.

Raises `ValidationError` if:
- Not numeric.
- Outside `[pwm_min, pwm_max]`.

**Deliberately does NOT clamp.** Silent clamping hides bugs in calling code (e.g. a mixer that produces 2000 μs). Raising ensures the problem is visible.

---

### 8.7 `_validate_thrust`

```python
def _validate_thrust(self, thrust: float) -> float
```

**Returns:** `thrust` as `float`.

Raises `ValidationError` if:
- Not numeric.
- Outside `[−1.0, 1.0]`.

---

### 8.8 `_require_connected`

```python
def _require_connected(self) -> None
```

Raises `SerialCommError("Not connected")` if `_is_connected` is False.

Called at the start of any method that needs the serial port.

---

### 8.9 `_require_armed`

```python
def _require_armed(self) -> None
```

Validates that the controller is ready to accept thrust commands. Checks in order:

1. `_require_connected()` — port must be open.
2. `_estop_active` — raises `NotArmedError` if True (with estop message).
3. `_is_armed` — raises `NotArmedError` if False (with arm message).

Called at the start of every public thrust method.

---

## 9. Module-Level Functions

These are pure functions (no class state, no side effects except for `_build_*` functions which construct bytes). They are prefixed with `_` but documented here for contributors.

---

### 9.1 `_xor_checksum`

```python
def _xor_checksum(data: bytes) -> int
```

Compute the XOR checksum of all bytes in `data`.

**Implementation:**
```python
return reduce(xor, data, 0)
```

Uses `functools.reduce` with `operator.xor`. The initial accumulator is 0 (XOR identity). Iterates once over `data` — O(N).

**Args:** `data` — the bytes to checksum (typically command byte + payload, not including start or checksum).

**Returns:** `int` in `[0, 255]`.

---

### 9.2 `_build_single_packet`

```python
def _build_single_packet(thruster_id: int, pwm_us: int) -> bytes
```

Build a 6-byte SET_SINGLE packet.

**Wire layout:**
```
[0xAA][0x01][thruster_id: u8][pwm_us: u16 big-endian][checksum: u8]
```

**Construction:**
```python
payload  = struct.pack('>BBH', Command.SET_SINGLE, thruster_id, pwm_us)
checksum = _xor_checksum(payload)
return bytes([PACKET_START]) + payload + bytes([checksum])
```

`struct.pack('>BBH', ...)`:
- `>` = big-endian byte order
- `B` = unsigned 8-bit (command byte)
- `B` = unsigned 8-bit (thruster_id)
- `H` = unsigned 16-bit (PWM value, 2 bytes)

**Returns:** 6-byte `bytes` object.

---

### 9.3 `_build_bulk_packet`

```python
def _build_bulk_packet(pwm_values: list[int], command: Command) -> bytes
```

Build a variable-length SET_ALL or ARM packet.

**Wire layout:**
```
[0xAA][cmd: u8][N: u8][pwm_0: u16 BE]...[pwm_N-1: u16 BE][checksum: u8]
```

**Construction:**
```python
header   = struct.pack('>BB', int(command), n)
pwm_buf  = struct.pack(f'>{n}H', *pwm_values)
payload  = header + pwm_buf
checksum = _xor_checksum(payload)
return bytes([PACKET_START]) + payload + bytes([checksum])
```

`f'>{n}H'` creates a format string for N big-endian uint16 values. `*pwm_values` unpacks the list as positional arguments to `struct.pack`.

**Total size:** `4 + 2×N` bytes.

**Returns:** `bytes` object.

---

### 9.4 `_build_estop_packet`

```python
def _build_estop_packet() -> bytes
```

Build the 3-byte ESTOP packet.

**Wire layout:**
```
[0xAA][0x03][0x03]
  ↑           ↑
start    checksum = XOR(0x03) = 0x03
```

The checksum of a single byte is that byte itself (XOR with 0 = value). So the ESTOP packet is always `b'\xAA\x03\x03'` — a fixed constant.

**Returns:** `b'\xAA\x03\x03'` (3 bytes).

---

## 10. Example Functions

These run when the file is executed directly (`python thruster_controller.py`). Each demonstrates a specific use pattern.

---

### 10.1 `example_context_manager`

```python
def example_context_manager() -> None
```

**Demonstrates:** Recommended usage pattern with context manager.

**Key points:**
- `with ThrusterController(...) as tc:` calls `connect()` on enter, `emergency_stop()` + `disconnect()` on exit.
- `arm()` must be called explicitly inside the block.
- Shows both `set_thrust()` (single) and `set_all_thrust()` (bulk).
- Shows `set_pwm()` for direct μs control.
- Shows reading back state with `get_pwm_state()` and `get_thrust_state()`.

---

### 10.2 `example_emergency_stop`

```python
def example_emergency_stop() -> None
```

**Demonstrates:** Full emergency stop and recovery sequence.

**Key points:**
- Normal operation, then `emergency_stop()` is triggered.
- Comment shows that `set_thrust()` would raise `NotArmedError` after estop.
- `clear_estop()` + `arm()` resets to operational state.
- `finally` block ensures cleanup even if an exception occurs.

---

### 10.3 `example_error_handling`

```python
def example_error_handling() -> None
```

**Demonstrates:** How to catch each exception type.

**Errors shown:**
1. `SerialCommError` from calling `arm()` without connecting first.
2. `NotArmedError` from calling `set_thrust()` before arming.
3. `ValidationError` from an out-of-range thruster ID.
4. `ValidationError` from a PWM value above `pwm_max`.
5. `ValidationError` from a thrust value above 1.0.

---

### 10.4 `example_threading`

```python
def example_threading() -> None
```

**Demonstrates:** Thread-safe operation and cross-thread emergency stop.

**Architecture:**
- `control_loop()` thread: sends sinusoidal thrust commands at 50 Hz.
- `watchdog()` thread: waits 2 seconds then calls `emergency_stop()`.

**Key points:**
- `tc.estop_active` is checked at the top of each control loop iteration — allows the control thread to exit cleanly when estop is triggered externally.
- `emergency_stop()` is thread-safe — can be called from the watchdog while the control thread is mid-write.
- `stop_event` (a `threading.Event`) is used to signal the control loop to exit after estop.

---

## 11. Internal State Reference

| Attribute | Type | Description | Set by |
|---|---|---|---|
| `_pwm_state` | `list[int]` | Last commanded PWM for each thruster (μs). Initialised to neutral. | `set_pwm`, `set_all_pwm`, `disarm`, `emergency_stop` |
| `_serial` | `serial.Serial \| None` | Active pyserial handle, or `None` if disconnected. | `connect`, `disconnect` |
| `_is_connected` | `bool` | True if serial port is open. | `connect`, `disconnect` |
| `_is_armed` | `bool` | True if ESC arming complete and estop not active. | `arm`, `disarm`, `emergency_stop` |
| `_estop_active` | `bool` | True after `emergency_stop()`, until `clear_estop()`. | `emergency_stop`, `clear_estop`, `arm` |
| `_serial_lock` | `threading.Lock` | Mutex for `serial.write()`. One write at a time. | Created in `__init__` |

---

## 12. Threading Model

```
Thread A (control loop)          Thread B (watchdog / UI)
────────────────────────         ──────────────────────────
set_all_thrust(...)              emergency_stop()
  └─ _require_armed()              ├─ _estop_active = True   ← GIL-atomic
  └─ _validate_thrust(...)         ├─ _is_armed = False
  └─ _serial_write()               └─ acquire _serial_lock
       └─ acquire _serial_lock          └─ write ESTOP packet
            [waiting...]                └─ flush()
            (estop flag set while        └─ release lock
            waiting for lock)
       └─ lock acquired — but
          _estop_active is True
          (wait... actually no:
          _require_armed was called
          BEFORE the lock — so
          Thread A proceeds to write
          its command, then Thread B
          writes ESTOP after)
```

**Worst-case ordering:** Thread A's thrust command arrives at the Arduino immediately before the ESTOP packet. Both are executed in sequence by the Arduino. The thrust runs for at most one Arduino servo update cycle (~20 ms at 50 Hz) before ESTOP overrides it.

**If this 20 ms is unacceptable:** A higher-priority serial interrupt on the Arduino can process ESTOP out-of-order, or a dedicated ESTOP GPIO line (not via serial) can provide sub-millisecond hardware stop.

---

## 13. Error Reference

| Exception | Raised by | Condition | Resolution |
|---|---|---|---|
| `ValidationError` | `__init__` | `num_thrusters` outside `[1, 8]` | Pass a valid count |
| `ValidationError` | `__init__` | PWM range invalid (`min ≥ neutral` or `neutral ≥ max`) | Use `1100 < 1500 < 1900` |
| `SerialCommError` | `connect` | Port not found or permission denied | Check port path, `ls /dev/tty*`, add user to `dialout` group on Linux |
| `SerialCommError` | `arm`, `set_*` | Not connected | Call `connect()` first |
| `SerialCommError` | `_serial_write` | Serial write fails mid-operation | Check cable, reconnect |
| `NotArmedError` | `set_*` | Not armed | Call `arm()` first |
| `NotArmedError` | `set_*` | Estop is active | Call `clear_estop()` then `arm()` |
| `ValidationError` | `set_pwm` | `thruster_id` out of `[0, n−1]` | Use valid 0-indexed ID |
| `ValidationError` | `set_pwm` | `pwm_us` outside `[1100, 1900]` | Use value in valid μs range |
| `ValidationError` | `set_thrust` | `thrust` outside `[−1.0, 1.0]` | Clamp thrust values before calling |
| `ValidationError` | `set_all_*` | Wrong sequence length | Pass exactly `num_thrusters` values |

---

## 14. Wiring and Setup Notes

### Serial port identification

| Platform | Typical port | How to find it |
|---|---|---|
| Linux | `/dev/ttyUSB0` or `/dev/ttyACM0` | `ls /dev/tty*` before/after plugging USB |
| Windows | `COM3`, `COM4`, etc. | Device Manager → Ports (COM & LPT) |
| macOS | `/dev/tty.usbserial-XXXX` | `ls /dev/tty.*` |

On Linux, the user must be in the `dialout` group:
```bash
sudo usermod -a -G dialout $USER
# log out and back in for this to take effect
```

### Arduino wiring

Each ESC signal wire connects to a separate PWM-capable Arduino pin. The Arduino sketch should:
1. Use the `Servo` library (or direct timer control) to generate PWM.
2. Listen on `Serial` at the matching baud rate.
3. Parse the packet protocol described in [Section 3](#3-serial-protocol).
4. On receiving ESTOP (`0xAA 0x03 0x03`), immediately call `servo.writeMicroseconds(1500)` for all servos.

### Baud rate selection

| Rate | Notes |
|---|---|
| 9600 | Too slow for 8-thruster SET_ALL at 100 Hz (each packet is 22 bytes = ~22 ms) |
| 57600 | Acceptable for 8 thrusters at ≤50 Hz |
| 115200 | **Recommended.** 8-thruster SET_ALL packet (22 bytes) takes ~1.9 ms at 115200 |
| 230400+ | Available on modern USB-serial chips. Overkill for 8 thrusters but useful if adding telemetry in the opposite direction |

### Packet rate vs. baud rate

At 115200 baud with 8 thrusters:
- SET_ALL packet size: `4 + 2×8 = 20 bytes`
- Bytes per second: `115200 / 10 bits = 11520 bytes/s` (10 bits per byte including start/stop)
- Max packet rate: `11520 / 20 = 576 packets/s`
- At 100 Hz control loop: `20 bytes × 100 = 2000 bytes/s` — only 17% of bandwidth used
