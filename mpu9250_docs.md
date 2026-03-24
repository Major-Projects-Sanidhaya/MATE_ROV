# MPU9250 IMU Driver — Complete Reference Documentation

**File:** `mpu9250.py`
**Purpose:** Read accelerometer, gyroscope, and magnetometer from the InvenSense MPU9250 over I2C.
**Dependencies:** Python 3.10+, smbus2, loguru

---

## Table of Contents

1. [High-Level Overview](#1-high-level-overview)
2. [Hardware Architecture](#2-hardware-architecture)
   - [MPU9250 Internal Structure](#21-mpu9250-internal-structure)
   - [I2C Bypass Mode](#22-i2c-bypass-mode)
   - [Register Addressing Model](#23-register-addressing-model)
3. [Data Flow: Raw Bits to SI Units](#3-data-flow-raw-bits-to-si-units)
   - [Reading 14 Bytes at Once](#31-reading-14-bytes-at-once)
   - [Big-Endian vs Little-Endian](#32-big-endian-vs-little-endian)
   - [Two's Complement Conversion](#33-twos-complement-conversion)
   - [Scale Factor Application](#34-scale-factor-application)
4. [Module Constants and Register Map](#4-module-constants-and-register-map)
   - [I2C Addresses](#41-i2c-addresses)
   - [MPU-6500 Registers](#42-mpu-6500-registers)
   - [AK8963 Registers](#43-ak8963-registers)
   - [AK8963 Mode Constants](#44-ak8963-mode-constants)
   - [Conversion Constants](#45-conversion-constants)
   - [I2C Retry Parameters](#46-i2c-retry-parameters)
5. [Enums](#5-enums)
   - [`AccelRange`](#51-accelrange)
   - [`GyroRange`](#52-gyrorange)
   - [`DLPFBandwidth`](#53-dlpfbandwidth)
6. [Scale Factor Tables](#6-scale-factor-tables)
7. [Data Structures](#7-data-structures)
   - [`IMUData`](#71-imudata)
   - [`CalibrationData`](#72-calibrationdata)
8. [Exception Hierarchy](#8-exception-hierarchy)
9. [Class: `MPU9250`](#9-class-mpu9250)
   - [State Machine](#91-state-machine)
   - [`__init__`](#92-__init__)
   - [`connect`](#93-connect)
   - [`disconnect`](#94-disconnect)
   - [`configure`](#95-configure)
   - [`calibrate_gyro_accel`](#96-calibrate_gyro_accel)
   - [`set_calibration`](#97-set_calibration)
   - [`reset_calibration`](#98-reset_calibration)
   - [`read`](#99-read)
   - [Properties](#910-properties)
   - [Context Manager](#911-context-manager)
   - [`__repr__`](#912-__repr__)
10. [Internal Methods](#10-internal-methods)
    - [`_init_magnetometer`](#101-_init_magnetometer)
    - [`_read_magnetometer`](#102-_read_magnetometer)
    - [`_write_reg`](#103-_write_reg)
    - [`_read_reg`](#104-_read_reg)
    - [`_read_block`](#105-_read_block)
    - [`_require_connected`](#106-_require_connected)
    - [`_require_configured`](#107-_require_configured)
11. [Example Functions](#11-example-functions)
    - [`example_basic_reading`](#111-example_basic_reading)
    - [`example_with_calibration`](#112-example_with_calibration)
    - [`example_100hz_loop`](#113-example_100hz_loop)
    - [`example_error_handling`](#114-example_error_handling)
12. [Internal State Reference](#12-internal-state-reference)
13. [Calibration Guide](#13-calibration-guide)
14. [Performance and Timing](#14-performance-and-timing)
15. [Error Reference](#15-error-reference)
16. [Raspberry Pi Setup](#16-raspberry-pi-setup)

---

## 1. High-Level Overview

The MPU9250 driver reads 9 axes of inertial measurement data over I2C and converts them to SI units:

```
MPU9250 Hardware               Driver                    Your ROV code
──────────────────             ──────────────────────    ──────────────────
Accelerometer (3-axis) ──►     raw int16 × scale    ──►  accel (m/s²)
Gyroscope (3-axis)     ──►     raw int16 × scale    ──►  gyro  (rad/s)
Magnetometer (3-axis)  ──►     raw int16 × 0.15     ──►  mag   (μT)
                               × factory_trim
                               − calibration bias
Temperature            ──►     raw / 333.87 + 21    ──►  temp  (°C)
```

A single call to `read()` returns an `IMUData` dataclass containing all of the above plus a timestamp. At 100 Hz, this is called every 10 ms.

---

## 2. Hardware Architecture

### 2.1 MPU9250 Internal Structure

The MPU9250 is a **System-in-Package (SiP)** — two separate chips bonded into one package:

```
┌─────────────────────────────────────────────────────┐
│                     MPU9250 SiP                      │
│                                                      │
│  ┌──────────────────────┐   ┌──────────────────┐    │
│  │      MPU-6500         │   │     AK8963        │    │
│  │  (accel + gyro)       │   │  (magnetometer)   │    │
│  │  I2C addr: 0x68/0x69  │   │  I2C addr: 0x0C   │    │
│  │                       │   │                  │    │
│  │  Auxiliary I2C master ├───┤  Internal I2C    │    │
│  │  (can poll AK8963)    │   │  slave port      │    │
│  └──────────┬────────────┘   └──────────────────┘    │
│             │                                        │
└─────────────┼────────────────────────────────────────┘
              │ External I2C (SDA, SCL) to Raspberry Pi
```

The AK8963 is physically connected to the MPU-6500's auxiliary I2C bus. There are two methods to access it:

| Method | Description | Complexity |
|---|---|---|
| **I2C Master Mode** | MPU-6500 polls AK8963 automatically and places its data in "external sensor" registers (0x49–0x60) | Complex — requires configuring slave registers |
| **Bypass Mode** *(used here)* | The auxiliary I2C bus is bridged to the external pins, making AK8963 directly addressable at 0x0C | Simple — just two register writes |

### 2.2 I2C Bypass Mode

Bypass mode is enabled with two register writes:

```
Step 1: USER_CTRL (0x6A) — clear bit 5 (I2C_MST_EN)
        Disables the MPU-6500's internal I2C master so it doesn't drive the bus.
        Write: 0x00

Step 2: INT_PIN_CFG (0x37) — set bit 1 (BYPASS_EN)
        Bridges the internal AK8963 I2C bus to the external SDA/SCL pins.
        Write: 0x02
```

After this, the Raspberry Pi can address both 0x68 (MPU-6500) and 0x0C (AK8963) on the same I2C bus.

**Verification:** Run `i2cdetect -y 1` — you should see both 0x68 and 0x0c.

### 2.3 Register Addressing Model

All registers are **8-bit addressed** (256 possible registers per device). Multi-byte values span consecutive register addresses. The I2C protocol supports a "register pointer auto-increment" mode where after the first register address, the device increments the pointer on each successive byte read — this enables single-transaction burst reads.

---

## 3. Data Flow: Raw Bits to SI Units

### 3.1 Reading 14 Bytes at Once

The accelerometer, temperature, and gyroscope data registers are contiguous in memory:

```
Register  0x3B: ACCEL_XOUT_H  ─┐
Register  0x3C: ACCEL_XOUT_L  ─┘ accel X (int16 big-endian)
Register  0x3D: ACCEL_YOUT_H  ─┐
Register  0x3E: ACCEL_YOUT_L  ─┘ accel Y
Register  0x3F: ACCEL_ZOUT_H  ─┐
Register  0x40: ACCEL_ZOUT_L  ─┘ accel Z
Register  0x41: TEMP_OUT_H    ─┐
Register  0x42: TEMP_OUT_L    ─┘ temperature (int16 big-endian)
Register  0x43: GYRO_XOUT_H   ─┐
Register  0x44: GYRO_XOUT_L   ─┘ gyro X
Register  0x45: GYRO_YOUT_H   ─┐
Register  0x46: GYRO_YOUT_L   ─┘ gyro Y
Register  0x47: GYRO_ZOUT_H   ─┐
Register  0x48: GYRO_ZOUT_L   ─┘ gyro Z
```

A single `read_i2c_block_data(0x68, 0x3B, 14)` reads all 14 bytes in one I2C transaction. This is better than 7 separate 2-byte reads because:
- All values are captured at the same hardware timestamp (no inter-read skew).
- Only one I2C START/STOP overhead instead of seven.
- Less CPU time spent in I2C kernel driver calls.

### 3.2 Big-Endian vs Little-Endian

**MPU-6500 (accel + gyro):** Big-endian — high byte first.
```
Byte 0: 0x06  (high byte)
Byte 1: 0x72  (low byte)
Combined: 0x0672 = 1650 (decimal)
```

**AK8963 (magnetometer):** Little-endian — low byte first.
```
Byte 0: 0x72  (low byte)
Byte 1: 0x06  (high byte)
Combined: 0x0672 = 1650 (decimal)  ← same value, different byte order
```

The driver uses `struct.unpack` to handle this:
```python
# MPU-6500 (7 big-endian int16 values from 14 bytes)
ax, ay, az, t, gx, gy, gz = struct.unpack('>7h', bytes(raw_14_bytes))

# AK8963 (3 little-endian int16 values from 6 bytes)
mx, my, mz = struct.unpack('<3h', bytes(raw_6_bytes))
```

The format strings:
- `>` = big-endian, `<` = little-endian
- `h` = signed 16-bit integer (2 bytes)
- `7h` = seven consecutive signed 16-bit integers

### 3.3 Two's Complement Conversion

The raw int16 from `struct.unpack('>h', ...)` is already a Python signed integer — no manual conversion needed. `struct` handles the sign extension automatically:
- `0x0672` = +1650
- `0xFF8E` = −114 (two's complement)

If you were doing this manually: if `raw > 32767`, subtract 65536.

### 3.4 Scale Factor Application

```
raw_value (int16) × scale_factor → physical_value (SI unit)
```

**Accelerometer (±8g example):**
```
Full scale = ±8g = ±8 × 9.80665 m/s²
Max raw value = ±32767
Scale factor = (8 × 9.80665) / 32768 = 0.002394927 m/s²/LSB

Example: raw = +4096 → 4096 × 0.002394927 = +9.807 m/s² ≈ 1g ✓
```

**Gyroscope (±1000°/s example):**
```
Full scale = ±1000°/s = ±17.453 rad/s
Max raw value = ±32767
Scale factor = (1000 / 32768) × (π / 180) = 5.326 × 10⁻⁴ rad/s/LSB

Example: raw = +32768 → wraps to full scale → +17.453 rad/s
```

**Magnetometer (16-bit mode):**
```
Raw → physical = raw × 0.15 μT/LSB × factory_sensitivity_adj
Factory adj ≈ 0.95–1.05 (per-axis, from Fuse ROM)
```

**Temperature:**
```
°C = raw / 333.87 + 21.0
At 25°C: raw ≈ 1334 LSB
```

---

## 4. Module Constants and Register Map

### 4.1 I2C Addresses

| Constant | Value | Description |
|---|---|---|
| `MPU9250_ADDR_LOW` | `0x68` | Default address (AD0 pin = GND) |
| `MPU9250_ADDR_HIGH` | `0x69` | Alternate address (AD0 pin = 3.3V). Use when two MPU9250s share a bus. |
| `AK8963_ADDR` | `0x0C` | Fixed magnetometer address — cannot be changed. |

### 4.2 MPU-6500 Registers

| Constant | Address | Description |
|---|---|---|
| `_SMPLRT_DIV` | `0x19` | Sample rate divider. Output rate = 1000 / (1 + value) Hz when DLPF enabled. |
| `_CONFIG` | `0x1A` | Bits [2:0]: DLPF_CFG. Bits [5:3]: EXT_SYNC_SET (unused here). |
| `_GYRO_CONFIG` | `0x1B` | Bits [4:3]: full-scale range. Bits [2:0]: self-test (set 0). |
| `_ACCEL_CONFIG` | `0x1C` | Bits [4:3]: full-scale range. Bits [2:0]: self-test (set 0). |
| `_ACCEL_CONFIG2` | `0x1D` | Bits [2:0]: accel DLPF. Bit [3]: ACCEL_FCHOICE_B (0 = enable DLPF). |
| `_INT_PIN_CFG` | `0x37` | Bit [1]: BYPASS_EN. Set to 1 to expose AK8963 on main bus. |
| `_USER_CTRL` | `0x6A` | Bit [5]: I2C_MST_EN. Clear to 0 when using bypass mode. |
| `_PWR_MGMT_1` | `0x6B` | Bit [7]: reset. Bit [6]: sleep. Bits [2:0]: clock source. |
| `_PWR_MGMT_2` | `0x6C` | Bits [5:3]: disable accel axes. Bits [2:0]: disable gyro axes. `0x00` = all on. |
| `_ACCEL_XOUT_H` | `0x3B` | First byte of the 14-byte accel+temp+gyro data block. |
| `_WHO_AM_I` | `0x75` | Device ID. MPU9250 → `0x71`. MPU9255 → `0x73`. |

### 4.3 AK8963 Registers

| Constant | Address | Description |
|---|---|---|
| `_AK_WHO_AM_I` | `0x00` | Device ID. Should return `0x48`. |
| `_AK_ST1` | `0x02` | Status 1. Bit [0]: DRDY (data ready). Bit [1]: DOR (data overrun). |
| `_AK_XOUT_L` | `0x03` | First byte of 7-byte data block: `MX_L, MX_H, MY_L, MY_H, MZ_L, MZ_H, ST2`. |
| `_AK_ST2` | `0x09` | Status 2. Bit [3]: HOFL (overflow). **Must be read** to unlock next measurement. |
| `_AK_CNTL1` | `0x0A` | Bits [3:0]: mode. Bit [4]: output resolution (0=14-bit, 1=16-bit). |
| `_AK_CNTL2` | `0x0B` | Bit [0]: SRST (soft reset). |
| `_AK_ASAX` | `0x10` | Sensitivity adjustment X (Fuse ROM — factory programmed, read-only). |
| `_AK_ASAY` | `0x11` | Sensitivity adjustment Y. |
| `_AK_ASAZ` | `0x12` | Sensitivity adjustment Z. |

### 4.4 AK8963 Mode Constants

| Constant | Value | Description |
|---|---|---|
| `_AK_MODE_POWER_DOWN` | `0x00` | No measurement. Low current. |
| `_AK_MODE_SINGLE` | `0x01` | One measurement, then auto power-down. |
| `_AK_MODE_CONT1` | `0x02` | Continuous measurement at 8 Hz. |
| `_AK_MODE_CONT2` | `0x06` | Continuous measurement at 100 Hz. |
| `_AK_MODE_FUSE_ROM` | `0x0F` | Read factory sensitivity registers (ASAX/Y/Z). |
| `_AK_OUTPUT_16BIT` | `0x10` | Bit 4 of CNTL1 — enables 16-bit output (0.15 μT/LSB). |
| `_AK_MODE_16BIT_100HZ` | `0x16` | Combined: 16-bit + 100 Hz continuous. `0x06 | 0x10`. Used in `configure()`. |

### 4.5 Conversion Constants

| Constant | Value | Description |
|---|---|---|
| `_TEMP_SENSITIVITY` | `333.87` | LSB per °C. From MPU9250 datasheet section 4.18. |
| `_TEMP_OFFSET` | `21.0` | °C at raw = 0. |
| `_MAG_RESOLUTION` | `0.15` | μT per LSB in 16-bit mode (before factory sensitivity correction). |

### 4.6 I2C Retry Parameters

| Constant | Value | Description |
|---|---|---|
| `_I2C_MAX_RETRIES` | `3` | Number of attempts before raising `IMUI2CError`. |
| `_I2C_RETRY_DELAY` | `0.005` s | Base delay between retries. Doubles each attempt (exponential backoff). |

---

## 5. Enums

### 5.1 `AccelRange`

```python
class AccelRange(IntEnum):
    G2  = 0b00    # ±2g  — 16384 LSB/g
    G4  = 0b01    # ±4g  — 8192  LSB/g
    G8  = 0b10    # ±8g  — 4096  LSB/g  ← default
    G16 = 0b11    # ±16g — 2048  LSB/g
```

The integer value (0–3) is shifted left 3 bits and written to `ACCEL_CONFIG` register bits [4:3]:
```python
self._write_reg(address, _ACCEL_CONFIG, int(accel_range) << 3)
# G8 (0b10) → 0b00010000 = 0x10
```

**Choosing a range:**
- `G2`: Maximum resolution (0.5985 mm/s² per bit). Only useful for precision levelling or seismic measurement. Normal ROV acceleration will clip.
- `G8`: Handles ~8× gravity of acceleration — enough for thruster thrust and moderate impacts.
- `G16`: Use only if expecting hard collisions or drops.

### 5.2 `GyroRange`

```python
class GyroRange(IntEnum):
    DPS250  = 0b00    # ±250  °/s
    DPS500  = 0b01    # ±500  °/s
    DPS1000 = 0b10    # ±1000 °/s  ← default
    DPS2000 = 0b11    # ±2000 °/s
```

Written to `GYRO_CONFIG` bits [4:3] with the same shift pattern.

**Choosing a range:**
- `DPS250`: 1.332 × 10⁻⁴ rad/s per LSB — best precision. Max rotation: ~2.75 Hz (165 RPM). Adequate for slow, precision ROV yaw control.
- `DPS1000`: Handles up to ~11 Hz (660 RPM) rotation. Covers aggressive yaw thruster commands.
- `DPS2000`: For aerial or fast-spinning platforms. More noise per bit for slow ROV movement.

### 5.3 `DLPFBandwidth`

```python
class DLPFBandwidth(IntEnum):
    HZ_250 = 0    # DLPF off (8 kHz internal Fs)
    HZ_184 = 1
    HZ_92  = 2
    HZ_41  = 3    # ← default (good balance at 100 Hz output)
    HZ_20  = 4
    HZ_10  = 5
    HZ_5   = 6
```

Written to `CONFIG` register bits [2:0].

**Critical interaction with sample rate:**
When DLPF is 1–6, the internal gyro sample rate is 1 kHz. The SMPLRT_DIV register divides this:
```
output_rate = 1000 / (1 + SMPLRT_DIV)
For 100 Hz: SMPLRT_DIV = 9
```

**Choosing a bandwidth:**
The DLPF cutoff should be at most half the output rate (Nyquist limit). At 100 Hz output:
- `HZ_41` is the recommended default — removes vibration above 41 Hz, below the 50 Hz Nyquist limit.
- `HZ_20` or lower: More filtering, but adds group delay (signal lags behind reality). At 20 Hz: ~8.5 ms delay. At 5 Hz: ~33 ms delay.
- `HZ_184`: Minimal filtering — only use with clean sensors or when detecting fast transients.

---

## 6. Scale Factor Tables

```python
_ACCEL_SCALE: dict[AccelRange, float] = {
    AccelRange.G2:  9.80665 / 16384.0,   # 5.985e-4 m/s² per LSB
    AccelRange.G4:  9.80665 / 8192.0,    # 1.197e-3 m/s² per LSB
    AccelRange.G8:  9.80665 / 4096.0,    # 2.394e-3 m/s² per LSB
    AccelRange.G16: 9.80665 / 2048.0,    # 4.788e-3 m/s² per LSB
}

_GYRO_SCALE: dict[GyroRange, float] = {
    GyroRange.DPS250:  math.radians(250.0  / 32768.0),   # 1.332e-4 rad/s per LSB
    GyroRange.DPS500:  math.radians(500.0  / 32768.0),   # 2.665e-4 rad/s per LSB
    GyroRange.DPS1000: math.radians(1000.0 / 32768.0),   # 5.326e-4 rad/s per LSB
    GyroRange.DPS2000: math.radians(2000.0 / 32768.0),   # 1.065e-3 rad/s per LSB
}
```

These are computed once at module load time and looked up by range during `__init__`. Using `math.radians` is equivalent to multiplying by `π/180` but is more readable and avoids a floating-point constant.

---

## 7. Data Structures

### 7.1 `IMUData`

```python
@dataclass
class IMUData:
    timestamp:   float   # time.monotonic() seconds
    accel_x:     float   # m/s²
    accel_y:     float   # m/s²
    accel_z:     float   # m/s²  (includes gravity)
    gyro_x:      float   # rad/s
    gyro_y:      float   # rad/s
    gyro_z:      float   # rad/s
    mag_x:       float   # μT
    mag_y:       float   # μT
    mag_z:       float   # μT
    temperature: float   # °C
    mag_valid:   bool    # False if AK8963 data not ready or overflow
```

#### Field details

**`timestamp`:** `time.monotonic()` — a monotonically increasing clock that never jumps backward (unlike `time.time()` which adjusts for NTP). Use it to compute `dt` between samples:
```python
prev = imu.read()
# ... wait ...
curr = imu.read()
dt = curr.timestamp - prev.timestamp  # always positive, never discontinuous
```

**`accel_z` and gravity:** The accelerometer measures **specific force**, not pure acceleration. When the sensor is stationary on a flat surface (chip face up), `accel_z` ≈ +9.807 m/s². This is because gravity is always acting, and the chip's suspension resists it. To get true linear acceleration, subtract gravity after determining the sensor's orientation (e.g. via a quaternion filter).

**`mag_valid`:** Set to `False` in two situations:
1. DRDY (data ready) bit in ST1 was 0 — AK8963 hasn't produced a new sample yet. This can happen if `read()` is called faster than 100 Hz (the mag update rate), or on the very first call before the first mag sample is available.
2. HOFL (overflow) bit in ST2 was 1 — the magnetic field was too strong for the sensor range (>4912 μT). In normal Earth-strength magnetic fields this should never occur. If it does, check for nearby strong magnets or motors.

**Coordinate system:** Follows the MPU9250 package markings. When the chip is face-up on a horizontal surface with the X axis pointing away from you:
- X = forward (roll axis)
- Y = left (pitch axis)
- Z = up (yaw axis), right-hand rule

The magnetometer axes are **not aligned** with the accel/gyro axes. The AK8963 datasheet shows the offset. For fusion algorithms (e.g. Madgwick filter), the magnetometer axes must be remapped to align with the accel/gyro reference frame.

### 7.2 `CalibrationData`

```python
@dataclass
class CalibrationData:
    accel_bias_x:    float = 0.0   # m/s²
    accel_bias_y:    float = 0.0   # m/s²
    accel_bias_z:    float = 0.0   # m/s²
    gyro_bias_x:     float = 0.0   # rad/s
    gyro_bias_y:     float = 0.0   # rad/s
    gyro_bias_z:     float = 0.0   # rad/s
    mag_hard_iron_x: float = 0.0   # μT
    mag_hard_iron_y: float = 0.0   # μT
    mag_hard_iron_z: float = 0.0   # μT
```

All fields default to 0.0, so a fresh `CalibrationData()` is equivalent to "no calibration." The biases are subtracted in `read()`:
```python
accel_x = raw_accel_x * scale - calibration.accel_bias_x
```

**Gyro bias:** A constant angular rate offset that exists at rest due to manufacturing imperfections and temperature drift. Typical values: ±0.05 rad/s (±3°/s). This causes heading to drift over time if not corrected.

**Accel bias:** Offset in the accelerometer outputs. For X and Y axes, the bias is subtracted directly. For Z, the expected value at rest is +9.80665 m/s² (gravity), so the bias is computed as `mean_Z - 9.80665`.

**Mag hard-iron offset:** Caused by nearby permanent magnets (motor magnets, speaker, battery cells) creating a constant magnetic field that offsets all readings. Manifests as an offset circle instead of a centred circle when the sensor is rotated 360°.

---

## 8. Exception Hierarchy

```
IMUError (base)
├── IMUNotFoundError       — WHO_AM_I check failed (wrong device or address)
├── IMUNotInitialisedError — called read() before configure()
└── IMUI2CError            — I2C transaction failed after retries
```

Catch the base class to handle any IMU error:
```python
try:
    data = imu.read()
except IMUError as exc:
    logger.error("IMU failed: {}", exc)
    emergency_stop()
```

Or catch specific types:
```python
except IMUI2CError:
    # Bus error — try to reconnect
except IMUNotInitialisedError:
    # Logic error in code — should not happen at runtime
```

---

## 9. Class: `MPU9250`

### 9.1 State Machine

```
┌──────────────────┐
│  UNCONFIGURED    │  ← initial state after __init__()
│  _bus = None     │
│  _is_configured  │
│  = False         │
└────────┬─────────┘
         │ connect()
         │ - opens SMBus
         │ - verifies WHO_AM_I
         ▼
┌──────────────────┐
│   CONNECTED      │
│  _bus = SMBus()  │
│  _is_configured  │
│  = False         │
└────────┬─────────┘
         │ configure()
         │ - resets MPU9250
         │ - sets ranges and DLPF
         │ - initialises AK8963
         ▼
┌──────────────────┐
│   CONFIGURED     │  ← read() is now valid
│  _bus = SMBus()  │
│  _is_configured  │
│  = True          │
└────────┬─────────┘
         │ disconnect()
         │ - closes SMBus
         │ - sets _is_configured = False
         ▼
┌──────────────────┐
│  UNCONFIGURED    │
└──────────────────┘
```

---

### 9.2 `__init__`

```python
MPU9250(
    bus_number:     int           = 1,
    address:        int           = 0x68,
    accel_range:    AccelRange    = AccelRange.G8,
    gyro_range:     GyroRange     = GyroRange.DPS1000,
    dlpf_bandwidth: DLPFBandwidth = DLPFBandwidth.HZ_41,
    sample_rate_hz: int           = 100,
) -> None
```

Stores configuration. Does **not** open I2C, reset the sensor, or touch any hardware.

#### Parameters

| Parameter | Type | Default | Description |
|---|---|---|---|
| `bus_number` | `int` | `1` | Linux I2C bus number. Raspberry Pi 3/4/5: bus 1 (`/dev/i2c-1`). Pi Zero: also bus 1. Desktop Ubuntu: depends on USB-I2C adapter. |
| `address` | `int` | `0x68` | MPU9250 I2C address. `0x68` = AD0 low (default). `0x69` = AD0 high (two sensors on one bus). |
| `accel_range` | `AccelRange` | `G8` | Accelerometer full-scale range. ±8g handles typical ROV dynamics. |
| `gyro_range` | `GyroRange` | `DPS1000` | Gyroscope full-scale range. ±1000°/s covers aggressive ROV yaw. |
| `dlpf_bandwidth` | `DLPFBandwidth` | `HZ_41` | Low-pass filter cutoff for gyro and temperature. 41 Hz is a good balance at 100 Hz output. |
| `sample_rate_hz` | `int` | `100` | Output sample rate in Hz. Sets `SMPLRT_DIV = (1000 / rate) − 1`. Must be in [1, 1000]. |

#### Computed on construction

| Internal attribute | Formula | Description |
|---|---|---|
| `_accel_scale` | `_ACCEL_SCALE[accel_range]` | Scale factor m/s² per LSB |
| `_gyro_scale` | `_GYRO_SCALE[gyro_range]` | Scale factor rad/s per LSB |
| `_smplrt_div` | `(1000 // sample_rate_hz) - 1` | Register value for SMPLRT_DIV |

#### Raises

| Exception | Condition |
|---|---|
| `ValueError` | `sample_rate_hz` outside [1, 1000] |

---

### 9.3 `connect`

```python
def connect(self) -> None
```

Open the I2C bus and confirm the MPU9250 is present.

#### What it does

1. Calls `SMBus(bus_number)` — opens `/dev/i2c-{bus_number}`.
2. Reads `WHO_AM_I` register at `0x75`.
3. Checks value against `0x71` (MPU9250) and `0x73` (MPU9255). Raises `IMUNotFoundError` if neither.
4. Sets `self._bus = SMBus(...)`.

#### State transition

`UNCONFIGURED → CONNECTED`

#### Raises

| Exception | Condition |
|---|---|
| `IMUI2CError` | Cannot open `/dev/i2c-{N}` (wrong number, permissions, hardware fault) |
| `IMUNotFoundError` | `WHO_AM_I` returned unexpected value |

#### Notes

- Idempotent: calling `connect()` again when already connected logs a warning and returns.
- After opening the bus, a short delay may be needed if the Arduino reset when the Pi connected (USB-serial). For I2C directly, no delay is needed.

---

### 9.4 `disconnect`

```python
def disconnect(self) -> None
```

Close the I2C bus. Safe to call multiple times.

#### What it does

1. Calls `self._bus.close()` if the bus is open.
2. Sets `_bus = None`, `_is_configured = False`.

Does **not** put the sensor into sleep mode. The sensor continues running on its own until powered off or reconfigured.

---

### 9.5 `configure`

```python
def configure(self) -> None
```

Full 13-step initialisation sequence. Blocks for ~250 ms due to reset and AK8963 delays.

#### Complete step-by-step sequence

| Step | Register | Value | What it does |
|---|---|---|---|
| 1 | `PWR_MGMT_1` (0x6B) | `0x80` | Set H_RESET bit — full device reset, all registers to default |
| — | — | sleep 100 ms | Wait for reset and oscillator to stabilise |
| 2 | `PWR_MGMT_1` (0x6B) | `0x01` | Wake from sleep. CLKSEL=001 = auto-select PLL (more stable than internal osc) |
| 3 | `PWR_MGMT_2` (0x6C) | `0x00` | Enable all 6 axes (accel X/Y/Z, gyro X/Y/Z) |
| 4 | `CONFIG` (0x1A) | dlpf enum value | Set gyro digital low-pass filter bandwidth |
| 5 | `SMPLRT_DIV` (0x19) | `(1000/rate)−1` | Set output sample rate divider |
| 6 | `GYRO_CONFIG` (0x1B) | `gyro_range << 3` | Set gyroscope full-scale range in bits [4:3] |
| 7 | `ACCEL_CONFIG` (0x1C) | `accel_range << 3` | Set accelerometer full-scale range in bits [4:3] |
| 8 | `ACCEL_CONFIG2` (0x1D) | dlpf enum value | Set accelerometer DLPF bandwidth |
| 9–13 | — | — | `_init_magnetometer()` (see below) |

#### Why `CLKSEL = 0x01`?

The internal 20 MHz RC oscillator (CLKSEL=0) has ±1% accuracy and temperature drift. The PLL (CLKSEL=1) locks to the gyroscope crystal, which is specified at ±50 ppm. At 100 Hz, this reduces timing jitter from 100 μs to 5 ns.

#### State transition

`CONNECTED → CONFIGURED`

#### Raises

| Exception | Condition |
|---|---|
| `IMUNotInitialisedError` | `connect()` not called |
| `IMUI2CError` | Any I2C write or read fails |
| `IMUNotFoundError` | AK8963 WHO_AM_I check fails |

---

### 9.6 `calibrate_gyro_accel`

```python
def calibrate_gyro_accel(
    self,
    num_samples:  int   = 500,
    sample_delay: float = 0.01,
) -> CalibrationData
```

Collect static sensor data to compute constant bias offsets for the gyroscope and accelerometer.

#### Preconditions (hardware)

- Sensor must be **stationary** — any vibration introduces noise that inflates the bias estimate.
- Sensor must be **level** with the Z axis pointing up — the algorithm expects `accel_z ≈ +9.807 m/s²`. If tilted, the X and Y accel biases will be wrong.
- Temperature should be close to the operating temperature — gyro bias has a temperature coefficient (~0.01 °/s/°C).

#### What it does

1. Temporarily replaces current calibration with zero (so raw values are collected).
2. Reads `num_samples` IMU samples spaced `sample_delay` seconds apart.
3. Computes mean of each axis.
4. Gyro bias = mean (should be 0 at rest).
5. Accel bias X/Y = mean (should be 0 at rest on level surface).
6. Accel bias Z = mean − 9.80665 (should be ≈0 deviation from gravity).
7. Preserves existing mag hard-iron calibration.
8. Stores and returns the new `CalibrationData`.

#### Parameters

| Parameter | Default | Description |
|---|---|---|
| `num_samples` | `500` | More samples = lower noise in the bias estimate. 500 samples ≈ 5 seconds at 100 Hz. |
| `sample_delay` | `0.01` s | Spacing between samples. Must be ≥ `1 / sample_rate_hz`. |

#### Returns

`CalibrationData` with gyro and accel bias fields populated. Also stored internally.

#### Raises

| Exception | Condition |
|---|---|
| `IMUNotInitialisedError` | `configure()` not called |
| `IMUI2CError` | I2C failure during collection |

---

### 9.7 `set_calibration`

```python
def set_calibration(self, cal: CalibrationData) -> None
```

Load a `CalibrationData` from an external source (file, config, previous session).

Immediately replaces the current calibration. No sensor reads are performed.

**Typical pattern:**
```python
import json

# Save after calibration
cal = imu.calibrate_gyro_accel()
with open('cal.json', 'w') as f:
    json.dump(vars(cal), f)

# Load on next run
with open('cal.json') as f:
    cal_dict = json.load(f)
imu.set_calibration(CalibrationData(**cal_dict))
```

---

### 9.8 `reset_calibration`

```python
def reset_calibration(self) -> None
```

Replace the current calibration with a zero `CalibrationData`. No I2C activity. Equivalent to `set_calibration(CalibrationData())`.

---

### 9.9 `read`

```python
def read(self) -> IMUData
```

Read one complete sample from all 9 axes, temperature, and timestamp.

#### What it does — step by step

**Step 1 — Timestamp**
```python
ts = time.monotonic()
```
Called before the I2C reads to capture the time the measurement was *requested*. The actual hardware capture happens ~50–200 μs later (I2C latency), but this is consistent and negligible at 100 Hz.

**Step 2 — Burst read 14 bytes from MPU-6500**
```python
raw = self._read_block(self.address, _ACCEL_XOUT_H, 14)
```
One I2C transaction reads all accel + temp + gyro data.

**Step 3 — Unpack to signed integers**
```python
ax_r, ay_r, az_r, t_r, gx_r, gy_r, gz_r = struct.unpack('>7h', bytes(raw))
```
`struct.unpack('>7h', ...)` interprets 14 bytes as 7 big-endian signed 16-bit integers. This is the idiomatic, zero-branch way to convert two's complement — no `if value > 32767` logic needed.

**Step 4 — Scale and subtract calibration**
```python
ax = ax_r * self._accel_scale - cal.accel_bias_x
gx = gx_r * self._gyro_scale  - cal.gyro_bias_x
```

**Step 5 — Temperature**
```python
temperature = t_r / 333.87 + 21.0
```

**Step 6 — Magnetometer**
```python
mag_x, mag_y, mag_z, mag_valid = self._read_magnetometer()
```
Separate I2C transaction with AK8963.

**Step 7 — Return IMUData**

#### Returns

`IMUData` dataclass. Always returns — never raises on stale or invalid mag data (sets `mag_valid=False` instead).

#### Raises

| Exception | Condition |
|---|---|
| `IMUNotInitialisedError` | `configure()` not called |
| `IMUI2CError` | I2C failure (after retries) |

---

### 9.10 Properties

#### `calibration`

```python
@property
def calibration(self) -> CalibrationData
```

Read-only access to the current `CalibrationData`. To modify, use `set_calibration()` or `reset_calibration()`.

---

### 9.11 Context Manager

```python
def __enter__(self) -> MPU9250   # calls connect()
def __exit__(...) -> bool        # calls disconnect(); returns False
```

Enables:
```python
with MPU9250(bus_number=1) as imu:
    imu.configure()
    data = imu.read()
# disconnect() called here even if exception occurred
```

`__exit__` returns `False` — exceptions propagate normally.

---

### 9.12 `__repr__`

```python
def __repr__(self) -> str
```

**Example:**
```
MPU9250(bus=1, addr=0x68, accel=G8, gyro=DPS1000, configured=True)
```

---

## 10. Internal Methods

### 10.1 `_init_magnetometer`

Called by `configure()`. Performs 6 sub-steps:

1. **Enable bypass mode:** `USER_CTRL = 0x00`, `INT_PIN_CFG = 0x02`
2. **Verify AK8963:** Read `WHO_AM_I` at 0x0C → must return `0x48`
3. **Soft reset:** `CNTL2 = 0x01`, sleep 100 ms
4. **Fuse ROM access mode:** `CNTL1 = 0x0F`, read ASA registers
5. **Compute sensitivity factors:**
   ```python
   adj = (ASA - 128) / 256.0 + 1.0
   ```
   Stored in `_mag_adj_x/y/z`. Typical range: 0.95–1.05.
6. **Start continuous measurement:** `CNTL1 = 0x16` (16-bit, 100 Hz)

**Why power down before setting mode?** The AK8963 datasheet requires transitioning through power-down mode when changing the operating mode. Writing the new mode directly from Fuse ROM mode may not work reliably.

---

### 10.2 `_read_magnetometer`

Returns `(mag_x, mag_y, mag_z, valid: bool)`.

**Execution path:**

```
Read ST1 register (0x02)
    │
    ├── DRDY bit (bit 0) = 0 → return (0, 0, 0, False)  [no new data]
    │
    └── DRDY = 1 → read 7 bytes from 0x03
             │
             └── Check ST2 (byte 6) bit 3 (HOFL)
                    │
                    ├── HOFL = 1 → overflow, return (0, 0, 0, False)
                    │
                    └── HOFL = 0 → unpack 3 little-endian int16
                                   apply: raw × 0.15 × adj − hard_iron_bias
                                   return (mx, my, mz, True)
```

**The ST2 read-to-unlock mechanism:** Reading ST2 is mandatory — it signals the AK8963 to release the data registers and begin sampling the next measurement. If ST2 is not read, the data registers are frozen and DRDY will never go high again. The 7-byte block read starting at 0x03 automatically reads ST2 as the last byte, satisfying this requirement.

---

### 10.3 `_write_reg`

```python
def _write_reg(self, device_addr: int, register: int, value: int) -> None
```

Write one byte to a register.

**Retry logic:**
```
Attempt 1: write
    ├── success → return
    └── OSError:
         Attempt 2: sleep 5 ms, write
             ├── success → return
             └── OSError:
                  Attempt 3: sleep 10 ms, write
                      ├── success → return
                      └── OSError → raise IMUI2CError
```

Exponential backoff: delay = `_I2C_RETRY_DELAY × 2^attempt = 5ms, 10ms, 20ms`.

Logs at TRACE level on success (very verbose, only visible when loguru level is TRACE).

---

### 10.4 `_read_reg`

```python
def _read_reg(self, device_addr: int, register: int) -> int
```

Read one byte. Same retry logic as `_write_reg`. Returns `int` in [0, 255].

---

### 10.5 `_read_block`

```python
def _read_block(self, device_addr: int, register: int, length: int) -> list[int]
```

Read `length` consecutive bytes via `read_i2c_block_data`.

**SMBus transaction generated:**
```
[START]
[ADDR | W]        ← write address to select register
[REG]             ← register address (auto-incremented on device)
[REPEATED-START]
[ADDR | R]        ← switch to read
[DATA_0]          ← device sends bytes
[DATA_1]
...
[DATA_{N-1}]
[STOP]
```

This is a **single atomic transaction** from the I2C bus master's perspective. All `length` bytes are captured at the same hardware moment — important for sensor data consistency.

**Limit:** `smbus2.read_i2c_block_data` supports up to 32 bytes per call. The 14-byte accel+temp+gyro read and 7-byte magnetometer read are both within this limit.

---

### 10.6 `_require_connected`

```python
def _require_connected(self) -> None
```

Raises `IMUNotInitialisedError("I2C bus not open — call connect() first")` if `self._bus is None`.

---

### 10.7 `_require_configured`

```python
def _require_configured(self) -> None
```

Calls `_require_connected()` then raises `IMUNotInitialisedError("Sensor not configured — call configure() first")` if `self._is_configured` is False.

Called at the start of `read()`, `calibrate_gyro_accel()`, and `set_calibration()`.

---

## 11. Example Functions

### 11.1 `example_basic_reading`

**Demonstrates:** Minimal usage with context manager.

Reads 10 samples at 100 Hz and logs all 9 axes + temperature + `mag_valid` flag.

**Output line format:**
```
t=123.456s | a=(+0.012, -0.003, +9.807) m/s² | g=(+0.0001, -0.0002, +0.0000) rad/s | m=(+22.4, -8.1, -42.3) μT | MAG OK
```

---

### 11.2 `example_with_calibration`

**Demonstrates:** Full calibration workflow.

1. `calibrate_gyro_accel(200 samples × 10 ms = 2 s)` — collect while stationary.
2. Log the computed biases.
3. Read one calibrated sample — `accel_z` should be close to +9.807 m/s².

**Expected output (flat sensor):**
```
Gyro  (rad/s): X=+0.000312  Y=-0.000089  Z=+0.000156
Accel (m/s²):  X=+0.003012  Y=-0.001230  Z=+0.004567
After calibration: accel=(+0.0000, +0.0000, +9.8069) m/s²
```

---

### 11.3 `example_100hz_loop`

**Demonstrates:** Timing-controlled 100 Hz control loop.

Runs 500 cycles, sleeping for the remainder of each 10 ms period. After completion, prints statistics:
- Mean `dt` between samples (should be ≈ 0.010 s)
- Standard deviation of `dt` (jitter, should be < 0.5 ms on a modern Pi)
- Jitter as a percentage of mean dt

**Comments show where PID controller calls go:**
```python
# pid_depth.compute(setpoint=target_depth, measurement=data.accel_z, dt=dt)
# pid_yaw.compute(setpoint=target_heading, measurement=data.gyro_z, dt=dt)
```

---

### 11.4 `example_error_handling`

**Demonstrates:** All three exception types.

1. `read()` before `connect()` → `IMUNotInitialisedError`
2. `connect()` on bus 99 → `IMUI2CError` (no such device)
3. `connect()` with wrong address 0x12 → `IMUI2CError` or `IMUNotFoundError`

---

## 12. Internal State Reference

| Attribute | Type | Initial | Description |
|---|---|---|---|
| `_bus` | `SMBus \| None` | `None` | Active smbus2 handle. `None` until `connect()`. |
| `_is_configured` | `bool` | `False` | Set True when `configure()` completes. Gate for `read()`. |
| `_calibration` | `CalibrationData` | all zeros | Current bias offsets, applied in `read()`. |
| `_mag_adj_x/y/z` | `float` | `1.0` | Factory sensitivity correction for each mag axis. Read from AK8963 Fuse ROM during `configure()`. |
| `_accel_scale` | `float` | from enum | m/s² per raw LSB. Computed once in `__init__`. |
| `_gyro_scale` | `float` | from enum | rad/s per raw LSB. Computed once in `__init__`. |
| `_smplrt_div` | `int` | from rate | SMPLRT_DIV register value. `(1000 // rate) - 1`. |

---

## 13. Calibration Guide

### Gyroscope calibration

The gyroscope has a **temperature-dependent bias** (zero-rate offset). A calibration collected at 20°C may be slightly off at 35°C (the operating temperature of a sealed ROV enclosure). Options:

1. **Calibrate warm:** Let the ROV run for 5–10 minutes before calibrating so the temperature stabilises.
2. **Re-calibrate on each deployment:** Before the dive, while the ROV is stationary in the water.
3. **In-motion gyro bias estimation:** Use an EKF (Extended Kalman Filter) to estimate and correct gyro bias while in motion. This is the professional approach but requires a full navigation filter.

### Accelerometer calibration

Calibration in a single orientation (flat, Z up) only removes the **zero-g offset** — the bias when the sensor should read 0. It does **not** correct:
- **Scale factor error:** The actual sensitivity may differ from the datasheet value by ±0.5%.
- **Cross-axis sensitivity:** A force along X produces a small reading in Y.

For precise orientation sensing, a 6-position calibration (hold the sensor in each of 6 orientations: +X up, -X up, +Y up, -Y up, +Z up, +Z down) gives scale, offset, and cross-axis correction. This requires a custom calibration algorithm not included here.

### Magnetometer calibration

**Hard-iron offset** (implemented): Caused by permanent magnets near the sensor. Manifests as a constant offset on all readings. Calibration method: rotate the sensor in a full 3D figure-eight pattern while logging data. The center of the resulting ellipsoid is the hard-iron offset.

**Soft-iron distortion** (not implemented): Caused by nearby ferrous metals distorting the field shape. Calibrated by computing the full 3×3 transformation matrix that maps the distorted ellipsoid back to a sphere. Requires a full ellipsoid fit algorithm (e.g. least-squares fitting).

For heading estimation underwater, hard-iron calibration is usually sufficient. Soft-iron correction matters most in environments with large steel structures.

---

## 14. Performance and Timing

### I2C transaction timing at 100 kHz (standard mode)

| Operation | Bytes | Approximate time |
|---|---|---|
| `_write_reg` | 1 | ~100 μs |
| `_read_reg` | 1 | ~150 μs |
| `_read_block(14)` — accel+temp+gyro | 14 | ~400 μs |
| `_read_block(1)` — ST1 check | 1 | ~150 μs |
| `_read_block(7)` — magnetometer | 7 | ~250 μs |
| **Total per `read()` call** | ~23 | **~800 μs** |

At 400 kHz (fast mode, typical Raspberry Pi default): roughly 4× faster, ~200 μs per `read()`.

At 100 Hz, the `read()` call occupies ~8% of the available time at 100 kHz, leaving 92% for control logic.

### Sample rate accuracy

The actual output rate from the sensor is `1000 / (1 + SMPLRT_DIV)`. For 100 Hz: `1000 / 10 = 100.000 Hz` exactly (when DLPF is enabled). The Python control loop timing introduces jitter on the order of 0.5–2 ms due to OS scheduling. Use `dt = curr.timestamp - prev.timestamp` to account for this jitter instead of assuming a fixed 10 ms step.

### DLPF group delay

| DLPF Setting | Group delay (gyro) |
|---|---|
| HZ_184 | 1.9 ms |
| HZ_92 | 3.9 ms |
| HZ_41 | 5.9 ms |
| HZ_20 | 9.9 ms |
| HZ_10 | 17.9 ms |
| HZ_5 | 33.9 ms |

Group delay means the filtered output lags behind the true value by this amount. At `HZ_41`, there is a 5.9 ms lag. For a 100 Hz control loop with 10 ms period, this is ~60% of a sample period — significant for fast dynamics, negligible for slow depth/heading control.

---

## 15. Error Reference

| Exception | Raised by | Condition | Resolution |
|---|---|---|---|
| `ValueError` | `__init__` | `sample_rate_hz` outside [1, 1000] | Use a valid integer rate |
| `IMUI2CError` | `connect` | `/dev/i2c-N` cannot be opened | Check bus number, enable I2C on Pi, check permissions |
| `IMUNotFoundError` | `connect` | WHO_AM_I not 0x71 or 0x73 | Check I2C address (AD0 pin), wiring, device identity |
| `IMUNotInitialisedError` | `configure` | `connect()` not called | Call `connect()` first |
| `IMUI2CError` | `configure` | Write fails during init | Check I2C wiring, power supply stability |
| `IMUNotFoundError` | `configure` → `_init_magnetometer` | AK8963 WHO_AM_I not 0x48 | Check bypass mode wiring; some MPU9250 clones lack AK8963 |
| `IMUNotInitialisedError` | `read` | `configure()` not called | Call `configure()` after `connect()` |
| `IMUI2CError` | `read` | 3 consecutive I2C failures | Hardware fault — check connections, try power cycle |

---

## 16. Raspberry Pi Setup

### Enable I2C

```bash
sudo raspi-config
# → Interface Options → I2C → Enable
# Then reboot
```

Or edit `/boot/config.txt` directly:
```
dtparam=i2c_arm=on
```

### Install dependencies

```bash
sudo apt-get install python3-smbus i2c-tools
pip install smbus2 loguru
```

### Add user to i2c group

```bash
sudo usermod -a -G i2c $USER
# log out and back in
```

### Verify hardware is detected

```bash
i2cdetect -y 1
```

Expected output with MPU9250 connected and bypass mode configured:
```
     0  1  2  3  4  5  6  7  8  9  a  b  c  d  e  f
00:          -- -- -- -- -- -- -- -- -- -- 0c -- -- --
...
60: -- -- -- -- -- -- -- -- 68 -- -- -- -- -- -- --
```

`0x68` = MPU-6500 (accel + gyro), `0x0c` = AK8963 (magnetometer).

### I2C clock speed

The default Raspberry Pi I2C clock is 100 kHz. Increase to 400 kHz for lower latency:

```bash
# Add to /boot/config.txt:
dtparam=i2c_arm_baudrate=400000
```

At 400 kHz, a full 14-byte accel+gyro read takes ~100 μs instead of ~400 μs, reducing `read()` call overhead from ~0.8 ms to ~0.2 ms.

### Wiring (MPU9250 breakout board to Raspberry Pi)

| MPU9250 pin | Raspberry Pi pin | Note |
|---|---|---|
| VCC | Pin 1 (3.3V) | **3.3V only** — MPU9250 is NOT 5V tolerant |
| GND | Pin 6 (GND) | |
| SDA | Pin 3 (GPIO 2, SDA1) | I2C data |
| SCL | Pin 5 (GPIO 3, SCL1) | I2C clock |
| AD0 | GND | Address 0x68 (default). Pull to 3.3V for 0x69. |
| INT | Optional (not used here) | Interrupt output — not used in polling mode |

Most breakout boards include 4.7 kΩ pull-up resistors on SDA and SCL. If yours does not, add them externally between SDA/SCL and 3.3V.
