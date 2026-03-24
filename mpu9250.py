"""
mpu9250.py — MPU9250 9-DOF IMU driver for Raspberry Pi / Linux via I2C (smbus2).

MPU9250 internal architecture
-------------------------------
The MPU9250 is a System-in-Package (SiP) containing two separate chips:

  1. MPU-6500  — 3-axis accelerometer + 3-axis gyroscope (I2C address 0x68 or 0x69)
  2. AK8963    — 3-axis magnetometer (fixed I2C address 0x0C)

The AK8963 sits behind the MPU-6500 on an internal I2C bus. There are two ways
to reach it:

  a) I2C Master mode: MPU-6500 polls AK8963 automatically and exposes its data
     in external sensor registers (0x49–0x60). Complex to set up.

  b) Bypass mode (used here): The internal I2C bus is bridged to the external
     I2C pins, making AK8963 directly addressable at 0x0C. Simpler and more
     transparent.

     To enable bypass:
       - Clear I2C_MST_EN in USER_CTRL (0x6A) to disable internal I2C master
       - Set BYPASS_EN in INT_PIN_CFG (0x37) to bridge the buses

I2C register addressing
------------------------
All registers are 8-bit. Multi-byte values (accel, gyro, mag, temp) are stored
as 16-bit two's complement big-endian (MPU-6500 side) or little-endian (AK8963).

Reading 14 bytes from ACCEL_XOUT_H (0x3B) returns the full motion dataset:
  [AX_H][AX_L][AY_H][AY_L][AZ_H][AZ_L][T_H][T_L][GX_H][GX_L][GY_H][GY_L][GZ_H][GZ_L]

Reading 7 bytes from AK8963 XOUT_L (0x03) returns the magnetic dataset:
  [MX_L][MX_H][MY_L][MY_H][MZ_L][MZ_H][ST2]
  Note: little-endian byte order (opposite of MPU-6500).
  ST2 must be read — it signals the AK8963 to latch new data for the next read.

Raw value to SI unit conversion
---------------------------------
  Accel:  raw (int16) × scale_factor  →  m/s²
          scale_factor = 9.80665 / full_scale_LSB
          e.g. ±8g: 9.80665 / 4096 = 0.002394927 m/s² per LSB

  Gyro:   raw (int16) × scale_factor  →  rad/s
          scale_factor = (full_scale_deg / 32768) × (π / 180)
          e.g. ±1000°/s: (1000/32768) × (π/180) = 5.326e-4 rad/s per LSB

  Mag:    raw (int16) × 0.15 × sensitivity_adj  →  μT
          sensitivity_adj = (ASA_register - 128) / 256 + 1   (factory trim)
          where ASA is read from AK8963 Fuse ROM (range ≈ 0.95–1.05)

  Temp:   raw (int16) / 333.87 + 21.0  →  °C
"""

import math
import struct
import time
from dataclasses import dataclass
from enum import IntEnum
from typing import Optional

from loguru import logger
from smbus2 import SMBus


# ── Device I2C addresses ──────────────────────────────────────────────────────

MPU9250_ADDR_LOW  = 0x68   # AD0 pin pulled LOW  (default)
MPU9250_ADDR_HIGH = 0x69   # AD0 pin pulled HIGH (alternative)
AK8963_ADDR       = 0x0C   # AK8963 magnetometer — fixed, cannot change


# ── MPU-6500 register map ─────────────────────────────────────────────────────
#
# Only registers used by this driver are listed. Full register map in datasheet
# PS-MPU-9250A-01 Rev 1.1, sections 4.1–4.37.

_SMPLRT_DIV    = 0x19  # Sample rate divider.
                       # Output rate = 1000 Hz / (1 + SMPLRT_DIV) when DLPF on.
                       # Output rate = 8000 Hz / (1 + SMPLRT_DIV) when DLPF off.

_CONFIG        = 0x1A  # Bits [2:0]: DLPF_CFG — gyro/temp digital low-pass filter.
                       # Bit  [6]:   FIFO_MODE.

_GYRO_CONFIG   = 0x1B  # Bits [4:3]: GYRO_FS_SEL — full-scale range.
                       # Bits [2:0]: self-test enable (set 0 for normal operation).
                       # Write: (range << 3). Range 0=±250, 1=±500, 2=±1000, 3=±2000 °/s.

_ACCEL_CONFIG  = 0x1C  # Bits [4:3]: ACCEL_FS_SEL — full-scale range.
                       # Write: (range << 3). Range 0=±2g, 1=±4g, 2=±8g, 3=±16g.

_ACCEL_CONFIG2 = 0x1D  # Bits [3:0]: A_DLPFCFG — accel digital low-pass filter.
                       # Bit  [3]:   ACCEL_FCHOICE_B (set 0 to enable DLPF).

_INT_PIN_CFG   = 0x37  # Bit [1]: BYPASS_EN — 1 = bridge internal I2C bus to
                       # external pins. Allows direct access to AK8963 at 0x0C.

_USER_CTRL     = 0x6A  # Bit [5]: I2C_MST_EN — 1 = enable internal I2C master.
                       # Must be 0 when BYPASS_EN is 1.
                       # Bit [2]: I2C_MST_RST.

_PWR_MGMT_1    = 0x6B  # Bit [7]: H_RESET — device reset (self-clears).
                       # Bit [6]: SLEEP   — 1 = low-power sleep mode.
                       # Bits [2:0]: CLKSEL — clock source.
                       #   0 = internal 20 MHz oscillator (less stable)
                       #   1 = auto-select best available (recommended)

_PWR_MGMT_2    = 0x6C  # Bits [5:3]: disable accel axes (active-high).
                       # Bits [2:0]: disable gyro  axes (active-high).
                       # 0x00 = all axes enabled.

_ACCEL_XOUT_H  = 0x3B  # Start of 14-byte contiguous data block:
                       # [AX_H AX_L AY_H AY_L AZ_H AZ_L T_H T_L GX_H GX_L GY_H GY_L GZ_H GZ_L]

_WHO_AM_I      = 0x75  # Device identification. MPU9250 → 0x71. MPU9255 → 0x73.


# ── AK8963 register map ───────────────────────────────────────────────────────

_AK_WHO_AM_I = 0x00   # Device ID. Should return 0x48.

_AK_ST1      = 0x02   # Status 1.
                      # Bit [0]: DRDY — 1 = new data available.
                      # Bit [1]: DOR  — 1 = data overrun (previous data not read).

_AK_XOUT_L   = 0x03   # Start of 7-byte contiguous data block (little-endian!):
                      # [MX_L MX_H MY_L MY_H MZ_L MZ_H ST2]

_AK_ST2      = 0x09   # Status 2. Must be read after each data read to release
                      # the data registers for the next measurement.
                      # Bit [3]: HOFL — 1 = magnetic sensor overflow (data invalid).

_AK_CNTL1    = 0x0A   # Control 1.
                      # Bits [3:0]: MODE — operating mode (see constants below).
                      # Bit  [4]:   BIT  — 0 = 14-bit output, 1 = 16-bit output.

_AK_CNTL2    = 0x0B   # Control 2.
                      # Bit [0]: SRST — soft reset (returns all registers to default).

_AK_ASAX     = 0x10   # Sensitivity adjustment X — factory-programmed Fuse ROM.
_AK_ASAY     = 0x11   # Sensitivity adjustment Y.
_AK_ASAZ     = 0x12   # Sensitivity adjustment Z.
                      # Applied as: adj_factor = (ASA - 128) / 256 + 1
                      # Physical value (μT) = raw × 0.15 × adj_factor


# ── AK8963 operating mode constants ──────────────────────────────────────────

_AK_MODE_POWER_DOWN  = 0x00   # No measurement
_AK_MODE_SINGLE      = 0x01   # One measurement then power down
_AK_MODE_CONT1       = 0x02   # Continuous at 8 Hz
_AK_MODE_CONT2       = 0x06   # Continuous at 100 Hz
_AK_MODE_FUSE_ROM    = 0x0F   # Access factory sensitivity trim registers (ASAX/Y/Z)
_AK_OUTPUT_16BIT     = 0x10   # OR with mode to select 16-bit output (0.15 μT/LSB)

# Combined: 16-bit output, 100 Hz continuous measurement
_AK_MODE_16BIT_100HZ = _AK_MODE_CONT2 | _AK_OUTPUT_16BIT   # = 0x16

# Expected WHO_AM_I values
_WHO_AM_I_MPU9250 = 0x71
_WHO_AM_I_MPU9255 = 0x73   # Compatible clone; treated identically
_WHO_AM_I_AK8963  = 0x48

# Temperature conversion constants (from MPU9250 datasheet Section 4.18)
_TEMP_SENSITIVITY = 333.87   # LSB/°C
_TEMP_OFFSET      = 21.0     # °C at raw = 0

# I2C retry parameters
_I2C_MAX_RETRIES = 3
_I2C_RETRY_DELAY = 0.005   # 5 ms between retries


# ── Enums ─────────────────────────────────────────────────────────────────────

class AccelRange(IntEnum):
    """
    Accelerometer full-scale range.
    The value is the 2-bit field written to ACCEL_CONFIG bits [4:3].
    A wider range = fewer LSBs per g = less precision but higher max measurement.
    """
    G2  = 0b00   # ±2g  — 16384 LSB/g — best resolution, small motion only
    G4  = 0b01   # ±4g  — 8192  LSB/g
    G8  = 0b10   # ±8g  — 4096  LSB/g — good for ROV (handles bumps)
    G16 = 0b11   # ±16g — 2048  LSB/g — high-shock environments


class GyroRange(IntEnum):
    """
    Gyroscope full-scale range.
    The value is the 2-bit field written to GYRO_CONFIG bits [4:3].
    """
    DPS250  = 0b00   # ±250  °/s — 131.0 LSB/°/s — slowest turns, highest precision
    DPS500  = 0b01   # ±500  °/s — 65.5  LSB/°/s
    DPS1000 = 0b10   # ±1000 °/s — 32.8  LSB/°/s — suitable for ROV manoeuvres
    DPS2000 = 0b11   # ±2000 °/s — 16.4  LSB/°/s — fast spinning platforms


class DLPFBandwidth(IntEnum):
    """
    Digital Low-Pass Filter (DLPF) bandwidth for the gyroscope and temperature sensor.
    Written to CONFIG register bits [2:0].

    When DLPF = 1–6: internal gyro sample rate = 1 kHz.
    When DLPF = 0:   internal gyro sample rate = 8 kHz (DLPF bypassed).

    The output rate is then: 1000 / (1 + SMPLRT_DIV) Hz.
    Setting DLPF = HZ_41 and SMPLRT_DIV = 9 gives 100 Hz output with
    41 Hz noise bandwidth — a good starting point for ROV control.
    """
    HZ_250 = 0   # 250 Hz bandwidth, 8 kHz internal Fs (DLPF effectively off)
    HZ_184 = 1   # 184 Hz bandwidth, 1 kHz internal Fs
    HZ_92  = 2   #  92 Hz bandwidth
    HZ_41  = 3   #  41 Hz bandwidth  ← default (good balance at 100 Hz output)
    HZ_20  = 4   #  20 Hz bandwidth
    HZ_10  = 5   #  10 Hz bandwidth
    HZ_5   = 6   #   5 Hz bandwidth  (very smooth but introduces significant lag)


# ── Scale factor tables ────────────────────────────────────────────────────────
# Maps range enum → conversion factor from raw int16 to SI unit.

_ACCEL_SCALE: dict[AccelRange, float] = {
    AccelRange.G2:  9.80665 / 16384.0,   # = 5.985e-4 m/s² per LSB
    AccelRange.G4:  9.80665 / 8192.0,    # = 1.197e-3 m/s² per LSB
    AccelRange.G8:  9.80665 / 4096.0,    # = 2.394e-3 m/s² per LSB
    AccelRange.G16: 9.80665 / 2048.0,    # = 4.788e-3 m/s² per LSB
}

_GYRO_SCALE: dict[GyroRange, float] = {
    # math.radians converts deg/s to rad/s: multiply by π/180
    GyroRange.DPS250:  math.radians(250.0  / 32768.0),   # = 1.332e-4 rad/s per LSB
    GyroRange.DPS500:  math.radians(500.0  / 32768.0),   # = 2.665e-4 rad/s per LSB
    GyroRange.DPS1000: math.radians(1000.0 / 32768.0),   # = 5.326e-4 rad/s per LSB
    GyroRange.DPS2000: math.radians(2000.0 / 32768.0),   # = 1.065e-3 rad/s per LSB
}

# Magnetometer 16-bit resolution (0.15 μT/LSB before factory sensitivity correction)
_MAG_RESOLUTION = 0.15


# ── Data structures ────────────────────────────────────────────────────────────

@dataclass
class IMUData:
    """
    One complete sample from the MPU9250.

    All values are calibration-corrected and converted to SI units.
    Use time.monotonic() (stored in timestamp) for dt calculations — it is
    not affected by NTP adjustments or leap seconds.

    Coordinate system follows the MPU9250 chip orientation markings:
      X  → pointing toward the connector/pin-1 dot on the package
      Y  → 90° counterclockwise from X on the chip face
      Z  → pointing up out of the chip face (right-hand rule)
    """
    timestamp: float     # time.monotonic() seconds

    accel_x:  float      # m/s²
    accel_y:  float      # m/s²
    accel_z:  float      # m/s² (includes gravity: +9.81 when flat, chip-up)

    gyro_x:   float      # rad/s  (roll  rate — rotation around X axis)
    gyro_y:   float      # rad/s  (pitch rate — rotation around Y axis)
    gyro_z:   float      # rad/s  (yaw   rate — rotation around Z axis)

    mag_x:    float      # μT  (after AK8963 factory sensitivity correction)
    mag_y:    float      # μT
    mag_z:    float      # μT

    temperature: float   # °C  (chip die temperature, not water temperature)
    mag_valid:   bool    # False if AK8963 not ready or magnetic overflow detected


@dataclass
class CalibrationData:
    """
    Additive bias offsets subtracted from every reading during conversion.

    Populate by calling MPU9250.calibrate_gyro_accel() (automated) or by
    loading previously saved values. Units match the corresponding IMUData fields.

    Accel bias note: calibrate_gyro_accel() assumes the sensor is stationary
    and level (Z axis pointing up) during collection. The Z bias is computed
    relative to +9.80665 m/s² (expected gravity). If the sensor is not level,
    only gyro calibration will be accurate.

    Mag bias note: These are hard-iron offsets (constant additive distortion
    from nearby permanent magnets or PCB traces). Soft-iron correction (scale
    and cross-axis) is not implemented here — use a full ellipsoid fit if needed.
    """
    accel_bias_x: float = 0.0   # m/s²
    accel_bias_y: float = 0.0   # m/s²
    accel_bias_z: float = 0.0   # m/s²  (relative to expected ±g, not zero)

    gyro_bias_x:  float = 0.0   # rad/s
    gyro_bias_y:  float = 0.0   # rad/s
    gyro_bias_z:  float = 0.0   # rad/s

    mag_hard_iron_x: float = 0.0   # μT
    mag_hard_iron_y: float = 0.0   # μT
    mag_hard_iron_z: float = 0.0   # μT


# ── Exceptions ────────────────────────────────────────────────────────────────

class IMUError(Exception):
    """Base class for all MPU9250 errors."""


class IMUNotFoundError(IMUError):
    """
    WHO_AM_I register returned an unexpected value.
    Causes: wrong I2C address, wrong chip, damaged device, wiring fault.
    """


class IMUNotInitialisedError(IMUError):
    """
    A read or configuration method was called before connect() + configure()
    completed successfully.
    """


class IMUI2CError(IMUError):
    """
    An I2C bus transaction failed after all retries were exhausted.
    Causes: device disconnected mid-session, I2C bus contention, power glitch.
    Wraps the underlying OSError from smbus2.
    """


# ── Driver ────────────────────────────────────────────────────────────────────

class MPU9250:
    """
    Driver for the InvenSense MPU9250 9-axis IMU over I2C.

    Reads accelerometer, gyroscope, and magnetometer at up to 100 Hz.
    Applies factory sensitivity correction to the magnetometer.
    Supports optional bias calibration for gyroscope and accelerometer.

    Typical usage (context manager):
        with MPU9250(bus_number=1) as imu:
            imu.configure()
            while True:
                data = imu.read()
                print(data.accel_z, data.gyro_z)

    Typical usage (manual):
        imu = MPU9250(bus_number=1)
        imu.connect()
        imu.configure()
        imu.calibrate_gyro_accel()
        data = imu.read()
        imu.disconnect()
    """

    def __init__(
        self,
        bus_number:        int          = 1,
        address:           int          = MPU9250_ADDR_LOW,
        accel_range:       AccelRange   = AccelRange.G8,
        gyro_range:        GyroRange    = GyroRange.DPS1000,
        dlpf_bandwidth:    DLPFBandwidth = DLPFBandwidth.HZ_41,
        sample_rate_hz:    int          = 100,
    ) -> None:
        """
        Configure driver parameters. Does not open I2C or touch hardware.

        Args:
            bus_number:     Linux I2C bus number. Raspberry Pi: 1 (/dev/i2c-1).
                            Run `ls /dev/i2c-*` to list available buses.

            address:        MPU9250 I2C address. 0x68 (AD0=LOW, default) or
                            0x69 (AD0=HIGH, for two sensors on the same bus).

            accel_range:    Accelerometer full-scale range.
                            AccelRange.G8 handles typical ROV dynamics.
                            Use G16 only if expecting hard impacts.

            gyro_range:     Gyroscope full-scale range.
                            DPS1000 covers aggressive ROV manoeuvres (~5.7 rev/s).
                            Use DPS250 for slow, precision work.

            dlpf_bandwidth: Digital low-pass filter cutoff for gyro and temp.
                            HZ_41 is a good default at 100 Hz output rate — it
                            attenuates vibration noise above 41 Hz while allowing
                            the full 100 Hz bandwidth to pass through.

            sample_rate_hz: Desired output sample rate in Hz (1–1000).
                            Sets SMPLRT_DIV = (1000 / sample_rate_hz) - 1.
                            The actual rate is 1000 / (1 + SMPLRT_DIV) Hz.
                            Values must evenly divide 1000 for exact rates.
        """
        if not (1 <= sample_rate_hz <= 1000):
            raise ValueError(f"sample_rate_hz must be 1–1000, got {sample_rate_hz}")

        self.bus_number      = bus_number
        self.address         = address
        self.accel_range     = accel_range
        self.gyro_range      = gyro_range
        self.dlpf_bandwidth  = dlpf_bandwidth
        self.sample_rate_hz  = sample_rate_hz

        # Derived configuration
        self._accel_scale    = _ACCEL_SCALE[accel_range]
        self._gyro_scale     = _GYRO_SCALE[gyro_range]
        self._smplrt_div     = (1000 // sample_rate_hz) - 1

        # Runtime state
        self._bus:           Optional[SMBus]          = None
        self._is_configured: bool                     = False
        self._calibration:   CalibrationData          = CalibrationData()

        # AK8963 factory sensitivity adjustment factors (read during configure)
        # Applied as: corrected_μT = raw × 0.15 × _mag_adj[axis]
        self._mag_adj_x: float = 1.0
        self._mag_adj_y: float = 1.0
        self._mag_adj_z: float = 1.0

        logger.info(
            "MPU9250 driver created: bus={bus}, addr=0x{addr:02X}, "
            "accel={accel}, gyro={gyro}, dlpf={dlpf}, rate={rate}Hz",
            bus=bus_number, addr=address,
            accel=accel_range.name, gyro=gyro_range.name,
            dlpf=dlpf_bandwidth.name, rate=sample_rate_hz,
        )

    # ── Connection ────────────────────────────────────────────────────────────

    def connect(self) -> None:
        """
        Open the I2C bus and verify the MPU9250 is present.

        Reads the WHO_AM_I register (0x75) and checks for known device IDs
        (0x71 for MPU9250, 0x73 for MPU9255 clone). Does NOT configure the
        sensor — call configure() after connect().

        Raises:
            IMUI2CError:      If the I2C bus cannot be opened.
            IMUNotFoundError: If WHO_AM_I returns an unexpected value.
        """
        if self._bus is not None:
            logger.warning("connect() called while already connected — ignoring")
            return

        logger.info("Opening I2C bus {bus}", bus=self.bus_number)
        try:
            self._bus = SMBus(self.bus_number)
        except OSError as exc:
            raise IMUI2CError(f"Failed to open /dev/i2c-{self.bus_number}: {exc}") from exc

        # Verify device identity
        who = self._read_reg(self.address, _WHO_AM_I)
        if who not in (_WHO_AM_I_MPU9250, _WHO_AM_I_MPU9255):
            raise IMUNotFoundError(
                f"WHO_AM_I at 0x{self.address:02X} returned 0x{who:02X}, "
                f"expected 0x71 (MPU9250) or 0x73 (MPU9255)"
            )
        chip = "MPU9250" if who == _WHO_AM_I_MPU9250 else "MPU9255"
        logger.success("Found {chip} at 0x{addr:02X}", chip=chip, addr=self.address)

    def disconnect(self) -> None:
        """
        Close the I2C bus. Safe to call even if not connected.

        Does not put the sensor into sleep mode — power cycling or a
        subsequent connect() + configure() will reset it.
        """
        if self._bus is not None:
            self._bus.close()
            self._bus = None
            self._is_configured = False
            logger.info("I2C bus {bus} closed", bus=self.bus_number)

    # ── Configuration / initialisation ────────────────────────────────────────

    def configure(self) -> None:
        """
        Execute the full MPU9250 initialisation sequence.

        Steps performed:
          1.  Hard reset the MPU9250 (PWR_MGMT_1 = 0x80). Clears all registers.
          2.  Wait 100 ms for reset to complete and oscillator to stabilise.
          3.  Wake from sleep, select auto clock (PWR_MGMT_1 = 0x01).
          4.  Enable all accelerometer and gyroscope axes (PWR_MGMT_2 = 0x00).
          5.  Set DLPF bandwidth (CONFIG register).
          6.  Set output sample rate divider (SMPLRT_DIV).
          7.  Set gyroscope full-scale range (GYRO_CONFIG).
          8.  Set accelerometer full-scale range (ACCEL_CONFIG).
          9.  Set accelerometer DLPF (ACCEL_CONFIG2).
          10. Enable I2C bypass mode to expose AK8963 on main bus.
          11. Reset AK8963 (CNTL2 = 0x01).
          12. Read AK8963 factory sensitivity trim from Fuse ROM.
          13. Start AK8963 in 16-bit, 100 Hz continuous measurement mode.

        After configure() returns, the sensor is producing data and read()
        can be called.

        Raises:
            IMUNotInitialisedError: If connect() has not been called.
            IMUI2CError:            If any I2C transaction fails.
            IMUNotFoundError:       If AK8963 WHO_AM_I check fails.
        """
        self._require_connected()

        logger.info("Configuring MPU9250 ...")

        # ── Step 1–2: Reset and wait ─────────────────────────────────────────
        # Bit 7 (H_RESET) = 1 triggers a full device reset. Self-clears.
        self._write_reg(self.address, _PWR_MGMT_1, 0x80)
        time.sleep(0.1)   # datasheet specifies >100 ms after reset

        # ── Step 3: Wake up, auto-select clock source ────────────────────────
        # CLKSEL = 001 (auto-select PLL with gyro reference; more stable than
        # the internal 20 MHz oscillator at CLKSEL=000).
        self._write_reg(self.address, _PWR_MGMT_1, 0x01)
        time.sleep(0.01)

        # ── Step 4: Enable all sensor axes ───────────────────────────────────
        # Bits [5:3] = accel axes disable, bits [2:0] = gyro axes disable.
        # 0x00 = all axes enabled.
        self._write_reg(self.address, _PWR_MGMT_2, 0x00)

        # ── Step 5: Set gyro/temp DLPF ───────────────────────────────────────
        # Bits [2:0] = DLPF_CFG. Value from DLPFBandwidth enum.
        self._write_reg(self.address, _CONFIG, int(self.dlpf_bandwidth))

        # ── Step 6: Set sample rate divider ──────────────────────────────────
        # Output rate = 1000 Hz / (1 + SMPLRT_DIV) when DLPF is enabled.
        # For 100 Hz: SMPLRT_DIV = 9 → 1000/(1+9) = 100 Hz.
        self._write_reg(self.address, _SMPLRT_DIV, self._smplrt_div)
        logger.debug(
            "SMPLRT_DIV={div}, actual rate={rate:.1f} Hz",
            div=self._smplrt_div,
            rate=1000.0 / (1 + self._smplrt_div),
        )

        # ── Step 7: Set gyroscope full-scale range ────────────────────────────
        # Bits [4:3] = GYRO_FS_SEL. Shift enum value into position.
        # Example: DPS1000 = 0b10 → write 0b00010000 = 0x10.
        self._write_reg(self.address, _GYRO_CONFIG, int(self.gyro_range) << 3)

        # ── Step 8: Set accelerometer full-scale range ────────────────────────
        # Bits [4:3] = ACCEL_FS_SEL.
        # Example: G8 = 0b10 → write 0b00010000 = 0x10.
        self._write_reg(self.address, _ACCEL_CONFIG, int(self.accel_range) << 3)

        # ── Step 9: Set accelerometer DLPF ────────────────────────────────────
        # Bits [2:0] = A_DLPFCFG. Use same bandwidth value as gyro DLPF.
        # Bit [3] = ACCEL_FCHOICE_B; 0 = enable DLPF path.
        self._write_reg(self.address, _ACCEL_CONFIG2, int(self.dlpf_bandwidth) & 0x07)

        # ── Steps 10–13: Initialise AK8963 magnetometer ───────────────────────
        self._init_magnetometer()

        self._is_configured = True
        logger.success(
            "MPU9250 configured: accel={accel}, gyro={gyro}, "
            "dlpf={dlpf}, rate={rate}Hz",
            accel=self.accel_range.name, gyro=self.gyro_range.name,
            dlpf=self.dlpf_bandwidth.name, rate=self.sample_rate_hz,
        )

    def _init_magnetometer(self) -> None:
        """
        Configure AK8963 in bypass mode and read factory sensitivity trim.

        Bypass mode bridges the MPU9250's auxiliary I2C pins to the main bus,
        making AK8963 directly accessible at address 0x0C.

        Factory sensitivity adjustment (ASA registers):
            The AK8963 stores per-axis magnetic sensitivity correction values
            in one-time-programmable (OTP) Fuse ROM at addresses 0x10–0x12.
            These must be read while in Fuse ROM access mode.
            Correction formula: adj = (ASA - 128) / 256 + 1
            Typical values: 0.95–1.05 (small deviation from 1.0).

        After this method returns, AK8963 is producing 16-bit measurements
        at 100 Hz (mode 0x16).
        """
        # ── Enable I2C bypass mode ────────────────────────────────────────────
        # Clear I2C_MST_EN (bit 5) in USER_CTRL to disable internal I2C master.
        # Then set BYPASS_EN (bit 1) in INT_PIN_CFG to bridge the buses.
        self._write_reg(self.address, _USER_CTRL, 0x00)
        self._write_reg(self.address, _INT_PIN_CFG, 0x02)   # BYPASS_EN = 1
        time.sleep(0.01)

        # ── Verify AK8963 identity ────────────────────────────────────────────
        ak_who = self._read_reg(AK8963_ADDR, _AK_WHO_AM_I)
        if ak_who != _WHO_AM_I_AK8963:
            raise IMUNotFoundError(
                f"AK8963 WHO_AM_I returned 0x{ak_who:02X}, expected 0x48. "
                "Check bypass mode wiring or MPU9250 package version."
            )
        logger.debug("AK8963 found at 0x{addr:02X}", addr=AK8963_ADDR)

        # ── Soft reset AK8963 ─────────────────────────────────────────────────
        # SRST bit (bit 0) of CNTL2 = 1 resets all registers to power-on defaults.
        self._write_reg(AK8963_ADDR, _AK_CNTL2, 0x01)
        time.sleep(0.1)   # datasheet requires >100 μs; use 100 ms for safety

        # ── Read factory sensitivity trim ─────────────────────────────────────
        # Must put AK8963 into Fuse ROM access mode (0x0F) before ASAX/Y/Z
        # registers are readable. These are OTP values set at the factory.
        self._write_reg(AK8963_ADDR, _AK_CNTL1, _AK_MODE_FUSE_ROM)
        time.sleep(0.01)

        asa = self._read_block(AK8963_ADDR, _AK_ASAX, 3)

        # Sensitivity adjustment formula from AK8963 datasheet section 8.3.11:
        # Hadj = H × (ASA - 128) / 256 + 1
        # where H is the raw value and Hadj is the corrected value.
        self._mag_adj_x = (asa[0] - 128) / 256.0 + 1.0
        self._mag_adj_y = (asa[1] - 128) / 256.0 + 1.0
        self._mag_adj_z = (asa[2] - 128) / 256.0 + 1.0
        logger.debug(
            "AK8963 sensitivity adj: X={x:.4f}, Y={y:.4f}, Z={z:.4f}",
            x=self._mag_adj_x, y=self._mag_adj_y, z=self._mag_adj_z,
        )

        # ── Start continuous measurement mode ─────────────────────────────────
        # Power down first (required before changing mode).
        self._write_reg(AK8963_ADDR, _AK_CNTL1, _AK_MODE_POWER_DOWN)
        time.sleep(0.01)

        # Set 16-bit output, 100 Hz continuous measurement.
        # CNTL1 = 0x16 = 0b00010110:
        #   Bit [4]   = 1  → 16-bit output (0.15 μT/LSB)
        #   Bits [2:0] = 110 = 6 → continuous measurement mode 2 (100 Hz)
        self._write_reg(AK8963_ADDR, _AK_CNTL1, _AK_MODE_16BIT_100HZ)
        time.sleep(0.01)
        logger.debug("AK8963 started: 16-bit, 100 Hz continuous mode")

    # ── Data reading ──────────────────────────────────────────────────────────

    def read(self) -> IMUData:
        """
        Read one complete sample from all 9 axes plus temperature.

        Reads the accelerometer, gyroscope, and temperature in a single 14-byte
        I2C burst (more efficient and more temporally consistent than separate
        reads). Then reads the magnetometer separately from AK8963.

        Calibration biases (from calibrate_gyro_accel()) are subtracted before
        returning. Factory sensitivity correction is applied to the magnetometer.

        Returns:
            IMUData with all fields populated. If the magnetometer has no new
            data or reports overflow, mag_x/y/z = 0.0 and mag_valid = False.

        Raises:
            IMUNotInitialisedError: If connect() + configure() not called.
            IMUI2CError:            If I2C read fails after retries.
        """
        self._require_configured()

        ts = time.monotonic()

        # ── Read accel + temp + gyro in one burst ─────────────────────────────
        # 14 contiguous bytes starting at ACCEL_XOUT_H (0x3B):
        #   bytes  0–1:  accel X (big-endian int16)
        #   bytes  2–3:  accel Y
        #   bytes  4–5:  accel Z
        #   bytes  6–7:  temperature
        #   bytes  8–9:  gyro X
        #   bytes 10–11: gyro Y
        #   bytes 12–13: gyro Z
        raw = self._read_block(self.address, _ACCEL_XOUT_H, 14)

        # Combine high and low bytes into signed 16-bit integers.
        # struct.unpack('>7h', ...) = 7 big-endian signed 16-bit values.
        ax_r, ay_r, az_r, t_r, gx_r, gy_r, gz_r = struct.unpack('>7h', bytes(raw))

        # ── Convert to SI units ───────────────────────────────────────────────
        # Scale raw LSB values then subtract calibration bias.
        cal = self._calibration

        ax = ax_r * self._accel_scale - cal.accel_bias_x
        ay = ay_r * self._accel_scale - cal.accel_bias_y
        az = az_r * self._accel_scale - cal.accel_bias_z

        gx = gx_r * self._gyro_scale - cal.gyro_bias_x
        gy = gy_r * self._gyro_scale - cal.gyro_bias_y
        gz = gz_r * self._gyro_scale - cal.gyro_bias_z

        # Temperature: datasheet formula (Section 4.18)
        # TEMP_degC = (TEMP_OUT / 333.87) + 21.0
        temperature = t_r / _TEMP_SENSITIVITY + _TEMP_OFFSET

        # ── Read magnetometer ─────────────────────────────────────────────────
        mag_x, mag_y, mag_z, mag_valid = self._read_magnetometer()

        return IMUData(
            timestamp   = ts,
            accel_x     = ax,
            accel_y     = ay,
            accel_z     = az,
            gyro_x      = gx,
            gyro_y      = gy,
            gyro_z      = gz,
            mag_x       = mag_x,
            mag_y       = mag_y,
            mag_z       = mag_z,
            temperature = temperature,
            mag_valid   = mag_valid,
        )

    def _read_magnetometer(self) -> tuple[float, float, float, bool]:
        """
        Read one magnetometer sample from AK8963.

        Protocol:
          1. Read ST1 (0x02) — check DRDY bit (bit 0) for data ready.
          2. If DRDY=1, read 7 bytes from XOUT_L (0x03):
             [MX_L, MX_H, MY_L, MY_H, MZ_L, MZ_H, ST2]
             Note: AK8963 data is LITTLE-ENDIAN (unlike MPU-6500).
          3. Check ST2 bit 3 (HOFL) for magnetic sensor overflow.
             If overflow, data is invalid.
          4. Reading ST2 triggers the next measurement cycle.
          5. Apply factory sensitivity correction.
          6. Subtract hard-iron calibration bias.

        Returns:
            (mag_x_μT, mag_y_μT, mag_z_μT, valid)
            valid = False if DRDY=0 or HOFL=1.
        """
        st1 = self._read_reg(AK8963_ADDR, _AK_ST1)

        # Bit 0: DRDY — 1 means a new measurement is ready
        if not (st1 & 0x01):
            logger.trace("AK8963: no new data (DRDY=0)")
            return 0.0, 0.0, 0.0, False

        # Read 7 bytes: X_L, X_H, Y_L, Y_H, Z_L, Z_H, ST2
        data = self._read_block(AK8963_ADDR, _AK_XOUT_L, 7)
        st2  = data[6]

        # Bit 3 of ST2: HOFL (magnetic sensor overflow) — data invalid if set
        if st2 & 0x08:
            logger.warning("AK8963: magnetic sensor overflow (HOFL=1) — data discarded")
            return 0.0, 0.0, 0.0, False

        # AK8963 stores data little-endian: low byte first, high byte second.
        # struct.unpack('<3h', ...) = 3 little-endian signed 16-bit values.
        mx_r, my_r, mz_r = struct.unpack('<3h', bytes(data[0:6]))

        # Apply factory sensitivity adjustment (from Fuse ROM, read in _init_magnetometer)
        # and convert to μT: raw × 0.15 μT/LSB × adj_factor
        cal = self._calibration
        mx = mx_r * _MAG_RESOLUTION * self._mag_adj_x - cal.mag_hard_iron_x
        my = my_r * _MAG_RESOLUTION * self._mag_adj_y - cal.mag_hard_iron_y
        mz = mz_r * _MAG_RESOLUTION * self._mag_adj_z - cal.mag_hard_iron_z

        return mx, my, mz, True

    # ── Calibration ───────────────────────────────────────────────────────────

    def calibrate_gyro_accel(
        self,
        num_samples:  int   = 500,
        sample_delay: float = 0.01,
    ) -> CalibrationData:
        """
        Collect static samples to compute gyroscope and accelerometer biases.

        IMPORTANT: The sensor must be STATIONARY and LEVEL (Z axis pointing up)
        during the entire calibration procedure. Vibration, motion, or tilt will
        corrupt the results.

        Gyroscope bias: at rest, the gyro should read 0 rad/s on all axes. The
        mean of N static samples gives the constant offset to subtract.

        Accelerometer bias: at rest on a level surface:
          - accel_x and accel_y should read 0 m/s²
          - accel_z should read +9.80665 m/s² (1g upward)
          The bias is the deviation from these expected values.

        The computed CalibrationData is stored internally (applied in read())
        and also returned for logging or saving to disk.

        Args:
            num_samples:  Number of samples to average. 500 samples at 10 ms
                          spacing = 5 seconds of collection.
            sample_delay: Seconds between samples. Must be ≥ 1/sample_rate_hz.

        Returns:
            CalibrationData with gyro and accel bias fields populated.

        Raises:
            IMUNotInitialisedError: If not configured.
            IMUI2CError:            If reads fail during collection.
        """
        self._require_configured()

        logger.info(
            "Starting gyro/accel calibration: {n} samples × {dt}s = {total:.1f}s",
            n=num_samples, dt=sample_delay, total=num_samples * sample_delay,
        )
        logger.warning("Keep sensor STATIONARY and LEVEL (Z up) during calibration!")

        # Temporarily clear existing calibration so raw values are collected
        saved_cal = self._calibration
        self._calibration = CalibrationData()

        accel_sums = [0.0, 0.0, 0.0]
        gyro_sums  = [0.0, 0.0, 0.0]

        for i in range(num_samples):
            d = self.read()
            accel_sums[0] += d.accel_x
            accel_sums[1] += d.accel_y
            accel_sums[2] += d.accel_z
            gyro_sums[0]  += d.gyro_x
            gyro_sums[1]  += d.gyro_y
            gyro_sums[2]  += d.gyro_z
            time.sleep(sample_delay)

            if (i + 1) % 100 == 0:
                logger.debug("Calibration progress: {i}/{n}", i=i + 1, n=num_samples)

        n = num_samples
        cal = CalibrationData(
            # Gyro: mean should be 0 when stationary; bias = mean
            gyro_bias_x = gyro_sums[0] / n,
            gyro_bias_y = gyro_sums[1] / n,
            gyro_bias_z = gyro_sums[2] / n,

            # Accel: X and Y should be 0, Z should be +9.80665 (gravity)
            # Bias = mean - expected
            accel_bias_x = accel_sums[0] / n - 0.0,
            accel_bias_y = accel_sums[1] / n - 0.0,
            accel_bias_z = accel_sums[2] / n - 9.80665,

            # Mag bias unchanged (not collected here)
            mag_hard_iron_x = saved_cal.mag_hard_iron_x,
            mag_hard_iron_y = saved_cal.mag_hard_iron_y,
            mag_hard_iron_z = saved_cal.mag_hard_iron_z,
        )

        self._calibration = cal
        logger.success(
            "Calibration complete.\n"
            "  Gyro  bias (rad/s): X={gx:+.6f}  Y={gy:+.6f}  Z={gz:+.6f}\n"
            "  Accel bias (m/s²):  X={ax:+.6f}  Y={ay:+.6f}  Z={az:+.6f}",
            gx=cal.gyro_bias_x,  gy=cal.gyro_bias_y,  gz=cal.gyro_bias_z,
            ax=cal.accel_bias_x, ay=cal.accel_bias_y, az=cal.accel_bias_z,
        )
        return cal

    def set_calibration(self, cal: CalibrationData) -> None:
        """
        Load a previously computed CalibrationData (e.g. from disk or config file).

        Replaces the current calibration. Call after configure().

        Args:
            cal: CalibrationData instance. All fields default to 0.0, so you
                 can supply only the fields you have values for.
        """
        self._calibration = cal
        logger.info("Calibration loaded from external source")

    def reset_calibration(self) -> None:
        """Remove all calibration — all biases reset to 0.0."""
        self._calibration = CalibrationData()
        logger.info("Calibration reset to zero")

    @property
    def calibration(self) -> CalibrationData:
        """Read-only access to the current calibration values."""
        return self._calibration

    # ── Context manager ───────────────────────────────────────────────────────

    def __enter__(self) -> "MPU9250":
        """Open the I2C bus on context entry. Call configure() inside the block."""
        self.connect()
        return self

    def __exit__(
        self,
        exc_type: type | None,
        exc_val:  BaseException | None,
        exc_tb:   object | None,
    ) -> bool:
        """Always close the I2C bus on context exit."""
        self.disconnect()
        return False   # do not suppress exceptions

    def __repr__(self) -> str:
        return (
            f"MPU9250(bus={self.bus_number}, addr=0x{self.address:02X}, "
            f"accel={self.accel_range.name}, gyro={self.gyro_range.name}, "
            f"configured={self._is_configured})"
        )

    # ── Low-level I2C helpers ─────────────────────────────────────────────────

    def _write_reg(self, device_addr: int, register: int, value: int) -> None:
        """
        Write one byte to a register on a given I2C device.

        Args:
            device_addr: 7-bit I2C address of the target device.
            register:    Register address (8-bit).
            value:       Byte value to write (0–255).

        Raises:
            IMUI2CError: After _I2C_MAX_RETRIES failed attempts.
        """
        for attempt in range(_I2C_MAX_RETRIES):
            try:
                self._bus.write_byte_data(device_addr, register, value)
                logger.trace(
                    "I2C write: dev=0x{d:02X} reg=0x{r:02X} val=0x{v:02X}",
                    d=device_addr, r=register, v=value,
                )
                return
            except OSError as exc:
                if attempt < _I2C_MAX_RETRIES - 1:
                    logger.warning(
                        "I2C write retry {a}/{m}: dev=0x{d:02X} reg=0x{r:02X}: {e}",
                        a=attempt + 1, m=_I2C_MAX_RETRIES,
                        d=device_addr, r=register, e=exc,
                    )
                    time.sleep(_I2C_RETRY_DELAY * (2 ** attempt))   # exponential backoff
                else:
                    raise IMUI2CError(
                        f"I2C write failed after {_I2C_MAX_RETRIES} attempts: "
                        f"dev=0x{device_addr:02X} reg=0x{register:02X}: {exc}"
                    ) from exc

    def _read_reg(self, device_addr: int, register: int) -> int:
        """
        Read one byte from a register on a given I2C device.

        Args:
            device_addr: 7-bit I2C address.
            register:    Register address (8-bit).

        Returns:
            Byte value (0–255).

        Raises:
            IMUI2CError: After _I2C_MAX_RETRIES failed attempts.
        """
        for attempt in range(_I2C_MAX_RETRIES):
            try:
                value = self._bus.read_byte_data(device_addr, register)
                logger.trace(
                    "I2C read:  dev=0x{d:02X} reg=0x{r:02X} → 0x{v:02X}",
                    d=device_addr, r=register, v=value,
                )
                return value
            except OSError as exc:
                if attempt < _I2C_MAX_RETRIES - 1:
                    logger.warning(
                        "I2C read retry {a}/{m}: dev=0x{d:02X} reg=0x{r:02X}: {e}",
                        a=attempt + 1, m=_I2C_MAX_RETRIES,
                        d=device_addr, r=register, e=exc,
                    )
                    time.sleep(_I2C_RETRY_DELAY * (2 ** attempt))
                else:
                    raise IMUI2CError(
                        f"I2C read failed after {_I2C_MAX_RETRIES} attempts: "
                        f"dev=0x{device_addr:02X} reg=0x{register:02X}: {exc}"
                    ) from exc
        return 0   # unreachable, satisfies type checker

    def _read_block(self, device_addr: int, register: int, length: int) -> list[int]:
        """
        Read `length` consecutive bytes starting at `register`.

        Uses SMBus read_i2c_block_data which sends a repeated START condition:
          [START][ADDR+W][REG][REPEATED-START][ADDR+R][DATA × length][STOP]

        This is the most efficient way to read multi-byte sensor data — one
        transaction instead of `length` separate reads.

        Args:
            device_addr: 7-bit I2C address.
            register:    Starting register address.
            length:      Number of bytes to read (1–32 for smbus2).

        Returns:
            List of `length` unsigned byte values (0–255 each).

        Raises:
            IMUI2CError: After _I2C_MAX_RETRIES failed attempts.
        """
        for attempt in range(_I2C_MAX_RETRIES):
            try:
                data = self._bus.read_i2c_block_data(device_addr, register, length)
                logger.trace(
                    "I2C block read: dev=0x{d:02X} reg=0x{r:02X} len={l} → {data}",
                    d=device_addr, r=register, l=length,
                    data=' '.join(f'{b:02X}' for b in data),
                )
                return data
            except OSError as exc:
                if attempt < _I2C_MAX_RETRIES - 1:
                    logger.warning(
                        "I2C block read retry {a}/{m}: dev=0x{d:02X} reg=0x{r:02X}: {e}",
                        a=attempt + 1, m=_I2C_MAX_RETRIES,
                        d=device_addr, r=register, e=exc,
                    )
                    time.sleep(_I2C_RETRY_DELAY * (2 ** attempt))
                else:
                    raise IMUI2CError(
                        f"I2C block read failed after {_I2C_MAX_RETRIES} attempts: "
                        f"dev=0x{device_addr:02X} reg=0x{register:02X} "
                        f"len={length}: {exc}"
                    ) from exc
        return []   # unreachable

    # ── State guards ──────────────────────────────────────────────────────────

    def _require_connected(self) -> None:
        """Raise IMUNotInitialisedError if the I2C bus is not open."""
        if self._bus is None:
            raise IMUNotInitialisedError("I2C bus not open — call connect() first")

    def _require_configured(self) -> None:
        """Raise IMUNotInitialisedError if configure() has not completed."""
        self._require_connected()
        if not self._is_configured:
            raise IMUNotInitialisedError("Sensor not configured — call configure() first")


# ── Example / demo functions ──────────────────────────────────────────────────

def example_basic_reading() -> None:
    """
    Minimal example: connect, configure, read 10 samples, disconnect.
    """
    logger.info("=== Basic reading example ===")

    with MPU9250(bus_number=1, accel_range=AccelRange.G8, gyro_range=GyroRange.DPS1000) as imu:
        imu.configure()

        for i in range(10):
            data = imu.read()
            logger.info(
                "t={ts:.3f}s | "
                "a=({ax:+.3f}, {ay:+.3f}, {az:+.3f}) m/s² | "
                "g=({gx:+.4f}, {gy:+.4f}, {gz:+.4f}) rad/s | "
                "m=({mx:+.2f}, {my:+.2f}, {mz:+.2f}) μT | "
                "{mv}",
                ts=data.timestamp,
                ax=data.accel_x, ay=data.accel_y, az=data.accel_z,
                gx=data.gyro_x,  gy=data.gyro_y,  gz=data.gyro_z,
                mx=data.mag_x,   my=data.mag_y,   mz=data.mag_z,
                mv="MAG OK" if data.mag_valid else "MAG INVALID",
            )
            time.sleep(0.01)   # 100 Hz


def example_with_calibration() -> None:
    """
    Demonstrates calibration workflow.
    Place sensor flat and still before running.
    """
    logger.info("=== Calibration example ===")

    imu = MPU9250(bus_number=1)
    imu.connect()
    imu.configure()

    logger.info("Collecting calibration samples (hold sensor flat and still)...")
    cal = imu.calibrate_gyro_accel(num_samples=200, sample_delay=0.01)

    logger.info(
        "Calibration result:\n"
        "  Gyro  (rad/s): X={gx:+.6f}  Y={gy:+.6f}  Z={gz:+.6f}\n"
        "  Accel (m/s²):  X={ax:+.6f}  Y={ay:+.6f}  Z={az:+.6f}",
        gx=cal.gyro_bias_x,  gy=cal.gyro_bias_y,  gz=cal.gyro_bias_z,
        ax=cal.accel_bias_x, ay=cal.accel_bias_y, az=cal.accel_bias_z,
    )

    # Read one sample with calibration applied
    data = imu.read()
    logger.info(
        "After calibration: accel=({ax:+.4f}, {ay:+.4f}, {az:+.4f}) m/s²  "
        "(Z ≈ +9.807 when flat)",
        ax=data.accel_x, ay=data.accel_y, az=data.accel_z,
    )

    imu.disconnect()


def example_100hz_loop() -> None:
    """
    100 Hz control loop with timing measurement.
    """
    logger.info("=== 100 Hz loop example ===")

    TARGET_HZ  = 100
    PERIOD     = 1.0 / TARGET_HZ
    NUM_CYCLES = 500

    imu = MPU9250(bus_number=1, sample_rate_hz=TARGET_HZ)
    imu.connect()
    imu.configure()

    intervals: list[float] = []
    prev_ts = time.monotonic()

    for cycle in range(NUM_CYCLES):
        loop_start = time.monotonic()

        data = imu.read()

        # Measure actual inter-sample interval
        dt = data.timestamp - prev_ts
        intervals.append(dt)
        prev_ts = data.timestamp

        # --- Your ROV control code goes here ---
        # pid_depth.compute(setpoint=target_depth, measurement=data.accel_z, dt=dt)
        # pid_yaw.compute(setpoint=target_heading, measurement=data.gyro_z, dt=dt)

        # Sleep for the remainder of the period to maintain rate
        elapsed = time.monotonic() - loop_start
        sleep_time = PERIOD - elapsed
        if sleep_time > 0:
            time.sleep(sleep_time)

    import statistics
    mean_dt = statistics.mean(intervals[1:])    # skip first (no prev_ts yet)
    std_dt  = statistics.stdev(intervals[1:])
    logger.info(
        "Loop statistics over {n} cycles: mean_dt={m:.4f}s ({hz:.1f}Hz), "
        "std_dt={s:.5f}s, jitter={j:.2f}%",
        n=NUM_CYCLES,
        m=mean_dt, hz=1.0 / mean_dt if mean_dt > 0 else 0,
        s=std_dt,
        j=100.0 * std_dt / mean_dt if mean_dt > 0 else 0,
    )

    imu.disconnect()


def example_error_handling() -> None:
    """
    Demonstrates exception handling for each error type.
    """
    logger.info("=== Error handling example ===")

    imu = MPU9250(bus_number=1)

    # Not connected
    try:
        imu.read()
    except IMUNotInitialisedError as exc:
        logger.warning("Expected: {e}", e=exc)

    # Wrong bus number
    try:
        bad_imu = MPU9250(bus_number=99)
        bad_imu.connect()
    except IMUI2CError as exc:
        logger.warning("Expected: {e}", e=exc)

    # Wrong address (if hardware present)
    try:
        wrong_addr_imu = MPU9250(bus_number=1, address=0x12)
        wrong_addr_imu.connect()
    except (IMUI2CError, IMUNotFoundError) as exc:
        logger.warning("Expected: {e}", e=exc)


if __name__ == "__main__":
    logger.remove()
    logger.add(
        sink=lambda msg: print(msg, end=""),
        format="<green>{time:HH:mm:ss.SSS}</green> | <level>{level: <8}</level> | {message}",
        level="DEBUG",
    )

    for example in (
        example_basic_reading,
        example_with_calibration,
        example_100hz_loop,
        example_error_handling,
    ):
        try:
            example()
        except (IMUI2CError, IMUNotFoundError) as exc:
            logger.info("No hardware connected (expected in test environment): {e}", e=exc)
        print()
