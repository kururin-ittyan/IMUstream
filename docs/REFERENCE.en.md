# IMUstream Reference

English | [日本語](REFERENCE.md)

Version covered: v0.2.1 (`IMUSTREAM_VERSION`).
**Not yet verified on real hardware.** Verification covers host
tests (mock transport) and real compiles (Arduino Nano, and
XIAO ESP32-S3 in CI) only; no real sensor has been tested yet.
Read [Hardware verification notes](#hardware-verification-notes)
before using it on real hardware.

## Contents

- [Installation](#installation)
- [Supported sensors, boards and wiring](#supported-sensors-boards-and-wiring)
- [Basic flow](#basic-flow)
- [Minimal sketches (4 families)](#minimal-sketches-4-families)
- [Core API](#core-api)
- [State, errors and recovery](#state-errors-and-recovery)
- [Physical conversion](#physical-conversion)
- [Template parameters](#template-parameters)
- [MPU6xxx](#mpu6xxx)
- [MPU9xxx (magnetometer extension)](#mpu9xxx-magnetometer-extension)
- [BNO055 (fusion and magnetometer extensions)](#bno055-fusion-and-magnetometer-extensions)
- [BMI270](#bmi270)
- [BMI270 extensions: diagnostics and power](#bmi270-extensions-diagnostics-and-power)
- [BMI270 extensions: FIFO and interrupts](#bmi270-extensions-fifo-and-interrupts)
- [BMI270 extensions: feature engine](#bmi270-extensions-feature-engine)
- [BMI270 extensions: AUX](#bmi270-extensions-aux)
- [BMI270 extensions: calibration, self-test and NVM](#bmi270-extensions-calibration-self-test-and-nvm)
- [BMI270 extensions: SPI](#bmi270-extensions-spi)
- [Custom transports](#custom-transports)
- [Hardware verification notes](#hardware-verification-notes)
- [Out of scope](#out-of-scope)
- [License](#license)

## Installation

### Arduino Library Manager

Search for `IMUstream` in the Library Manager and install it; the
dependency [Wirestream](https://github.com/kururin-ittyan/Wirestream)
is installed together. The bundled transport adapter and all
examples assume Wirestream.

### Manual

1. Place [IMUstream](https://github.com/kururin-ittyan/IMUstream)
   and [Wirestream](https://github.com/kururin-ittyan/Wirestream)
   in the Arduino libraries folder (ZIP extraction works).
2. Include only the headers you need in your sketch.

The core (`IMUstream.h`) and the backends do not depend on Arduino
or Wirestream. With a custom transport you can use the library
without Wirestream (see [Custom transports](#custom-transports)).

## Supported sensors, boards and wiring

| Family | Header | Devices | I2C address |
| :--- | :--- | :--- | :--- |
| MPU6xxx | `IMUstreamMpu6xxx.h` | MPU-6000 / 6050, MPU-6500, MPU-6886 | 0x68 / 0x69 (AD0 pin) |
| MPU9xxx | `IMUstreamMpu9xxx.h` | MPU-9150 (AK8975), MPU-9250 (AK8963), MPU-9255 (secondary sources) | main 0x68 / 0x69 + mag 0x0C fixed |
| BMI270 | `IMUstreamBmi270.h` | BMI270 | 0x68 / 0x69 (SDO pin) |
| BNO055 | `IMUstreamBno055.h` | BNO055 (built-in fusion) | 0x28 / 0x29 (COM3 pin) |

- The address is chosen by the transport type (Wirestream
  `Device<Addr7<...>>`), not by the backend.
- Wire SDA / SCL to the board's I2C pins. Provide pull-up
  resistors if the module does not have them.
- If BNO055 COM3 is left unconnected, the internal pull-up makes
  the address 0x29. The BNO055 uses I2C clock stretching, so set
  the Wirestream timeout long enough to tolerate it.
- The MPU9xxx magnetometer appears on the main bus at 0x0C via
  I2C bypass. Two MPU9xxx devices on the same bus with bypass
  enabled will collide.
- Real compiles are verified on AVR (Arduino Nano). ESP32
  (XIAO ESP32-S3) is covered by CI. Other architectures are
  unverified (`architectures=avr,esp32` in library.properties).

Unused backends and extensions cost 0 bytes if not included.

## Basic flow

1. Initialize the bus (`Bus::begin()`, the caller's job).
2. Call `imu.begin()` for identity check and initialization. If
   the main-device identity register does not match, no settings
   are written. For an MPU9xxx magnetometer mismatch, however,
   it fails after the main-device settings have been written and
   I2C bypass has been enabled.
3. Read raw samples with `imu.read(raw)`. Convert with
   `Imu::to_physical(raw, phys)` only when physical units are
   needed (opt-in; if never called, no float code is linked).
4. Read family-specific data (magnetometer, fusion, ...) with
   `imu.readExtension(sample)`.
5. On failure, inspect `imu.last_error()` and recover with
   `imu.clear()` then `imu.begin()`.

Ranges, modes and ODRs are all template arguments (compile-time
constants). There is no runtime reconfiguration API. Invalid
values are rejected at compile time by `static_assert`.

## Minimal sketches (4 families)

See `examples/` (Mpu6xxxBasic / Mpu9xxxBasic / Bmi270Basic /
Bno055Basic) for complete sketches. The excerpts below show the
type setup and key points. Include order matters (Wirestream,
core, backend, adapter).

### MPU-6050 (MPU6xxx)

```cpp
#include <Wirestream.h>
#include <IMUstream.h>
#include <IMUstreamMpu6xxx.h>
#include <IMUstreamWirestream.h>

typedef wirestream::Bus<400000> Bus;
typedef wirestream::Device<wirestream::Addr7<0x68>,
                           wirestream::DefaultTraits, Bus> Device;
typedef imustream::WirestreamTransport<Device> Transport;
typedef imustream::Mpu6050<2, 250> Backend;  // +/-2g, +/-250 dps
typedef imustream::Imu<Transport, Backend> Imu;

static Transport transport;
static Imu imu(transport);

void setup() {
    Bus::begin();
    if (!imu.begin()) {
        // inspect imu.last_error() and transport.last_status
    }
}
void loop() {
    imustream::RawSample raw;
    imu >> raw;                 // stream operator also works
    if (imu) {
        imustream::PhysicalSample phys;
        Imu::to_physical(raw, phys);  // g / deg/s / degC
    } else {
        imu.clear();
        imu.begin();            // recovery is clear() then begin()
    }
}
```

For MPU-6500 / 6886, name the chip explicitly, e.g.
`imustream::Mpu6xxx<imustream::Mpu6Chip::Mpu6500>`
(`Mpu6050` is the only alias type).

### MPU-9250 (MPU9xxx, with magnetometer)

Bundle the main transport and the magnetometer transport (0x0C)
with `Mpu9xxxTransport`.

```cpp
#include <Wirestream.h>
#include <IMUstream.h>
#include <IMUstreamMpu9xxx.h>
#include <IMUstreamWirestream.h>

typedef wirestream::Bus<400000> Bus;
typedef wirestream::Device<wirestream::Addr7<0x68>,
                           wirestream::DefaultTraits, Bus> MainDevice;
typedef wirestream::Device<wirestream::Addr7<0x0C>,
                           wirestream::DefaultTraits, Bus> MagDevice;
typedef imustream::WirestreamTransport<MainDevice> MainTransport;
typedef imustream::WirestreamTransport<MagDevice> MagTransport;
typedef imustream::Mpu9xxxTransport<MainTransport, MagTransport>
    Transport;
typedef imustream::Mpu9xxx<imustream::Mpu9Chip::Mpu9250, 2, 250, 100>
    Backend;  // +/-2g, +/-250 dps, magnetometer 100Hz
typedef imustream::Imu<Transport, Backend> Imu;

static MainTransport main_transport;
static MagTransport mag_transport;
static Transport transport(main_transport, mag_transport);
static Imu imu(transport);
// setup: Bus::begin(); imu.begin();
// loop:  imu.read(raw); imu.readExtension(mag);
```

### BMI270

The config file (8192 bytes) is bundled, so `begin()` alone
initializes the device (see [BMI270](#bmi270)).

```cpp
#include <Wirestream.h>
#include <IMUstream.h>
#include <IMUstreamBmi270.h>
#include <IMUstreamWirestream.h>

typedef wirestream::Bus<400000> Bus;
typedef wirestream::Device<wirestream::Addr7<0x68>,
                           wirestream::DefaultTraits, Bus> Device;
typedef imustream::WirestreamTransport<Device> Transport;
typedef imustream::Bmi270<2, 2000, 100, 200> Backend;
// +/-2g, +/-2000 dps, accel 100Hz, gyro 200Hz
typedef imustream::Imu<Transport, Backend> Imu;

static Transport transport;
static Imu imu(transport);
// setup: Bus::begin(); imu.begin();  // config auto-upload
// loop:  imu.read(raw);
```

### BNO055 (NDOF fusion)

Boot takes about 400ms after power-up, so retry `begin()` after
`clear()` on failure.

```cpp
#include <Wirestream.h>
#include <IMUstream.h>
#include <IMUstreamBno055.h>
#include <IMUstreamWirestream.h>

typedef wirestream::Bus<400000> Bus;
typedef wirestream::Device<wirestream::Addr7<0x28>,
                           wirestream::DefaultTraits, Bus> Device;
typedef imustream::WirestreamTransport<Device> Transport;
typedef imustream::Bno055<imustream::Bno055Mode::Ndof> Backend;
typedef imustream::Imu<Transport, Backend> Imu;

static Transport transport;
static Imu imu(transport);
// setup: Bus::begin();
//        for (int i = 0; i < 10 && !imu.begin(); ++i) {
//            if (i < 9) { imu.clear(); delay(100); }
//        }
// loop:  imustream::Bno055FusionSample fusion;
//        imu.readExtension(fusion);
//        Backend::fusion_to_physical(fusion, phys);
```

## Core API

Everything lives in `namespace imustream`.

### `Imu<Transport, Backend>`

Represents one IMU. The caller owns the transport lifetime; `Imu`
holds only a reference. Copying/moving is deleted (to prevent
duplicated state). Do not use multiple `Imu` objects for the same
device.

| Method | Meaning |
| :--- | :--- |
| `explicit Imu(Transport&)` | Bind a transport. Bus initialization is separate |
| `bool begin()` | Identity check and initialization. True on success; while in fail state, does nothing and returns false |
| `bool beginWithConfig(const uint8_t* data, uint16_t len, bool progmem)` | Initialization with config data (BMI270 only; compile error on other backends) |
| `bool read(RawSample& out)` | Read one raw sample. `out` is unchanged on failure |
| `bool readExtension(Sample& out)` | Read a family-specific extension sample. `out` is unchanged on failure |
| `Imu& operator>>(RawSample& out)` | Stream-operator form of `read()`. Check `good()` etc. for success |
| `void clear()` | Reset state and drop begun. Does not change sensor settings |
| `bool good() / fail()` | State check |
| `explicit operator bool() / operator!()` | Same as `good()` |
| `Error last_error() const` | Most recent failure kind. Returns to `Error::None` on success |
| `bool begun() const` | Whether `begin()` has succeeded |
| `uint8_t state() const` | State bits (`goodbit` / `failbit`) |
| `const Backend::State& backend_state() const` | Read-only access to backend state (diagnostics, correction factors) |
| `static void to_physical(const RawSample&, PhysicalSample&)` | Raw-to-physical conversion (opt-in) |

### Sample types

```cpp
struct RawSample {          // raw values, all int16_t
    int16_t accel_x, accel_y, accel_z;
    int16_t gyro_x, gyro_y, gyro_z;
    int16_t temp;
};
struct PhysicalSample {     // physical units, all float
    float accel_x_g, accel_y_g, accel_z_g;      // g
    float gyro_x_dps, gyro_y_dps, gyro_z_dps;   // deg/s
    float temp_c;                               // degC
};
```

In configurations without temperature, `temp` is 0 and the
conversion must not be used. The BMI270 gyro X value is
GYR_CAS-corrected (see [BMI270](#bmi270)).

### Version constants

`IMUSTREAM_VERSION` (string), `IMUSTREAM_VERSION_MAJOR` /
`_MINOR` / `_PATCH`.

## State, errors and recovery

- Failures are **sticky**. While in fail state, `begin()`,
  `read()`, `readExtension()` and `>>` return false without
  touching the transport (so a dead bus is not hammered).
- Recovery is an explicit `clear()` then `begin()` retry.
  `clear()` also drops begun, so reading without `begin()` yields
  `Error::NotBegun` (values from an uninitialized device after a
  power cycle are never returned as valid).
- Exception: `Error::NotReady` (data not ready) and
  `Error::Overflow` (that sample alone is invalid) are transient
  and not sticky. They return false and set `last_error()`, but
  the state stays good, so you can simply retry.
- Invalid arguments to BMI270 extension functions return false
  without touching the transport, without becoming sticky and
  without changing `last_error()` (a caller mistake must not force
  re-initialization).

### `Error` values

| Value | Meaning | Typical action |
| :--- | :--- | :--- |
| `None` | Success | — |
| `Transport` | Transport failure (NACK, timeout, ...) | Wiring, address, pull-ups, bus speed. With Wirestream, `transport.last_status` has details |
| `IdentityMismatch` | Identity register differs from expected | Wrong sensor type, chip selection or address. For MPU9xxx magnetometer mismatch, main-device settings may already be written |
| `NotBegun` | Read before successful `begin()` | `clear()` then `begin()` |
| `DeviceError` | The device itself reports an error | BMI270: `diag_*` in `backend_state()`; BNO055: SYS_ERR etc. Then `clear()` and `begin()` |
| `NotReady` | Data not ready (transient) | Poll again |
| `Overflow` | That sample is out of range (transient, e.g. magnetometer HOFL) | Wait for the next sample |

## Physical conversion

`Imu::to_physical(raw, phys)` uses the backend compile-time
constants `accel_lsb_per_g` / `gyro_lsb_per_dps_x1000` and
`temperature_c(raw)`. If never called, no float code is linked.

Family-specific conversions are static backend functions:

- MPU9xxx: `Backend::mag_to_physical(mag, mphys)` (µT)
- BNO055: `Backend::fusion_to_physical(fusion, phys)`,
  `Backend::mag_to_physical(mag, mphys)` (µT)
- BMI270: `Backend::temperature_valid(raw)` /
  `temperature_c(raw)` (NaN for the invalid value),
  `Backend::sensor_time_us(ticks)`


## Template parameters

### `Mpu6xxx<Chip, AccelRangeG, GyroRangeDps>`

| Parameter | Default | Allowed values |
| :--- | :--- | :--- |
| `Chip` (`Mpu6Chip`) | `Mpu6050` | `Mpu6050` (6000 treated the same) / `Mpu6500` / `Mpu6886` |
| `AccelRangeG` | 2 | 2 / 4 / 8 / 16 |
| `GyroRangeDps` | 250 | 250 / 500 / 1000 / 2000 |

Alias: `Mpu6050<AccelRangeG, GyroRangeDps>`.

### `Mpu9xxx<Chip, AccelRangeG, GyroRangeDps, MagRateHz>`

| Parameter | Default | Allowed values |
| :--- | :--- | :--- |
| `Chip` (`Mpu9Chip`) | `Mpu9250` | `Mpu9150` / `Mpu9250` / `Mpu9255` |
| `AccelRangeG` | 2 | 2 / 4 / 8 / 16 |
| `GyroRangeDps` | 250 | 250 / 500 / 1000 / 2000 |
| `MagRateHz` | 100 | 8 / 100 (AK8963 continuous rate; ignored for AK8975, but invalid values are still rejected) |

### `Bno055<Mode, AccelRangeG, GyroRangeDps>`

| Parameter | Default | Allowed values |
| :--- | :--- | :--- |
| `Mode` (`Bno055Mode`) | `Ndof` | See below |
| `AccelRangeG` | 4 | 2 / 4 / 8 / 16 |
| `GyroRangeDps` | 2000 | 125 / 250 / 500 / 1000 / 2000 |

In fusion modes (`Imu` / `Compass` / `M4g` / `NdofFmcOff` /
`Ndof`) ranges are auto-controlled with effective values fixed at
±4g / 2000 dps, so any other specification is rejected at
compile time.

`Bno055Mode`: `AccOnly` / `MagOnly` / `GyroOnly` / `AccMag` /
`AccGyro` / `MagGyro` / `Amg` (raw 3-sensor, no fusion) /
`Imu` (accel+gyro) / `Compass`, `M4g` (accel+mag) /
`NdofFmcOff`, `Ndof` (9-axis fusion).

### `Bmi270<...>`

```cpp
template <int AccelRangeG = 2, int GyroRangeDps = 2000,
          int AccelOdrHz = 100, int GyroOdrHz = 200,
          int ChunkSize = 32,
          bool AccelFilterPerf = true, int AccelBwp = 2,
          bool GyroFilterPerf = true, bool GyroNoisePerf = false,
          int GyroBwp = 2, typename ConfigTag = /* automatic */>
struct Bmi270;
```

| Parameter | Default | Allowed values / conditions |
| :--- | :--- | :--- |
| `AccelRangeG` | 2 | 2 / 4 / 8 / 16 |
| `GyroRangeDps` | 2000 | 125 / 250 / 500 / 1000 / 2000 |
| `AccelOdrHz` | 100 | 25 / 50 / 100 / 200 / 400 / 800 / 1600 (below 25Hz not exposed) |
| `GyroOdrHz` | 200 | 25 / 50 / 100 / 200 / 400 / 800 / 1600 / 3200 |
| `ChunkSize` | 32 | Bytes per config upload chunk. Even, 2..256 |
| `AccelFilterPerf` | true | true = performance-optimized, false = power-optimized (averaging) |
| `AccelBwp` | 2 | Performance mode 0..3 (0=OSR4, 1=OSR2, 2=normal, 3=CIC). Power mode 0..7 (average of 2^AccelBwp samples). Power mode requires `(1<<AccelBwp) * AccelOdrHz <= 1600` |
| `GyroFilterPerf` | true | false (low power) requires `GyroOdrHz <= 100` |
| `GyroNoisePerf` | false | Gyro noise_perf bit |
| `GyroBwp` | 2 | 0=OSR4, 1=OSR2, 2=normal |
| `ConfigTag` | automatic | Normally not specified; carries the opt-out macro state in the type |

## MPU6xxx

- `begin()` checks WHO_AM_I (6050 family 0x68 / 6500 0x70 /
  6886 0x19; on mismatch nothing is written and
  `IdentityMismatch` is returned), applies 6886-specific
  initialization, wakes the device, waits 100ms for gyro start-up,
  normalizes leftover state (axis standby, DLPF, divider, FIFO,
  interrupts, ...) and sets the ranges. It converges to a known
  state even when only the MCU rebooted (user offsets and similar
  previous settings are not erased).
- DLPF is left at its default (wide bandwidth, gyro 8kHz output).
  Mind noise and aliasing when polling. There is no DRDY freshness
  guarantee.
- Temperature conversion is per chip (6050 family
  `raw/340+36.53`, 6500 `raw/333.87+21`, 6886 `raw/326.8+25`).
- There is no extension sample (`readExtension`).
- Interrupts, DMP, FIFO and calibration are out of scope.
- Whether burst reads on 6500 / 6886 are guaranteed to be from a
  single sampling instant is not stated in the datasheets and is
  unconfirmed.

## MPU9xxx (magnetometer extension)

- `begin()` checks the main device, applies the 6-axis settings
  (same procedure as MPU6xxx), enables I2C bypass, checks the
  magnetometer WIA (0x48), reads the ASA sensitivity adjustment
  values and sets the AK8963 measurement mode.
  **Magnetometer initialization is mandatory; without a
  magnetometer the 6-axis part cannot be opened either.** If you
  do not need the magnetometer, use the MPU6xxx family instead
  (note the 9250 WHO_AM_I differs from the 6500, so it cannot be
  used as-is).
- The 9255 WHO_AM_I 0x73 comes from secondary sources only; it is
  treated as a 9250. The 9150 WHO_AM_I cannot be distinguished
  from the 6050.

### `MagSample` / `MagPhysicalSample`

```cpp
struct MagSample {              // ASA-adjusted raw values
    int16_t x, y, z;
    bool data_skipped;          // a sample was dropped since last read
};
struct MagPhysicalSample { float x_ut, y_ut, z_ut; };  // µT
```

- Read with `imu.readExtension(mag)`; convert with
  `Backend::mag_to_physical(mag, mphys)`
  (AK8963 0.15 µT/LSB, AK8975 0.3 µT/LSB).
- Magnetometer axes are in the magnetometer die frame and do not
  match the accel/gyro axes (on the 9250, mag X = accel Y,
  mag Y = accel X, mag Z = −accel Z). No axis conversion is done;
  convert on the caller side before feeding attitude estimation.
  The 9150 correspondence is unconfirmed.
- On AK8963, if DRDY is not set, `NotReady` (transient) is
  returned without touching the data. HOFL (magnetic overflow)
  yields `Overflow` (transient).
- AK8975 (9150) starts a single measurement on every read and
  blocks for up to about 20ms. Timeout yields `NotReady`.

## BNO055 (fusion and magnetometer extensions)

- Units are fixed to mg / deg/s / deg / degC. Accel 1 LSB = 1 mg,
  gyro 16 LSB/(deg/s), Euler angles 16 LSB/deg, temperature
  1 LSB = 1 degC. Heading is 0–360deg, roll ±90deg,
  pitch ±180deg.
- `begin()` polls for the ID response for up to about 500ms,
  configures units, power and page-1 ranges in CONFIG mode, then
  switches to the operating mode. It verifies settings by
  read-back and checks SYS_ERR. Even if it fails on page 1, the
  next `begin()` restores the page and retries.
- Axis remap and temperature source are normalized to defaults;
  offset/calibration values and external crystal selection are
  not touched.
- In fusion modes the accel/gyro registers are offset-corrected
  values, not strictly raw.
- Whether values of sensors disabled by the mode read as 0 or hold
  the previous value is not stated in the datasheet and is
  unconfirmed. The temperature source is the accelerometer, so
  temperature may not update in accel-disabled modes.

### `Bno055FusionSample` / `Bno055FusionPhysical`

```cpp
struct Bno055FusionSample {     // raw values
    int16_t quat_w, quat_x, quat_y, quat_z;        // 16384 = 1.0
    int16_t euler_heading, euler_roll, euler_pitch; // 16 LSB/deg
    int16_t linear_accel_x, linear_accel_y, linear_accel_z; // mg
    int16_t gravity_x, gravity_y, gravity_z;       // mg
    uint8_t calib_stat;  // [7:6]sys [5:4]gyro [3:2]accel [1:0]mag
};
struct Bno055FusionPhysical {   // converted
    float quat_w, quat_x, quat_y, quat_z;
    float heading_deg, roll_deg, pitch_deg;
    float linear_accel_x_g, linear_accel_y_g, linear_accel_z_g;
    float gravity_x_g, gravity_y_g, gravity_z_g;
    uint8_t calib_sys, calib_gyro, calib_accel, calib_mag; // 0-3 each
};
```

Read with `imu.readExtension(fusion)` and convert with
`Backend::fusion_to_physical(fusion, phys)`. Calling it in a
non-fusion mode is a compile error.

### `Bno055MagSample` / `Bno055MagPhysical`

```cpp
struct Bno055MagSample { int16_t x, y, z; };        // 16 LSB/µT
struct Bno055MagPhysical { float x_ut, y_ut, z_ut; };
```

Read with `imu.readExtension(mag)` and convert with
`Backend::mag_to_physical(mag, mphys)`.

## BMI270

### Bundled config file and zero-setup initialization

The BMI270 requires an 8192-byte config file upload after every
power-up and soft reset; it cannot measure before that. The
official BMI270_SensorAPI `bmi270_config_file` (BSD-3-Clause) is
bundled, so `imu.begin()` alone initializes the device with
nothing to prepare.

- The Flash cost is +8192 bytes as a single copy, linked only
  when BMI270 `begin()` is used. Even across multiple TUs and
  different `Bmi270<...>` types, only one copy is linked. On AVR
  it lives in PROGMEM and costs no RAM.
- Whether an upload is needed is decided from the real device's
  INTERNAL_STATUS, so both "only the sensor lost power" and
  "only the MCU rebooted" converge via `clear()` then `begin()`
  on the same `Imu` object. On initialization failure it soft
  resets and retries once.
- On `DeviceError`, diagnostics (INTERNAL_STATUS / ERR_REG /
  EVENT) may remain in `imu.backend_state()` `diag_*`
  (check `diag_valid`).

### Opt-out (your own blob)

To avoid the Flash cost, define this before including
`IMUstreamBmi270.h`:

```cpp
#define IMUSTREAM_BMI270_NO_BUNDLED_CONFIG
#include <IMUstreamBmi270.h>
// imu.beginWithConfig(data, len, progmem);  // len must be 8192
```

- With opt-out, `begin()` without a blob succeeds only as a
  settings re-apply when the device is already initialized in the
  same power session; otherwise it returns `DeviceError` without
  writing settings.
- `beginWithConfig()` can also be used with the bundled config.
  Passing a blob different from the one you uploaded to an
  already-initialized device yields `DeviceError` (use `begin()`
  to accept an initialized device).
- The macro state is part of the `Bmi270` type as a type tag, so
  differing definitions across TUs do not violate the ODR; they
  become different types, and code sharing the type gets a link
  error instead.

### CAS correction and temperature

- Gyro X is returned GYR_CAS cross-sensitivity corrected
  (`x -= factor_zx * z / 512`, saturating; applied on normal
  reads, extension samples and FIFO frames). The factor is
  `imu.backend_state().cas_factor` (validity: `cas_valid`).
  The uncorrected value can be back-computed from the factor, but
  saturation and integer-division truncation mean exact inversion
  is not guaranteed.
- Temperature is 1/512 degC/LSB with raw 0 = 23 degC. The invalid
  value `raw = -32768` is detected by
  `Backend::temperature_valid(raw)`, and `temperature_c(raw)`
  returns NaN for it.
- If only the sensor loses power and is re-powered after
  `begin()`, `read()` itself may return reset values as a valid
  sample. Poll `Bmi270Status` `por_detected()` /
  `internal_message()` periodically if detection matters.


## BMI270 extensions: diagnostics and power

Extension samples and power APIs are in `IMUstreamBmi270.h`
itself.

### `Bmi270Sample` / `Bmi270Status`

```cpp
struct Bmi270Sample {
    RawSample raw;          // gyro X is CAS-corrected
    uint32_t sensor_time;   // 24-bit, 39.0625 µs/LSB, wraps ~655.36s
    uint8_t status;         // STATUS raw value (just before the read)
};
struct Bmi270Status {       // all uint8_t raw values
    uint8_t status, err_reg, event, internal_status, saturation;
    // predicates:
    // drdy_acc() / drdy_gyr() / drdy_aux() / cmd_ready() / aux_busy()
    // fatal_err() / fifo_err() / aux_err()
    // por_detected() / config_error_code()
    // internal_message() / init_ok()
    // saturated_acc() / saturated_gyr()
};
```

```cpp
imustream::Bmi270Sample sample;
if (imu.readExtension(sample)) {
    uint32_t us = Backend::sensor_time_us(sample.sensor_time);
}
imustream::Bmi270Status st;
if (imu.readExtension(st)) {
    if (st.por_detected()) { /* power loss / re-power detected */ }
}
```

Note: reading `Bmi270Status` clears ERR_REG / EVENT
(clear-on-read), so that read clears `fifo_err` / `aux_err` and
`por_detected`. Saturation flags indicate raw-sample saturation
at the filter input stage and can be set even when the output has
not reached the rail. Sensor time is the value at read start, not
the sample instant itself.

### Power modes

```cpp
enum class Bmi270PowerMode : uint8_t {
    Suspend,        // all sensors off + APS, ~3.5 µA
    Configuration,  // all sensors off, APS off, ~120 µA
    LowPower,       // measuring with APS; requires filter_perf=0
    Normal          // re-apply settings + APS off
};

bool imustream::bmi270_set_power(imu, mode);
bool imustream::bmi270_set_fast_power_up(imu, enable);
bool imustream::bmi270_soft_reset(imu);
```

- `LowPower` requires `filter_perf=false` for both accel and
  gyro. Types that do not satisfy this, and out-of-enum modes,
  return false without touching the transport (non-sticky).
- During Suspend / Configuration, `read()` returns `NotReady`
  instead of treating held values as valid. Resume with `Normal`
  or `LowPower`; `clear()` / `begin()` are not needed.
- `bmi270_set_fast_power_up(true)` shortens gyro start-up from
  45ms to 2ms at higher current draw.
- `bmi270_soft_reset()` also calls `imu.clear()` on success, so
  follow it with `imu.begin()` to re-upload the config and
  re-initialize.

## BMI270 extensions: FIFO and interrupts

`#include <IMUstreamBmi270Fifo.h>` (opt-in, 0 bytes if unused).

```cpp
using namespace imustream;
Bmi270FifoConfig cfg;              // acc+gyr, header, time on (defaults)
bmi270_fifo_configure(imu, cfg);
bmi270_fifo_flush(imu);            // drop old-format frames
Bmi270FifoReader<> reader;
reader.reset();
Bmi270FifoFrame frame;
if (reader.read_frame(imu, cfg, frame)) {
    if (frame.has_acc) { /* frame.accel_x/y/z */ }
    if (frame.has_gyr) { /* frame.gyro_x/y/z (x CAS-corrected) */ }
    if (frame.has_sensor_time) { /* frame.sensor_time */ }
}
// false with imu.last_error() == Error::NotReady means
// "no data right now" (transient, polling is fine)
```

### `Bmi270FifoConfig` (main fields)

| Field | Default | Meaning / constraints |
| :--- | :--- | :--- |
| `acc_en` / `gyr_en` / `aux_en` | true / true / false | Sensors fed into the FIFO |
| `aux_burst_len` | 0 | Required 1 / 2 / 6 / 8 when `aux_en`; a declaration matching the AUX-side setting |
| `header_en` | true | Header mode / headerless |
| `stop_on_full` | false | Stop when full |
| `time_en` | true | Sensortime enabled |
| `watermark` | 512 | Bytes, 0..8191. FIFO capacity is 2048 bytes with the standard config |
| `acc_downs` / `gyr_downs` | 0 | Downsampling factor 2^k, k=0..7 |
| `acc_filt` / `gyr_filt` | true | Filtered data |
| `tag_int1` / `tag_int2` | 0 | 0=int_edge, 1=int_level, 2=acc_sat, 3=gyr_sat (header mode only) |

- The `cfg` passed to `reader.read_frame()` must match the
  device-side configuration (especially `header_en` and
  `aux_burst_len`). After changing the format,
  `bmi270_fifo_flush()` plus `reader.reset()` are mandatory.
- Headerless mode assumes all enabled sensors share the same ODR.
- Sensors themselves are not enabled here (that is begin / AUX
  extension work); stopped sensors produce no frames.
- The FIFO shares memory with the self-test stream storage. Do
  not enable the FIFO during self-test; afterwards restart from
  flush + reset.
- `bmi270_fifo_length(imu, out)` reads the FIFO byte count
  (excluding sensortime frames).
- `Bmi270FifoReader<Capacity>` takes Capacity 21..2048,
  default 128 bytes. Use one reader per imu / configuration.

### `Bmi270FifoFrame`

Carries `has_acc` / `has_gyr` / `has_aux`, `accel_x/y/z`,
`gyro_x/y/z` (x CAS-corrected), `aux[8]` + `aux_len`, `tag`,
`skipped` (preceding skip total), `has_sensor_time` +
`sensor_time`, and `config_changed` + `config_change`. There is
no temperature frame.

### Interrupts

```cpp
Bmi270InterruptConfig icfg;
icfg.int1_output_en = true;
icfg.int1_active_high = true;
icfg.map_data = BMI270_INT_FWM1;                 // watermark -> INT1
icfg.map_feat_int1 = BMI270_FEAT_INT_ANY_MOTION; // feature must be on
bmi270_interrupt_configure(imu, icfg);

uint8_t s0 = 0, s1 = 0;
if (bmi270_interrupt_status(imu, s0, s1)) {      // clear-on-read
    if (s1 & BMI270_INT_STATUS1_FWM) { /* watermark reached */ }
}
```

- `Bmi270InterruptConfig` holds INT1/INT2 output enable,
  polarity, open-drain and input enable, `latched`, `map_data`
  (combination of `BMI270_INT_*`), `map_feat_int1/2`
  (combination of `BMI270_FEAT_INT_*`) and `err_mask`.
- Feature interrupts do not fire unless the feature engine
  feature is enabled.
- `bmi270_interrupt_status()` is clear-on-read. Interpret `s0`
  with the feature-side `bmi270_int_*` bits and `s1` with
  `BMI270_INT_STATUS1_*`. Do not also read
  `bmi270_feature_int_status()` (events would be lost).
- Pin control itself is the caller's job.

## BMI270 extensions: feature engine

`#include <IMUstreamBmi270Feature.h>` (opt-in). Requires a
successful `imu.begin()` with the accelerometer enabled. With
`acc_filter_perf=0` (power-optimized), accel ODR of at least
50Hz is required.

```cpp
using namespace imustream;
Bmi270AnyMotionConfig any;
any.duration_samples = 5;        // 20ms units -> fires after 100ms
any.threshold = 100;             // raw value
any.select_x = any.select_y = any.select_z = true;
any.enable = true;
bmi270_feature_any_motion(imu, any);

Bmi270StepConfig step;
step.en_detector = true;
step.en_counter = true;
step.en_activity = true;
step.watermark_steps = 100;      // multiples of 20 only
bmi270_feature_step(imu, step);

uint8_t st = 0;
if (bmi270_feature_int_status(imu, st)) {   // clear-on-read
    if (st & bmi270_int_any_motion) { /* any-motion fired */ }
    if (st & bmi270_int_step) { /* step detected */ }
}
uint32_t count = 0;
bmi270_feature_step_count(imu, count);
```

| Function | Description |
| :--- | :--- |
| `bmi270_feature_any_motion(imu, cfg)` | Any motion. `duration_samples` (0..8191, 20ms units), `threshold` (0..2047 raw), `select_x/y/z` (at least one axis when enabling), `enable` |
| `bmi270_feature_no_motion(imu, cfg)` | No motion, same config (`Bmi270NoMotionConfig`) |
| `bmi270_feature_significant_motion(imu, enable, block_size_samples)` | Significant motion |
| `bmi270_feature_step(imu, cfg)` | Step detector / counter / activity. `watermark_steps` is a multiple of 20, 0..20460 |
| `bmi270_feature_step_count(imu, out)` | Step count (32-bit) |
| `bmi270_feature_step_reset(imu)` | Reset the step counter |
| `bmi270_feature_activity_gesture(imu, activity, gesture)` | Activity class (`Bmi270WristActivity`) and gesture (`Bmi270WristGesture`) |
| `bmi270_feature_wrist_gesture(imu, enable, right_arm)` | Wrist gesture |
| `bmi270_feature_wrist_wear_wakeup(imu, enable)` | Wrist wear wakeup |
| `bmi270_feature_axis_remap(imu, map_x, sign_x, map_y, sign_y, map_z, sign_z)` | Feature-input axis remap (normal sample axes unchanged) |
| `bmi270_feature_int_status(imu, status0)` | Read INT_STATUS_0 (clear-on-read, `bmi270_int_*` bits) |

- The mg conversion for motion thresholds,
  `bmi270_motion_threshold_mg(threshold)` (about 0.488 mg/LSB),
  is a derived estimate, not a datasheet-guaranteed conversion.
- Routing to INT1/INT2 is configured on the FIFO side with
  `bmi270_interrupt_configure()`.
- tap / orientation / flat / high-g / low-g are legacy-config
  only, mutually exclusive with the bundled base config, and not
  implemented.

## BMI270 extensions: AUX

`#include <IMUstreamBmi270Aux.h>` (opt-in). Generic AUX I2C
master transport only; sensor-specific initialization,
compensation and interpretation (e.g. BMM150) are the caller's
job.

```cpp
using namespace imustream;
Bmi270AuxConfig cfg;
cfg.i2c_addr = 0x10;        // external sensor 7-bit address (example)
cfg.odr_code = 8;           // 1..11 (1=0.78Hz, doubling, 11=800Hz)
cfg.offset = 0;             // 0..15, phase offset in 2.5ms units
cfg.burst_len = 6;          // 1 / 2 / 6 / 8
cfg.data_addr = 0x42;       // first register read in data mode (example)
cfg.trigger_addr = 0x4C;    // harmless register written each cycle
cfg.trigger_data = 0x01;

bmi270_aux_setup(imu, cfg);                 // setup mode
bmi270_aux_write(imu, 0x4B, 0x01);          // sensor init (example)
uint8_t id = 0;
bmi270_aux_read(imu, 0x40, &id, 1);         // manual read (example)

bmi270_aux_start(imu, cfg);                 // start data mode
uint8_t sample[8];
if (bmi270_aux_sample(imu, sample)) {
    // first cfg.burst_len bytes are valid; the rest is undefined
}
bmi270_aux_stop(imu);                       // back to manual mode
```

- Flow: `bmi270_aux_setup()` → manual read/write to initialize
  the sensor → `bmi270_aux_start()` → `bmi270_aux_sample()` →
  `bmi270_aux_stop()`.
- In data mode, "trigger write then data read" runs every cycle.
  The write cannot be suppressed even for sensors that need no
  trigger, so point it at a harmless register.
- APS is disabled by both setup and start and is not restored.
  To return to low power, re-apply the power mode after
  `bmi270_aux_stop()`.
- aux_busy timeouts and mode mismatches are transient
  `NotReady`.
- When combined with FIFO, match `burst_len` with the FIFO
  config's `aux_burst_len`.


## BMI270 extensions: calibration, self-test and NVM

`#include <IMUstreamBmi270Calib.h>` (opt-in). Requires a
successful `imu.begin()` first. Invalid arguments return false
without touching the transport (non-sticky).

### Offset compensation

```cpp
using namespace imustream;
Bmi270AccelOffset aoff;   // int8_t x/y/z, 3.9 mg/LSB, +/-0.5g
bool aen = false;
bmi270_accel_offset_get(imu, aoff, aen);
bmi270_accel_offset_set(imu, aoff, true);

Bmi270GyroOffset goff;    // int16_t x/y/z, 10-bit, 61 mdps/LSB, +/-31 dps
bool gen = false;
bmi270_gyro_offset_get(imu, goff, gen);
bmi270_gyro_offset_set(imu, goff, true);   // range -512..511
```

Offset values are added to the data. To cancel an error, write
the sign-inverted value (FOC returns / writes already-inverted
values). No `clear()` / `begin()` is needed after success.

### IOC / FOC

```cpp
bmi270_gyro_ioc_set(imu, true);    // gyro self offset compensation

Bmi270AccelOffset aresult;
bmi270_accel_foc(imu, 2, false, aresult);  // still, +1g on z axis
Bmi270GyroOffset gresult;
bmi270_gyro_foc(imu, gresult);             // still, about 6.4s
```

- While IOC is enabled, do not call
  `bmi270_gyro_offset_set()` or `bmi270_gyro_foc()` (the device
  updates the registers internally). Disabling IOC also stops
  manual offset compensation.
- FOC assumes the device is still. Moving during measurement
  (accel about 2.6s, gyro about 6.4s) bakes in a wrong offset
  (it disappears on power loss unless saved to NVM).
- Accel FOC `gravity_axis` is 0=x, 1=y, 2=z; `negative` selects
  the posture where −1g acts on that axis. If the selected axis
  is outside ±1g±2%, it returns `DeviceError` and writes no
  offset.
- On success the offset is written and enabled, and `result`
  holds the same value. Measurement can continue immediately.

### Self-test

```cpp
Bmi270SelfTestResult ares;
if (bmi270_accel_self_test(imu, ares)) {
    // ares.passed, ares.diff_x_mg / diff_y_mg / diff_z_mg
}
imu.begin();  // clear() already done on success; re-init required

Bmi270GyroSelfTestResult gres;
if (bmi270_gyro_self_test(imu, gres)) {
    // gres.passed, axis_x_ok / axis_y_ok / axis_z_ok,
    // gres.g_trig_status
}
imu.begin();
```

- Sensor settings are left broken afterwards. **On success
  `imu.clear()` has already been called, so `imu.begin()` is
  mandatory.** On failure the state is sticky fail; recover with
  `clear()` then `begin()`.
- A failing result (`passed=false`) still returns true if the
  test itself completed normally. Pass/fail and API success are
  separate.
- Gyro self-test may need to re-download part of the bundled
  config blob depending on the device. With opt-out, entering
  that path returns `DeviceError`.

### Gyro gain update

```cpp
bmi270_gyro_gain_update(imu, 1.0f, 1.0f, 1.0f);  // each 0.75..1.25
```

Out-of-range values (including NaN) return false without
touching the transport. No `clear()` / `begin()` is needed after
success.

### NVM save (dangerous)

```cpp
bmi270_nvm_save(imu, Bmi270NvmSaveConfirm(14));
imu.begin();  // clear() already done on success; re-init required
```

- **NVM writes are limited to 14 over the device lifetime** and
  are irreversible. The explicit token
  `Bmi270NvmSaveConfirm(14)` is required to prevent accidental
  calls.
- The whole NVM is saved (`NV_CONF`, offsets, AUX trim,
  sensitivity correction, ...), so the current `NV_CONF` is
  baked in as-is. Depending on `spi_en` and similar bits, the
  interface could be fixed unintentionally; always check current
  values before saving.
- On success `imu.clear()` has already been called, so
  `imu.begin()` is mandatory.

## BMI270 extensions: SPI

`#include <IMUstreamBmi270Spi.h>` (opt-in). A 4-wire SPI
transport adapter. CS control, mode and speed are the caller's
responsibility (mode 0 / mode 3, max 10MHz, MSB first, CS idle
High).

```cpp
struct MySpi {
    static uint8_t transfer(uint8_t byte);  // 1 byte full-duplex, CS asserted
    static void select(bool active);        // true asserts CS
};

imustream::Bmi270SpiTransport<MySpi> transport;
imustream::Imu<imustream::Bmi270SpiTransport<MySpi>,
               imustream::Bmi270<> > imu(transport);
transport.begin();  // confirm SPI selection (recommended; auto on
                    // first access if omitted)
imu.begin();        // config blob upload also works over SPI
```

- On a shared bus, implement `select(true)` as
  `SPI.beginTransaction(settings)` and `select(false)` as
  `SPI.endTransaction()`.
- Dummy-byte handling on reads and SPI re-selection after soft
  reset are absorbed by the adapter.
- SPI has no ACK, so transport success is always true; a missing
  device is detected by the CHIP_ID check.
- 3-wire SPI is not supported (the initial interface-switch
  procedure is not in the datasheet and cannot be verified).
- Outside Arduino, pass a Delay type with `delay_ms` as the
  second template argument
  (`Bmi270SpiTransport<MySpi, MyDelay>`).

## Custom transports

A transport is a small type with the following methods. State is
managed by `Imu`; the transport only reports success/failure.

```cpp
struct MyTransport {
    bool writeReg(uint8_t reg, uint8_t value);
    bool readRegs(uint8_t reg, uint8_t *buf, uint8_t len);
    // burst read; buf contents are not guaranteed on failure

    // required by some backends:
    bool writeRegs(uint8_t reg, const uint8_t *buf, uint16_t len);
    bool writeRegsProgmem(uint8_t reg, const uint8_t *buf,
                          uint16_t len);
    void delayMs(uint16_t ms);  // must wait at least ms (contract)
};
```

- Extra methods are required only by the backends that need them
  (BMI270: `writeRegs` / `writeRegsProgmem` / `delayMs`;
  BNO055 and MPU families: `delayMs`). Unused backends need no
  implementation and cost no code.
- The `delayMs` contract is "wait at least the given ms".
  Returning early breaks initialization sequences.
- The Wirestream adapter (`IMUstreamWirestream.h`) requires
  `Wirestream.h` to be included first (it is not included
  unconditionally). The most recent Wirestream Status is kept in
  `transport.last_status`. Outside Arduino it is a compile error.

## Hardware verification notes

**No family has been verified on real hardware yet.** First
things to check on real hardware:

- Wiring, address, pull-ups and successful `begin()`. At rest,
  accel magnitude about 1g, gyro about 0, temperature near room
  temperature.
- Disconnect during operation → fail → `clear()` → `begin()`
  recovers.
- MPU6xxx: real WHO_AM_I values per chip (especially 6500 /
  6886), scale tracking across range changes.
- MPU9xxx: 0x0C responds via bypass, magnetic vector magnitude
  near the geomagnetic field (about 25–65 µT), magnetometer vs
  accel axis sign correspondence.
- BMI270: config upload completes initialization, upload time,
  residual error after CAS correction (X leakage while rotating
  about Z), and each of FIFO / interrupts / features / AUX /
  calibration & self-test / SPI. Do not casually try NVM save
  (14-write lifetime limit).
- BNO055: boot wait time, clock stretching vs Wirestream
  timeout, calibration progress in NDOF, Euler angle orientation
  and axis definition, LSB value of 1g at rest (unit setting
  check).

## Out of scope

Attitude estimation filters, general axis conversion (except
BMI270 feature-input remap), MPU / BNO055 FIFO and DMP details,
BMI270 legacy-config features (tap / orientation / flat /
high-g / low-g), the separate 6kB FIFO config, OIS-specific
paths, 3-wire SPI, and AUX-attached sensor-specific
initialization/compensation. BMI270 accel ODR below 25Hz is not
exposed.

## License

Pinstream Low Copyright Custom License v2.4 (name replaced with
IMUstream only). The Japanese `LICENSE` is authoritative; the
English `LICENSE_EN.md` is a reference translation.

Exception: the BMI270 config file in
`src/IMUstreamBmi270Config.h` is Bosch Sensortec BSD-3-Clause,
with the copyright notice and full text kept in
`LICENSES/BSD-3-Clause-BoschSensortec.txt`.
