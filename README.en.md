# IMUstream

English | [日本語](README.md)

A C++11 header-only Arduino library that handles the BMI270, BNO055,
MPU9xxx and MPU6xxx families through a unified interface. It is the
domain layer of the Stream series. No dynamic allocation, no virtual
functions; ranges and modes are compile-time constants, and physical
conversion and extension samples (magnetometer, fusion) are opt-in.
Transport is abstracted, and a Wirestream adapter is included as
opt-in.

v0.1.0 (not yet verified on real hardware; see Verification below).

## Installation and supported environments

Installing IMUstream from the Arduino Library Manager also installs
the dependency Wirestream (the transport adapter and all examples
assume Wirestream; the core itself uses an abstract transport, so a
custom transport can also be implemented). Real compiles have been
verified on AVR (Arduino Nano) and ESP32 (XIAO ESP32-S3). Other
architectures are unverified.

## Supported families

| Family | Header | Devices | Address |
| :--- | :--- | :--- | :--- |
| MPU6xxx | `IMUstreamMpu6xxx.h` | MPU-6000/6050, MPU-6500, MPU-6886 | 0x68/0x69 |
| MPU9xxx | `IMUstreamMpu9xxx.h` | MPU-9150 (AK8975), MPU-9250/9255 (AK8963) | main 0x68/0x69 + mag 0x0C |
| BMI270 | `IMUstreamBmi270.h` | BMI270 | 0x68/0x69 |
| BNO055 | `IMUstreamBno055.h` | BNO055 (built-in fusion) | 0x28/0x29 |

Unused backends cost 0 bytes if their header is not included.

## Usage (MPU-6050 example)

```cpp
#include <Wirestream.h>
#include <IMUstream.h>
#include <IMUstreamMpu6xxx.h>
#include <IMUstreamWirestream.h>

typedef wirestream::Bus<400000> Bus;
typedef wirestream::Device<wirestream::Addr7<0x68>,
                           wirestream::DefaultTraits, Bus> Device;
typedef imustream::WirestreamTransport<Device> Transport;
typedef imustream::Imu<Transport, imustream::Mpu6050<2, 250> > Imu;

Transport transport;
Imu imu(transport);

Bus::begin();
if (!imu.begin()) {
    // imu.last_error(): Transport / IdentityMismatch etc.
    // transport.last_status: Wirestream Status detail
}
imustream::RawSample raw;
imu >> raw;
if (imu) {
    imustream::PhysicalSample phys;
    Imu::to_physical(raw, phys);  // opt-in conversion (g / deg/s / degC)
}
```

Minimal examples for each family are in `examples/` (Mpu6xxxBasic /
Mpu9xxxBasic / Bmi270Basic / Bno055Basic).

### State semantics

- `good()` / `fail()`. Failure is **sticky**: while in `fail`,
  `begin()` / `read()` / `>>` return failure without touching the
  transport.
- Recovery is `clear()` (resets state only) followed by retrying
  `begin()`.
- `last_error()` distinguishes the cause: `Transport`,
  `IdentityMismatch` (identity check failed; in this case no settings
  are written at all), `NotBegun`, `DeviceError` (e.g. BMI270
  internal status error), `NotReady` / `Overflow` (magnetometer not
  ready / overflow; transient, so `readExtension` does not make them
  sticky).
- On failure, the output argument of a read is left unchanged.

### Notes per family

- **MPU6xxx**: The chip is selected at compile time with `Mpu6Chip`
  (WHO_AM_I, temperature formula and 6886-specific initialization
  switch accordingly). DLPF / sample-rate divider are not configured
  in v0.1.0 because their meaning differs between generations.
- **MPU9xxx**: The magnetometer uses I2C bypass mode (a bundle of the
  main transport and the magnetometer transport at 0x0C,
  `Mpu9xxxTransport`). Magnetometer data is the opt-in extension
  `MagSample` (ASA sensitivity adjustment applied). No axis
  conversion is performed (unverified on hardware).
- **BMI270**: An 8192-byte config file transfer is required at every
  power-up. The official BMI270_SensorAPI (BSD-3-Clause)
  `bmi270_config_file` is bundled in `IMUstreamBmi270Config.h`, so
  the user needs to prepare nothing and `imu.begin()` alone
  initializes the device (Flash +8192 bytes, only when the BMI270
  backend is used; on AVR it is placed in PROGMEM and consumes no
  RAM). Chunked transfer and INTERNAL_STATUS checking are done by
  the library, and calling `begin()` again in an already-transferred
  session does not re-transfer. To avoid the Flash cost, define
  `#define IMUSTREAM_BMI270_NO_BUNDLED_CONFIG` before including
  `IMUstreamBmi270.h`; the bundled blob is then excluded and the
  user supplies the data via
  `imu.beginWithConfig(data, len, progmem)` (in that case `begin()`
  without a blob only re-applies settings in an
  already-transferred session). Even with the bundled config, a
  custom blob can be passed via `beginWithConfig()`.
- **BNO055**: The mode is selected at compile time with `Bno055Mode`
  (default NDOF). Fusion output is the opt-in extension
  `Bno055FusionSample`. Units are fixed to mg / deg/s / deg / degC.
  Mode transition waits (19ms / 7ms) are absorbed by the transport's
  `delayMs`. Beware of I2C clock stretching.

## Out of scope (v0.1.0)

Attitude estimation filters, calibration, axis conversion, DLPF/ODR
fine tuning (except BMI270 ODR selection), FIFO, interrupts, DMP,
feature engine, SPI transport, and magnetometer reading via the
auxiliary I2C master.

## Verification (recorded by tier)

- 1. Host: **133 checks all passing** with a mock transport
  (per family: no settings written on ID mismatch, initialization
  sequence, sign/endianness parsing, scale conversion, transport
  errors and stickiness, retry after clear, BMI270 bundled-config
  zero-setup transfer / no re-transfer / status failure (131 checks
  with the opt-out macro confirming the legacy behavior), BNO055
  mode/page/fusion parsing, MPU9xxx magnetometer parsing).
  ASan+UBSan passing. Compilation failure of 4 invalid settings also
  confirmed.
- 2. Real compiles: all examples succeed on Arduino Nano (AVR core
  1.8.8) and XIAO ESP32-S3 (ESP32 core 4.0.0) (combined with
  Wirestream 1.8.0, with backend guards). Nano: Mpu6xxx Flash
  5,426B/RAM 324B, Mpu9xxx 6,268B/317B, Bno055 5,450B/346B, Bmi270
  13,910B/310B (of which 8,192B is the bundled config blob; example
  sizes without BMI270 are unchanged from before bundling; the
  Bmi270 example with opt-out is 5,222B/310B). XIAO ESP32-S3:
  Bmi270 298,009B/22,176B, other examples Flash approx. 290KB / RAM
  approx. 22KB (including the ESP32 core base).
- 3. Real hardware: **not yet tested**. Hardware check points:
  wiring, address and pull-ups, successful `begin()`, acceleration
  magnitude of about 1g and gyro near 0 at rest, temperature near
  room temperature, and recovery via fail on disconnect ->
  `clear()` -> `begin()`. Per family, the main items are MPU9xxx
  bypass magnetometer response and axis signs, BMI270
  INTERNAL_STATUS after config transfer, and BNO055 clock-stretch
  compatibility and calibration progress.

## License

Pinstream Low Copyright Custom License v2.4 (name replaced with
IMUstream only). The Japanese `LICENSE` is authoritative; the
English `LICENSE_EN.md` is a reference translation. Exception: the
BMI270 config file in `src/IMUstreamBmi270Config.h` is Bosch
Sensortec's BSD-3-Clause, with the copyright notice and full text
kept in `LICENSES/BSD-3-Clause-BoschSensortec.txt`.
