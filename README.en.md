# IMUstream

English | [日本語](README.md)

A C++11 header-only Arduino library that handles the BMI270, BNO055,
MPU9xxx and MPU6xxx families through a unified interface. It is the
domain layer of the Stream series. No dynamic allocation, no virtual
functions; ranges and modes are compile-time constants, and physical
conversion and extension features (magnetometer, fusion, and the
BMI270 FIFO, feature engine, AUX, calibration and SPI extensions)
are opt-in.
Transport is abstracted, and a Wirestream adapter is included as
opt-in.

v0.2.1 (not yet verified on real hardware; see Verification below).

See [docs/REFERENCE.en.md](docs/REFERENCE.en.md)
([日本語](docs/REFERENCE.md)) for the full usage reference.

## Installation and supported environments

Installing IMUstream from the Arduino Library Manager also installs
the dependency Wirestream (the transport adapter and all examples
assume Wirestream; the core itself uses an abstract transport, so a
custom transport can also be implemented). Real compiles have been
verified on AVR (Arduino Nano). ESP32 (XIAO ESP32-S3) is covered
by CI. Other architectures are unverified.

## Supported families

| Family | Header | Devices | Address |
| :--- | :--- | :--- | :--- |
| MPU6xxx | `IMUstreamMpu6xxx.h` | MPU-6000/6050, MPU-6500, MPU-6886 | 0x68/0x69 |
| MPU9xxx | `IMUstreamMpu9xxx.h` | MPU-9150 (AK8975), MPU-9250 (AK8963), MPU-9255 (secondary sources) | main 0x68/0x69 + mag 0x0C |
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
- Recovery is `clear()` (also drops the begun flag) followed by retrying
  `begin()`.
- `last_error()` distinguishes the cause: `Transport`,
  `IdentityMismatch` (identity check failed; if the main-device
  identity mismatches, no settings are written at all, but for an
  MPU9xxx magnetometer mismatch the main-device settings and I2C
  bypass have already been applied), `NotBegun`, `DeviceError`
  (e.g. BMI270 internal
  status error), `NotReady` / `Overflow` (magnetometer not
  ready / overflow; transient, so `readExtension` does not make them
  sticky).
- On failure, the output argument of a read is left unchanged.

### Notes per family

- **MPU6xxx**: The chip is selected at compile time with `Mpu6Chip`
  (WHO_AM_I, temperature formula and 6886-specific initialization
  switch accordingly). DLPF stays at the default (wide bandwidth,
  8kHz gyro output); expect noise when polling. begin() waits for
  startup and normalizes leftover register state.
- **MPU9xxx**: The magnetometer uses I2C bypass mode (a bundle of the
  main transport and the magnetometer transport at 0x0C,
  `Mpu9xxxTransport`). Magnetometer data is the opt-in extension
  `MagSample` (ASA sensitivity adjustment applied). Magnetometer
  axes are in the magnetometer die frame and do not match the
  accel axes; no axis conversion is performed. begin() requires
  the magnetometer to be present.
- **BMI270**: An 8192-byte config file transfer is required at
  every power-up and soft reset. The official BMI270_SensorAPI
  (BSD-3-Clause) `bmi270_config_file` is bundled, so
  `imu.begin()` alone initializes the device. The blob is linked
  as exactly one copy even across multiple translation units and
  different `Bmi270<...>` types, and is omitted if `begin()` is
  not used (PROGMEM on AVR, so no RAM cost). Transfer necessity
  is judged from the device's INTERNAL_STATUS, so both sensor-only
  power cycling and MCU-only restart recover through the same
  object's `clear()` -> `begin()`. Initialization failure retries
  once after a soft reset, and DeviceError diagnostics
  (INTERNAL_STATUS / ERR_REG / EVENT) may remain in
  `imu.backend_state().diag_*`.
  To avoid the Flash cost, define
  `#define IMUSTREAM_BMI270_NO_BUNDLED_CONFIG` before including
  `IMUstreamBmi270.h` and supply the blob via
  `imu.beginWithConfig(data, len, progmem)`. The macro state is
  part of the `Bmi270` type, so inconsistent definitions across
  translation units become distinct types (a link error where the
  type is shared) instead of an ODR violation.
  In addition to range, ODR and ChunkSize, accel/gyro
  `filter_perf`, `bwp`, and gyro `noise_perf` are compile-time
  selectable (defaults unchanged; invalid combinations are
  rejected by `static_assert`). Accel ODR is exposed for
  25-1600Hz and gyro ODR for 25-3200Hz.
  **Gyro X is returned with GYR_CAS cross-axis sensitivity
  correction applied** (changed from the uncorrected raw value in
  v0.1.x; the coefficient is `imu.backend_state().cas_factor`).
  `Bmi270Sample` adds STATUS and sensor time; `Bmi270Status`
  adds ERR_REG / EVENT / INTERNAL_STATUS / SATURATION
  (ERR_REG and EVENT are clear-on-read). Power is handled by
  `bmi270_set_power()` (Suspend / Configuration / LowPower /
  Normal), `bmi270_set_fast_power_up()` and
  `bmi270_soft_reset()`. Reads during Suspend / Configuration
  return `NotReady` instead of presenting held values as valid.
  However, if only the sensor is power-cycled after `begin()`,
  `read()` itself may return reset values as a normal sample;
  poll `Bmi270Status::por_detected()` / `internal_message()` if
  detection is required. Do not use multiple Imu objects for the
  same device.

  BMI270 extensions are opt-in headers and cost 0 bytes unused:
  - `IMUstreamBmi270Fifo.h`: FIFO configuration, flush, length,
    frame parsing (header/headerless, skip / sensortime / input
    config, CAS correction, AUX frames), and INT1/INT2 interrupt
    configuration/status. The reader config must match the device
    configuration; headerless mode requires equal ODRs.
  - `IMUstreamBmi270Feature.h`: base-config any/no/significant
    motion, step detector/counter, activity, wrist gesture,
    wrist wear wakeup, and feature-input axis remapping.
    Tap / orientation / flat / high-g / low-g are legacy-config
    only and mutually exclusive with the bundled base config, so
    they are not implemented. Motion threshold mg conversion is
    a derived approximation.
  - `IMUstreamBmi270Aux.h`: generic AUX I2C master transport
    (setup manual access and data-mode periodic reads).
    Sensor-specific initialization, compensation and decoding
    (e.g. BMM150) are left to the user.
  - `IMUstreamBmi270Calib.h`: accel/gyro offset compensation,
    gyro IOC, FOC, accel/gyro self-test, gyro gain update, and
    NVM save. Self-test and NVM save call `imu.clear()` on
    success, so `imu.begin()` is required afterwards. NVM save
    is limited to 14 writes over the device lifetime, updates the
    whole NVM, and can bake in current values such as `spi_en`;
    the explicit `Bmi270NvmSaveConfirm(14)` token is required.
  - `IMUstreamBmi270Spi.h`: 4-wire SPI transport adapter
    (mode 0/3; up to 10MHz configured by the user; dummy byte
    and SPI re-selection after soft reset are handled). 3-wire
    SPI is not supported because the initial interface-switch
    procedure is not specified in the source documents.
- **BNO055**: The mode is selected at compile time with `Bno055Mode`
  (default NDOF). Fusion output is the opt-in extension
  `Bno055FusionSample`. Units are fixed to mg / deg/s / deg / degC.
  Mode transition waits are absorbed by the transport's `delayMs`.
  In fusion modes the ranges are auto-controlled (fixed at
  +/-4g / 2000dps; specifying non-default ranges is a compile
  error). Startup takes about 400ms after power-up; begin() polls
  for the ID response, and on failure call clear() and retry.
  With COM3 unconnected the internal pull-up selects address 0x29.
  Beware of I2C clock stretching.

## Out of scope (v0.2.1)

Attitude estimation filters, general axis conversion (except
BMI270 feature-input remapping), MPU/BNO055 FIFO/DMP details,
BMI270 legacy-config features (tap / orientation / flat / high-g /
low-g), the separate 6kB-FIFO config, OIS-specific paths, 3-wire
SPI, and sensor-specific AUX initialization/compensation. BMI270
accel ODR below 25Hz is not exposed.

## Verification (recorded by tier)

- 1. Host: all passing with mock transports under ASan+UBSan.
  `host_test.cpp` **220 checks** (217 with opt-out), BMI270
  FIFO/interrupts **341 checks**, feature/AUX **223 checks**,
  calibration/self-test/NVM/SPI **205 checks** (191 with opt-out).
  Compilation rejection of 10 invalid settings was also confirmed.
  The bundled blob was measured as one 8192-byte copy across
  multiple translation units and different `Bmi270<...>` types on
  host and AVR, and inconsistent opt-out macro definitions were
  confirmed to produce a link error.
- 2. Real compiles: all examples succeed on Arduino Nano (AVR core
  1.8.8, Wirestream 1.8.0). Nano: Mpu6xxx Flash 5,534B/RAM 324B,
  Mpu9xxx 6,646B/345B, Bno055 5,854B/346B, Bmi270
  14,538B/322B (of which 8,192B is the bundled config blob).
  Non-BMI270 examples are unchanged in size from the v0.1.1
  preparation. BMI270 extension headers were also compile-checked
  on Nano with representative sketches. XIAO ESP32-S3 is covered
  by CI and was not measured locally.
- 3. Real hardware: **not yet tested**. Hardware check points:
  wiring, address and pull-ups, successful `begin()`, acceleration
  magnitude of about 1g and gyro near 0 at rest, temperature near
  room temperature, and recovery via fail on disconnect ->
  `clear()` -> `begin()`. BMI270 config transfer, CAS correction,
  FIFO/interrupts, features, AUX, calibration/self-test and SPI
  also remain to be checked on hardware.

## License

Pinstream Low Copyright Custom License v2.4 (name replaced with
IMUstream only). The Japanese `LICENSE` is authoritative; the
English `LICENSE_EN.md` is a reference translation. Exception: the
BMI270 config file in `src/IMUstreamBmi270Config.h` is Bosch
Sensortec's BSD-3-Clause, with the copyright notice and full text
kept in `LICENSES/BSD-3-Clause-BoschSensortec.txt`.
