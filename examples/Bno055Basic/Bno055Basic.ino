// IMUstream 最小スケッチ: BNO055 (NDOF フュージョン)
// 配線: SDA/SCL をボードの I2C ピンへ、COM3 = GND (0x28)。
// 電源投入直後は起動に約400msかかるため、begin 失敗時は
// clear() して再試行する。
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
static_assert(Backend::chip_id_value == 0xA0, "backend guard");
static_assert(Backend::is_fusion_mode, "backend guard");

static Transport transport;
static Imu imu(transport);

void setup() {
    Serial.begin(115200);
    if (Bus::begin() != wirestream::Status::Ok) {
        Serial.println("bus begin failed");
        return;
    }
    for (int i = 0; i < 10 && !imu.begun(); ++i) {
        if (!imu.begin()) {
            if (i == 9) break;  // last_error を消さない
            imu.clear();
            delay(100);
        }
    }
    if (!imu.begun()) {
        Serial.print("imu begin failed, error=");
        Serial.println(static_cast<int>(imu.last_error()));
        return;
    }
    Serial.println("imu ready");
}

void loop() {
    imustream::Bno055FusionSample fusion;
    if (imu.readExtension(fusion)) {
        imustream::Bno055FusionPhysical phys;
        Backend::fusion_to_physical(fusion, phys);
        Serial.print("heading_deg ");
        Serial.print(phys.heading_deg, 2);
        Serial.print(" roll ");
        Serial.print(phys.roll_deg, 2);
        Serial.print(" pitch ");
        Serial.println(phys.pitch_deg, 2);
        Serial.print("calib sys/gyro/accel/mag ");
        Serial.print(phys.calib_sys); Serial.print('/');
        Serial.print(phys.calib_gyro); Serial.print('/');
        Serial.print(phys.calib_accel); Serial.print('/');
        Serial.println(phys.calib_mag);
    } else {
        Serial.print("imu failed, error=");
        Serial.println(static_cast<int>(imu.last_error()));
        imu.clear();
        imu.begin();
        delay(1000);
        return;
    }
    delay(100);
}
