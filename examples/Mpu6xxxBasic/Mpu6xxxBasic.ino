// IMUstream 最小スケッチ: MPU6xxx 系統 (MPU-6050/6500/6886)
// 配線: SDA/SCL をボードの I2C ピンへ、AD0 = GND (0x68)。
// チップは型で選ぶ: Mpu6050 / Mpu6xxx<Mpu6Chip::Mpu6500> /
// Mpu6xxx<Mpu6Chip::Mpu6886>。レンジもコンパイル時定数。
#include <Wirestream.h>
#include <IMUstream.h>
#include <IMUstreamMpu6xxx.h>
#include <IMUstreamWirestream.h>

typedef wirestream::Bus<400000> Bus;
typedef wirestream::Device<wirestream::Addr7<0x68>,
                           wirestream::DefaultTraits, Bus> Device;
typedef imustream::WirestreamTransport<Device> Transport;
typedef imustream::Mpu6050<2, 250> Backend;
typedef imustream::Imu<Transport, Backend> Imu;
// 意図したバックエンドが選ばれたことのガード
static_assert(Backend::who_am_i_value == 0x68,
              "backend guard");

static Transport transport;
static Imu imu(transport);

void setup() {
    Serial.begin(115200);
    if (Bus::begin() != wirestream::Status::Ok) {
        Serial.println("bus begin failed");
        return;
    }
    if (!imu.begin()) {
        Serial.print("imu begin failed, error=");
        Serial.println(static_cast<int>(imu.last_error()));
        return;
    }
    Serial.println("imu ready");
}

void loop() {
    imustream::RawSample raw;
    imu >> raw;
    if (!imu) {
        Serial.print("imu read failed, error=");
        Serial.println(static_cast<int>(imu.last_error()));
        imu.clear();
        imu.begin();
        delay(1000);
        return;
    }
    imustream::PhysicalSample phys;
    Imu::to_physical(raw, phys);
    Serial.print("accel_g ");
    Serial.print(phys.accel_x_g, 3); Serial.print(' ');
    Serial.print(phys.accel_y_g, 3); Serial.print(' ');
    Serial.println(phys.accel_z_g, 3);
    Serial.print("gyro_dps ");
    Serial.print(phys.gyro_x_dps, 2); Serial.print(' ');
    Serial.print(phys.gyro_y_dps, 2); Serial.print(' ');
    Serial.println(phys.gyro_z_dps, 2);
    Serial.print("temp_c ");
    Serial.println(phys.temp_c, 2);
    delay(500);
}
