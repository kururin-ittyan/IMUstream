// IMUstream 最小スケッチ: MPU9xxx 系統 (MPU-9250 + 磁気 AK8963)
// 配線: SDA/SCL をボードの I2C ピンへ、AD0 = GND (本体 0x68)。
// 磁気は I2C バイパスで 0x0C に現れる (begin() が有効化する)。
// MPU-9150 の場合は Mpu9Chip::Mpu9150 に変える (磁気 AK8975)。
// 注意: 磁気軸は磁気ダイ座標系で加速度軸と一致しない
// (9250 では mag X = accel Y、mag Y = accel X、mag Z = -accel Z)。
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
    Backend;
typedef imustream::Imu<Transport, Backend> Imu;
static_assert(Backend::who_am_i_value == 0x71, "backend guard");

static MainTransport main_transport;
static MagTransport mag_transport;
static Transport transport(main_transport, mag_transport);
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
    if (imu.read(raw)) {
        imustream::PhysicalSample phys;
        Imu::to_physical(raw, phys);
        Serial.print("accel_g ");
        Serial.print(phys.accel_x_g, 3); Serial.print(' ');
        Serial.print(phys.accel_y_g, 3); Serial.print(' ');
        Serial.println(phys.accel_z_g, 3);
    }
    imustream::MagSample mag;
    if (imu.readExtension(mag)) {
        imustream::MagPhysicalSample mphys;
        Backend::mag_to_physical(mag, mphys);
        Serial.print("mag_ut ");
        Serial.print(mphys.x_ut, 2); Serial.print(' ');
        Serial.print(mphys.y_ut, 2); Serial.print(' ');
        Serial.println(mphys.z_ut, 2);
    } else if (imu.last_error() == imustream::Error::Overflow) {
        Serial.println("mag overflow (strong field?)");
    } else if (imu.fail()) {
        Serial.print("imu failed, error=");
        Serial.println(static_cast<int>(imu.last_error()));
        imu.clear();
        imu.begin();
        delay(1000);
        return;
    }
    // NotReady (磁気未準備) は一過性で fail にはならない
    delay(100);
}
