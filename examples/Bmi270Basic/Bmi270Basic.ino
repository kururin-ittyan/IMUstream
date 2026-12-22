// IMUstream 最小スケッチ: BMI270
// 配線: SDA/SCL をボードの I2C ピンへ、SDO = GND (0x68)。
//
// BMI270 は電源投入ごとに 8192 バイトの config file 転送が必須だが、
// 公式 config file をライブラリに同梱しているため、利用者側の
// 用意は不要。imu.begin() だけで転送と初期化が完了する。
// (Flash +8192 バイト実体1コピー。避けたい場合は
//  IMUstreamBmi270.h の include 前に
//  IMUSTREAM_BMI270_NO_BUNDLED_CONFIG を定義し、
//  beginWithConfig() で自前の blob を渡す。README 参照)
// ジャイロ X 軸は GYR_CAS クロス感度補正済みの値を返す。
#include <Wirestream.h>
#include <IMUstream.h>
#include <IMUstreamBmi270.h>
#include <IMUstreamWirestream.h>

typedef wirestream::Bus<400000> Bus;
typedef wirestream::Device<wirestream::Addr7<0x68>,
                           wirestream::DefaultTraits, Bus> Device;
typedef imustream::WirestreamTransport<Device> Transport;
typedef imustream::Bmi270<2, 2000, 100, 200> Backend;
typedef imustream::Imu<Transport, Backend> Imu;
static_assert(Backend::chip_id_value == 0x24, "backend guard");
static_assert(Backend::has_bundled_config, "bundled config guard");

static Transport transport;
static Imu imu(transport);

void setup() {
    Serial.begin(115200);
    if (Bus::begin() != wirestream::Status::Ok) {
        Serial.println("bus begin failed");
        return;
    }
    // 同梱 config file を自動転送して初期化する (無設定)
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
        Serial.print("temp_c ");
        Serial.println(phys.temp_c, 2);
    } else {
        Serial.print("imu failed, error=");
        Serial.println(static_cast<int>(imu.last_error()));
        imu.clear();
        // 同じ Imu オブジェクトで回復できる。begin() が実デバイスの
        // INTERNAL_STATUS を見て、初期化済みなら設定再適用、
        // 未初期化 (センサーだけ電源断・再投入等) なら
        // ソフトリセットして config 再転送する。
        // ただし電源断後の read() 自体はリセット値を正常サンプル
        // として返し得るため、検出が要る場合は Bmi270Status の
        // por_detected / internal_message を定期確認すること。
        imu.begin();
        delay(1000);
        return;
    }
    delay(100);
}
