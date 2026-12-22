// IMUstreamWirestream.h - Wirestream アダプタ (opt-in, v0.2.0)
// Wirestream の Device 型を IMUstream の輸送概念に適合させる薄い層。
//
// 使い方 (include 順序が重要。このヘッダは Wirestream.h を
// 無条件 include しない):
//   #include <Wirestream.h>
//   #include <IMUstream.h>
//   #include <IMUstreamMpu6xxx.h>
//   #include <IMUstreamWirestream.h>
//
//   using Bus = wirestream::Bus<400000>;
//   using MpuDevice =
//       wirestream::Device<wirestream::Addr7<0x68>,
//                          wirestream::DefaultTraits, Bus>;
//   imustream::WirestreamTransport<MpuDevice> transport;
//   imustream::Imu<imustream::WirestreamTransport<MpuDevice>,
//                  imustream::Mpu6050<2, 250> > imu(transport);
//   // バス初期化は利用側: Bus::begin();
//
// アドレスと SCL 速度は Wirestream 側の型で決める
// (MPU6/9xxx: 0x68/0x69、磁気 0x0C、BMI270: 0x68/0x69、
//  BNO055: 0x28/0x29)。バックエンドはアドレスを知らない。
// Status の詳細は last_status に保持し、成否だけを Imu へ返す
// (通信失敗の内訳を捨てない)。
// delayMs は Arduino の delay() で吸収する (コア/バックエンドに
// Arduino 依存を入れないための輸送側抽象)。
#ifndef IMUSTREAM_WIRESTREAM_H
#define IMUSTREAM_WIRESTREAM_H

#include <stdint.h>

#if defined(ARDUINO)
#include <Arduino.h>
#else
#error "IMUstreamWirestream.h requires Arduino (delayMs). Use a mock transport on host."
#endif

#include "IMUstream.h"

namespace imustream {

template <typename Device>
struct WirestreamTransport {
    // 直近の Wirestream Status。初期値は Ok。
    // Wirestream.h を先に include していないとここでコンパイル
    // エラーになる (意図的。依存を隠さない)。
    ::wirestream::Status last_status;

    WirestreamTransport() : last_status(::wirestream::Status::Ok) {}

    bool writeReg(uint8_t reg, uint8_t value) {
        last_status = Device::writeReg(reg, value);
        return last_status == ::wirestream::Status::Ok;
    }

    bool readRegs(uint8_t reg, uint8_t *buf, uint8_t len) {
        last_status = Device::read(reg, buf, len);
        return last_status == ::wirestream::Status::Ok;
    }

    bool writeRegs(uint8_t reg, const uint8_t *buf, uint16_t len) {
        last_status = Device::write(reg, buf, len);
        return last_status == ::wirestream::Status::Ok;
    }

    bool writeRegsProgmem(uint8_t reg, const uint8_t *buf,
                          uint16_t len) {
        last_status = Device::writeProgmem(reg, buf, len);
        return last_status == ::wirestream::Status::Ok;
    }

    void delayMs(uint16_t ms) {
        // 契約は「指定 ms 以上」。ESP32 の delay() は tick 量子化で
        // 最大約1ms 短く戻りうるため 1ms 余分に待つ。
        ::delay(static_cast<unsigned long>(ms) + 1);
    }
};

} // namespace imustream

#endif // IMUSTREAM_WIRESTREAM_H
