// IMUstreamBmi270Spi.h - BMI270 SPI 輸送アダプタ (opt-in, v0.2.1)
// 4線 SPI で BMI270 を駆動する輸送型。C++11 ヘッダオンリー、
// 動的確保・仮想関数なし。使わなければ 0 バイト。
//
// 使い方:
//   struct MySpi {
//       static uint8_t transfer(uint8_t byte);  // 1バイト全二重
//       static void select(bool active);        // CS 制御
//   };
//   imustream::Bmi270SpiTransport<MySpi> transport;
//   imustream::Imu<imustream::Bmi270SpiTransport<MySpi>,
//                  imustream::Bmi270<> > imu(transport);
//   transport.begin();  // SPI 選択確定 (推奨。省略時は初回
//                       // アクセスで自動実行)
//   imu.begin();
//
// Spi 概念:
//   static uint8_t transfer(uint8_t byte);
//       CS アサート中に1バイト送受信する。
//   static void select(bool active);
//       active=true で CS をアサート (Low)、false でデアサート
//       (High)。共有バスでは select(true) で
//       SPI.beginTransaction(設定)、select(false) で
//       SPI.endTransaction() する実装を推奨。
// Delay 概念:
//   static void delay_ms(uint16_t ms);
//       指定 ms 以上待つこと (下回って戻らない)。
//       既定は Bmi270ArduinoDelay (Arduino の delay() + 1ms)。
//
// バス設定は利用側の責任: 4線 SPI、mode 0 / mode 3 両対応、
// 最大 10MHz、MSB first、CS アイドル High。
// 3線 SPI は非対応 (初期のインターフェース切替手順が原典に
// 無く、検証できないため)。
//
// BMI270 の SPI 特性への対処:
// - 電源投入・ソフトリセット後は I2C モードで起動し、CS の
//   立ち上がりで SPI が選択される。選択直後の最初の読みは
//   ダミーバイトが返るため、begin() / 初回アクセス /
//   ソフトリセット検出時に CHIP_ID ダミー読み + 待ちで
//   SPI 選択を確定してから本アクセスする。
// - 読みフレームは [addr|0x80][ダミー1B (破棄)][データ...]。
// - ソフトリセット (CMD 0x7E = 0xB6) 書き込みを検出したら、
//   ブート待ちの後にダミー読みで SPI を再選択する
//   (バックエンドの config 転送がソフトリセットから始まる
//   ため、これが無いと転送全体が I2C モードのデバイスへ
//   空振りする)。
// SPI には ACK が無いため成否は常に true。last_status 相当は
// 持たない (デバイス不在は CHIP_ID 照合で検出される)。
#ifndef IMUSTREAM_BMI270_SPI_H
#define IMUSTREAM_BMI270_SPI_H

#include <stdint.h>

#if defined(ARDUINO)
#include <Arduino.h>
#endif
#if defined(__AVR__)
#include <avr/pgmspace.h>
#endif

#include "IMUstream.h"

namespace imustream {

// Arduino 用デフォルト遅延。ARDUINO 未定義環境では delay_ms を
// 持たない (使うとコンパイルエラー。ホストではモック Delay を
// 明示すること。待ちを黙って省略しないため)。
struct Bmi270ArduinoDelay {
#if defined(ARDUINO)
    static void delay_ms(uint16_t ms) {
        // 契約は「指定 ms 以上」。tick 量子化で短く戻りうる
        // 環境への余裕として 1ms 余分に待つ。
        ::delay(static_cast<unsigned long>(ms) + 1);
    }
#endif
};

template <typename Spi, typename Delay = Bmi270ArduinoDelay>
struct Bmi270SpiTransport {
    Bmi270SpiTransport() : spi_selected_(false) {}

    // SPI 選択確定: CHIP_ID ダミー読み (値は捨てる) + 1ms 待ち。
    // imu.begin() 前に呼ぶことを推奨するが、省略しても初回
    // アクセス時に自動実行される。
    bool begin() {
        dummy_read();
        spi_selected_ = true;
        Delay::delay_ms(1);
        return true;
    }

    bool writeReg(uint8_t reg, uint8_t value) {
        ensure_selected();
        Spi::select(true);
        Spi::transfer(static_cast<uint8_t>(reg & 0x7F));
        Spi::transfer(value);
        Spi::select(false);
        if (reg == 0x7E && value == 0xB6) reselect_after_reset();
        return true;
    }

    bool readRegs(uint8_t reg, uint8_t *buf, uint8_t len) {
        ensure_selected();
        Spi::select(true);
        Spi::transfer(static_cast<uint8_t>(reg | 0x80));
        Spi::transfer(0x00);  // ダミーバイト (破棄)
        for (uint8_t i = 0; i < len; ++i)
            buf[i] = Spi::transfer(0x00);
        Spi::select(false);
        return true;
    }

    bool writeRegs(uint8_t reg, const uint8_t *buf, uint16_t len) {
        ensure_selected();
        Spi::select(true);
        Spi::transfer(static_cast<uint8_t>(reg & 0x7F));
        for (uint16_t i = 0; i < len; ++i) Spi::transfer(buf[i]);
        Spi::select(false);
        if (reg == 0x7E && len >= 1 && buf[0] == 0xB6)
            reselect_after_reset();
        return true;
    }

    bool writeRegsProgmem(uint8_t reg, const uint8_t *buf,
                          uint16_t len) {
        ensure_selected();
        Spi::select(true);
        Spi::transfer(static_cast<uint8_t>(reg & 0x7F));
        uint8_t first = 0;
        for (uint16_t i = 0; i < len; ++i) {
#if defined(__AVR__)
            const uint8_t byte = pgm_read_byte(buf + i);
#else
            const uint8_t byte = buf[i];
#endif
            if (i == 0) first = byte;
            Spi::transfer(byte);
        }
        Spi::select(false);
        if (reg == 0x7E && len >= 1 && first == 0xB6)
            reselect_after_reset();
        return true;
    }

    void delayMs(uint16_t ms) { Delay::delay_ms(ms); }

private:
    // CHIP_ID (0x00) のダミー読み。CS の立ち上がりで SPI が
    // 選択され、返るダミーバイトは捨てる。
    void dummy_read() {
        Spi::select(true);
        Spi::transfer(0x80);
        Spi::transfer(0x00);  // ダミーバイト
        Spi::transfer(0x00);  // CHIP_ID (捨てる)
        Spi::select(false);
    }

    void ensure_selected() {
        if (spi_selected_) return;
        dummy_read();
        spi_selected_ = true;
        Delay::delay_ms(1);
    }

    // ソフトリセット後は I2C モードに戻るため、ブート待ちの
    // 後にダミー読み + 待ちで SPI を再選択する。
    void reselect_after_reset() {
        spi_selected_ = false;
        Delay::delay_ms(2);  // ブート待ち
        dummy_read();
        spi_selected_ = true;
        Delay::delay_ms(1);
    }

    bool spi_selected_;
};

} // namespace imustream

#endif // IMUSTREAM_BMI270_SPI_H
