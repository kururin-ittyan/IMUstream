// IMUstreamBmi270.h - BMI270 バックエンド (v0.1.0)
// Bosch Sensortec BMI270 (6軸)。C++11 ヘッダオンリー。
// 輸送に要求する追加メソッド: writeRegs / writeRegsProgmem / delayMs。
//
// config blob の扱い:
//   BMI270 は電源投入・ソフトリセットのたびに 8192 バイトの
//   config file 転送が必須で、転送前は測定できない (データシート
//   §4.4)。公式 config file (Bosch BMI270_SensorAPI、BSD-3-Clause)
//   を IMUstreamBmi270Config.h に同梱するので、利用者は何も用意
//   せず imu.begin() だけで初期化できる (Flash +8192 バイト、
//   BMI270 バックエンド使用時のみ)。転送は ChunkSize バイトずつ
//   分割し、INTERNAL_STATUS で初期化成否を確認する。転送済み
//   セッションでの begin() 再呼び出しは再転送せず設定再適用のみ。
//
//   Flash 8192 バイトを避けたい場合は、このヘッダの include 前に
//     #define IMUSTREAM_BMI270_NO_BUNDLED_CONFIG
//   を定義する。同梱ヘッダは include されず、利用者が用意した
//   データを imu.beginWithConfig(data, len, progmem) で渡す方式に
//   戻る。その場合 blob なし begin() は、同一電源セッションで
//   転送済みの場合のみ設定再適用として成功し、未転送なら
//   DeviceError を返す (設定は書かない)。
//   同梱時でも beginWithConfig() で自前の blob を渡すことはできる。
//
// アドレス: SDO=GND で 0x68 / VDDIO で 0x69 (輸送側の型で決める)。
// 特徴エンジン (歩数・ジェスチャ等)・FIFO・割り込み・AUX は範囲外。
#ifndef IMUSTREAM_BMI270_H
#define IMUSTREAM_BMI270_H

#include <stdint.h>

#include "IMUstream.h"

#if !defined(IMUSTREAM_BMI270_NO_BUNDLED_CONFIG)
#include "IMUstreamBmi270Config.h"
#endif

namespace imustream {

// AccelRangeG: 2/4/8/16、GyroRangeDps: 125/250/500/1000/2000、
// AccelOdrHz / GyroOdrHz: 25/50/100/200/400/800/1600
// (ジャイロのみ 3200 も可)。ChunkSize: config 分割転送の
// 1回あたりバイト数 (偶数、2..256)。
template <int AccelRangeG = 2, int GyroRangeDps = 2000,
          int AccelOdrHz = 100, int GyroOdrHz = 200,
          int ChunkSize = 32>
struct Bmi270 {
    static_assert(AccelRangeG == 2 || AccelRangeG == 4 ||
                      AccelRangeG == 8 || AccelRangeG == 16,
                  "IMUstream Bmi270: AccelRangeG must be 2, 4, 8 or 16");
    static_assert(GyroRangeDps == 125 || GyroRangeDps == 250 ||
                      GyroRangeDps == 500 || GyroRangeDps == 1000 ||
                      GyroRangeDps == 2000,
                  "IMUstream Bmi270: GyroRangeDps must be "
                  "125, 250, 500, 1000 or 2000");
    static_assert(AccelOdrHz == 25 || AccelOdrHz == 50 ||
                      AccelOdrHz == 100 || AccelOdrHz == 200 ||
                      AccelOdrHz == 400 || AccelOdrHz == 800 ||
                      AccelOdrHz == 1600,
                  "IMUstream Bmi270: AccelOdrHz not supported");
    static_assert(GyroOdrHz == 25 || GyroOdrHz == 50 ||
                      GyroOdrHz == 100 || GyroOdrHz == 200 ||
                      GyroOdrHz == 400 || GyroOdrHz == 800 ||
                      GyroOdrHz == 1600 || GyroOdrHz == 3200,
                  "IMUstream Bmi270: GyroOdrHz not supported");
    static_assert(ChunkSize >= 2 && ChunkSize <= 256 &&
                      (ChunkSize % 2) == 0,
                  "IMUstream Bmi270: ChunkSize must be even, 2..256");

    struct State {
        bool config_loaded;
        State() : config_loaded(false) {}
    };

    static const uint8_t reg_chip_id        = 0x00;
    static const uint8_t reg_data_start     = 0x0C;  // ACC X LSB
    static const uint8_t reg_internal_status = 0x21;
    static const uint8_t reg_temperature    = 0x22;
    static const uint8_t reg_acc_conf       = 0x40;
    static const uint8_t reg_acc_range      = 0x41;
    static const uint8_t reg_gyr_conf       = 0x42;
    static const uint8_t reg_gyr_range      = 0x43;
    static const uint8_t reg_init_ctrl      = 0x59;
    static const uint8_t reg_init_addr_0    = 0x5B;
    static const uint8_t reg_init_data      = 0x5E;
    static const uint8_t reg_pwr_conf       = 0x7C;
    static const uint8_t reg_pwr_ctrl       = 0x7D;
    static const uint8_t chip_id_value      = 0x24;
    static const uint16_t config_file_bytes = 8192;

    static const uint8_t acc_range_value =
        (AccelRangeG == 2) ? 0 : (AccelRangeG == 4) ? 1
                             : (AccelRangeG == 8) ? 2 : 3;
    static const uint8_t gyr_range_value =
        (GyroRangeDps == 2000) ? 0 : (GyroRangeDps == 1000) ? 1
        : (GyroRangeDps == 500) ? 2 : (GyroRangeDps == 250) ? 3 : 4;
    // ODR コード: 25Hz=6 から倍々 (acc_odr / gyr_odr 共通の並び)
    static const uint8_t acc_odr_code =
        (AccelOdrHz == 25) ? 6 : (AccelOdrHz == 50) ? 7
        : (AccelOdrHz == 100) ? 8 : (AccelOdrHz == 200) ? 9
        : (AccelOdrHz == 400) ? 10 : (AccelOdrHz == 800) ? 11 : 12;
    static const uint8_t gyr_odr_code =
        (GyroOdrHz == 25) ? 6 : (GyroOdrHz == 50) ? 7
        : (GyroOdrHz == 100) ? 8 : (GyroOdrHz == 200) ? 9
        : (GyroOdrHz == 400) ? 10 : (GyroOdrHz == 800) ? 11
        : (GyroOdrHz == 1600) ? 12 : 13;
    // ACC_CONF: acc_filter_perf=1, acc_bwp=2 (normal), acc_odr
    static const uint8_t acc_conf_value =
        static_cast<uint8_t>(0xA0 | acc_odr_code);
    // GYR_CONF: gyr_filter_perf=1, gyr_noise_perf=0, gyr_bwp=2, gyr_odr
    static const uint8_t gyr_conf_value =
        static_cast<uint8_t>(0xA0 | gyr_odr_code);

    static const int32_t accel_lsb_per_g =
        (AccelRangeG == 2) ? 16384 : (AccelRangeG == 4) ? 8192
                                 : (AccelRangeG == 8) ? 4096 : 2048;
    // 16.384 / 32.768 / 65.536 / 131.072 / 262.144 LSB/(deg/s) の×10
    static const int32_t gyro_lsb_per_dps_x10 =
        (GyroRangeDps == 2000) ? 164 : (GyroRangeDps == 1000) ? 328
        : (GyroRangeDps == 500) ? 655 : (GyroRangeDps == 250) ? 1311
                                                              : 2621;

    // 温度: 1/512 degC/LSB、0 = 23 degC。raw = -32768 (0x8000) は
    // 無効値 (temperature_valid で確認すること)。
    static bool temperature_valid(int16_t raw) { return raw != -32768; }
    static float temperature_c(int16_t raw) {
        return static_cast<float>(raw) / 512.0f + 23.0f;
    }

    // 既定 (同梱 config あり): 同梱 blob を自動転送して初期化する。
    // 転送済みセッションでは再転送せず設定再適用のみ。
    // opt-out 時: 転送済みセッションでの設定再適用だけを行い、
    // 未転送なら DeviceError (何も書かない)。
    template <typename Transport>
    static Error begin(Transport &transport, State &state) {
#if !defined(IMUSTREAM_BMI270_NO_BUNDLED_CONFIG)
        if (!state.config_loaded) {
            return beginWithConfig(transport, state,
                                   detail::bmi270_bundled_config,
                                   config_file_bytes, true);
        }
#endif
        const Error id_error = check_id(transport);
        if (id_error != Error::None) return id_error;
        if (!state.config_loaded) return Error::DeviceError;
        return apply_settings(transport);
    }

    // 同梱 config が有効か (opt-out マクロで false)。
    static const bool has_bundled_config =
#if !defined(IMUSTREAM_BMI270_NO_BUNDLED_CONFIG)
        true;
#else
        false;
#endif

    // config blob 付き初期化 (データシート §4.4 の手順):
    //   CHIP_ID 照合 → PWR_CONF=0x00 (adv_power_save 無効) →
    //   450us 以上待ち (delayMs(1)) → INIT_CTRL=0x00 →
    //   INIT_ADDR 設定 + INIT_DATA へ分割転送 → INIT_CTRL=0x01 →
    //   20ms 待ち → INTERNAL_STATUS.message == 1 確認 → 設定適用。
    // len が 0 / 奇数なら何も書かず DeviceError。
    template <typename Transport>
    static Error beginWithConfig(Transport &transport, State &state,
                                 const uint8_t *data, uint16_t len,
                                 bool progmem) {
        if (data == 0 || len == 0 || (len % 2) != 0)
            return Error::DeviceError;
        // config 転送は POR / ソフトリセットごとに1回まで
        // (データシート §4.4)。転送済みセッションでは再転送せず
        // 設定再適用だけ行う。チップ電源が落ちていた場合は
        // 新しい Imu オブジェクトでやり直すこと。
        if (state.config_loaded) {
            const Error id_error = check_id(transport);
            if (id_error != Error::None) return id_error;
            return apply_settings(transport);
        }
        const Error id_error = check_id(transport);
        if (id_error != Error::None) return id_error;
        if (!transport.writeReg(reg_pwr_conf, 0x00))
            return Error::Transport;
        transport.delayMs(1);  // >= 450us
        if (!transport.writeReg(reg_init_ctrl, 0x00))
            return Error::Transport;
        for (uint16_t offset = 0; offset < len;) {
            uint16_t chunk = static_cast<uint16_t>(len - offset);
            if (chunk > ChunkSize) chunk = ChunkSize;
            // INIT_ADDR はバイトオフセット/2 (INIT_ADDR_0 下位4bit、
            // INIT_ADDR_1 上位8bit)
            const uint16_t hw_addr = static_cast<uint16_t>(offset / 2);
            const uint8_t addr_buf[2] = {
                static_cast<uint8_t>(hw_addr & 0x0F),
                static_cast<uint8_t>((hw_addr >> 4) & 0xFF)};
            if (!transport.writeRegs(reg_init_addr_0, addr_buf, 2))
                return Error::Transport;
            const bool ok =
                progmem ? transport.writeRegsProgmem(
                              reg_init_data, data + offset, chunk)
                        : transport.writeRegs(reg_init_data,
                                              data + offset, chunk);
            if (!ok) return Error::Transport;
            offset = static_cast<uint16_t>(offset + chunk);
        }
        if (!transport.writeReg(reg_init_ctrl, 0x01))
            return Error::Transport;
        transport.delayMs(20);
        uint8_t status = 0;
        if (!transport.readRegs(reg_internal_status, &status, 1))
            return Error::Transport;
        if ((status & 0x0F) != 0x01) {  // init_ok でなければ失敗
            state.config_loaded = false;
            return Error::DeviceError;
        }
        state.config_loaded = true;
        return apply_settings(transport);
    }

    // 加速度+ジャイロ 12バイト (0x0C、リトルエンディアン) と
    // 温度 2バイト (0x22) を読む。
    template <typename Transport>
    static Error readSample(Transport &transport, State &,
                            RawSample &out) {
        uint8_t buf[12];
        if (!transport.readRegs(reg_data_start, buf, 12))
            return Error::Transport;
        uint8_t tbuf[2];
        if (!transport.readRegs(reg_temperature, tbuf, 2))
            return Error::Transport;
        out.accel_x = detail::parse_le_i16(buf[0], buf[1]);
        out.accel_y = detail::parse_le_i16(buf[2], buf[3]);
        out.accel_z = detail::parse_le_i16(buf[4], buf[5]);
        out.gyro_x  = detail::parse_le_i16(buf[6], buf[7]);
        out.gyro_y  = detail::parse_le_i16(buf[8], buf[9]);
        out.gyro_z  = detail::parse_le_i16(buf[10], buf[11]);
        out.temp    = detail::parse_le_i16(tbuf[0], tbuf[1]);
        return Error::None;
    }

private:
    template <typename Transport>
    static Error check_id(Transport &transport) {
        uint8_t id = 0;
        if (!transport.readRegs(reg_chip_id, &id, 1))
            return Error::Transport;
        if (id != chip_id_value) return Error::IdentityMismatch;
        return Error::None;
    }

    // レンジ/ODR 設定と測定有効化 (データシートの normal mode 例に
    // 準拠: PWR_CTRL=0x0E temp+acc+gyr 有効、PWR_CONF=0x02)。
    template <typename Transport>
    static Error apply_settings(Transport &transport) {
        if (!transport.writeReg(reg_acc_range, acc_range_value))
            return Error::Transport;
        if (!transport.writeReg(reg_gyr_range, gyr_range_value))
            return Error::Transport;
        if (!transport.writeReg(reg_acc_conf, acc_conf_value))
            return Error::Transport;
        if (!transport.writeReg(reg_gyr_conf, gyr_conf_value))
            return Error::Transport;
        if (!transport.writeReg(reg_pwr_ctrl, 0x0E))
            return Error::Transport;
        if (!transport.writeReg(reg_pwr_conf, 0x02))
            return Error::Transport;
        return Error::None;
    }
};

} // namespace imustream

#endif // IMUSTREAM_BMI270_H
