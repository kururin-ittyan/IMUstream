// IMUstreamBno055.h - BNO055 バックエンド (v0.1.0)
// Bosch Sensortec BNO055 (9軸 + フュージョン内蔵)。
// C++11 ヘッダオンリー。輸送に要求する追加メソッド: delayMs のみ
// (モード遷移の必須待ち時間を輸送側抽象で吸収する。コア/
// バックエンドに Arduino の delay を入れない)。
//
// アドレス: COM3=GND で 0x28 / VDD で 0x29 (輸送側の型で決める)。
// 注意: BNO055 は I2C クロックストレッチを使う。Wirestream の
// タイムアウト設定はストレッチを許容する長さにすること。
// 電源投入後は CONFIG モードで起動するまで約 400ms、リセット後は
// 約 650ms かかる。begin() 前に待つか、失敗したら clear() して
// 再試行すること (本バックエンドはリセットを発行しない)。
//
// 単位は UNIT_SEL=0x01 に固定する: 加速度 mg (1 LSB = 1 mg)、
// ジャイロ deg/s (16 LSB/(deg/s))、オイラー角 deg (16 LSB/deg)、
// 温度 degC (1 LSB = 1 degC)。レンジ設定 (ページ1) は生値スケール
// には影響しない。フュージョンモードではセンサー設定が自動制御
// される場合があるため、レンジ指定の効き方は実機確認項目。
//
// フュージョン出力 (クォータニオン/オイラー/線形加速度/重力/
// キャリブレーション状態) はコア RawSample に入れず、opt-in 拡張
// Bno055FusionSample として分離する。
#ifndef IMUSTREAM_BNO055_H
#define IMUSTREAM_BNO055_H

#include <stdint.h>

#include "IMUstream.h"

namespace imustream {

// 動作モード (OPR_MODE 値)。コンパイル時選択。
enum class Bno055Mode : uint8_t {
    AccOnly    = 0x01,
    MagOnly    = 0x02,
    GyroOnly   = 0x03,
    AccMag     = 0x04,
    AccGyro    = 0x05,
    MagGyro    = 0x06,
    Amg        = 0x07,  // 生値3センサー (フュージョンなし)
    Imu        = 0x08,  // フュージョン (加速度+ジャイロ)
    Compass    = 0x09,  // フュージョン (加速度+磁気)
    M4g        = 0x0A,  // フュージョン (加速度+磁気)
    NdofFmcOff = 0x0B,  // フュージョン 9軸
    Ndof       = 0x0C   // フュージョン 9軸
};

// フュージョン拡張サンプル (opt-in)。生値のまま保持し、換算は
// Bno055::fusion_to_physical() で行う。
struct Bno055FusionSample {
    int16_t quat_w;        // 16384 = 1.0
    int16_t quat_x;
    int16_t quat_y;
    int16_t quat_z;
    int16_t euler_heading; // 16 LSB/deg
    int16_t euler_roll;
    int16_t euler_pitch;
    int16_t linear_accel_x;  // mg
    int16_t linear_accel_y;
    int16_t linear_accel_z;
    int16_t gravity_x;       // mg
    int16_t gravity_y;
    int16_t gravity_z;
    uint8_t calib_stat;      // [7:6]sys [5:4]gyro [3:2]accel [1:0]mag
};
struct Bno055FusionPhysical {
    float quat_w, quat_x, quat_y, quat_z;
    float heading_deg, roll_deg, pitch_deg;
    float linear_accel_x_g, linear_accel_y_g, linear_accel_z_g;
    float gravity_x_g, gravity_y_g, gravity_z_g;
    uint8_t calib_sys, calib_gyro, calib_accel, calib_mag;
};

// AccelRangeG: 2/4/8/16、GyroRangeDps: 125/250/500/1000/2000
// (ページ1 ACC_CONFIG / GYR_CONFIG_0 のレンジ欄のみ書き換え、
// 帯域等の他ビットは読み戻して保持する)。
template <Bno055Mode Mode = Bno055Mode::Ndof, int AccelRangeG = 4,
          int GyroRangeDps = 2000>
struct Bno055 {
    static_assert(AccelRangeG == 2 || AccelRangeG == 4 ||
                      AccelRangeG == 8 || AccelRangeG == 16,
                  "IMUstream Bno055: AccelRangeG must be 2, 4, 8 or 16");
    static_assert(GyroRangeDps == 125 || GyroRangeDps == 250 ||
                      GyroRangeDps == 500 || GyroRangeDps == 1000 ||
                      GyroRangeDps == 2000,
                  "IMUstream Bno055: GyroRangeDps must be "
                  "125, 250, 500, 1000 or 2000");

    struct State {};  // 保持状態なし

    static const bool is_fusion_mode =
        (Mode == Bno055Mode::Imu || Mode == Bno055Mode::Compass ||
         Mode == Bno055Mode::M4g || Mode == Bno055Mode::NdofFmcOff ||
         Mode == Bno055Mode::Ndof);

    // ページ0レジスタ
    static const uint8_t reg_chip_id    = 0x00;
    static const uint8_t reg_page_id    = 0x07;
    static const uint8_t reg_acc_data   = 0x08;
    static const uint8_t reg_eul_data   = 0x1A;
    static const uint8_t reg_temp       = 0x34;
    static const uint8_t reg_unit_sel   = 0x3B;
    static const uint8_t reg_opr_mode   = 0x3D;
    static const uint8_t reg_pwr_mode   = 0x3E;
    // ページ1レジスタ
    static const uint8_t reg_acc_config    = 0x08;
    static const uint8_t reg_gyr_config_0  = 0x0A;
    static const uint8_t chip_id_value     = 0xA0;
    static const uint8_t mode_config       = 0x00;

    static const uint8_t acc_range_value =
        (AccelRangeG == 2) ? 0 : (AccelRangeG == 4) ? 1
                             : (AccelRangeG == 8) ? 2 : 3;
    static const uint8_t gyr_range_value =
        (GyroRangeDps == 2000) ? 0 : (GyroRangeDps == 1000) ? 1
        : (GyroRangeDps == 500) ? 2 : (GyroRangeDps == 250) ? 3 : 4;

    // UNIT_SEL=0x01 (mg / deg/s / deg / degC) 前提のスケール
    static const int32_t accel_lsb_per_g = 1000;
    static const int32_t gyro_lsb_per_dps_x10 = 160;
    // 温度は符号付き1バイト (1 LSB = 1 degC)。RawSample.temp に
    // そのまま入れる。
    static float temperature_c(int16_t raw) {
        return static_cast<float>(raw);
    }

    static void fusion_to_physical(const Bno055FusionSample &raw,
                                   Bno055FusionPhysical &out) {
        out.quat_w = raw.quat_w / 16384.0f;
        out.quat_x = raw.quat_x / 16384.0f;
        out.quat_y = raw.quat_y / 16384.0f;
        out.quat_z = raw.quat_z / 16384.0f;
        out.heading_deg = raw.euler_heading / 16.0f;
        out.roll_deg = raw.euler_roll / 16.0f;
        out.pitch_deg = raw.euler_pitch / 16.0f;
        out.linear_accel_x_g = raw.linear_accel_x / 1000.0f;
        out.linear_accel_y_g = raw.linear_accel_y / 1000.0f;
        out.linear_accel_z_g = raw.linear_accel_z / 1000.0f;
        out.gravity_x_g = raw.gravity_x / 1000.0f;
        out.gravity_y_g = raw.gravity_y / 1000.0f;
        out.gravity_z_g = raw.gravity_z / 1000.0f;
        out.calib_sys   = static_cast<uint8_t>((raw.calib_stat >> 6) & 3);
        out.calib_gyro  = static_cast<uint8_t>((raw.calib_stat >> 4) & 3);
        out.calib_accel = static_cast<uint8_t>((raw.calib_stat >> 2) & 3);
        out.calib_mag   = static_cast<uint8_t>(raw.calib_stat & 3);
    }

    // 初期化: CHIP_ID 照合 (不一致なら何も書かない) → CONFIG へ
    // (19ms 待ち) → ページ0で UNIT_SEL / PWR_MODE → ページ1で
    // レンジ設定 (他ビット保持) → ページ0へ戻す → 動作モードへ
    // (7ms 待ち)。設定書き込みは CONFIG モードでのみ有効。
    template <typename Transport>
    static Error begin(Transport &transport, State &) {
        uint8_t id = 0;
        if (!transport.readRegs(reg_chip_id, &id, 1))
            return Error::Transport;
        if (id != chip_id_value) return Error::IdentityMismatch;
        if (!transport.writeReg(reg_opr_mode, mode_config))
            return Error::Transport;
        transport.delayMs(19);  // 任意モード → CONFIG
        if (!transport.writeReg(reg_page_id, 0x00))
            return Error::Transport;
        if (!transport.writeReg(reg_unit_sel, 0x01))
            return Error::Transport;
        if (!transport.writeReg(reg_pwr_mode, 0x00))  // Normal
            return Error::Transport;
        // ページ1: レンジ欄だけ読み戻して書き換える
        if (!transport.writeReg(reg_page_id, 0x01))
            return Error::Transport;
        uint8_t acc_cfg = 0;
        if (!transport.readRegs(reg_acc_config, &acc_cfg, 1))
            return Error::Transport;
        acc_cfg = static_cast<uint8_t>((acc_cfg & ~0x03) |
                                       acc_range_value);
        if (!transport.writeReg(reg_acc_config, acc_cfg))
            return Error::Transport;
        uint8_t gyr_cfg = 0;
        if (!transport.readRegs(reg_gyr_config_0, &gyr_cfg, 1))
            return Error::Transport;
        gyr_cfg = static_cast<uint8_t>((gyr_cfg & ~0x07) |
                                       gyr_range_value);
        if (!transport.writeReg(reg_gyr_config_0, gyr_cfg))
            return Error::Transport;
        if (!transport.writeReg(reg_page_id, 0x00))
            return Error::Transport;
        if (!transport.writeReg(reg_opr_mode,
                                static_cast<uint8_t>(Mode)))
            return Error::Transport;
        transport.delayMs(7);  // CONFIG → 任意モード
        return Error::None;
    }

    // 加速度+磁気+ジャイロ 18バイト (0x08、リトルエンディアン) と
    // 温度1バイト (0x34) を読む。モードにより無効なセンサー
    // (例: Compass のジャイロ) は 0 が返る。
    template <typename Transport>
    static Error readSample(Transport &transport, State &,
                            RawSample &out) {
        uint8_t buf[18];
        if (!transport.readRegs(reg_acc_data, buf, 18))
            return Error::Transport;
        uint8_t temp = 0;
        if (!transport.readRegs(reg_temp, &temp, 1))
            return Error::Transport;
        out.accel_x = detail::parse_le_i16(buf[0], buf[1]);
        out.accel_y = detail::parse_le_i16(buf[2], buf[3]);
        out.accel_z = detail::parse_le_i16(buf[4], buf[5]);
        // buf[6..11] は磁気 (コア RawSample には入れない)
        out.gyro_x  = detail::parse_le_i16(buf[12], buf[13]);
        out.gyro_y  = detail::parse_le_i16(buf[14], buf[15]);
        out.gyro_z  = detail::parse_le_i16(buf[16], buf[17]);
        out.temp = (temp & 0x80)
                       ? static_cast<int16_t>(
                             static_cast<int16_t>(temp) - 256)
                       : static_cast<int16_t>(temp);
        return Error::None;
    }

    // フュージョン拡張読み (opt-in)。オイラー〜CALIB_STAT の
    // 0x1A から28バイトを一括読みする。非フュージョンモードで
    // 呼ぶとコンパイルエラー (値が意味を持たないため)。
    template <typename Transport>
    static Error readExtension(Transport &transport, State &,
                               Bno055FusionSample &out) {
        static_assert(is_fusion_mode,
                      "IMUstream Bno055: fusion sample requires a "
                      "fusion mode (Imu/Compass/M4g/NdofFmcOff/Ndof)");
        uint8_t buf[28];
        if (!transport.readRegs(reg_eul_data, buf, 28))
            return Error::Transport;
        out.euler_heading = detail::parse_le_i16(buf[0], buf[1]);
        out.euler_roll    = detail::parse_le_i16(buf[2], buf[3]);
        out.euler_pitch   = detail::parse_le_i16(buf[4], buf[5]);
        out.quat_w = detail::parse_le_i16(buf[6], buf[7]);
        out.quat_x = detail::parse_le_i16(buf[8], buf[9]);
        out.quat_y = detail::parse_le_i16(buf[10], buf[11]);
        out.quat_z = detail::parse_le_i16(buf[12], buf[13]);
        out.linear_accel_x = detail::parse_le_i16(buf[14], buf[15]);
        out.linear_accel_y = detail::parse_le_i16(buf[16], buf[17]);
        out.linear_accel_z = detail::parse_le_i16(buf[18], buf[19]);
        out.gravity_x = detail::parse_le_i16(buf[20], buf[21]);
        out.gravity_y = detail::parse_le_i16(buf[22], buf[23]);
        out.gravity_z = detail::parse_le_i16(buf[24], buf[25]);
        // buf[26] は温度
        out.calib_stat = buf[27];
        return Error::None;
    }
};

} // namespace imustream

#endif // IMUSTREAM_BNO055_H
