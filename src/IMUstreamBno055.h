// IMUstreamBno055.h - BNO055 バックエンド (v0.2.1)
// Bosch Sensortec BNO055 (9軸 + フュージョン内蔵)。
// C++11 ヘッダオンリー。輸送に要求する追加メソッド: delayMs のみ
// (モード遷移の必須待ち時間を輸送側抽象で吸収する。コア/
// バックエンドに Arduino の delay を入れない)。
//
// アドレス: COM3=GND で 0x28 / VDD で 0x29 (輸送側の型で決める)。
// 注意: BNO055 は I2C クロックストレッチを使う。Wirestream の
// タイムアウト設定はストレッチを許容する長さにすること。
// 電源投入後は CONFIG モードで起動するまで約 400ms、リセット後は
// 約 650ms かかる。begin() は ID 応答を最大約500ms ポーリングする
// が、それを超える場合は clear() して再試行すること
// (本バックエンドはリセットを発行しない)。
// 軸リマップ・温度ソースは既定値へ正規化するが、オフセット/
// キャリブレーション値と外部水晶選択は触らない。
//
// 単位は UNIT_SEL=0x01 に固定する: 加速度 mg (1 LSB = 1 mg)、
// ジャイロ deg/s (16 LSB/(deg/s))、オイラー角 deg (16 LSB/deg)、
// 温度 degC (1 LSB = 1 degC)、方位は Windows 形式
// (heading 0〜360deg、roll ±90deg、pitch ±180deg)。
// レンジ設定 (ページ1) は非フュージョンモードでのみ有効。
// フュージョンモードではセンサー設定が自動制御され実効値は
// 加速度 ±4g / ジャイロ 2000dps 固定 (データシート §3.5.1) の
// ため、フュージョンで非既定レンジを指定するとコンパイル拒否。
// フュージョン時の加速度/ジャイロレジスタはオフセット補正済み
// の値で、厳密な生値ではない。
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

// 磁気拡張サンプル (opt-in)。16 LSB/uT。
struct Bno055MagSample {
    int16_t x;
    int16_t y;
    int16_t z;
};
struct Bno055MagPhysical {
    float x_ut, y_ut, z_ut;
};

// AccelRangeG: 2/4/8/16、GyroRangeDps: 125/250/500/1000/2000
// (ページ1 ACC_CONFIG / GYR_CONFIG_0 は帯域・電源欄も含め
// 既定値で正規化する。フュージョンモードでは 4/2000 のみ可)。
template <Bno055Mode Mode = Bno055Mode::Ndof, int AccelRangeG = 4,
          int GyroRangeDps = 2000>
struct Bno055 {
    static_assert(Mode == Bno055Mode::AccOnly ||
                      Mode == Bno055Mode::MagOnly ||
                      Mode == Bno055Mode::GyroOnly ||
                      Mode == Bno055Mode::AccMag ||
                      Mode == Bno055Mode::AccGyro ||
                      Mode == Bno055Mode::MagGyro ||
                      Mode == Bno055Mode::Amg ||
                      Mode == Bno055Mode::Imu ||
                      Mode == Bno055Mode::Compass ||
                      Mode == Bno055Mode::M4g ||
                      Mode == Bno055Mode::NdofFmcOff ||
                      Mode == Bno055Mode::Ndof,
                  "IMUstream Bno055: invalid Bno055Mode");
    static_assert(AccelRangeG == 2 || AccelRangeG == 4 ||
                      AccelRangeG == 8 || AccelRangeG == 16,
                  "IMUstream Bno055: AccelRangeG must be 2, 4, 8 or 16");
    static_assert(GyroRangeDps == 125 || GyroRangeDps == 250 ||
                      GyroRangeDps == 500 || GyroRangeDps == 1000 ||
                      GyroRangeDps == 2000,
                  "IMUstream Bno055: GyroRangeDps must be "
                  "125, 250, 500, 1000 or 2000");

    struct State {
        bool page_dirty;  // ページ1に残った可能性 (失敗時回復用)
        State() : page_dirty(false) {}
    };

    static const bool is_fusion_mode =
        (Mode == Bno055Mode::Imu || Mode == Bno055Mode::Compass ||
         Mode == Bno055Mode::M4g || Mode == Bno055Mode::NdofFmcOff ||
         Mode == Bno055Mode::Ndof);

    static_assert(!is_fusion_mode ||
                      (AccelRangeG == 4 && GyroRangeDps == 2000),
                  "IMUstream Bno055: fusion modes auto-control "
                  "sensor ranges (fixed 4g / 2000dps); use "
                  "AccelRangeG=4, GyroRangeDps=2000");

    // ページ0レジスタ
    static const uint8_t reg_chip_id    = 0x00;
    static const uint8_t reg_page_id    = 0x07;
    static const uint8_t reg_acc_data   = 0x08;
    static const uint8_t reg_eul_data   = 0x1A;
    static const uint8_t reg_temp       = 0x34;
    static const uint8_t reg_unit_sel   = 0x3B;
    static const uint8_t reg_opr_mode   = 0x3D;
    static const uint8_t reg_pwr_mode   = 0x3E;
    static const uint8_t reg_temp_source = 0x40;
    static const uint8_t reg_axis_map_config = 0x41;
    static const uint8_t reg_axis_map_sign   = 0x42;
    static const uint8_t reg_sys_err    = 0x3A;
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
    static const int32_t gyro_lsb_per_dps_x1000 = 16000;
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

    static void mag_to_physical(const Bno055MagSample &raw,
                                Bno055MagPhysical &out) {
        out.x_ut = raw.x / 16.0f;
        out.y_ut = raw.y / 16.0f;
        out.z_ut = raw.z / 16.0f;
    }

    // 初期化: ページ回復 → ID 照合 (CHIP/ACC/MAG/GYR、不一致なら
    // 設定を書かない) → CONFIG へ (20ms 待ち) → PWR_MODE Normal →
    // ページ0で UNIT_SEL・温度ソース・軸リマップ正規化 → ページ1で
    // レンジ/帯域/電源欄を既定値で正規化 → ページ0へ戻す →
    // 動作モードへ (8ms 待ち) → 読み戻し検証。
    // ページ1で失敗しても page_dirty を残し、次回 begin() が
    // ページを戻してから再試行できる (回復不能にしない)。
    template <typename Transport>
    static Error begin(Transport &transport, State &state) {
        if (state.page_dirty) {
            if (!transport.writeReg(reg_page_id, 0x00))
                return Error::Transport;
            state.page_dirty = false;
        }
        // 起動待ち: ID 応答を最大約500ms ポーリングする
        // (電源投入後約400ms は応答しないことがある)
        uint8_t ids[4] = {0, 0, 0, 0};
        bool id_ok = false;
        for (int i = 0; i < 51; ++i) {
            if (transport.readRegs(reg_chip_id, ids, 4)) {
                id_ok = true;
                break;
            }
            transport.delayMs(10);
        }
        if (!id_ok) return Error::Transport;
        if (ids[0] != chip_id_value) {
            // 前回セッションがページ1に残した可能性を1回だけ回復
            // して再照合する (ページ1の 0x00 は Reserved)
            if (!transport.writeReg(reg_page_id, 0x00))
                return Error::Transport;
            if (!transport.readRegs(reg_chip_id, ids, 4))
                return Error::Transport;
            if (ids[0] != chip_id_value)
                return Error::IdentityMismatch;
        }
        // ACC_ID 0xFB / MAG_ID 0x32 / GYR_ID 0x0F
        if (ids[1] != 0xFB || ids[2] != 0x32 || ids[3] != 0x0F)
            return Error::IdentityMismatch;
        if (!transport.writeReg(reg_opr_mode, mode_config))
            return Error::Transport;
        transport.delayMs(20);  // 任意モード → CONFIG (仕様19ms+余裕)
        if (!transport.writeReg(reg_pwr_mode, 0x00))  // Normal 先行
            return Error::Transport;
        transport.delayMs(1);
        if (!transport.writeReg(reg_page_id, 0x00))
            return Error::Transport;
        if (!transport.writeReg(reg_unit_sel, 0x01))
            return Error::Transport;
        if (!transport.writeReg(reg_temp_source, 0x00))
            return Error::Transport;
        if (!transport.writeReg(reg_axis_map_config, 0x24))
            return Error::Transport;
        if (!transport.writeReg(reg_axis_map_sign, 0x00))
            return Error::Transport;
        // ページ1: 帯域・電源欄も含め既定値で正規化する
        // ACC_CONFIG: Normal / 62.5Hz / range、GYR_CONFIG_0:
        // 32Hz / range、GYR_CONFIG_1: Normal
        state.page_dirty = true;
        if (!transport.writeReg(reg_page_id, 0x01))
            return Error::Transport;
        const uint8_t acc_cfg =
            static_cast<uint8_t>(0x0C | acc_range_value);
        if (!transport.writeReg(reg_acc_config, acc_cfg))
            return Error::Transport;
        const uint8_t gyr_cfg =
            static_cast<uint8_t>(0x38 | gyr_range_value);
        if (!transport.writeReg(reg_gyr_config_0, gyr_cfg))
            return Error::Transport;
        if (!transport.writeReg(0x0B, 0x00))  // GYR_CONFIG_1
            return Error::Transport;
        if (!transport.writeReg(reg_page_id, 0x00))
            return Error::Transport;
        state.page_dirty = false;
        if (!transport.writeReg(reg_opr_mode,
                                static_cast<uint8_t>(Mode)))
            return Error::Transport;
        transport.delayMs(8);  // CONFIG → 任意モード (仕様7ms+余裕)
        // 読み戻し検証 (CONFIG 外書き込みの無言破棄を検出する)
        uint8_t verify[2] = {0, 0};
        // UNIT_SEL 0x3B と OPR_MODE 0x3D は2バイト離れているため
        // 個別に読む
        if (!transport.readRegs(reg_unit_sel, &verify[0], 1))
            return Error::Transport;
        if (!transport.readRegs(reg_opr_mode, &verify[1], 1))
            return Error::Transport;
        if (verify[0] != 0x01 ||
            (verify[1] & 0x0F) != static_cast<uint8_t>(Mode))
            return Error::DeviceError;
        uint8_t sys_err = 0;
        if (!transport.readRegs(reg_sys_err, &sys_err, 1))
            return Error::Transport;
        if (sys_err != 0) return Error::DeviceError;
        return Error::None;
    }

    // 加速度+磁気+ジャイロ 18バイト (0x08、リトルエンディアン) と
    // 温度1バイト (0x34) を読む。モードにより無効なセンサーの
    // 値が 0 か前回値保持かはデータシートに明記が無く未確認。
    // 温度ソースは加速度のため、加速度無効モードでは温度が
    // 更新されない可能性がある。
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

    // 磁気拡張読み (opt-in)。0x0E から6バイト、16 LSB/uT。
    template <typename Transport>
    static Error readExtension(Transport &transport, State &,
                               Bno055MagSample &out) {
        uint8_t buf[6];
        if (!transport.readRegs(0x0E, buf, 6))
            return Error::Transport;
        out.x = detail::parse_le_i16(buf[0], buf[1]);
        out.y = detail::parse_le_i16(buf[2], buf[3]);
        out.z = detail::parse_le_i16(buf[4], buf[5]);
        return Error::None;
    }
};

} // namespace imustream

#endif // IMUSTREAM_BNO055_H
