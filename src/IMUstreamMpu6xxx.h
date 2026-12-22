// IMUstreamMpu6xxx.h - MPU6xxx 系統バックエンド (v0.2.0)
// MPU-6000 / MPU-6050 / MPU-6500 / MPU-6886 の6軸部。
// C++11 ヘッダオンリー。輸送に要求するのは writeReg / readRegs /
// delayMs (スリープ解除後の起動待ちに使う)。
//
// 対象範囲と互換性判断:
//   共通: I2Cアドレス 0x68/0x69 (AD0)、WHO_AM_I 0x75、
//         PWR_MGMT_1 0x6B (bit7 RESET / bit6 SLEEP)、
//         GYRO_CONFIG 0x1B FS_SEL bit[4:3]、
//         ACCEL_CONFIG 0x1C AFS_SEL bit[4:3]、
//         データ 0x3B から14バイト (加速度XYZ・温度・ジャイロXYZ、
//         ビッグエンディアン)、レンジとスケール。
//   チップ依存 (コンパイル時選択で切り替える):
//         WHO_AM_I 期待値 (6000/6050=0x68, 6500=0x70, 6886=0x19)、
//         温度換算 (6050: raw/340+36.53, 6500: raw/333.87+21,
//         6886: raw/326.8+25)、6886 固有初期化
//         (CONFIG 0x1A bit7 を 0 に、ACCEL_INTEL_CTRL 0x69 bit1 を 1 に)。
//   DLPF は既定 (DLPF_CFG=0) のまま: 加速度 BW 約260Hz (6500系は
//   460Hz系)、ジャイロ BW 約250Hz、出力レートはジャイロ 8kHz /
//   加速度 1kHz と広帯域・高レート。ポーリング読みではノイズと
//   エイリアシングに注意。ACCEL_CONFIG2 (0x1D) は 6050系で FF_THR
//   のため 6500/6886 のみ既定値へ戻す。
//   割り込み・DMP・FIFO・キャリブレーション・姿勢推定も範囲外。
//   ユーザオフセット等の前回設定は消さない (begin は全レジスタの
//   正規化ではない)。鮮度保証 (DRDY) も無いポーリング前提。
//
// 初期化: WHO_AM_I 照合 (不一致なら設定を書かない) →
//         (6886 のみ固有初期化) → PWR_MGMT_1 = 0x01
//         (SLEEP 解除 + CLKSEL=1。6050系では X ジャイロ PLL、
//         6500系では自動選択、6886 では必須指定) → 起動待ち 100ms
//         (ジャイロ起動 max 100ms) → 残留状態の正規化
//         (CONFIG / SMPLRT_DIV / PWR_MGMT_2 / USER_CTRL /
//         INT_ENABLE / FIFO_EN、6500/6886 は ACCEL_CONFIG2 /
//         LP_MODE_CFG も) → レンジ設定。MCU のみ再起動して
//         センサー電源が残る構成でも既知状態へ収束させる。
#ifndef IMUSTREAM_MPU6XXX_H
#define IMUSTREAM_MPU6XXX_H

#include <stdint.h>

#include "IMUstream.h"

namespace imustream {

enum class Mpu6Chip : uint8_t {
    Mpu6050,  // MPU-6000 も同一 (WHO_AM_I 0x68、温度式も同じ)
    Mpu6500,
    Mpu6886
};

// AccelRangeG: 2 / 4 / 8 / 16、GyroRangeDps: 250 / 500 / 1000 / 2000。
// レンジはコンパイル時定数。不正値は static_assert で拒否する
// (実行時に「設定したつもり」とスケール換算がずれる誤用を消す)。
template <Mpu6Chip Chip = Mpu6Chip::Mpu6050, int AccelRangeG = 2,
          int GyroRangeDps = 250>
struct Mpu6xxx {
    static_assert(Chip == Mpu6Chip::Mpu6050 ||
                      Chip == Mpu6Chip::Mpu6500 ||
                      Chip == Mpu6Chip::Mpu6886,
                  "IMUstream Mpu6xxx: invalid Mpu6Chip");
    static_assert(AccelRangeG == 2 || AccelRangeG == 4 ||
                      AccelRangeG == 8 || AccelRangeG == 16,
                  "IMUstream Mpu6xxx: AccelRangeG must be 2, 4, 8 or 16");
    static_assert(GyroRangeDps == 250 || GyroRangeDps == 500 ||
                      GyroRangeDps == 1000 || GyroRangeDps == 2000,
                  "IMUstream Mpu6xxx: GyroRangeDps must be "
                  "250, 500, 1000 or 2000");

    struct State {};  // 保持状態なし

    // レジスタアドレス
    static const uint8_t reg_smplrt_div      = 0x19;
    static const uint8_t reg_config          = 0x1A;
    static const uint8_t reg_gyro_config     = 0x1B;
    static const uint8_t reg_accel_config    = 0x1C;
    static const uint8_t reg_data_start      = 0x3B;  // ACCEL_XOUT_H
    static const uint8_t reg_fifo_en         = 0x23;
    static const uint8_t reg_int_enable      = 0x38;
    static const uint8_t reg_accel_intel_ctl = 0x69;  // 6886 のみ
    static const uint8_t reg_user_ctrl       = 0x6A;
    static const uint8_t reg_pwr_mgmt_2      = 0x6C;
    static const uint8_t reg_pwr_mgmt_1      = 0x6B;
    static const uint8_t reg_who_am_i        = 0x75;
    static const uint8_t sample_bytes        = 14;

    static const uint8_t who_am_i_value =
        (Chip == Mpu6Chip::Mpu6050) ? 0x68
        : (Chip == Mpu6Chip::Mpu6500) ? 0x70 : 0x19;

    // AFS_SEL / FS_SEL (bit[4:3] に置く値)
    static const uint8_t afs_sel =
        (AccelRangeG == 2) ? 0 : (AccelRangeG == 4) ? 1
                             : (AccelRangeG == 8) ? 2 : 3;
    static const uint8_t fs_sel =
        (GyroRangeDps == 250) ? 0 : (GyroRangeDps == 500) ? 1
                                : (GyroRangeDps == 1000) ? 2 : 3;

    // 生値→物理量のスケール (IMUstream.h のバックエンド概念)
    static const int32_t accel_lsb_per_g =
        (AccelRangeG == 2) ? 16384 : (AccelRangeG == 4) ? 8192
                                 : (AccelRangeG == 8) ? 4096 : 2048;
    static const int32_t gyro_lsb_per_dps_x1000 =
        (GyroRangeDps == 250) ? 131000 : (GyroRangeDps == 500) ? 65500
                                     : (GyroRangeDps == 1000) ? 32800
                                                              : 16400;

    static float temperature_c(int16_t raw) {
        // チップごとに感度・オフセットが違う
        return (Chip == Mpu6Chip::Mpu6050)
                   ? static_cast<float>(raw) / 340.0f + 36.53f
               : (Chip == Mpu6Chip::Mpu6500)
                   ? static_cast<float>(raw) / 333.87f + 21.0f
                   : static_cast<float>(raw) / 326.8f + 25.0f;
    }

    template <typename Transport>
    static Error begin(Transport &transport, State &) {
        uint8_t id = 0;
        if (!transport.readRegs(reg_who_am_i, &id, 1))
            return Error::Transport;
        if (id != who_am_i_value) return Error::IdentityMismatch;
        return begin_settings(transport);
    }

    // ID 照合済み前提の設定適用 (MPU9xxx が本体設定に共用する)。
    template <typename Transport>
    static Error begin_settings(Transport &transport) {
        if (Chip == Mpu6Chip::Mpu6886) {
            // DS-000193: CONFIG bit7 (既定1) はユーザーが0にすること。
            if (!transport.writeReg(reg_config, 0x00))
                return Error::Transport;
            // ACCEL_INTEL_CTRL bit1 OUTPUT_LIMIT は電源投入のたびに
            // 1 にすること (同上)。
            if (!transport.writeReg(reg_accel_intel_ctl, 0x02))
                return Error::Transport;
        }
        // SLEEP 解除 + CLKSEL=1
        if (!transport.writeReg(reg_pwr_mgmt_1, 0x01))
            return Error::Transport;
        // ジャイロ起動待ち (6886 max 100ms、6050 typ 30ms)。
        // 待たないと begin 直後の読みが未整定値を正常として返す。
        transport.delayMs(100);
        // 残留状態の正規化 (暖機再起動・他コードの設定残り対策)。
        // 軸スタンバイ・DLPF/EXT_SYNC・分周・FIFO・割り込み・
        // 補助マスタを既定へ戻す。
        if (!transport.writeReg(reg_pwr_mgmt_2, 0x00))
            return Error::Transport;
        if (!transport.writeReg(reg_config, 0x00))
            return Error::Transport;
        if (!transport.writeReg(reg_smplrt_div, 0x00))
            return Error::Transport;
        if (Chip != Mpu6Chip::Mpu6050) {
            // 6500/6886 のみ (6050系 0x1D は FF_THR、0x1E は別用途)
            if (!transport.writeReg(0x1D, 0x00))  // ACCEL_CONFIG2
                return Error::Transport;
            if (!transport.writeReg(0x1E, 0x00))  // LP_MODE_CFG
                return Error::Transport;
        }
        if (!transport.writeReg(reg_user_ctrl, 0x00))
            return Error::Transport;
        if (!transport.writeReg(reg_int_enable, 0x00))
            return Error::Transport;
        if (!transport.writeReg(reg_fifo_en, 0x00))
            return Error::Transport;
        if (!transport.writeReg(reg_gyro_config,
                                static_cast<uint8_t>(fs_sel << 3)))
            return Error::Transport;
        if (!transport.writeReg(reg_accel_config,
                                static_cast<uint8_t>(afs_sel << 3)))
            return Error::Transport;
        return Error::None;
    }

    // 0x3B から14バイト一括読み。6050 ではバースト読みの同一
    // サンプリング時刻が保証される。6500/6886 では原典に明文が
    // 無く未確認 (8kHz 更新に対し読みが跨ぐ可能性は残る)。
    template <typename Transport>
    static Error readSample(Transport &transport, State &,
                            RawSample &out) {
        uint8_t buf[sample_bytes];
        if (!transport.readRegs(reg_data_start, buf, sample_bytes))
            return Error::Transport;
        out.accel_x = detail::parse_be_i16(buf[0], buf[1]);
        out.accel_y = detail::parse_be_i16(buf[2], buf[3]);
        out.accel_z = detail::parse_be_i16(buf[4], buf[5]);
        out.temp    = detail::parse_be_i16(buf[6], buf[7]);
        out.gyro_x  = detail::parse_be_i16(buf[8], buf[9]);
        out.gyro_y  = detail::parse_be_i16(buf[10], buf[11]);
        out.gyro_z  = detail::parse_be_i16(buf[12], buf[13]);
        return Error::None;
    }
};

// プロトタイプ互換の別名 (MPU-6050 / MPU-6000)
template <int AccelRangeG = 2, int GyroRangeDps = 250>
struct Mpu6050 : Mpu6xxx<Mpu6Chip::Mpu6050, AccelRangeG, GyroRangeDps> {};

} // namespace imustream

#endif // IMUSTREAM_MPU6XXX_H
