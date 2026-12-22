// IMUstreamMpu6xxx.h - MPU6xxx 系統バックエンド (v0.1.0)
// MPU-6000 / MPU-6050 / MPU-6500 / MPU-6886 の6軸部。
// C++11 ヘッダオンリー。輸送に要求するのは writeReg / readRegs のみ
// (追加メソッド不要。MPU-6050 経路の単純さを維持する)。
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
//   触らないもの: CONFIG DLPF / SMPLRT_DIV / ACCEL_CONFIG2 は
//         世代で意味が違う (6050系で 0x1D は FF_THR) ため v0.1.0 では
//         設定しない。既定値のまま生値を読む最小構成。
//         割り込み・DMP・FIFO・キャリブレーション・姿勢推定も範囲外。
//
// 初期化: WHO_AM_I 照合 (不一致なら設定を書かない) →
//         (6886 のみ固有初期化) → PWR_MGMT_1 = 0x01
//         (SLEEP 解除 + CLKSEL=1。6050系では X ジャイロ PLL、
//         6500系では自動選択、6886 では必須指定) →
//         GYRO_CONFIG / ACCEL_CONFIG にレンジ設定。冪等。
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
    static_assert(AccelRangeG == 2 || AccelRangeG == 4 ||
                      AccelRangeG == 8 || AccelRangeG == 16,
                  "IMUstream Mpu6xxx: AccelRangeG must be 2, 4, 8 or 16");
    static_assert(GyroRangeDps == 250 || GyroRangeDps == 500 ||
                      GyroRangeDps == 1000 || GyroRangeDps == 2000,
                  "IMUstream Mpu6xxx: GyroRangeDps must be "
                  "250, 500, 1000 or 2000");

    struct State {};  // 保持状態なし

    // レジスタアドレス
    static const uint8_t reg_config          = 0x1A;
    static const uint8_t reg_gyro_config     = 0x1B;
    static const uint8_t reg_accel_config    = 0x1C;
    static const uint8_t reg_data_start      = 0x3B;  // ACCEL_XOUT_H
    static const uint8_t reg_accel_intel_ctl = 0x69;  // 6886 のみ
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
    static const int32_t gyro_lsb_per_dps_x10 =
        (GyroRangeDps == 250) ? 1310 : (GyroRangeDps == 500) ? 655
                                   : (GyroRangeDps == 1000) ? 328 : 164;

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
        if (Chip == Mpu6Chip::Mpu6886) {
            // DS-000193: CONFIG bit7 (既定1) はユーザーが0にすること。
            // DLPF_CFG 下位は既定のまま 0 を書く。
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
        if (!transport.writeReg(reg_gyro_config,
                                static_cast<uint8_t>(fs_sel << 3)))
            return Error::Transport;
        if (!transport.writeReg(reg_accel_config,
                                static_cast<uint8_t>(afs_sel << 3)))
            return Error::Transport;
        return Error::None;
    }

    // 0x3B から14バイト一括読み。1回のバーストなので軸間の
    // サンプリング時刻がずれない。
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
