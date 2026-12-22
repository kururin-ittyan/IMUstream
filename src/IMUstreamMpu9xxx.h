// IMUstreamMpu9xxx.h - MPU9xxx 系統バックエンド (v0.1.0)
// MPU-9150 (磁気 AK8975) / MPU-9250・9255 (磁気 AK8963)。
// C++11 ヘッダオンリー。
//
// 磁気経路の設計判断: I2C バイパス方式を採用する。
//   USER_CTRL I2C_MST_EN=0 + INT_PIN_CFG BYPASS_EN=1 で磁気チップが
//   主バスに 0x0C で現れ、通常の I2C デバイスとして読み書きできる。
//   ASA (感度調整値) 読み・モード設定・DRDY 確認がそのまま書ける。
//   補助 I2C マスタ方式 (EXT_SENS_DATA) は SPI 接続時に必須だが、
//   本ライブラリは I2C 輸送前提のため v0.1.0 では実装しない
//   そのため輸送は「本体用」と「磁気用 (0x0C)」の
//   2つを束ねた Mpu9xxxTransport を使う。
// 輸送に要求する追加メソッド: delayMs (AK8975 単発測定のポーリングと
//   モード遷移待ち)。本体・磁気どちらの輸送が持っていてもよいが、
//   本実装は本体輸送 (main) の delayMs を呼ぶ。
//
// 磁気はコア RawSample に入れず、opt-in 拡張 MagSample として分離する
// (磁気を使わない構成では磁気コードも ASA 保持もサイズに乗らない。
// ただし begin() は磁気初期化まで行う。磁気が不要なら Mpu6xxx 系統
// として使うこと: 9250 は Mpu6Chip::Mpu6500 と WHO_AM_I が違うため
// そのままでは使えない点に注意)。
//
// 軸方向: 磁気軸は加速度/ジャイロ軸と一致していないことが公式資料で
// 確認できるが、対応関係の符号は実機未検証のため、生値をそのまま
// 返す (軸変換はしない)。
#ifndef IMUSTREAM_MPU9XXX_H
#define IMUSTREAM_MPU9XXX_H

#include <stdint.h>

#include "IMUstream.h"
#include "IMUstreamMpu6xxx.h"

namespace imustream {

// 本体輸送と磁気輸送 (0x0C) の束。writeReg/readRegs/delayMs は
// 本体へ転送するので、コア Imu<> の輸送としてそのまま使える。
template <typename MainTransport, typename MagTransport>
struct Mpu9xxxTransport {
    MainTransport &main;
    MagTransport &mag;
    Mpu9xxxTransport(MainTransport &m, MagTransport &g)
        : main(m), mag(g) {}
    bool writeReg(uint8_t reg, uint8_t value) {
        return main.writeReg(reg, value);
    }
    bool readRegs(uint8_t reg, uint8_t *buf, uint8_t len) {
        return main.readRegs(reg, buf, len);
    }
    void delayMs(uint16_t ms) { main.delayMs(ms); }
};

// 磁気サンプル (opt-in 拡張)。ASA 感度調整を適用済みの生値。
// 物理量換算は Mpu9xxx::mag_to_physical() (uT)。
struct MagSample {
    int16_t x;
    int16_t y;
    int16_t z;
};
struct MagPhysicalSample {
    float x_ut;
    float y_ut;
    float z_ut;
};

enum class Mpu9Chip : uint8_t {
    Mpu9150,  // WHO_AM_I 0x68 (6050 と区別不可), 磁気 AK8975
    Mpu9250,  // WHO_AM_I 0x71, 磁気 AK8963
    Mpu9255   // WHO_AM_I 0x73 (二次資料のみ。9250 として扱う)
};

// MagRateHz: AK8963 の連続測定レート 8 / 100。AK8975 (9150) には
// 連続モードが無いため単発測定を繰り返す (この引数は無視されるが、
// 不正値は同じく拒否する)。
template <Mpu9Chip Chip = Mpu9Chip::Mpu9250, int AccelRangeG = 2,
          int GyroRangeDps = 250, int MagRateHz = 100>
struct Mpu9xxx {
    static_assert(MagRateHz == 8 || MagRateHz == 100,
                  "IMUstream Mpu9xxx: MagRateHz must be 8 or 100");

    // 6軸部は Mpu6xxx と同一レジスタ・スケール。温度式は
    // 9150=6050式、9250/9255=6500式。
    typedef Mpu6xxx<(Chip == Mpu9Chip::Mpu9150) ? Mpu6Chip::Mpu6050
                                                 : Mpu6Chip::Mpu6500,
                    AccelRangeG, GyroRangeDps>
        SixAxis;

    struct State {
        uint8_t asa_x;  // 磁気感度調整値 (ヒューズROM)
        uint8_t asa_y;
        uint8_t asa_z;
        State() : asa_x(128), asa_y(128), asa_z(128) {}
    };

    static const int32_t accel_lsb_per_g = SixAxis::accel_lsb_per_g;
    static const int32_t gyro_lsb_per_dps_x10 =
        SixAxis::gyro_lsb_per_dps_x10;
    static float temperature_c(int16_t raw) {
        return SixAxis::temperature_c(raw);
    }

    static const uint8_t who_am_i_value =
        (Chip == Mpu9Chip::Mpu9150) ? 0x68
        : (Chip == Mpu9Chip::Mpu9250) ? 0x71 : 0x73;
    static const bool mag_is_ak8963 = (Chip != Mpu9Chip::Mpu9150);
    // 磁気スケール: AK8975 0.3 uT/LSB (13bit)、
    // AK8963 16bit モード 0.15 uT/LSB
    static float mag_ut_per_lsb() {
        return mag_is_ak8963 ? 0.15f : 0.3f;
    }
    static void mag_to_physical(const MagSample &raw,
                                MagPhysicalSample &out) {
        const float s = mag_ut_per_lsb();
        out.x_ut = raw.x * s;
        out.y_ut = raw.y * s;
        out.z_ut = raw.z * s;
    }

    // 本体レジスタ
    static const uint8_t reg_int_pin_cfg = 0x37;
    static const uint8_t reg_user_ctrl   = 0x6A;
    // 磁気レジスタ (AK8975 / AK8963 共通配置)
    static const uint8_t mag_reg_wia  = 0x00;  // 期待値 0x48
    static const uint8_t mag_reg_st1  = 0x02;  // bit0 DRDY
    static const uint8_t mag_reg_hxl  = 0x03;  // ここから6バイト LE
    static const uint8_t mag_reg_st2  = 0x09;  // bit3 HOFL
    static const uint8_t mag_reg_cntl = 0x0A;  // CNTL / CNTL1
    static const uint8_t mag_reg_asa  = 0x10;  // ASAX..ASAZ
    static const uint8_t mag_wia_value = 0x48;

    // 初期化: 本体 WHO_AM_I 照合 (不一致なら何も書かない) → 6軸設定 →
    // バイパス有効化 → 磁気 WIA 照合 → ASA 読み (ヒューズROM) →
    // 測定モード設定。磁気照合に失敗したら IdentityMismatch
    // (本体設定は書かれている。バイパス経路・磁気不在の切り分け用)。
    template <typename Transport>
    static Error begin(Transport &transport, State &state) {
        uint8_t id = 0;
        if (!transport.main.readRegs(SixAxis::reg_who_am_i, &id, 1))
            return Error::Transport;
        if (id != who_am_i_value) return Error::IdentityMismatch;
        // 6軸部 (WHO_AM_I 再照合を含む。期待値が SixAxis と違う
        // 9250/9255 では使えないため、設定部分だけここで行う)
        if (!transport.main.writeReg(SixAxis::reg_pwr_mgmt_1, 0x01))
            return Error::Transport;
        if (!transport.main.writeReg(
                SixAxis::reg_gyro_config,
                static_cast<uint8_t>(SixAxis::fs_sel << 3)))
            return Error::Transport;
        if (!transport.main.writeReg(
                SixAxis::reg_accel_config,
                static_cast<uint8_t>(SixAxis::afs_sel << 3)))
            return Error::Transport;
        // バイパス: 補助マスタ無効 + BYPASS_EN=1
        if (!transport.main.writeReg(reg_user_ctrl, 0x00))
            return Error::Transport;
        if (!transport.main.writeReg(reg_int_pin_cfg, 0x02))
            return Error::Transport;
        // 磁気照合
        uint8_t wia = 0;
        if (!transport.mag.readRegs(mag_reg_wia, &wia, 1))
            return Error::Transport;
        if (wia != mag_wia_value) return Error::IdentityMismatch;
        // ASA 読み: パワーダウン → ヒューズROMモード → 読み →
        // パワーダウン → 測定モード。モード遷移は 100us 以上空ける
        // (AK8963 データシート明記。AK8975 でも安全側で共通化し、
        // delayMs(1) で吸収する)。
        if (!transport.mag.writeReg(mag_reg_cntl, 0x00))
            return Error::Transport;
        transport.main.delayMs(1);
        if (!transport.mag.writeReg(mag_reg_cntl, 0x0F))
            return Error::Transport;
        transport.main.delayMs(1);
        uint8_t asa[3];
        if (!transport.mag.readRegs(mag_reg_asa, asa, 3))
            return Error::Transport;
        state.asa_x = asa[0];
        state.asa_y = asa[1];
        state.asa_z = asa[2];
        if (!transport.mag.writeReg(mag_reg_cntl, 0x00))
            return Error::Transport;
        transport.main.delayMs(1);
        if (mag_is_ak8963) {
            // 16bit (BIT=1) + 連続測定 8Hz=0x12 / 100Hz=0x16
            const uint8_t mode = (MagRateHz == 8) ? 0x12 : 0x16;
            if (!transport.mag.writeReg(mag_reg_cntl, mode))
                return Error::Transport;
        }
        // AK8975 は単発測定を readExtension ごとに起動する
        return Error::None;
    }

    template <typename Transport>
    static Error readSample(Transport &transport, State &,
                            RawSample &out) {
        typename SixAxis::State dummy;
        return SixAxis::readSample(transport.main, dummy, out);
    }

    // 磁気読み (opt-in 拡張)。DRDY 未準備は NotReady、HOFL は
    // Overflow (どちらも一過性で sticky にしない。コア側の意味論)。
    // ST2 まで読むことが AK8963 の読み出し終了条件。
    template <typename Transport>
    static Error readExtension(Transport &transport, State &state,
                               MagSample &out) {
        if (!mag_is_ak8963) {
            // AK8975: 単発測定を起動して DRDY を待つ (上限付き)
            if (!transport.mag.writeReg(mag_reg_cntl, 0x01))
                return Error::Transport;
            bool ready = false;
            for (int i = 0; i < 20; ++i) {
                uint8_t st1 = 0;
                if (!transport.mag.readRegs(mag_reg_st1, &st1, 1))
                    return Error::Transport;
                if (st1 & 0x01) { ready = true; break; }
                transport.main.delayMs(1);
            }
            if (!ready) return Error::NotReady;
        }
        // ST1 + データ6 + ST2 を一括読み (0x02 から8バイト)
        uint8_t buf[8];
        if (!transport.mag.readRegs(mag_reg_st1, buf, 8))
            return Error::Transport;
        if (!(buf[0] & 0x01)) return Error::NotReady;
        if (buf[7] & 0x08) return Error::Overflow;  // HOFL
        out.x = adjust(detail::parse_le_i16(buf[1], buf[2]), state.asa_x);
        out.y = adjust(detail::parse_le_i16(buf[3], buf[4]), state.asa_y);
        out.z = adjust(detail::parse_le_i16(buf[5], buf[6]), state.asa_z);
        return Error::None;
    }

private:
    // 感度調整: Hadj = H * (((ASA-128)*0.5/128) + 1)
    // 整数演算で丸め付き。float を使わないので磁気生値経路は軽い。
    static int16_t adjust(int16_t h, uint8_t asa) {
        const int32_t factor = 256 + (static_cast<int32_t>(asa) - 128);
        int32_t v = static_cast<int32_t>(h) * factor;
        v = (v >= 0) ? (v + 128) / 256 : (v - 128) / 256;
        if (v > 32767) v = 32767;
        if (v < -32768) v = -32768;
        return static_cast<int16_t>(v);
    }
};

} // namespace imustream

#endif // IMUSTREAM_MPU9XXX_H
