// IMUstreamBmi270Calib.h - BMI270 校正・自己診断・NVM保存 (opt-in, v0.2.1)
// オフセット補償 / IOC / FOC / 加速度・ジャイロ自己診断 /
// ジャイロゲイン更新 / NVM保存。C++11 ヘッダオンリー、
// 動的確保・仮想関数なし。使わなければ 0 バイト
// (ジャイロ自己診断のダウンロード経路を使う場合のみ同梱 config
// blob 8192 バイトが乗る。begin() 使用時は元々乗っている)。
//
// 前提: imu.begin() 成功後 (begun) に呼ぶこと。成否・sticky・
// NotBegun の意味論は Imu::with_backend に従う。
// 例外: 引数不正 (軸番号、10bit 範囲外、ゲイン比範囲外、
// NVM トークン不一致) は輸送に一切触れず false を返し、
// sticky にもしない (last_error は変わらない。呼び出し側の
// 取り違えで再初期化を強制しないため)。
//
// 輸送に要求する追加メソッド: writeRegs / writeRegsProgmem /
// delayMs (BMI270 バックエンド自体と同じ要求)。
// delayMs(ms) は指定 ms 以上待つ契約。
//
// レジスタ事実の出典: BMI270 データシート Rev1.6 と公式
// BMI270_SensorAPI の裏取り。公式 API の加速度 FOC の sign
// 不具合は真似ていない (重力軸の符号は negative 引数で明示)。
//
// ============================================================
// 警告 (NVM保存 bmi270_nvm_save)
// ============================================================
// - NVM 書き込みは生涯 14 回まで。超えると保存できなくなる
//   (デバイス寿命を消費する不可逆操作)。
// - 保存対象は現在の NV_CONF / OFFSET_0-6 / AUX_IF_TRIM /
//   DRV / 感度補正など NVM 全体。現在の NV_CONF がそのまま
//   焼き付くため、spi_en (NV_CONF bit0) の状態次第では
//   インターフェースが意図せず固定される危険がある。
//   保存前に NV_CONF・オフセット等の現在値を必ず確認すること。
// - 誤呼び出し防止のため Bmi270NvmSaveConfirm(14) の明示
//   トークンが必須 (14 以外は輸送に触れず拒否)。
// - 保存後はソフトリセットを自動では行わない。成功時は
//   imu.clear() まで行うので、呼び出し側が imu.begin() で
//   再初期化すること (必須)。
// ============================================================
//
// 自己診断 (accel/gyro self test) は終了後にセンサー設定が
// 壊れた状態になる。自動では復旧しないが、成功時は
// imu.clear() まで行うので、呼び出し側が imu.begin() すること
// (必須。失敗時は sticky fail のため clear() → begin())。特にジャイロ
// 自己診断後はジャイロ無効・FIFO 無効・APS 無効状態になる。
//
// FOC (accel/gyro) は静止前提。測定中 (加速度 約2.6秒、
// ジャイロ 約6.4秒) に動かすと誤ったオフセットが焼き付く
// (NVM 保存しなければ電源断で消える)。
//
// IOC (ジャイロ自己オフセット補償) 有効中は、ホストが
// OFFSET_3-6 を書いてはいけない (デバイスが内部で更新する。
// bmi270_gyro_offset_set も IOC 中は呼ぶな)。
#ifndef IMUSTREAM_BMI270_CALIB_H
#define IMUSTREAM_BMI270_CALIB_H

#include <stdint.h>

#include "IMUstream.h"
#include "IMUstreamBmi270.h"

namespace imustream {

// 加速度オフセット (OFFSET_0/1/2、3.9mg/LSB、±0.5g)。
// 値はデータに加算される (誤差を打ち消すには符号反転した値を
// 入れる。FOC は符号反転済みの値を返す/書く)。
struct Bmi270AccelOffset {
    int8_t x;
    int8_t y;
    int8_t z;
};

// ジャイロオフセット (OFFSET_3-6、10bit、61mdps/LSB、±31dps、
// 範囲 -512..511)。値はデータに加算される (同上)。
struct Bmi270GyroOffset {
    int16_t x;
    int16_t y;
    int16_t z;
};

// 加速度自己診断結果。diff_*_mg は sign=1 読み値 - sign=0
// 読み値 (±16g、2048LSB/g 換算)。合格条件は
// x > +16000mg、y < -15000mg、z > +10000mg。
struct Bmi270SelfTestResult {
    bool passed;
    int32_t diff_x_mg;
    int32_t diff_y_mg;
    int32_t diff_z_mg;
};

// ジャイロ自己診断結果。g_trig_status は GYR_GAIN_STATUS
// (FEATURES Page0 0x38 bit5:3): 0=正常、1=前提エラー、
// 2=ダウンロードエラー、3=中断。
struct Bmi270GyroSelfTestResult {
    bool passed;
    bool axis_x_ok;
    bool axis_y_ok;
    bool axis_z_ok;
    uint8_t g_trig_status;
};

// NVM 保存の明示確認トークン。生涯14回制限にちなみ 14 のみ受理。
struct Bmi270NvmSaveConfirm {
    explicit Bmi270NvmSaveConfirm(int token) : token_(token) {}
    int token_;
};

namespace detail {

// --- レジスタ定数 (このヘッダ内でのみ使う) ---
enum Bmi270CalibReg {
    bmi270_calib_reg_status         = 0x03,  // bit7/6 drdy, bit4 cmd_rdy
    bmi270_calib_reg_data_acc       = 0x0C,
    bmi270_calib_reg_data_gyr       = 0x12,
    bmi270_calib_reg_feat_page      = 0x2F,
    bmi270_calib_reg_feat_data      = 0x30,  // FEATURES 16B 窓
    bmi270_calib_reg_acc_conf       = 0x40,
    bmi270_calib_reg_acc_range      = 0x41,
    bmi270_calib_reg_gyr_conf       = 0x42,
    bmi270_calib_reg_gyr_range      = 0x43,
    bmi270_calib_reg_fifo_config_1  = 0x49,  // bit7/6/5 gyr/acc/aux en
    bmi270_calib_reg_init_addr_0    = 0x5B,  // INIT_ADDR_0/1
    bmi270_calib_reg_init_data      = 0x5E,
    bmi270_calib_reg_gyr_crt_conf   = 0x69,  // bit2 crt_running, bit3 rdy_for_dl
    bmi270_calib_reg_nvm_conf       = 0x6A,
    bmi270_calib_reg_acc_self_test  = 0x6D,  // bit0 en, bit2 sign, bit3 amp
    bmi270_calib_reg_gyr_self_axes  = 0x6E,  // bit0 done, bit1/2/3 x/y/z ok
    bmi270_calib_reg_nv_conf        = 0x70,  // bit3 acc_off_en, bit0 spi_en
    bmi270_calib_reg_offset_0       = 0x71,  // OFFSET_0..6 = 0x71..0x77
    bmi270_calib_reg_pwr_conf       = 0x7C,  // bit0 adv_power_save (APS)
    bmi270_calib_reg_pwr_ctrl       = 0x7D,  // bit1 gyr_en, bit2 acc_en
    bmi270_calib_reg_cmd            = 0x7E
};

// FEATURES ページ内オフセット (0x30 からの相対)。
// Page1: G_TRIG_1 0x32 (bit7:0 max_burst_len, bit8 select
//   0=BIST, bit9 block)、GEN_SET_1 0x34 (bit9 gyr_self_off,
//   bit10 nvm_prog_prep)、GYR_GAIN_UPD 0x36/0x38/0x3A
//   (bit10:0 Q1.10、0x3A bit11 enable)。
// Page0: GYR_GAIN_STATUS 0x38 (bit5:3 g_trig_status)。
enum Bmi270CalibFeatOffset {
    bmi270_calib_feat_g_trig_1       = 0x32 - 0x30,
    bmi270_calib_feat_gen_set_1      = 0x34 - 0x30,
    bmi270_calib_feat_gyr_gain_upd_x = 0x36 - 0x30,
    bmi270_calib_feat_gyr_gain_upd_y = 0x38 - 0x30,
    bmi270_calib_feat_gyr_gain_upd_z = 0x3A - 0x30,
    bmi270_calib_feat_gyr_gain_status = 0x38 - 0x30  // Page0
};

// ダウンロード用チャンク上限: バックエンドの ChunkSize
// (輸送が1トランザクションで送れる保証バイト数) を型から取る。
// Bmi270 以外の型では既定 32 バイト (本来 BMI270 専用 API)。
template <typename Backend>
struct Bmi270CalibChunkBytes {
    static const uint16_t value = 32;
};
template <int AccelRangeG, int GyroRangeDps, int AccelOdrHz,
          int GyroOdrHz, int ChunkSize, bool AccelFilterPerf,
          int AccelBwp, bool GyroFilterPerf, bool GyroNoisePerf,
          int GyroBwp, typename ConfigTag>
struct Bmi270CalibChunkBytes<
    Bmi270<AccelRangeG, GyroRangeDps, AccelOdrHz, GyroOdrHz,
           ChunkSize, AccelFilterPerf, AccelBwp, GyroFilterPerf,
           GyroNoisePerf, GyroBwp, ConfigTag> > {
    static const uint16_t value = static_cast<uint16_t>(ChunkSize);
};

template <typename Transport>
Error bmi270_calib_read1(Transport &t, uint8_t reg, uint8_t &value) {
    return t.readRegs(reg, &value, 1) ? Error::None
                                      : Error::Transport;
}

template <typename Transport>
Error bmi270_calib_write1(Transport &t, uint8_t reg, uint8_t value) {
    return t.writeReg(reg, value) ? Error::None : Error::Transport;
}

// 1バイト RMW (mask ビットを bits の値にする。他ビット保持)。
template <typename Transport>
Error bmi270_calib_rmw1(Transport &t, uint8_t reg, uint8_t mask,
                        uint8_t bits) {
    uint8_t value = 0;
    Error error = bmi270_calib_read1(t, reg, value);
    if (error != Error::None) return error;
    value = static_cast<uint8_t>((value & ~mask) | (bits & mask));
    return bmi270_calib_write1(t, reg, value);
}

// APS (adv_power_save) が有効なら無効化する (FEATURES アクセスと
// 性能モード測定の前提)。復元用に元の PWR_CONF を返す。
template <typename Transport>
Error bmi270_calib_aps_off(Transport &t, uint8_t &saved_pwr_conf,
                           bool &was_on) {
    Error error =
        bmi270_calib_read1(t, bmi270_calib_reg_pwr_conf,
                           saved_pwr_conf);
    if (error != Error::None) return error;
    was_on = (saved_pwr_conf & 0x01) != 0;
    if (was_on) {
        error = bmi270_calib_write1(
            t, bmi270_calib_reg_pwr_conf,
            static_cast<uint8_t>(saved_pwr_conf & ~0x01));
        if (error != Error::None) return error;
        t.delayMs(2);
    }
    return Error::None;
}

template <typename Transport>
Error bmi270_calib_aps_restore(Transport &t, uint8_t saved_pwr_conf,
                               bool was_on) {
    if (!was_on) return Error::None;
    const Error error = bmi270_calib_write1(
        t, bmi270_calib_reg_pwr_conf, saved_pwr_conf);
    if (error == Error::None) t.delayMs(1);
    return error;
}

// FEATURES ページ 16B 読み/書き (APS 無効が前提)。
template <typename Transport>
Error bmi270_calib_page_read(Transport &t, uint8_t page,
                             uint8_t buf[16]) {
    Error error =
        bmi270_calib_write1(t, bmi270_calib_reg_feat_page, page);
    if (error != Error::None) return error;
    return t.readRegs(bmi270_calib_reg_feat_data, buf, 16)
               ? Error::None
               : Error::Transport;
}

template <typename Transport>
Error bmi270_calib_page_write(Transport &t, uint8_t page,
                              const uint8_t buf[16]) {
    Error error =
        bmi270_calib_write1(t, bmi270_calib_reg_feat_page, page);
    if (error != Error::None) return error;
    return t.writeRegs(bmi270_calib_reg_feat_data, buf, 16)
               ? Error::None
               : Error::Transport;
}

// ページ RMW: APS 無効化 → 16B 読み → modify(buf) → 16B 書き戻し
// → APS 復元。失敗時も APS 復元を試みる。
template <typename Transport, typename Modify>
Error bmi270_calib_page_rmw(Transport &t, uint8_t page, Modify modify) {
    uint8_t saved_pwr_conf = 0;
    bool aps_was_on = false;
    Error error = bmi270_calib_aps_off(t, saved_pwr_conf, aps_was_on);
    if (error == Error::None) {
        uint8_t buf[16];
        error = bmi270_calib_page_read(t, page, buf);
        if (error == Error::None) {
            modify(buf);
            error = bmi270_calib_page_write(t, page, buf);
        }
    }
    const Error restore_error =
        bmi270_calib_aps_restore(t, saved_pwr_conf, aps_was_on);
    return error != Error::None ? error : restore_error;
}

// STATUS の drdy ビット待ち (1ms ポーリング、上限 timeout_ms)。
template <typename Transport>
Error bmi270_calib_wait_drdy(Transport &t, uint8_t mask,
                             uint16_t timeout_ms) {
    for (uint16_t waited = 0;; ++waited) {
        uint8_t status = 0;
        const Error error =
            bmi270_calib_read1(t, bmi270_calib_reg_status, status);
        if (error != Error::None) return error;
        if ((status & mask) != 0) return Error::None;
        if (waited >= timeout_ms) return Error::DeviceError;
        t.delayMs(1);
    }
}

// 符号付き丸め除算 (den > 0)。
inline int32_t bmi270_calib_round_div(int32_t num, int32_t den) {
    if (num >= 0) return (num + den / 2) / den;
    return -((-num + den / 2) / den);
}

inline int32_t bmi270_calib_clamp(int32_t value, int32_t lo,
                                  int32_t hi) {
    if (value < lo) return lo;
    if (value > hi) return hi;
    return value;
}

// 10bit 符号付き値の符号拡張。
inline int16_t bmi270_calib_sign_extend_10(uint16_t bits) {
    bits = static_cast<uint16_t>(bits & 0x03FF);
    return static_cast<int16_t>(
        (bits & 0x0200) ? static_cast<int32_t>(bits) - 0x0400
                        : static_cast<int32_t>(bits));
}

// --- オフセット get/set ---

template <typename Transport>
Error bmi270_calib_accel_offset_get(Transport &t,
                                    Bmi270AccelOffset &out,
                                    bool &enable_out) {
    uint8_t buf[3];
    if (!t.readRegs(bmi270_calib_reg_offset_0, buf, 3))
        return Error::Transport;
    uint8_t nv_conf = 0;
    const Error error =
        bmi270_calib_read1(t, bmi270_calib_reg_nv_conf, nv_conf);
    if (error != Error::None) return error;
    Bmi270AccelOffset offset;
    offset.x = static_cast<int8_t>(buf[0]);
    offset.y = static_cast<int8_t>(buf[1]);
    offset.z = static_cast<int8_t>(buf[2]);
    out = offset;
    enable_out = (nv_conf & 0x08) != 0;
    return Error::None;
}

template <typename Transport>
Error bmi270_calib_accel_offset_set(Transport &t,
                                    const Bmi270AccelOffset &offset,
                                    bool enable) {
    uint8_t saved_pwr_conf = 0;
    bool aps_was_on = false;
    Error error =
        bmi270_calib_aps_off(t, saved_pwr_conf, aps_was_on);
    if (error != Error::None) return error;
    const uint8_t buf[3] = {static_cast<uint8_t>(offset.x),
                            static_cast<uint8_t>(offset.y),
                            static_cast<uint8_t>(offset.z)};
    if (!t.writeRegs(bmi270_calib_reg_offset_0, buf, 3))
        error = Error::Transport;
    // NV_CONF は acc_off_en (bit3) のみ変更。他ビット
    // (spi_en 等) は保持する。
    if (error == Error::None)
        error = bmi270_calib_rmw1(t, bmi270_calib_reg_nv_conf, 0x08,
                                  enable ? 0x08 : 0x00);
    const Error restore_error =
        bmi270_calib_aps_restore(t, saved_pwr_conf, aps_was_on);
    return error != Error::None ? error : restore_error;
}

template <typename Transport>
Error bmi270_calib_gyro_offset_get(Transport &t,
                                   Bmi270GyroOffset &out,
                                   bool &enable_out) {
    uint8_t buf[4];  // OFFSET_3..6
    if (!t.readRegs(
            static_cast<uint8_t>(bmi270_calib_reg_offset_0 + 3),
            buf, 4))
        return Error::Transport;
    Bmi270GyroOffset offset;
    offset.x = bmi270_calib_sign_extend_10(
        static_cast<uint16_t>(buf[0] | ((buf[3] & 0x03) << 8)));
    offset.y = bmi270_calib_sign_extend_10(
        static_cast<uint16_t>(buf[1] | (((buf[3] >> 2) & 0x03) << 8)));
    offset.z = bmi270_calib_sign_extend_10(
        static_cast<uint16_t>(buf[2] | (((buf[3] >> 4) & 0x03) << 8)));
    out = offset;
    enable_out = (buf[3] & 0x40) != 0;
    return Error::None;
}

template <typename Transport>
Error bmi270_calib_gyro_offset_set(Transport &t,
                                   const Bmi270GyroOffset &offset,
                                   bool enable) {
    uint8_t saved_pwr_conf = 0;
    bool aps_was_on = false;
    Error error =
        bmi270_calib_aps_off(t, saved_pwr_conf, aps_was_on);
    if (error != Error::None) return error;
    // OFFSET_6 の gyr_gain_en (bit7) を保持するため先に読む。
    uint8_t offset_6 = 0;
    error = bmi270_calib_read1(
        t, static_cast<uint8_t>(bmi270_calib_reg_offset_0 + 6),
        offset_6);
    if (error == Error::None) {
        const uint16_t x = static_cast<uint16_t>(offset.x) & 0x03FF;
        const uint16_t y = static_cast<uint16_t>(offset.y) & 0x03FF;
        const uint16_t z = static_cast<uint16_t>(offset.z) & 0x03FF;
        const uint8_t buf[4] = {
            static_cast<uint8_t>(x & 0xFF),
            static_cast<uint8_t>(y & 0xFF),
            static_cast<uint8_t>(z & 0xFF),
            static_cast<uint8_t>((offset_6 & 0x80) |
                                 (enable ? 0x40 : 0x00) |
                                 ((z >> 8) << 4) | ((y >> 8) << 2) |
                                 (x >> 8))};
        if (!t.writeRegs(
                static_cast<uint8_t>(bmi270_calib_reg_offset_0 + 3),
                buf, 4))
            error = Error::Transport;
    }
    const Error restore_error =
        bmi270_calib_aps_restore(t, saved_pwr_conf, aps_was_on);
    return error != Error::None ? error : restore_error;
}

// --- IOC ---

template <typename Transport>
Error bmi270_calib_gyro_ioc_set(Transport &t, bool enable) {
    // 有効化: gyr_off_en を先に立ててから gyr_self_off。
    // 無効化: gyr_self_off を先に落としてから gyr_off_en。
    // 無効化時は手動オフセット補償も止まる (連動仕様)。
    // 必要なら bmi270_gyro_offset_set で再有効化すること。
    // APS 有効時の書き込み間隔制約のため全体を APS 無効で囲む
    // (内側の page RMW は APS 無効状態を見て復元しない)。
    uint8_t saved_pwr_conf = 0;
    bool aps_was_on = false;
    Error error =
        bmi270_calib_aps_off(t, saved_pwr_conf, aps_was_on);
    if (error != Error::None) return error;
    if (enable) {
        error = bmi270_calib_rmw1(
            t, static_cast<uint8_t>(bmi270_calib_reg_offset_0 + 6),
            0x40, 0x40);
    }
    if (error == Error::None) {
        error = bmi270_calib_page_rmw(
            t, 1, [enable](uint8_t *buf) {
                uint8_t &gen_set_1_hi =
                    buf[bmi270_calib_feat_gen_set_1 + 1];
                gen_set_1_hi = static_cast<uint8_t>(
                    enable ? (gen_set_1_hi | 0x02)
                           : (gen_set_1_hi & ~0x02));  // bit9
            });
    }
    if (error == Error::None && !enable) {
        error = bmi270_calib_rmw1(
            t, static_cast<uint8_t>(bmi270_calib_reg_offset_0 + 6),
            0x40, 0x00);
    }
    const Error restore_error =
        bmi270_calib_aps_restore(t, saved_pwr_conf, aps_was_on);
    return error != Error::None ? error : restore_error;
}

// --- 加速度 FOC ---
// 静止前提。gravity_axis (0=x,1=y,2=z) が重力方向を向き、
// negative=false なら +1g、true なら -1g が掛かっていること。
// 手順: acc_off_en=0、ACC_CONF=0xB7 (perf=1,bwp=3,50Hz)、
// レンジ維持、128サンプル平均、姿勢検証 (選択軸 ±1g±2%)、
// delta=平均-重力、レンジ別除数 64/32/16/8 で丸め換算、
// 符号反転して OFFSET_0-2 書込、acc_off_en=1、設定復元。
// 失敗時も可能な限り設定を復元する (acc_off_en は元の状態へ)。
template <typename Transport>
Error bmi270_calib_accel_foc(Transport &t, uint8_t gravity_axis,
                             bool negative,
                             Bmi270AccelOffset &out) {
    uint8_t saved_acc_conf = 0, saved_acc_range = 0;
    uint8_t saved_nv_conf = 0, saved_pwr_ctrl = 0;
    uint8_t saved_pwr_conf = 0;
    bool aps_was_on = false;
    Error error = bmi270_calib_read1(t, bmi270_calib_reg_acc_conf,
                                     saved_acc_conf);
    if (error == Error::None)
        error = bmi270_calib_read1(t, bmi270_calib_reg_acc_range,
                                   saved_acc_range);
    if (error == Error::None)
        error = bmi270_calib_read1(t, bmi270_calib_reg_nv_conf,
                                   saved_nv_conf);
    if (error == Error::None)
        error = bmi270_calib_read1(t, bmi270_calib_reg_pwr_ctrl,
                                   saved_pwr_ctrl);
    if (error != Error::None) return error;  // まだ何も変えていない

    const uint8_t range = static_cast<uint8_t>(saved_acc_range & 0x03);
    const int32_t lsb_per_g = 16384 >> range;
    const int32_t divisor = 64 >> range;  // オフセット1LSB分のデータLSB

    bool modified = false;
    Bmi270AccelOffset result = Bmi270AccelOffset();

    error = bmi270_calib_aps_off(t, saved_pwr_conf, aps_was_on);
    if (error == Error::None) {
        modified = true;
        error = bmi270_calib_write1(
            t, bmi270_calib_reg_nv_conf,
            static_cast<uint8_t>(saved_nv_conf & ~0x08));
    }
    if (error == Error::None)
        error = bmi270_calib_write1(t, bmi270_calib_reg_acc_conf,
                                    0xB7);
    if (error == Error::None &&
        (saved_pwr_ctrl & 0x04) == 0)  // acc_en が無ければ立てる
        error = bmi270_calib_write1(
            t, bmi270_calib_reg_pwr_ctrl,
            static_cast<uint8_t>(saved_pwr_ctrl | 0x04));

    int32_t sum[3] = {0, 0, 0};
    if (error == Error::None) {
        // 設定変更直後の古いサンプルを1件捨てる
        uint8_t buf[6];
        error = bmi270_calib_wait_drdy(t, 0x80, 100);
        if (error == Error::None &&
            !t.readRegs(bmi270_calib_reg_data_acc, buf, 6))
            error = Error::Transport;
        for (int i = 0; error == Error::None && i < 128; ++i) {
            error = bmi270_calib_wait_drdy(t, 0x80, 100);
            if (error != Error::None) break;
            if (!t.readRegs(bmi270_calib_reg_data_acc, buf, 6)) {
                error = Error::Transport;
                break;
            }
            sum[0] += parse_le_i16(buf[0], buf[1]);
            sum[1] += parse_le_i16(buf[2], buf[3]);
            sum[2] += parse_le_i16(buf[4], buf[5]);
        }
    }

    if (error == Error::None) {
        int32_t avg[3];
        for (int axis = 0; axis < 3; ++axis)
            avg[axis] = bmi270_calib_round_div(sum[axis], 128);
        const int32_t expected = negative ? -lsb_per_g : lsb_per_g;
        int32_t posture_diff = avg[gravity_axis] - expected;
        if (posture_diff < 0) posture_diff = -posture_diff;
        if (posture_diff > lsb_per_g / 50) {  // ±2% 外
            error = Error::DeviceError;
        } else {
            int32_t offset[3];
            for (int axis = 0; axis < 3; ++axis) {
                const int32_t gravity =
                    (axis == gravity_axis) ? expected : 0;
                const int32_t delta = avg[axis] - gravity;
                offset[axis] = bmi270_calib_clamp(
                    -bmi270_calib_round_div(delta, divisor),
                    -128, 127);
            }
            result.x = static_cast<int8_t>(offset[0]);
            result.y = static_cast<int8_t>(offset[1]);
            result.z = static_cast<int8_t>(offset[2]);
            const uint8_t buf[3] = {
                static_cast<uint8_t>(result.x),
                static_cast<uint8_t>(result.y),
                static_cast<uint8_t>(result.z)};
            if (!t.writeRegs(bmi270_calib_reg_offset_0, buf, 3))
                error = Error::Transport;
        }
    }

    // 設定復元 (成功時は acc_off_en=1 で終える)。
    if (modified) {
        Error restore_error = bmi270_calib_write1(
            t, bmi270_calib_reg_acc_conf, saved_acc_conf);
        const Error e2 = bmi270_calib_write1(
            t, bmi270_calib_reg_pwr_ctrl, saved_pwr_ctrl);
        if (restore_error == Error::None) restore_error = e2;
        const uint8_t nv_conf = static_cast<uint8_t>(
            error == Error::None ? (saved_nv_conf | 0x08)
                                 : saved_nv_conf);
        const Error e3 = bmi270_calib_write1(
            t, bmi270_calib_reg_nv_conf, nv_conf);
        if (restore_error == Error::None) restore_error = e3;
        const Error e4 =
            bmi270_calib_aps_restore(t, saved_pwr_conf, aps_was_on);
        if (restore_error == Error::None) restore_error = e4;
        if (error == Error::None) error = restore_error;
    }
    if (error == Error::None) out = result;
    return error;
}

// --- ジャイロ FOC ---
// 静止前提。手順: gyr_off_en=0、GYR_CONF=0xB6、GYR_RANGE=0
// (±2000dps)、128サンプル平均 (50ms間隔・drdy確認)、
// 平均LSBがそのままオフセット値 (61mdps/LSB ≒ 2000dpsレンジの
// 1LSB)、符号反転して -512..511 へ飽和、OFFSET_3-6 書込、
// gyr_off_en=1、設定復元。失敗時も可能な限り復元する。
// 注: GYR_CONF=0xB6 の bwp=3 はデータシートでは reserved だが
// 公式 SensorAPI が FOC で使用する値。不一致を承知で公式に倣う。
// 読み値は CAS 補正前の生レジスタ値 (補償はハードウェア側)。
template <typename Transport>
Error bmi270_calib_gyro_foc(Transport &t, Bmi270GyroOffset &out) {
    uint8_t saved_gyr_conf = 0, saved_gyr_range = 0;
    uint8_t saved_offset_6 = 0, saved_pwr_ctrl = 0;
    uint8_t saved_pwr_conf = 0;
    bool aps_was_on = false;
    Error error = bmi270_calib_read1(t, bmi270_calib_reg_gyr_conf,
                                     saved_gyr_conf);
    if (error == Error::None)
        error = bmi270_calib_read1(t, bmi270_calib_reg_gyr_range,
                                   saved_gyr_range);
    if (error == Error::None)
        error = bmi270_calib_read1(
            t, static_cast<uint8_t>(bmi270_calib_reg_offset_0 + 6),
            saved_offset_6);
    if (error == Error::None)
        error = bmi270_calib_read1(t, bmi270_calib_reg_pwr_ctrl,
                                   saved_pwr_ctrl);
    if (error != Error::None) return error;

    bool modified = false;
    bool offsets_written = false;
    Bmi270GyroOffset result = Bmi270GyroOffset();
    uint8_t new_offset_6 = saved_offset_6;

    error = bmi270_calib_aps_off(t, saved_pwr_conf, aps_was_on);
    if (error == Error::None) {
        modified = true;
        error = bmi270_calib_write1(
            t, static_cast<uint8_t>(bmi270_calib_reg_offset_0 + 6),
            static_cast<uint8_t>(saved_offset_6 & ~0x40));
    }
    if (error == Error::None)
        error = bmi270_calib_write1(t, bmi270_calib_reg_gyr_conf,
                                    0xB6);
    if (error == Error::None)
        error = bmi270_calib_write1(t, bmi270_calib_reg_gyr_range,
                                    0x00);
    if (error == Error::None && (saved_pwr_ctrl & 0x02) == 0) {
        error = bmi270_calib_write1(
            t, bmi270_calib_reg_pwr_ctrl,
            static_cast<uint8_t>(saved_pwr_ctrl | 0x02));
        if (error == Error::None) t.delayMs(45);  // ジャイロ起動待ち
    }

    int32_t sum[3] = {0, 0, 0};
    for (int i = 0; error == Error::None && i < 128; ++i) {
        t.delayMs(50);
        error = bmi270_calib_wait_drdy(t, 0x40, 50);
        if (error != Error::None) break;
        uint8_t buf[6];
        if (!t.readRegs(bmi270_calib_reg_data_gyr, buf, 6)) {
            error = Error::Transport;
            break;
        }
        sum[0] += parse_le_i16(buf[0], buf[1]);
        sum[1] += parse_le_i16(buf[2], buf[3]);
        sum[2] += parse_le_i16(buf[4], buf[5]);
    }

    if (error == Error::None) {
        int32_t offset[3];
        for (int axis = 0; axis < 3; ++axis) {
            const int32_t avg =
                bmi270_calib_round_div(sum[axis], 128);
            offset[axis] =
                bmi270_calib_clamp(-avg, -512, 511);
        }
        result.x = static_cast<int16_t>(offset[0]);
        result.y = static_cast<int16_t>(offset[1]);
        result.z = static_cast<int16_t>(offset[2]);
        const uint16_t x = static_cast<uint16_t>(result.x) & 0x03FF;
        const uint16_t y = static_cast<uint16_t>(result.y) & 0x03FF;
        const uint16_t z = static_cast<uint16_t>(result.z) & 0x03FF;
        new_offset_6 = static_cast<uint8_t>(
            (saved_offset_6 & 0x80) | 0x40 | ((z >> 8) << 4) |
            ((y >> 8) << 2) | (x >> 8));
        const uint8_t buf[4] = {static_cast<uint8_t>(x & 0xFF),
                                static_cast<uint8_t>(y & 0xFF),
                                static_cast<uint8_t>(z & 0xFF),
                                new_offset_6};
        if (!t.writeRegs(
                static_cast<uint8_t>(bmi270_calib_reg_offset_0 + 3),
                buf, 4)) {
            error = Error::Transport;
        } else {
            offsets_written = true;
        }
    }

    if (modified) {
        Error restore_error = bmi270_calib_write1(
            t, bmi270_calib_reg_gyr_conf, saved_gyr_conf);
        const Error e2 = bmi270_calib_write1(
            t, bmi270_calib_reg_gyr_range, saved_gyr_range);
        if (restore_error == Error::None) restore_error = e2;
        if (error != Error::None) {
            // gyr_off_en を元の状態へ。オフセット書込済みなら
            // 上位ビットは新しい値と整合させる。
            const uint8_t offset_6 = static_cast<uint8_t>(
                offsets_written
                    ? ((new_offset_6 & ~0x40) |
                       (saved_offset_6 & 0x40))
                    : saved_offset_6);
            const Error e3 = bmi270_calib_write1(
                t,
                static_cast<uint8_t>(bmi270_calib_reg_offset_0 + 6),
                offset_6);
            if (restore_error == Error::None) restore_error = e3;
        }
        const Error e4 = bmi270_calib_write1(
            t, bmi270_calib_reg_pwr_ctrl, saved_pwr_ctrl);
        if (restore_error == Error::None) restore_error = e4;
        const Error e5 =
            bmi270_calib_aps_restore(t, saved_pwr_conf, aps_was_on);
        if (restore_error == Error::None) restore_error = e5;
        if (error == Error::None) error = restore_error;
    }
    if (error == Error::None) out = result;
    return error;
}

// --- 加速度自己診断 ---
// DS 手順。終了後は設定が壊れる (レンジ±16g、ACC_CONF=0xAC、
// APS 無効等)。自動復旧しない。公開 API が成功時に clear() するので
// 呼び出し側が begin() すること。輸送失敗時は result を変更しない。
template <typename Transport, typename State>
Error bmi270_calib_accel_self_test(Transport &t, State &state,
                                   Bmi270SelfTestResult &out) {
    uint8_t saved_pwr_conf = 0;
    bool aps_was_on = false;
    Error error = bmi270_calib_aps_off(t, saved_pwr_conf, aps_was_on);
    if (error != Error::None) return error;
    state.settings_applied = false;

    error = bmi270_calib_rmw1(t, bmi270_calib_reg_pwr_ctrl, 0x04,
                              0x04);  // acc_en=1
    if (error == Error::None)
        error = bmi270_calib_write1(t, bmi270_calib_reg_acc_range,
                                    0x03);  // ±16g
    if (error == Error::None)
        error = bmi270_calib_write1(
            t, bmi270_calib_reg_acc_self_test, 0x08);  // amp=1
    if (error == Error::None)
        error = bmi270_calib_write1(t, bmi270_calib_reg_acc_conf,
                                    0xAC);  // 1600Hz,bwp2,perf1
    int16_t positive[3] = {0, 0, 0};
    int16_t negative[3] = {0, 0, 0};
    if (error == Error::None) {
        t.delayMs(3);
        error = bmi270_calib_write1(
            t, bmi270_calib_reg_acc_self_test,
            0x0D);  // amp=1, sign=1, en=1
    }
    if (error == Error::None) {
        t.delayMs(51);
        uint8_t buf[6];
        if (!t.readRegs(bmi270_calib_reg_data_acc, buf, 6)) {
            error = Error::Transport;
        } else {
            positive[0] = parse_le_i16(buf[0], buf[1]);
            positive[1] = parse_le_i16(buf[2], buf[3]);
            positive[2] = parse_le_i16(buf[4], buf[5]);
        }
    }
    if (error == Error::None)
        error = bmi270_calib_write1(
            t, bmi270_calib_reg_acc_self_test,
            0x09);  // amp=1, sign=0, en=1
    if (error == Error::None) {
        t.delayMs(51);
        uint8_t buf[6];
        if (!t.readRegs(bmi270_calib_reg_data_acc, buf, 6)) {
            error = Error::Transport;
        } else {
            negative[0] = parse_le_i16(buf[0], buf[1]);
            negative[1] = parse_le_i16(buf[2], buf[3]);
            negative[2] = parse_le_i16(buf[4], buf[5]);
        }
    }
    // en=0 (amp も戻す)。失敗時も可能な限り止める。
    const Error stop_error = bmi270_calib_write1(
        t, bmi270_calib_reg_acc_self_test, 0x00);
    if (error == Error::None) error = stop_error;
    if (error != Error::None) return error;

    Bmi270SelfTestResult result;
    result.diff_x_mg = bmi270_calib_round_div(
        (static_cast<int32_t>(positive[0]) - negative[0]) * 1000,
        2048);
    result.diff_y_mg = bmi270_calib_round_div(
        (static_cast<int32_t>(positive[1]) - negative[1]) * 1000,
        2048);
    result.diff_z_mg = bmi270_calib_round_div(
        (static_cast<int32_t>(positive[2]) - negative[2]) * 1000,
        2048);
    result.passed = result.diff_x_mg > 16000 &&
                    result.diff_y_mg < -15000 &&
                    result.diff_z_mg > 10000;
    out = result;
    return Error::None;
}

// --- ジャイロ自己診断 ---
// DS 手順。終了後はジャイロ無効・FIFO 無効・APS 無効状態。
// 自動復旧しない。公開 API が成功時に clear() するので
// 呼び出し側が begin() すること (必須)。
// max_burst_len 非0 のデバイスでは 2kB ストリーム
// (同梱 config blob オフセット 0x1800 から 2048B) の
// 再ダウンロードが必要。opt-out
// (IMUSTREAM_BMI270_NO_BUNDLED_CONFIG) 時は blob が無いため、
// その経路に入ったら DeviceError を返す (前提設定は変更済みの
// 状態で返る。clear()→begin() で復旧すること)。
// done=0 または g_trig_status!=0 のときは result を埋めた上で
// DeviceError (sticky)。軸不合格のみなら成功として返し
// passed=false。輸送失敗時は result を変更しない。
template <typename Transport, typename Backend>
Error bmi270_calib_gyro_self_test(Transport &t,
                                  typename Backend::State &state,
                                  Bmi270GyroSelfTestResult &out) {
    uint8_t saved_pwr_conf = 0;
    bool aps_was_on = false;
    Error error = bmi270_calib_aps_off(t, saved_pwr_conf, aps_was_on);
    if (error != Error::None) return error;
    state.settings_applied = false;

    // 前提: ジャイロ無効、FIFO 無効、加速度有効
    error = bmi270_calib_rmw1(t, bmi270_calib_reg_pwr_ctrl, 0x02,
                              0x00);  // gyr_en=0
    if (error == Error::None)
        error = bmi270_calib_rmw1(t, bmi270_calib_reg_fifo_config_1,
                                  0xE0, 0x00);  // fifo en 全クリア
    if (error == Error::None)
        error = bmi270_calib_rmw1(t, bmi270_calib_reg_pwr_ctrl, 0x04,
                                  0x04);  // acc_en=1
    if (error != Error::None) return error;

    uint8_t page_buf[16];
    error = bmi270_calib_page_read(t, 1, page_buf);
    if (error != Error::None) return error;
    const uint8_t max_burst_len =
        page_buf[bmi270_calib_feat_g_trig_1];

    if (max_burst_len == 0) {
        // select=0 (BIST) を保証してから g_trigger
        page_buf[bmi270_calib_feat_g_trig_1 + 1] =
            static_cast<uint8_t>(
                page_buf[bmi270_calib_feat_g_trig_1 + 1] & ~0x01);
        error = bmi270_calib_page_write(t, 1, page_buf);
        if (error == Error::None)
            error = bmi270_calib_write1(t, bmi270_calib_reg_cmd,
                                        0x02);  // g_trigger
    } else {
#if defined(IMUSTREAM_BMI270_NO_BUNDLED_CONFIG)
        // 同梱 blob が無いため 2kB ストリームを再ダウンロード
        // できない。beginWithConfig で渡した blob は保持して
        // いない (ポインタのみで PROGMEM 判定も含め再利用
        // しない方針) ため、ここで DeviceError。
        return Error::DeviceError;
#else
        // チャンクは max_burst_len ワード以下、かつ輸送保証
        // (Backend::ChunkSize バイト) 以下に収める。
        uint16_t chunk_words = max_burst_len;
        const uint16_t transport_words = static_cast<uint16_t>(
            Bmi270CalibChunkBytes<Backend>::value / 2);
        if (chunk_words > transport_words)
            chunk_words = transport_words;
        if (chunk_words == 0) chunk_words = 1;
        page_buf[bmi270_calib_feat_g_trig_1] =
            static_cast<uint8_t>(chunk_words);
        page_buf[bmi270_calib_feat_g_trig_1 + 1] =
            static_cast<uint8_t>(
                page_buf[bmi270_calib_feat_g_trig_1 + 1] & ~0x01);
        error = bmi270_calib_page_write(t, 1, page_buf);
        if (error != Error::None) return error;

        uint8_t crt_conf = 0;
        error = bmi270_calib_read1(t, bmi270_calib_reg_gyr_crt_conf,
                                   crt_conf);
        if (error != Error::None) return error;
        uint8_t prev_rdy = static_cast<uint8_t>((crt_conf >> 3) & 1);

        // rdy_for_dl のトグル待ち (2ms × 100)
        // 初回 g_trigger → トグル待ち → チャンク毎
        // INIT_ADDR/INIT_DATA → g_trigger → (最終以外) トグル待ち
        error = bmi270_calib_write1(t, bmi270_calib_reg_cmd, 0x02);
        uint16_t sent = 0;
        while (error == Error::None) {
            bool toggled = false;
            for (int i = 0; i < 100; ++i) {
                t.delayMs(2);
                error = bmi270_calib_read1(
                    t, bmi270_calib_reg_gyr_crt_conf, crt_conf);
                if (error != Error::None) break;
                const uint8_t rdy =
                    static_cast<uint8_t>((crt_conf >> 3) & 1);
                if (rdy != prev_rdy) {
                    prev_rdy = rdy;
                    toggled = true;
                    break;
                }
            }
            if (error == Error::None && !toggled)
                error = Error::DeviceError;
            if (error != Error::None || sent >= 2048) break;

            uint16_t chunk_bytes =
                static_cast<uint16_t>(chunk_words * 2);
            if (chunk_bytes > 2048 - sent)
                chunk_bytes = static_cast<uint16_t>(2048 - sent);
            // INIT_ADDR は config file 内ワードアドレス
            // (blob オフセット 0x1800 起点)
            const uint16_t word_addr = static_cast<uint16_t>(
                (0x1800 + sent) / 2);
            const uint8_t addr_buf[2] = {
                static_cast<uint8_t>(word_addr & 0x0F),
                static_cast<uint8_t>((word_addr >> 4) & 0xFF)};
            if (!t.writeRegs(bmi270_calib_reg_init_addr_0, addr_buf,
                             2)) {
                error = Error::Transport;
                break;
            }
            if (!t.writeRegsProgmem(
                    bmi270_calib_reg_init_data,
                    Bmi270BundledConfig<void>::data + 0x1800 + sent,
                    chunk_bytes)) {
                error = Error::Transport;
                break;
            }
            sent = static_cast<uint16_t>(sent + chunk_bytes);
            error = bmi270_calib_write1(t, bmi270_calib_reg_cmd,
                                        0x02);
            // 最終チャンクの後はトグルを待たず完了ポーリングへ
            if (sent >= 2048) break;
        }
        if (error != Error::None) return error;
#endif
    }
    if (error != Error::None) return error;

    // crt_running=0 まで 10ms × 200 ポーリング
    bool finished = false;
    for (int i = 0; i < 200; ++i) {
        t.delayMs(10);
        uint8_t crt_conf = 0;
        error = bmi270_calib_read1(t, bmi270_calib_reg_gyr_crt_conf,
                                   crt_conf);
        if (error != Error::None) return error;
        if ((crt_conf & 0x04) == 0) {
            finished = true;
            break;
        }
    }
    if (!finished) return Error::DeviceError;

    uint8_t axes = 0;
    error = bmi270_calib_read1(t, bmi270_calib_reg_gyr_self_axes,
                               axes);
    if (error != Error::None) return error;
    error = bmi270_calib_page_read(t, 0, page_buf);
    if (error != Error::None) return error;

    Bmi270GyroSelfTestResult result;
    result.axis_x_ok = (axes & 0x02) != 0;
    result.axis_y_ok = (axes & 0x04) != 0;
    result.axis_z_ok = (axes & 0x08) != 0;
    result.g_trig_status = static_cast<uint8_t>(
        (page_buf[bmi270_calib_feat_gyr_gain_status] >> 3) & 0x07);
    const bool done = (axes & 0x01) != 0;
    result.passed = done && result.axis_x_ok && result.axis_y_ok &&
                    result.axis_z_ok && result.g_trig_status == 0;
    out = result;
    if (!done || result.g_trig_status != 0)
        return Error::DeviceError;
    return Error::None;
}

// --- ジャイロゲイン更新 ---
// ratio は 0.75..1.25 (Q1.10 で GYR_GAIN_UPD へ)。
// 手順: ジャイロ無効化 → ゲイン+enable 書込 → CMD usr_gain
// (0x03) → enable クリア待ち (2ms×100) → 設定復元。
// 失敗時も可能な限り復元する。
template <typename Transport, typename State>
Error bmi270_calib_gyro_gain_update(Transport &t, State &state,
                                    float ratio_x, float ratio_y,
                                    float ratio_z) {
    const float ratios[3] = {ratio_x, ratio_y, ratio_z};
    uint16_t encoded[3];
    for (int axis = 0; axis < 3; ++axis)
        encoded[axis] = static_cast<uint16_t>(
            ratios[axis] * 1024.0f + 0.5f);

    uint8_t saved_pwr_conf = 0;
    bool aps_was_on = false;
    Error error = bmi270_calib_aps_off(t, saved_pwr_conf, aps_was_on);
    if (error != Error::None) return error;
    uint8_t saved_pwr_ctrl = 0;
    bool have_saved_pwr_ctrl = false;
    error = bmi270_calib_read1(t, bmi270_calib_reg_pwr_ctrl,
                               saved_pwr_ctrl);
    have_saved_pwr_ctrl = (error == Error::None);
    if (error == Error::None)
        error = bmi270_calib_write1(
            t, bmi270_calib_reg_pwr_ctrl,
            static_cast<uint8_t>(saved_pwr_ctrl & ~0x02));
    if (error == Error::None) {
        uint8_t page_buf[16];
        error = bmi270_calib_page_read(t, 1, page_buf);
        if (error == Error::None) {
            const int offsets[3] = {bmi270_calib_feat_gyr_gain_upd_x,
                                    bmi270_calib_feat_gyr_gain_upd_y,
                                    bmi270_calib_feat_gyr_gain_upd_z};
            for (int axis = 0; axis < 3; ++axis) {
                page_buf[offsets[axis]] =
                    static_cast<uint8_t>(encoded[axis] & 0xFF);
                uint8_t hi = static_cast<uint8_t>(
                    page_buf[offsets[axis] + 1] & ~0x07);
                hi = static_cast<uint8_t>(
                    hi | ((encoded[axis] >> 8) & 0x07));
                if (axis == 2) hi = static_cast<uint8_t>(hi | 0x08);
                page_buf[offsets[axis] + 1] = hi;
            }
            error = bmi270_calib_page_write(t, 1, page_buf);
        }
    }
    if (error == Error::None)
        error = bmi270_calib_write1(t, bmi270_calib_reg_cmd, 0x03);
    if (error == Error::None) {
        bool cleared = false;
        for (int i = 0; i < 100; ++i) {
            t.delayMs(2);
            uint8_t page_buf[16];
            error = bmi270_calib_page_read(t, 1, page_buf);
            if (error != Error::None) break;
            if ((page_buf[bmi270_calib_feat_gyr_gain_upd_z + 1] &
                 0x08) == 0) {
                cleared = true;
                break;
            }
        }
        if (error == Error::None && !cleared)
            error = Error::DeviceError;
    }
    // 復元 (ジャイロ再有効化時は起動待ち)。保存値を読めていない
    // 場合は PWR_CTRL を書かない (0 で全センサーを止めない)。
    Error restore_error = Error::None;
    if (have_saved_pwr_ctrl) {
        restore_error = bmi270_calib_write1(
            t, bmi270_calib_reg_pwr_ctrl, saved_pwr_ctrl);
        if (restore_error == Error::None &&
            (saved_pwr_ctrl & 0x02) != 0)
            t.delayMs(state.fast_power_up ? 2 : 45);
    }
    const Error e2 =
        bmi270_calib_aps_restore(t, saved_pwr_conf, aps_was_on);
    if (restore_error == Error::None) restore_error = e2;
    return error != Error::None ? error : restore_error;
}

// --- NVM 保存 ---
// 手順: APS 無効 → cmd_rdy 確認 → GEN_SET_1 nvm_prog_prep=1
// (ページ RMW) → 40ms → NVM_CONF=0x02 → CMD=0xA0 →
// cmd_rdy=1 まで 20ms×100。最後にソフトリセットは行わない。
// 公開 API が成功時に clear() するので呼び出し側が
// begin() すること (必須)。生涯14回制限・spi_en 焼き付き危険はヘッダ冒頭の警告参照。
template <typename Transport, typename State>
Error bmi270_calib_nvm_save(Transport &t, State &state) {
    uint8_t saved_pwr_conf = 0;
    bool aps_was_on = false;
    Error error = bmi270_calib_aps_off(t, saved_pwr_conf, aps_was_on);
    if (error != Error::None) return error;
    state.settings_applied = false;
    (void)saved_pwr_conf;
    (void)aps_was_on;  // APS は復元しない (clear→begin 前提)

    // cmd_rdy 確認 (最大 100ms 待つ)
    bool ready = false;
    for (int i = 0; i <= 100; ++i) {
        uint8_t status = 0;
        error = bmi270_calib_read1(t, bmi270_calib_reg_status,
                                   status);
        if (error != Error::None) return error;
        if ((status & 0x10) != 0) {
            ready = true;
            break;
        }
        if (i < 100) t.delayMs(1);
    }
    if (!ready) return Error::DeviceError;

    uint8_t page_buf[16];
    error = bmi270_calib_page_read(t, 1, page_buf);
    if (error != Error::None) return error;
    page_buf[bmi270_calib_feat_gen_set_1 + 1] =
        static_cast<uint8_t>(
            page_buf[bmi270_calib_feat_gen_set_1 + 1] | 0x04);
    error = bmi270_calib_page_write(t, 1, page_buf);
    if (error != Error::None) return error;

    t.delayMs(40);
    error = bmi270_calib_write1(t, bmi270_calib_reg_nvm_conf, 0x02);
    if (error != Error::None) return error;
    error = bmi270_calib_write1(t, bmi270_calib_reg_cmd, 0xA0);
    if (error != Error::None) return error;

    for (int i = 0; i < 100; ++i) {
        t.delayMs(20);
        uint8_t status = 0;
        error = bmi270_calib_read1(t, bmi270_calib_reg_status,
                                   status);
        if (error != Error::None) return error;
        if ((status & 0x10) != 0) return Error::None;
    }
    return Error::DeviceError;
}

} // namespace detail

// --- 公開 API ---
// いずれも imu.begin() 成功後に呼ぶこと。成否・sticky の意味論は
// Imu::with_backend に従う (引数不正のみ例外。ヘッダ冒頭参照)。

template <typename Transport, typename Backend>
bool bmi270_accel_offset_get(Imu<Transport, Backend> &imu,
                             Bmi270AccelOffset &offset,
                             bool &enable) {
    static_assert(Backend::chip_id_value == 0x24 &&
                      Backend::reg_pwr_conf == 0x7C,
                  "IMUstream: bmi270 calib API needs a Bmi270 backend");
    return imu.with_backend(
        [&offset, &enable](Transport &t,
                           typename Backend::State &) {
            return detail::bmi270_calib_accel_offset_get(t, offset,
                                                         enable);
        });
}

template <typename Transport, typename Backend>
bool bmi270_accel_offset_set(Imu<Transport, Backend> &imu,
                             const Bmi270AccelOffset &offset,
                             bool enable) {
    static_assert(Backend::chip_id_value == 0x24 &&
                      Backend::reg_pwr_conf == 0x7C,
                  "IMUstream: bmi270 calib API needs a Bmi270 backend");
    return imu.with_backend(
        [&offset, enable](Transport &t, typename Backend::State &) {
            return detail::bmi270_calib_accel_offset_set(t, offset,
                                                         enable);
        });
}

template <typename Transport, typename Backend>
bool bmi270_gyro_offset_get(Imu<Transport, Backend> &imu,
                            Bmi270GyroOffset &offset, bool &enable) {
    static_assert(Backend::chip_id_value == 0x24 &&
                      Backend::reg_pwr_conf == 0x7C,
                  "IMUstream: bmi270 calib API needs a Bmi270 backend");
    return imu.with_backend(
        [&offset, &enable](Transport &t,
                           typename Backend::State &) {
            return detail::bmi270_calib_gyro_offset_get(t, offset,
                                                        enable);
        });
}

// IOC 有効中は呼んではいけない (OFFSET_3-6 はデバイスが更新する)。
// 範囲外 (-512..511 外) は輸送に触れず false (sticky にしない)。
template <typename Transport, typename Backend>
bool bmi270_gyro_offset_set(Imu<Transport, Backend> &imu,
                            const Bmi270GyroOffset &offset,
                            bool enable) {
    static_assert(Backend::chip_id_value == 0x24 &&
                      Backend::reg_pwr_conf == 0x7C,
                  "IMUstream: bmi270 calib API needs a Bmi270 backend");
    if (offset.x < -512 || offset.x > 511 || offset.y < -512 ||
        offset.y > 511 || offset.z < -512 || offset.z > 511)
        return false;
    return imu.with_backend(
        [&offset, enable](Transport &t, typename Backend::State &) {
            return detail::bmi270_calib_gyro_offset_set(t, offset,
                                                        enable);
        });
}

// ジャイロ IOC (自己オフセット補償) の有効/無効。
// GEN_SET_1 gyr_self_off と OFFSET_6 gyr_off_en を連動させる
// (無効化時は手動オフセット補償も止まる)。
// IOC 有効中はホストが OFFSET_3-6 を書いてはいけない
// (bmi270_gyro_offset_set / bmi270_gyro_foc も不可)。
template <typename Transport, typename Backend>
bool bmi270_gyro_ioc_set(Imu<Transport, Backend> &imu, bool enable) {
    static_assert(Backend::chip_id_value == 0x24 &&
                      Backend::reg_pwr_conf == 0x7C,
                  "IMUstream: bmi270 calib API needs a Bmi270 backend");
    return imu.with_backend(
        [enable](Transport &t, typename Backend::State &) {
            return detail::bmi270_calib_gyro_ioc_set(t, enable);
        });
}

// 加速度 FOC。静止前提。gravity_axis 0/1/2 の軸に
// negative=false で +1g、true で -1g が掛かる姿勢で呼ぶこと
// (選択軸が ±1g±2% 外なら DeviceError でオフセットは書かない)。
// 成功時はオフセット書込+有効化済みで result にも入る。
// 軸番号不正は輸送に触れず false (sticky にしない)。
template <typename Transport, typename Backend>
bool bmi270_accel_foc(Imu<Transport, Backend> &imu,
                      uint8_t gravity_axis, bool negative,
                      Bmi270AccelOffset &result) {
    static_assert(Backend::chip_id_value == 0x24 &&
                      Backend::reg_pwr_conf == 0x7C,
                  "IMUstream: bmi270 calib API needs a Bmi270 backend");
    if (gravity_axis > 2) return false;
    return imu.with_backend(
        [gravity_axis, negative, &result](
            Transport &t, typename Backend::State &) {
            return detail::bmi270_calib_accel_foc(
                t, gravity_axis, negative, result);
        });
}

// ジャイロ FOC。静止前提 (約6.4秒)。IOC 有効中は呼ぶな。
// 成功時はオフセット書込+有効化済みで result にも入る。
template <typename Transport, typename Backend>
bool bmi270_gyro_foc(Imu<Transport, Backend> &imu,
                     Bmi270GyroOffset &result) {
    static_assert(Backend::chip_id_value == 0x24 &&
                      Backend::reg_pwr_conf == 0x7C,
                  "IMUstream: bmi270 calib API needs a Bmi270 backend");
    return imu.with_backend(
        [&result](Transport &t, typename Backend::State &) {
            return detail::bmi270_calib_gyro_foc(t, result);
        });
}

// 加速度自己診断。終了後は設定が壊れるため、成功時は
// imu.clear() まで行う。結果によらず imu.begin() で再初期化
// すること (必須)。不合格でも true で返り passed=false。
template <typename Transport, typename Backend>
bool bmi270_accel_self_test(Imu<Transport, Backend> &imu,
                            Bmi270SelfTestResult &result) {
    static_assert(Backend::chip_id_value == 0x24 &&
                      Backend::reg_pwr_conf == 0x7C,
                  "IMUstream: bmi270 calib API needs a Bmi270 backend");
    const bool ok = imu.with_backend(
        [&result](Transport &t, typename Backend::State &state) {
            return detail::bmi270_calib_accel_self_test(t, state,
                                                        result);
        });
    if (ok) imu.clear();
    return ok;
}

// ジャイロ自己診断。終了後はジャイロ無効・FIFO 無効状態に
// なるため、成功時は imu.clear() まで行う。結果によらず
// imu.begin() で再初期化すること (必須)。
// max_burst_len 非0 デバイスでは同梱 blob の 2kB ストリーム
// 再ダウンロードを行う。opt-out 時はその経路で DeviceError。
template <typename Transport, typename Backend>
bool bmi270_gyro_self_test(Imu<Transport, Backend> &imu,
                           Bmi270GyroSelfTestResult &result) {
    static_assert(Backend::chip_id_value == 0x24 &&
                      Backend::reg_pwr_conf == 0x7C,
                  "IMUstream: bmi270 calib API needs a Bmi270 backend");
    const bool ok = imu.with_backend(
        [&result](Transport &t, typename Backend::State &state) {
            return detail::bmi270_calib_gyro_self_test<Transport,
                                                       Backend>(
                t, state, result);
        });
    if (ok) imu.clear();
    return ok;
}

// ジャイロゲイン更新。ratio は各軸 0.75..1.25。
// 範囲外 (NaN 含む) は輸送に触れず false (sticky にしない)。
template <typename Transport, typename Backend>
bool bmi270_gyro_gain_update(Imu<Transport, Backend> &imu,
                             float ratio_x, float ratio_y,
                             float ratio_z) {
    static_assert(Backend::chip_id_value == 0x24 &&
                      Backend::reg_pwr_conf == 0x7C,
                  "IMUstream: bmi270 calib API needs a Bmi270 backend");
    if (!(ratio_x >= 0.75f && ratio_x <= 1.25f) ||
        !(ratio_y >= 0.75f && ratio_y <= 1.25f) ||
        !(ratio_z >= 0.75f && ratio_z <= 1.25f))
        return false;
    return imu.with_backend(
        [ratio_x, ratio_y, ratio_z](Transport &t,
                                    typename Backend::State &state) {
            return detail::bmi270_calib_gyro_gain_update(
                t, state, ratio_x, ratio_y, ratio_z);
        });
}

// NVM 保存。生涯14回制限・全 NVM 更新・spi_en 焼き付き危険は
// ヘッダ冒頭の警告を必読。token が 14 でなければ輸送に触れず
// 拒否 (sticky にしない)。保存後はソフトリセットしないが、
// 成功時は imu.clear() まで行うので imu.begin() で再初期化
// すること (必須)。
template <typename Transport, typename Backend>
bool bmi270_nvm_save(Imu<Transport, Backend> &imu,
                     Bmi270NvmSaveConfirm confirm) {
    static_assert(Backend::chip_id_value == 0x24 &&
                      Backend::reg_pwr_conf == 0x7C,
                  "IMUstream: bmi270 calib API needs a Bmi270 backend");
    if (confirm.token_ != 14) return false;
    const bool ok = imu.with_backend(
        [](Transport &t, typename Backend::State &state) {
            return detail::bmi270_calib_nvm_save(t, state);
        });
    if (ok) imu.clear();
    return ok;
}

} // namespace imustream

#endif // IMUSTREAM_BMI270_CALIB_H
