// IMUstreamBmi270Feature.h - BMI270 特徴エンジン拡張 (opt-in, v0.2.1)
// Bosch Sensortec BMI270 の base config 特徴
// (any/no/significant motion、step detector/counter/activity、
//  wrist gesture / wrist wear wakeup、軸リマップ) を扱う。
// C++11 ヘッダオンリー。動的確保・仮想関数なし。
// 使わなければ 0 バイト (include しても未使用関数は乗らない)。
//
// 輸送に要求する追加メソッド: writeRegs / delayMs
// (IMUstreamBmi270.h と同じ。delayMs は指定 ms 以上待つこと)。
// Backend は Bmi270 系であること (他系統に使うと無意味な
// レジスタアクセスになる)。
//
// 前提:
// - config file 転送完了後 (imu.begin() 成功後) に使うこと。
//   特徴エンジンは config の一部であり、転送前は存在しない。
// - 加速度センサーが有効であること (begin() の既定は有効)。
// - acc_filter_perf=0 (電力最適) のときは加速度 ODR 最低
//   50Hz が必要。満たさないと odr_50hz_error となり特徴が
//   動作しない (本ヘッダは ODR を変更しない)。
// - out_conf (特徴出力の設定ビット) は変更しない。初期値を
//   読み戻して保持する (Reserved ビットも同様に保持する)。
// - 割り込みピン (INT1/INT2) へのルーティングは
//   IMUstreamBmi270Fifo.h の bmi270_interrupt_configure() で
//   設定する。本ヘッダだけでも bmi270_feature_int_status() の
//   ポーリングで使える。
//
// Legacy 特徴 (tap / orientation / flat / high-g / low-g) は
// 実装しない。これらは legacy config file 専用の特徴で、
// 同梱 base config とは排他 (config file はどちらか一方しか
// 転送できない) のため、本ヘッダの特徴とは同時使用できない。
// Legacy 特徴が必要な場合は config file の差し替えと別実装が
// 必要になる。
//
// エラー意味論 (Imu::with_backend に準拠):
// - 輸送失敗・デバイス異常は sticky fail (clear() → begin()
//   で回復)。
// - 引数不正 (範囲外・不正な組合せ) は呼び出し側の誤用として、
//   輸送に一切触れず false を返し、状態は good のまま
//   last_error() も変更しない。引数検証は begin 済み判定より
//   先に行う。
//
// FEATURES ページアクセス手順 (detail の共通基盤):
//   PWR_CONF を読み、APS (adv_power_save) 有効なら無効化して
//   2ms 待つ → FEAT_PAGE でページ選択 → FEATURES (0x30) から
//   16 バイト読み → 対象ワードだけ変更 → 16 バイト書き戻し
//   → APS を復元する。ワード単位書きでも済む箇所はあるが、
//   Reserved / out_conf の保持を確実にするため全量 RMW とする。
//   途中で失敗した場合も APS 復元は試みる (復元自体の失敗は
//   輸送失敗として報告する)。FEAT_PAGE は対象ページに残る
//   (本ライブラリ内の他経路は使う前にページを設定し直す)。
#ifndef IMUSTREAM_BMI270_FEATURE_H
#define IMUSTREAM_BMI270_FEATURE_H

#include <stdint.h>

#include "IMUstream.h"
#include "IMUstreamBmi270.h"

namespace imustream {

// any-motion / no-motion 共通設定。
struct Bmi270MotionConfig {
    // 検出継続時間。20ms 単位のサンプル数 (0..8191)。
    // any-motion では「この期間動きが続いたら発火」、
    // no-motion では「この期間静止が続いたら発火」。
    uint16_t duration_samples;
    // スロープ閾値の生値 (0..2047)。
    // 約 0.488mg/LSB は導出値 (1000mg / 2048) であり、
    // データシートが保証する換算ではない。目安として使うこと。
    uint16_t threshold;
    bool select_x;  // 対象軸 (enable 時は最低1軸必須)
    bool select_y;
    bool select_z;
    bool enable;
    Bmi270MotionConfig()
        : duration_samples(0), threshold(0), select_x(false),
          select_y(false), select_z(false), enable(false) {}
};
typedef Bmi270MotionConfig Bmi270AnyMotionConfig;
typedef Bmi270MotionConfig Bmi270NoMotionConfig;

// 閾値生値 → mg の目安換算 (導出値。上記コメント参照)。
// 呼ばなければ float コードは乗らない。
inline float bmi270_motion_threshold_mg(uint16_t threshold) {
    return static_cast<float>(threshold) * (1000.0f / 2048.0f);
}

// step detector / counter / activity 設定。
struct Bmi270StepConfig {
    bool en_detector;  // 歩行検出 (割り込み要因)
    bool en_counter;   // 歩数カウンタ
    bool en_activity;  // 活動分類 (still/walking/running)
    // watermark 割り込みの歩数。20 歩単位のレジスタ値に
    // 換算するため、20 の倍数で 0..20460 のみ受け付ける。
    // 倍数でない値は丸めずに拒否する (黙って変えない)。
    // 0 は watermark 無効相当として受け付ける。
    uint16_t watermark_steps;
    Bmi270StepConfig()
        : en_detector(false), en_counter(false),
          en_activity(false), watermark_steps(0) {}
};

// WR_GEST_ACT (0x20) の活動分類 (bit4:3)。
enum class Bmi270WristActivity : uint8_t {
    Still = 0,
    Walking = 1,
    Running = 2,
    Unknown = 3
};

// WR_GEST_ACT (0x20) のジェスチャ (bit2:0)。
enum class Bmi270WristGesture : uint8_t {
    None = 0,
    PushDown = 1,
    PivotUp = 2,
    Jiggle = 3,   // 手首を振る
    FlickIn = 4,
    FlickOut = 5
};

// INT_STATUS_0 (0x1C) のビット。読み出しでクリアされる。
static const uint8_t bmi270_int_significant_motion = 1 << 0;
static const uint8_t bmi270_int_step               = 1 << 1;
static const uint8_t bmi270_int_activity           = 1 << 2;
static const uint8_t bmi270_int_wrist_wear_wakeup  = 1 << 3;
static const uint8_t bmi270_int_wrist_gesture      = 1 << 4;
static const uint8_t bmi270_int_no_motion          = 1 << 5;
static const uint8_t bmi270_int_any_motion         = 1 << 6;

namespace detail {

// FEATURES ページ内のワード差し替え1件。
// offset は FEATURES 先頭 (0x30) からのバイトオフセット (偶数)。
struct Bmi270FeatureWordPatch {
    uint8_t offset;
    uint16_t mask;   // 変更するビット
    uint16_t value;  // mask 内に置く値
};

static const uint8_t bmi270_reg_features   = 0x30;
static const uint8_t bmi270_reg_wr_gest_act = 0x20;

// APS 無効化 + ページ選択。失敗時も aps_disabled / saved_conf
// は復元可能な状態にしておく (呼び出し側が必ず end を呼ぶ)。
template <typename Transport>
inline Error bmi270_feature_access_begin(Transport &transport,
                                         uint8_t page,
                                         uint8_t &saved_conf,
                                         bool &aps_disabled) {
    saved_conf = 0;
    aps_disabled = false;
    uint8_t conf = 0;
    if (!transport.readRegs(0x7C, &conf, 1))  // PWR_CONF
        return Error::Transport;
    saved_conf = conf;
    if ((conf & 0x01) != 0) {  // adv_power_save 有効
        if (!transport.writeReg(
                0x7C, static_cast<uint8_t>(conf & ~0x01)))
            return Error::Transport;
        aps_disabled = true;
        transport.delayMs(2);
    }
    if (!transport.writeReg(0x2F, page))  // FEAT_PAGE
        return Error::Transport;
    return Error::None;
}

template <typename Transport>
inline Error bmi270_feature_access_end(Transport &transport,
                                       uint8_t saved_conf,
                                       bool aps_disabled) {
    if (!aps_disabled) return Error::None;
    if (!transport.writeReg(0x7C, saved_conf))  // APS 復元
        return Error::Transport;
    transport.delayMs(1);  // APS 有効化後の書き込み間隔
    return Error::None;
}

// FEATURES ページ全量 RMW。patches 以外のワード・ビットは
// 読み戻した値をそのまま書き戻す (Reserved / out_conf 保持)。
template <typename Transport>
inline Error bmi270_feature_rmw(
    Transport &transport, uint8_t page,
    const Bmi270FeatureWordPatch *patches, uint8_t patch_count) {
    uint8_t saved_conf = 0;
    bool aps_disabled = false;
    Error error = bmi270_feature_access_begin(
        transport, page, saved_conf, aps_disabled);
    if (error == Error::None) {
        uint8_t buf[16];
        if (!transport.readRegs(bmi270_reg_features, buf, 16)) {
            error = Error::Transport;
        } else {
            for (uint8_t i = 0; i < patch_count; ++i) {
                const uint8_t offset = patches[i].offset;
                uint16_t word = static_cast<uint16_t>(
                    buf[offset] |
                    (static_cast<uint16_t>(buf[offset + 1]) << 8));
                word = static_cast<uint16_t>(
                    (word & ~patches[i].mask) |
                    (patches[i].value & patches[i].mask));
                buf[offset] = static_cast<uint8_t>(word & 0xFF);
                buf[offset + 1] =
                    static_cast<uint8_t>((word >> 8) & 0xFF);
            }
            if (!transport.writeRegs(bmi270_reg_features, buf, 16))
                error = Error::Transport;
        }
    }
    const Error end_error = bmi270_feature_access_end(
        transport, saved_conf, aps_disabled);
    return (error != Error::None) ? error : end_error;
}

// FEATURES ページ全量読み (歩数カウンタ等)。
template <typename Transport>
inline Error bmi270_feature_read_page(Transport &transport,
                                      uint8_t page, uint8_t buf[16]) {
    uint8_t saved_conf = 0;
    bool aps_disabled = false;
    Error error = bmi270_feature_access_begin(
        transport, page, saved_conf, aps_disabled);
    if (error == Error::None &&
        !transport.readRegs(bmi270_reg_features, buf, 16))
        error = Error::Transport;
    const Error end_error = bmi270_feature_access_end(
        transport, saved_conf, aps_disabled);
    return (error != Error::None) ? error : end_error;
}

inline bool bmi270_motion_config_valid(
    const Bmi270MotionConfig &cfg) {
    if (cfg.duration_samples > 8191) return false;  // bit12:0
    if (cfg.threshold > 2047) return false;         // bit10:0
    if (cfg.enable && !cfg.select_x && !cfg.select_y &&
        !cfg.select_z)
        return false;  // 対象軸なしの有効化は誤用
    return true;
}

// any (Page1 ANYMO_1 0x3C / ANYMO_2 0x3E) と
// no (Page2 NOMO_1 0x30 / NOMO_2 0x32) はワード配置が同じ。
// *_2 の bit14:11 out_conf (any 初期値7 / no 初期値6) は保持。
template <typename Transport>
inline Error bmi270_feature_motion_impl(
    Transport &transport, uint8_t page, uint8_t offset1,
    const Bmi270MotionConfig &cfg) {
    const uint16_t word1 = static_cast<uint16_t>(
        cfg.duration_samples |
        (cfg.select_x ? (1u << 13) : 0u) |
        (cfg.select_y ? (1u << 14) : 0u) |
        (cfg.select_z ? (1u << 15) : 0u));
    const uint16_t word2 = static_cast<uint16_t>(
        cfg.threshold | (cfg.enable ? (1u << 15) : 0u));
    const Bmi270FeatureWordPatch patches[2] = {
        {offset1, 0xFFFF, word1},
        {static_cast<uint8_t>(offset1 + 2),
         static_cast<uint16_t>(0x07FF | (1u << 15)), word2}};
    return bmi270_feature_rmw(transport, page, patches, 2);
}

} // namespace detail

// any-motion 設定 (Page1)。引数不正は輸送に触れず false。
template <typename Transport, typename Backend>
inline bool bmi270_feature_any_motion(
    Imu<Transport, Backend> &imu, const Bmi270MotionConfig &cfg) {
    static_assert(Backend::chip_id_value == 0x24 &&
                      Backend::reg_feat_page == 0x2F,
                  "IMUstream: bmi270_feature_* needs a Bmi270 backend");
    if (!detail::bmi270_motion_config_valid(cfg)) return false;
    return imu.with_backend(
        [&cfg](Transport &transport,
               typename Backend::State &) -> Error {
            return detail::bmi270_feature_motion_impl(
                transport, 1, 0x0C, cfg);  // ANYMO_1 = 0x3C
        });
}

// no-motion 設定 (Page2)。引数不正は輸送に触れず false。
template <typename Transport, typename Backend>
inline bool bmi270_feature_no_motion(
    Imu<Transport, Backend> &imu, const Bmi270MotionConfig &cfg) {
    static_assert(Backend::chip_id_value == 0x24 &&
                      Backend::reg_feat_page == 0x2F,
                  "IMUstream: bmi270_feature_* needs a Bmi270 backend");
    if (!detail::bmi270_motion_config_valid(cfg)) return false;
    return imu.with_backend(
        [&cfg](Transport &transport,
               typename Backend::State &) -> Error {
            return detail::bmi270_feature_motion_impl(
                transport, 2, 0x00, cfg);  // NOMO_1 = 0x30
        });
}

// significant-motion 設定 (Page2 SIGMO_1 0x34 / SIGMO_2 0x3E)。
// block_size_samples は評価ブロックのサンプル数。
// enable 時の 0 は意味を持たないため拒否する。
// SIGMO_2 の bit4:1 out_conf (初期値1) と中間ワードの
// Reserved は保持する。
template <typename Transport, typename Backend>
inline bool bmi270_feature_significant_motion(
    Imu<Transport, Backend> &imu, bool enable,
    uint16_t block_size_samples) {
    static_assert(Backend::chip_id_value == 0x24 &&
                      Backend::reg_feat_page == 0x2F,
                  "IMUstream: bmi270_feature_* needs a Bmi270 backend");
    if (enable && block_size_samples == 0) return false;
    return imu.with_backend(
        [enable, block_size_samples](
            Transport &transport,
            typename Backend::State &) -> Error {
            const detail::Bmi270FeatureWordPatch patches[2] = {
                {0x04, 0xFFFF, block_size_samples},  // SIGMO_1
                {0x0E, 0x0001,
                 static_cast<uint16_t>(enable ? 1 : 0)}};  // SIGMO_2
            return detail::bmi270_feature_rmw(transport, 2, patches,
                                              2);
        });
}

// step detector / counter / activity 設定
// (Page6 SC_26 0x32)。感度パラメータ SC_1..25 と
// SC_27 (0x34、out_conf) は初期値のまま触らない。
// reset_counter ビットはここでは 0 を書く (前回のリセット
// 要求が残っていても再発火させないため)。
template <typename Transport, typename Backend>
inline bool bmi270_feature_step(Imu<Transport, Backend> &imu,
                                const Bmi270StepConfig &cfg) {
    static_assert(Backend::chip_id_value == 0x24 &&
                      Backend::reg_feat_page == 0x2F,
                  "IMUstream: bmi270_feature_* needs a Bmi270 backend");
    if ((cfg.watermark_steps % 20) != 0 ||
        cfg.watermark_steps > 20460)
        return false;  // 丸めず拒否 (構造体のコメント参照)
    return imu.with_backend(
        [&cfg](Transport &transport,
               typename Backend::State &) -> Error {
            const uint16_t value = static_cast<uint16_t>(
                (cfg.watermark_steps / 20) |  // bit9:0
                (cfg.en_detector ? (1u << 11) : 0u) |
                (cfg.en_counter ? (1u << 12) : 0u) |
                (cfg.en_activity ? (1u << 13) : 0u));
            // bit10 reset_counter は mask に入れて 0 にする。
            // bit15:14 は保持。
            const detail::Bmi270FeatureWordPatch patch = {
                0x02,
                static_cast<uint16_t>(0x03FF | (1u << 10) |
                                      (1u << 11) | (1u << 12) |
                                      (1u << 13)),
                value};
            return detail::bmi270_feature_rmw(transport, 6, &patch,
                                              1);
        });
}

// 歩数カウンタ読み (Page0 0x30 から 32bit LE)。
// 失敗時は out を変更しない。
template <typename Transport, typename Backend>
inline bool bmi270_feature_step_count(Imu<Transport, Backend> &imu,
                                      uint32_t &out) {
    static_assert(Backend::chip_id_value == 0x24 &&
                      Backend::reg_feat_page == 0x2F,
                  "IMUstream: bmi270_feature_* needs a Bmi270 backend");
    uint32_t count = 0;
    const bool ok = imu.with_backend(
        [&count](Transport &transport,
                 typename Backend::State &) -> Error {
            uint8_t buf[16];
            const Error error = detail::bmi270_feature_read_page(
                transport, 0, buf);
            if (error != Error::None) return error;
            count = static_cast<uint32_t>(buf[0]) |
                    (static_cast<uint32_t>(buf[1]) << 8) |
                    (static_cast<uint32_t>(buf[2]) << 16) |
                    (static_cast<uint32_t>(buf[3]) << 24);
            return Error::None;
        });
    if (ok) out = count;
    return ok;
}

// 歩数カウンタリセット (Page6 SC_26 bit10 reset_counter)。
// en_* / watermark 等の設定ビットは保持する。
template <typename Transport, typename Backend>
inline bool bmi270_feature_step_reset(Imu<Transport, Backend> &imu) {
    static_assert(Backend::chip_id_value == 0x24 &&
                      Backend::reg_feat_page == 0x2F,
                  "IMUstream: bmi270_feature_* needs a Bmi270 backend");
    return imu.with_backend(
        [](Transport &transport,
           typename Backend::State &) -> Error {
            const detail::Bmi270FeatureWordPatch patch = {
                0x02, static_cast<uint16_t>(1u << 10),
                static_cast<uint16_t>(1u << 10)};
            return detail::bmi270_feature_rmw(transport, 6, &patch,
                                              1);
        });
}

// 活動分類とジェスチャ読み (WR_GEST_ACT 0x20)。
// activity は Bmi270WristActivity、gesture は
// Bmi270WristGesture の値。失敗時は出力を変更しない。
template <typename Transport, typename Backend>
inline bool bmi270_feature_activity_gesture(
    Imu<Transport, Backend> &imu, Bmi270WristActivity &activity,
    Bmi270WristGesture &gesture) {
    static_assert(Backend::chip_id_value == 0x24 &&
                      Backend::reg_feat_page == 0x2F,
                  "IMUstream: bmi270_feature_* needs a Bmi270 backend");
    uint8_t value = 0;
    const bool ok = imu.with_backend(
        [&value](Transport &transport,
                 typename Backend::State &) -> Error {
            if (!transport.readRegs(detail::bmi270_reg_wr_gest_act,
                                    &value, 1))
                return Error::Transport;
            return Error::None;
        });
    if (ok) {
        activity = static_cast<Bmi270WristActivity>(
            (value >> 3) & 0x03);
        gesture =
            static_cast<Bmi270WristGesture>(value & 0x07);
    }
    return ok;
}

// wrist gesture 設定 (Page6 WR_GEST_1 0x36)。
// right_arm=true で右腕 (wearable_arm=1)、false で左腕。
// bit3:0 out_conf (初期値5) と Reserved は保持する。
// 併せて SC_26 の reset_counter 残留を消す (全量 RMW で
// 書き戻す際に歩数リセットを再発火させないため)。
template <typename Transport, typename Backend>
inline bool bmi270_feature_wrist_gesture(
    Imu<Transport, Backend> &imu, bool enable, bool right_arm) {
    static_assert(Backend::chip_id_value == 0x24 &&
                      Backend::reg_feat_page == 0x2F,
                  "IMUstream: bmi270_feature_* needs a Bmi270 backend");
    return imu.with_backend(
        [enable, right_arm](Transport &transport,
                            typename Backend::State &) -> Error {
            const uint16_t value = static_cast<uint16_t>(
                (right_arm ? (1u << 4) : 0u) |
                (enable ? (1u << 5) : 0u));
            const detail::Bmi270FeatureWordPatch patches[2] = {
                {0x06, static_cast<uint16_t>((1u << 4) | (1u << 5)),
                 value},  // WR_GEST_1
                {0x02, static_cast<uint16_t>(1u << 10), 0}};  // SC_26
            return detail::bmi270_feature_rmw(transport, 6, patches,
                                              2);
        });
}

// wrist wear wakeup 設定 (Page7 WR_WAKEUP_1 0x30)。
// bit3:0 out_conf (初期値4) と Reserved は保持する。
template <typename Transport, typename Backend>
inline bool bmi270_feature_wrist_wear_wakeup(
    Imu<Transport, Backend> &imu, bool enable) {
    static_assert(Backend::chip_id_value == 0x24 &&
                      Backend::reg_feat_page == 0x2F,
                  "IMUstream: bmi270_feature_* needs a Bmi270 backend");
    return imu.with_backend(
        [enable](Transport &transport,
                 typename Backend::State &) -> Error {
            const detail::Bmi270FeatureWordPatch patch = {
                0x00, static_cast<uint16_t>(1u << 4),
                static_cast<uint16_t>(enable ? (1u << 4) : 0)};
            return detail::bmi270_feature_rmw(transport, 7, &patch,
                                              1);
        });
}

// 特徴エンジン入力の軸リマップ (Page1 GEN_SET_1 0x34)。
// map_* は特徴入力の各軸に割り当てる実軸 (0=x, 1=y, 2=z)、
// sign_* は符号反転。3軸は重複なしの置換であること
// (不正な組合せは輸送に触れず拒否)。
// 注意: これは特徴エンジン入力にのみ効く。ACC_DATA 等の
// 通常サンプル出力の軸は変わらない。
// bit9 gyr_self_off / bit10 nvm_prog_prep を含む他ビットは
// 保持する。
template <typename Transport, typename Backend>
inline bool bmi270_feature_axis_remap(
    Imu<Transport, Backend> &imu, uint8_t map_x, bool sign_x,
    uint8_t map_y, bool sign_y, uint8_t map_z, bool sign_z) {
    static_assert(Backend::chip_id_value == 0x24 &&
                      Backend::reg_feat_page == 0x2F,
                  "IMUstream: bmi270_feature_* needs a Bmi270 backend");
    if (map_x > 2 || map_y > 2 || map_z > 2) return false;
    if (map_x == map_y || map_y == map_z || map_z == map_x)
        return false;
    return imu.with_backend(
        [map_x, sign_x, map_y, sign_y, map_z, sign_z](
            Transport &transport,
            typename Backend::State &) -> Error {
            const uint16_t value = static_cast<uint16_t>(
                map_x | (sign_x ? (1u << 2) : 0u) |
                (static_cast<uint16_t>(map_y) << 3) |
                (sign_y ? (1u << 5) : 0u) |
                (static_cast<uint16_t>(map_z) << 6) |
                (sign_z ? (1u << 8) : 0u));
            const detail::Bmi270FeatureWordPatch patch = {
                0x04, 0x01FF, value};  // GEN_SET_1 bit8:0
            return detail::bmi270_feature_rmw(transport, 1, &patch,
                                              1);
        });
}

// 特徴割り込みステータス読み (INT_STATUS_0 0x1C)。
// 読み出しでクリアされる (clear-on-read)。ビット定義は
// bmi270_int_* 定数。失敗時は status0 を変更しない。
template <typename Transport, typename Backend>
inline bool bmi270_feature_int_status(Imu<Transport, Backend> &imu,
                                      uint8_t &status0) {
    static_assert(Backend::chip_id_value == 0x24 &&
                      Backend::reg_feat_page == 0x2F,
                  "IMUstream: bmi270_feature_* needs a Bmi270 backend");
    uint8_t value = 0;
    const bool ok = imu.with_backend(
        [&value](Transport &transport,
                 typename Backend::State &) -> Error {
            if (!transport.readRegs(0x1C, &value, 1))
                return Error::Transport;
            return Error::None;
        });
    if (ok) status0 = value;
    return ok;
}

} // namespace imustream

#endif // IMUSTREAM_BMI270_FEATURE_H
