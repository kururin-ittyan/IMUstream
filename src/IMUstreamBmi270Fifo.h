// IMUstreamBmi270Fifo.h - BMI270 FIFO + 割り込み拡張 (v0.2.0)
// opt-in 拡張ヘッダ。include して使わなければ 0 バイト。
// C++11 ヘッダオンリー、動的確保・仮想関数なし。
// 前提: Backend は Bmi270<...> 系であること (CAS 補正に
// Backend::apply_cas と State::cas_factor / cas_valid を使う)。
// 輸送に要求するメソッドは writeReg / readRegs / delayMs
// (APS 有効時の設定書き込み間隔を確保するため。readRegs の len は
// uint8_t のため、FIFO_DATA の1回のバースト読みは最大255バイトに
// 分割される)。
//
// 使い方:
//   Bmi270FifoConfig cfg;              // acc+gyr, header, time 有効
//   bmi270_fifo_configure(imu, cfg);
//   bmi270_fifo_flush(imu);            // 旧形式フレームを捨てる
//   Bmi270FifoReader<> reader;
//   reader.reset();
//   Bmi270FifoFrame frame;
//   if (reader.read_frame(imu, cfg, frame)) { ... }
//   // false かつ last_error()==Error::NotReady は「今はデータなし」
//   // (一過性。imu は good のままなのでポーリングを続けてよい)
//
// 設定変更時の約束:
//   - bmi270_fifo_configure はレジスタを書くだけで FIFO の中身は
//     捨てない。形式 (header 有無・有効センサー・AUX 長) を変えたら
//     bmi270_fifo_flush() と reader.reset() を行うこと。reader に
//     渡す config はデバイス側の設定と一致していること (特に
//     header_en と aux_burst_len。食い違うと解析がずれる)。
//   - aux_burst_len は FIFO レジスタには書かれない。AUX_IF_CONF の
//     aux_rd_burst (AUX 拡張ヘッダ側の設定) と一致させるための
//     「宣言」であり、パーサがフレーム長決定に使う。
//   - センサー自体の有効化 (PWR_CTRL) は begin() / AUX 拡張側の
//     仕事で、ここでは行わない。FIFO に入れるセンサーが止まって
//     いればフレームは来ない。
//   - ヘッダレスモードは全有効センサーの ODR が同一であることが
//     前提 (データシート §4.7.1)。ODR の一致はここでは検証できない。
//   - 引数不正 (範囲外・予約ビット・reader で全センサー無効) は
//     他の BMI270 拡張と同じく、輸送に触れず false を返し、
//     sticky にも last_error 変更もしない。デバイス側フレームの
//     不正は DeviceError (sticky) として区別する。
//   - FIFO は CRT / 自己診断のストリーム保持とメモリを共有する。
//     FIFO を有効化すると CRT・自己診断が保持しているストリーム
//     データが上書きされ得るため、それらの実行中は FIFO を有効化
//     しないこと。実行後は flush + reader.reset() から再開する。
//
// フレーム解析の仕様判断:
//   - 制御フレームの扱い: skip / input config は「次の通常
//     フレームに付随する情報」として保留し、次の通常フレームの
//     skipped / config_changed / config_change に載せて返す
//     (input config の sensortime も has_sensor_time /
//     sensor_time に載せる)。sensortime フレームはバースト末尾の
//     時刻であり次のフレームの時刻ではないため、単独フレーム
//     (has_acc/has_gyr/has_aux が全て false、has_sensor_time=true)
//     として即座に返す。保留中の skip / config があればそれも
//     その単独フレームに載せる。
//   - データなし・overread は Error::NotReady (一過性、sticky に
//     ならない)。保留中の skip / config は NotReady をまたいで
//     保持され、次の通常フレームに載る。
//   - 不正ヘッダ (mode 不正、予約 parm、config で無効な AUX を
//     含むフレーム等) は Error::DeviceError。内部バッファと保留
//     情報は捨てる。DeviceError はコアの意味論で sticky なので、
//     回復は imu.clear() → imu.begin() → (必要なら再設定・flush)
//     → reader を再び使う、の手順になる。デバイス側は部分読み
//     フレームを次回アクセスで完全再送するため、バッファを捨てて
//     次のバーストから読めばフレーム境界に再同期できる。
//   - 部分読みフレームの再送仕様への対応: FIFO_DATA のバーストが
//     フレーム途中で終わると、デバイスは次回そのフレームを頭から
//     再送する。reader は補充のたびに未完フレームの断片を捨てて
//     から読むので、二重取り込みは起きない。代償として、容量
//     境界をまたぐフレームは1回余分に読み直される。
//   - 補充は FIFO_LENGTH を見て行う。ヘッダモードでは sensortime
//     フレーム (FIFO_LENGTH に含まれない) を取りこぼさないよう
//     長さ+4バイトまで読むことがあり、末尾に overread
//     (0x80, 0x00) が付くことがあるが、これは NotReady として
//     吸収する。空を確認した後は、FIFO_LENGTH が 0 の間
//     FIFO_DATA を読みに行かない (reader.reset() で解除)。
//   - ヘッダレスモードでは FIFO_LENGTH がフレーム長未満なら
//     FIFO_DATA を読まず NotReady を返す。overread の 0x8000 を
//     実データと誤認しないための長さゲートであり、長さが示す
//     範囲内の 0x80,0x00 は通常データとして扱う。補充量は
//     フレーム長の倍数に切り下げる。
//   - ジャイロ X は通常読みと同じく GYR_CAS 補正済み
//     (cas_valid でない場合は生値)。温度フレームは存在しない。
//   - FIFO 容量は標準 config で 2048 バイト。watermark は
//     13bit (0..8191) だが、2048 を超えると実質発火しない。
//
// 割り込み:
//   - bmi270_interrupt_status は INT_STATUS_0/1 を読む。両レジスタ
//     とも clear-on-read なので、この読み出し自体がステータスを
//     クリアする副作用がある (ラッチ有効時は条件解消も必要)。
//     他の経路でステータスを読むと取りこぼす点に注意。
//   - 特徴割り込み (INTx_MAP_FEAT) は特徴エンジンが有効でないと
//     発火しない (IMUstreamBmi270Feature.h 側の設定が前提)。
//   - FIFO タグ (tag_int1/2) を使うには対応ピンの input_en が必要。
#ifndef IMUSTREAM_BMI270_FIFO_H
#define IMUSTREAM_BMI270_FIFO_H

#include <stdint.h>
#include <string.h>

#include "IMUstreamBmi270.h"

namespace imustream {

// INT_MAP_DATA (0x58) 用ビット
static const uint8_t BMI270_INT_FFULL1 = 0x01;
static const uint8_t BMI270_INT_FWM1   = 0x02;
static const uint8_t BMI270_INT_DRDY1  = 0x04;
static const uint8_t BMI270_INT_ERR1   = 0x08;
static const uint8_t BMI270_INT_FFULL2 = 0x10;
static const uint8_t BMI270_INT_FWM2   = 0x20;
static const uint8_t BMI270_INT_DRDY2  = 0x40;
static const uint8_t BMI270_INT_ERR2   = 0x80;

// INT1_MAP_FEAT (0x56) / INT2_MAP_FEAT (0x57) 用ビット
static const uint8_t BMI270_FEAT_INT_SIG          = 0x01;
static const uint8_t BMI270_FEAT_INT_STEP         = 0x02;
static const uint8_t BMI270_FEAT_INT_ACTIVITY     = 0x04;
static const uint8_t BMI270_FEAT_INT_WRIST_WAKEUP = 0x08;
static const uint8_t BMI270_FEAT_INT_WRIST_GESTURE = 0x10;
static const uint8_t BMI270_FEAT_INT_NO_MOTION    = 0x20;
static const uint8_t BMI270_FEAT_INT_ANY_MOTION   = 0x40;

// INT_STATUS_1 (0x1D) のビット (status1 の解釈用)
static const uint8_t BMI270_INT_STATUS1_FFULL    = 0x01;
static const uint8_t BMI270_INT_STATUS1_FWM      = 0x02;
static const uint8_t BMI270_INT_STATUS1_ERR      = 0x04;
static const uint8_t BMI270_INT_STATUS1_AUX_DRDY = 0x20;
static const uint8_t BMI270_INT_STATUS1_GYR_DRDY = 0x40;
static const uint8_t BMI270_INT_STATUS1_ACC_DRDY = 0x80;

// FIFO 設定。既定は acc+gyr 有効、header 有効、sensortime 有効、
// watermark 512 バイト、フィルタ済みデータ、他は無効/0。
// aux_en のとき aux_burst_len は 1/2/6/8 のいずれか必須
// (AUX_IF_CONF.aux_rd_burst と一致させること。ここでは書かない)。
// acc_downs / gyr_downs は間引き係数 2^k (k=0..7)。
// tag_int1 / tag_int2: 0=int_edge, 1=int_level, 2=acc_sat,
// 3=gyr_sat (ヘッダモードのみ意味を持つ)。
struct Bmi270FifoConfig {
    bool acc_en;
    bool gyr_en;
    bool aux_en;
    uint8_t aux_burst_len;
    bool header_en;
    bool stop_on_full;
    bool time_en;
    uint16_t watermark;
    uint8_t acc_downs;
    uint8_t gyr_downs;
    bool acc_filt;
    bool gyr_filt;
    uint8_t tag_int1;
    uint8_t tag_int2;
    Bmi270FifoConfig()
        : acc_en(true), gyr_en(true), aux_en(false), aux_burst_len(0),
          header_en(true), stop_on_full(false), time_en(true),
          watermark(512), acc_downs(0), gyr_downs(0),
          acc_filt(true), gyr_filt(true), tag_int1(0), tag_int2(0) {}
};

// 解析済み FIFO フレーム1件。gyro_x は CAS 補正済み。
// aux は先頭 aux_len バイトが有効 (残りは0)。
// tag はヘッダの fh_ext (bit1=INT2, bit0=INT1。ヘッダレスでは0)。
// skipped は直前の skip フレームの合計 (飽和付き)。
// has_sensor_time / sensor_time は、通常フレームでは直前の
// input config フレームが示した次フレーム時刻、単独フレーム
// (has_* が全て false) では sensortime フレームのバースト末尾時刻。
// sensor_time は 24bit、39.0625us/LSB (換算は
// Bmi270<...>::sensor_time_us)。
struct Bmi270FifoFrame {
    bool has_acc;
    bool has_gyr;
    bool has_aux;
    int16_t accel_x;
    int16_t accel_y;
    int16_t accel_z;
    int16_t gyro_x;
    int16_t gyro_y;
    int16_t gyro_z;
    uint8_t aux[8];
    uint8_t aux_len;
    uint8_t tag;
    uint16_t skipped;
    bool has_sensor_time;
    uint32_t sensor_time;
    bool config_changed;
    uint8_t config_change;
    Bmi270FifoFrame()
        : has_acc(false), has_gyr(false), has_aux(false),
          accel_x(0), accel_y(0), accel_z(0),
          gyro_x(0), gyro_y(0), gyro_z(0), aux_len(0), tag(0),
          skipped(0), has_sensor_time(false), sensor_time(0),
          config_changed(false), config_change(0) {
        memset(aux, 0, sizeof(aux));
    }
};

// 割り込み設定。既定は全て無効/0。
// map_data は BMI270_INT_* の組み合わせ、map_feat_int1/2 は
// BMI270_FEAT_INT_* の組み合わせ、err_mask は ERR_REG と同配置の
// マスク (bit7=aux_err, bit6=fifo_err, bit0=fatal_err 等)。
struct Bmi270InterruptConfig {
    bool int1_output_en;
    bool int1_active_high;
    bool int1_open_drain;
    bool int1_input_en;
    bool int2_output_en;
    bool int2_active_high;
    bool int2_open_drain;
    bool int2_input_en;
    bool latched;
    uint8_t map_data;
    uint8_t map_feat_int1;
    uint8_t map_feat_int2;
    uint8_t err_mask;
    Bmi270InterruptConfig()
        : int1_output_en(false), int1_active_high(false),
          int1_open_drain(false), int1_input_en(false),
          int2_output_en(false), int2_active_high(false),
          int2_open_drain(false), int2_input_en(false),
          latched(false), map_data(0), map_feat_int1(0),
          map_feat_int2(0), err_mask(0) {}
};

namespace detail {

static const uint8_t bmi270_reg_fifo_length_0 = 0x24;
static const uint8_t bmi270_reg_fifo_data     = 0x26;
static const uint8_t bmi270_reg_fifo_downs    = 0x45;
static const uint8_t bmi270_reg_fifo_wtm_0    = 0x46;
static const uint8_t bmi270_reg_fifo_wtm_1    = 0x47;
static const uint8_t bmi270_reg_fifo_config_0 = 0x48;
static const uint8_t bmi270_reg_fifo_config_1 = 0x49;
static const uint8_t bmi270_reg_err_reg_msk   = 0x52;
static const uint8_t bmi270_reg_int1_io_ctrl  = 0x53;
static const uint8_t bmi270_reg_int2_io_ctrl  = 0x54;
static const uint8_t bmi270_reg_int_latch     = 0x55;
static const uint8_t bmi270_reg_int1_map_feat = 0x56;
static const uint8_t bmi270_reg_int2_map_feat = 0x57;
static const uint8_t bmi270_reg_int_map_data  = 0x58;
static const uint8_t bmi270_cmd_fifo_flush    = 0xB0;

// 設定の妥当性。全センサー無効は「FIFO 無効化」として configure
// では許すが、reader ではフレーム長が決まらないため別途弾く。
inline bool bmi270_fifo_config_valid(const Bmi270FifoConfig &cfg) {
    if (cfg.acc_downs > 7 || cfg.gyr_downs > 7) return false;
    if (cfg.tag_int1 > 3 || cfg.tag_int2 > 3) return false;
    if (cfg.watermark > 8191) return false;  // 13bit
    if (cfg.aux_en && cfg.aux_burst_len != 1 &&
        cfg.aux_burst_len != 2 && cfg.aux_burst_len != 6 &&
        cfg.aux_burst_len != 8)
        return false;
    return true;
}

// ヘッダレス時の1フレーム長。AUX は burst<4 のとき4バイトへ
// パディングされる (データシート §4.7.1)。
inline uint8_t bmi270_fifo_headerless_frame_len(
    const Bmi270FifoConfig &cfg) {
    int len = 0;
    if (cfg.aux_en)
        len += (cfg.aux_burst_len < 4) ? 4 : cfg.aux_burst_len;
    if (cfg.gyr_en) len += 6;
    if (cfg.acc_en) len += 6;
    return static_cast<uint8_t>(len);
}

// APS 有効中はレジスタ書き込み間に 450us 以上のアイドルが
// 必要なため、複数レジスタ設定の間だけ APS を落として復元する。
template <typename Transport>
Error bmi270_fifo_aps_begin(Transport &transport, uint8_t &saved_conf,
                            bool &aps_disabled) {
    saved_conf = 0;
    aps_disabled = false;
    uint8_t conf = 0;
    if (!transport.readRegs(0x7C, &conf, 1))  // PWR_CONF
        return Error::Transport;
    saved_conf = conf;
    if ((conf & 0x01) != 0) {
        if (!transport.writeReg(
                0x7C, static_cast<uint8_t>(conf & ~0x01)))
            return Error::Transport;
        aps_disabled = true;
        transport.delayMs(1);
    }
    return Error::None;
}

template <typename Transport>
Error bmi270_fifo_aps_end(Transport &transport, uint8_t saved_conf,
                          bool aps_disabled) {
    if (!aps_disabled) return Error::None;
    if (!transport.writeReg(0x7C, saved_conf))
        return Error::Transport;
    transport.delayMs(1);  // APS 有効化後の書き込み間隔
    return Error::None;
}

template <typename Transport>
Error bmi270_fifo_read_length(Transport &transport, uint16_t &out) {
    uint8_t buf[2];
    if (!transport.readRegs(bmi270_reg_fifo_length_0, buf, 2))
        return Error::Transport;
    out = static_cast<uint16_t>(
        buf[0] | (static_cast<uint16_t>(buf[1] & 0x3F) << 8));
    return Error::None;
}

} // namespace detail

// FIFO 設定を書き込む (FIFO_DOWNS → FIFO_WTM_0/1 →
// FIFO_CONFIG_0 → FIFO_CONFIG_1 の順。有効化ビットは最後)。
// 不正な設定は引数不正として輸送に触れず false (非 sticky)。
// 途中の輸送失敗では部分適用のまま Transport になるため、
// 回復後は再び configure すること (書き込みは冪等)。
// FIFO の中身は捨てないので、形式変更時は flush + reader.reset()。
template <typename Transport, typename Backend>
bool bmi270_fifo_configure(Imu<Transport, Backend> &imu,
                           const Bmi270FifoConfig &cfg) {
    static_assert(Backend::chip_id_value == 0x24 &&
                      Backend::reg_pwr_conf == 0x7C,
                  "IMUstream: bmi270_fifo_* needs a Bmi270 backend");
    if (!detail::bmi270_fifo_config_valid(cfg)) return false;
    return imu.with_backend(
        [&cfg](Transport &transport, typename Backend::State &) -> Error {
            uint8_t saved_conf = 0;
            bool aps_disabled = false;
            Error error = detail::bmi270_fifo_aps_begin(
                transport, saved_conf, aps_disabled);
            if (error != Error::None) return error;
            const uint8_t downs = static_cast<uint8_t>(
                (cfg.gyr_downs & 0x07) | (cfg.gyr_filt ? 0x08 : 0x00) |
                ((cfg.acc_downs & 0x07) << 4) |
                (cfg.acc_filt ? 0x80 : 0x00));
            const uint8_t config0 = static_cast<uint8_t>(
                (cfg.stop_on_full ? 0x01 : 0x00) |
                (cfg.time_en ? 0x02 : 0x00));
            const uint8_t config1 = static_cast<uint8_t>(
                (cfg.gyr_en ? 0x80 : 0x00) |
                (cfg.acc_en ? 0x40 : 0x00) |
                (cfg.aux_en ? 0x20 : 0x00) |
                (cfg.header_en ? 0x10 : 0x00) |
                ((cfg.tag_int2 & 0x03) << 2) | (cfg.tag_int1 & 0x03));
            if (!transport.writeReg(detail::bmi270_reg_fifo_downs,
                                    downs))
                error = Error::Transport;
            if (error == Error::None &&
                !transport.writeReg(
                    detail::bmi270_reg_fifo_wtm_0,
                    static_cast<uint8_t>(cfg.watermark & 0xFF)))
                error = Error::Transport;
            if (error == Error::None &&
                !transport.writeReg(
                    detail::bmi270_reg_fifo_wtm_1,
                    static_cast<uint8_t>((cfg.watermark >> 8) & 0x1F)))
                error = Error::Transport;
            if (error == Error::None &&
                !transport.writeReg(detail::bmi270_reg_fifo_config_0,
                                    config0))
                error = Error::Transport;
            if (error == Error::None &&
                !transport.writeReg(detail::bmi270_reg_fifo_config_1,
                                    config1))
                error = Error::Transport;
            const Error end_error = detail::bmi270_fifo_aps_end(
                transport, saved_conf, aps_disabled);
            return (error != Error::None) ? error : end_error;
        });
}

// FIFO を空にする (CMD fifo_flush)。reader の内部バッファは
// 別物なので、合わせて reader.reset() すること。
template <typename Transport, typename Backend>
bool bmi270_fifo_flush(Imu<Transport, Backend> &imu) {
    static_assert(Backend::chip_id_value == 0x24 &&
                      Backend::reg_pwr_conf == 0x7C,
                  "IMUstream: bmi270_fifo_* needs a Bmi270 backend");
    return imu.with_backend(
        [](Transport &transport, typename Backend::State &) -> Error {
            if (!transport.writeReg(Backend::reg_cmd,
                                    detail::bmi270_cmd_fifo_flush))
                return Error::Transport;
            transport.delayMs(1);  // APS 有効時の書き込み間隔
            return Error::None;
        });
}

// FIFO 内のバイト数 (14bit)。sensortime フレーム分は含まれない。
// 失敗時は out を変更しない。
template <typename Transport, typename Backend>
bool bmi270_fifo_length(Imu<Transport, Backend> &imu, uint16_t &out) {
    static_assert(Backend::chip_id_value == 0x24 &&
                      Backend::reg_pwr_conf == 0x7C,
                  "IMUstream: bmi270_fifo_* needs a Bmi270 backend");
    uint16_t length = 0;
    const bool ok = imu.with_backend(
        [&length](Transport &transport,
                  typename Backend::State &) -> Error {
            return detail::bmi270_fifo_read_length(transport, length);
        });
    if (ok) out = length;
    return ok;
}

// 割り込み設定を書き込む (INT1_IO_CTRL → INT2_IO_CTRL →
// INT_LATCH → ERR_REG_MSK → INT1_MAP_FEAT → INT2_MAP_FEAT →
// INT_MAP_DATA の順。マッピングは最後)。
// map_feat の予約ビット (bit7) が立っていれば引数不正として
// 輸送に触れず false (非 sticky)。
template <typename Transport, typename Backend>
bool bmi270_interrupt_configure(Imu<Transport, Backend> &imu,
                                const Bmi270InterruptConfig &cfg) {
    static_assert(Backend::chip_id_value == 0x24 &&
                      Backend::reg_pwr_conf == 0x7C,
                  "IMUstream: bmi270_interrupt_* needs a Bmi270 backend");
    if ((cfg.map_feat_int1 & 0x80) != 0 ||
        (cfg.map_feat_int2 & 0x80) != 0)
        return false;
    return imu.with_backend(
        [&cfg](Transport &transport, typename Backend::State &) -> Error {
            uint8_t saved_conf = 0;
            bool aps_disabled = false;
            Error error = detail::bmi270_fifo_aps_begin(
                transport, saved_conf, aps_disabled);
            if (error != Error::None) return error;
            const uint8_t io1 = static_cast<uint8_t>(
                (cfg.int1_active_high ? 0x02 : 0x00) |
                (cfg.int1_open_drain ? 0x04 : 0x00) |
                (cfg.int1_output_en ? 0x08 : 0x00) |
                (cfg.int1_input_en ? 0x10 : 0x00));
            const uint8_t io2 = static_cast<uint8_t>(
                (cfg.int2_active_high ? 0x02 : 0x00) |
                (cfg.int2_open_drain ? 0x04 : 0x00) |
                (cfg.int2_output_en ? 0x08 : 0x00) |
                (cfg.int2_input_en ? 0x10 : 0x00));
            if (!transport.writeReg(detail::bmi270_reg_int1_io_ctrl,
                                    io1))
                error = Error::Transport;
            if (error == Error::None &&
                !transport.writeReg(detail::bmi270_reg_int2_io_ctrl,
                                    io2))
                error = Error::Transport;
            if (error == Error::None &&
                !transport.writeReg(detail::bmi270_reg_int_latch,
                                    cfg.latched ? 0x01 : 0x00))
                error = Error::Transport;
            if (error == Error::None &&
                !transport.writeReg(detail::bmi270_reg_err_reg_msk,
                                    cfg.err_mask))
                error = Error::Transport;
            if (error == Error::None &&
                !transport.writeReg(detail::bmi270_reg_int1_map_feat,
                                    cfg.map_feat_int1))
                error = Error::Transport;
            if (error == Error::None &&
                !transport.writeReg(detail::bmi270_reg_int2_map_feat,
                                    cfg.map_feat_int2))
                error = Error::Transport;
            if (error == Error::None &&
                !transport.writeReg(detail::bmi270_reg_int_map_data,
                                    cfg.map_data))
                error = Error::Transport;
            const Error end_error = detail::bmi270_fifo_aps_end(
                transport, saved_conf, aps_disabled);
            return (error != Error::None) ? error : end_error;
        });
}

// INT_STATUS_0 / INT_STATUS_1 を読む。clear-on-read のため、
// この読み出しで両ステータスはクリアされる (副作用)。
// status1 のビットは BMI270_INT_STATUS1_* で解釈する。
// 失敗時は出力引数を変更しない。
template <typename Transport, typename Backend>
bool bmi270_interrupt_status(Imu<Transport, Backend> &imu,
                             uint8_t &status0, uint8_t &status1) {
    static_assert(Backend::chip_id_value == 0x24 &&
                      Backend::reg_pwr_conf == 0x7C,
                  "IMUstream: bmi270_interrupt_* needs a Bmi270 backend");
    uint8_t buf[2] = {0, 0};
    const bool ok = imu.with_backend(
        [&buf](Transport &transport,
               typename Backend::State &) -> Error {
            if (!transport.readRegs(Backend::reg_int_status_0, buf, 2))
                return Error::Transport;
            return Error::None;
        });
    if (ok) {
        status0 = buf[0];
        status1 = buf[1];
    }
    return ok;
}

// FIFO フレームリーダ。内部バッファ Capacity バイトに
// FIFO_DATA から補充し、フレーム単位で解析して1件ずつ返す。
// Capacity は最大フレーム長 (header+AUX8+GYR6+ACC6=21) 以上。
// 大きいほど補充回数は減るが RAM を使う。既定128バイト
// (acc+gyr ヘッダモードで約9フレーム分)。
// 1個の reader は1個の imu / 1つの設定に対応させること。
// 設定変更・flush・外部からの FIFO 読み出しの後は reset()。
template <int Capacity = 128>
class Bmi270FifoReader {
    static_assert(Capacity >= 21 && Capacity <= 2048,
                  "IMUstream Bmi270FifoReader: Capacity must be "
                  "21..2048");

public:
    Bmi270FifoReader()
        : head_(0), tail_(0), pending_skipped_(0),
          pending_config_changed_(false), pending_config_change_(0),
          pending_has_sensor_time_(false), pending_sensor_time_(0),
          empty_confirmed_(false) {}
    Bmi270FifoReader(const Bmi270FifoReader &) = delete;
    Bmi270FifoReader &operator=(const Bmi270FifoReader &) = delete;

    // 内部バッファ・保留中の制御情報・空確認状態を捨てる。
    void reset() {
        head_ = 0;
        tail_ = 0;
        clear_pending();
        empty_confirmed_ = false;
    }

    // 内部バッファに残っている未解析バイト数 (診断用)。
    uint16_t buffered_bytes() const {
        return static_cast<uint16_t>(tail_ - head_);
    }

    // フレームを1件読む。成功で true。失敗時は out を変更しない。
    // データなしは false + Error::NotReady (一過性)。
    // 不正な config (センサー全無効を含む) は引数不正として
    // 輸送に触れず false (非 sticky)。不正ヘッダは
    // Error::DeviceError (sticky。冒頭コメントの回復手順参照)。
    template <typename Transport, typename Backend>
    bool read_frame(Imu<Transport, Backend> &imu,
                    const Bmi270FifoConfig &cfg,
                    Bmi270FifoFrame &out) {
        static_assert(Backend::chip_id_value == 0x24 &&
                          Backend::reg_pwr_conf == 0x7C,
                      "IMUstream: Bmi270FifoReader needs a Bmi270 "
                      "backend");
        if (!detail::bmi270_fifo_config_valid(cfg) ||
            (!cfg.acc_en && !cfg.gyr_en && !cfg.aux_en))
            return false;
        Bmi270FifoFrame frame;
        const bool ok = imu.with_backend(
            [this, &cfg, &frame](Transport &transport,
                                 typename Backend::State &state)
                -> Error {
                return read_frame_impl<Transport, Backend>(
                    transport, state, cfg, frame);
            });
        if (ok) out = frame;
        return ok;
    }

private:
    enum ParseResult {
        ParseDone,       // frame を1件返した
        ParseConsumed,   // 制御フレームを保留情報に取り込んだ
        ParseNeedMore,   // バイト不足。補充が要る
        ParseOverread,   // overread。データなし
        ParseInvalid     // 不正ヘッダ
    };

    void clear_pending() {
        pending_skipped_ = 0;
        pending_config_changed_ = false;
        pending_config_change_ = 0;
        pending_has_sensor_time_ = false;
        pending_sensor_time_ = 0;
    }

    void attach_pending(Bmi270FifoFrame &frame) {
        frame.skipped = pending_skipped_;
        frame.config_changed = pending_config_changed_;
        frame.config_change = pending_config_change_;
        if (pending_has_sensor_time_) {
            frame.has_sensor_time = true;
            frame.sensor_time = pending_sensor_time_;
        }
        clear_pending();
    }

    void consume(int len) {
        head_ += len;
        if (head_ >= tail_) {
            head_ = 0;
            tail_ = 0;
        }
    }

    // FIFO_LENGTH を見て FIFO_DATA から補充する。
    // 補充前に未完フレームの断片を捨てる (デバイスが完全再送する
    // ため。輸送失敗時も同様に再送で回復する)。
    // 戻り値: None=補充した、NotReady=データなし、それ以外=失敗。
    template <typename Transport>
    Error refill(Transport &transport, const Bmi270FifoConfig &cfg) {
        head_ = 0;
        tail_ = 0;
        uint16_t length = 0;
        const Error error =
            detail::bmi270_fifo_read_length(transport, length);
        if (error != Error::None) return error;
        int want = 0;
        if (cfg.header_en) {
            if (length == 0 && empty_confirmed_)
                return Error::NotReady;
            // sensortime フレーム分 (+4) まで読んで取りこぼさない。
            // 末尾の overread は解析側で吸収する。
            want = length + (cfg.time_en ? 4 : 0);
            if (want == 0) {
                empty_confirmed_ = true;
                return Error::NotReady;
            }
        } else {
            const int frame_len =
                detail::bmi270_fifo_headerless_frame_len(cfg);
            if (length < frame_len) return Error::NotReady;
            want = length;
            if (want > Capacity) want = Capacity;
            if (want > 255) want = 255;
            want -= want % frame_len;  // フレーム境界に揃える
        }
        if (want > Capacity) want = Capacity;
        if (want > 255) want = 255;  // readRegs の len は uint8_t
        if (!transport.readRegs(detail::bmi270_reg_fifo_data, buf_,
                                static_cast<uint8_t>(want)))
            return Error::Transport;
        tail_ = want;
        if (length > 0) empty_confirmed_ = false;
        return Error::None;
    }

    template <typename Backend>
    ParseResult parse_header_frame(const typename Backend::State &state,
                                   const Bmi270FifoConfig &cfg,
                                   Bmi270FifoFrame &out) {
        const int avail = tail_ - head_;
        if (avail == 0) return ParseNeedMore;
        const uint8_t header = buf_[head_];
        const uint8_t mode = static_cast<uint8_t>(header >> 6);
        const uint8_t parm = static_cast<uint8_t>((header >> 2) & 0x0F);
        if (mode == 2) {  // regular
            if (parm == 0) {
                // overread は 0x80,0x00 のみ。それ以外の parm=0 は不正。
                if (header != 0x80) return ParseInvalid;
                if (avail < 2) return ParseNeedMore;
                return (buf_[head_ + 1] == 0x00) ? ParseOverread
                                                 : ParseInvalid;
            }
            if ((parm & 0x08) != 0) return ParseInvalid;  // 予約ビット
            const bool has_aux = (parm & 0x04) != 0;
            const bool has_gyr = (parm & 0x02) != 0;
            const bool has_acc = (parm & 0x01) != 0;
            if (has_aux && !cfg.aux_en) return ParseInvalid;
            const int frame_len = 1 + (has_aux ? cfg.aux_burst_len : 0) +
                                  (has_gyr ? 6 : 0) + (has_acc ? 6 : 0);
            if (avail < frame_len) return ParseNeedMore;
            Bmi270FifoFrame frame;
            frame.has_aux = has_aux;
            frame.has_gyr = has_gyr;
            frame.has_acc = has_acc;
            frame.tag = static_cast<uint8_t>(header & 0x03);
            int pos = head_ + 1;
            if (has_aux) {  // ペイロード順: AUX → GYR → ACC
                memcpy(frame.aux, buf_ + pos, cfg.aux_burst_len);
                frame.aux_len = cfg.aux_burst_len;
                pos += cfg.aux_burst_len;
            }
            if (has_gyr) {
                parse_gyro<Backend>(state, buf_ + pos, frame);
                pos += 6;
            }
            if (has_acc) {
                parse_accel(buf_ + pos, frame);
                pos += 6;
            }
            attach_pending(frame);
            consume(frame_len);
            out = frame;
            return ParseDone;
        }
        if (mode == 1) {  // control
            if (parm == 0) {  // skip
                if (avail < 2) return ParseNeedMore;
                const uint32_t total =
                    static_cast<uint32_t>(pending_skipped_) +
                    buf_[head_ + 1];
                pending_skipped_ = static_cast<uint16_t>(
                    total > 0xFFFF ? 0xFFFF : total);
                consume(2);
                return ParseConsumed;
            }
            if (parm == 1) {  // sensortime: 単独フレームで返す
                if (avail < 4) return ParseNeedMore;
                Bmi270FifoFrame frame;
                attach_pending(frame);
                frame.has_sensor_time = true;
                frame.sensor_time = parse_sensor_time(buf_ + head_ + 1);
                consume(4);
                out = frame;
                return ParseDone;
            }
            if (parm == 2) {  // input config
                if (avail < 5) return ParseNeedMore;
                pending_config_changed_ = true;
                pending_config_change_ = static_cast<uint8_t>(
                    pending_config_change_ | buf_[head_ + 1]);
                pending_has_sensor_time_ = true;
                pending_sensor_time_ =
                    parse_sensor_time(buf_ + head_ + 2);
                consume(5);
                return ParseConsumed;
            }
            return ParseInvalid;  // 予約 parm
        }
        return ParseInvalid;  // mode 00 / 11
    }

    template <typename Backend>
    ParseResult parse_headerless_frame(
        const typename Backend::State &state,
        const Bmi270FifoConfig &cfg, Bmi270FifoFrame &out) {
        const int frame_len =
            detail::bmi270_fifo_headerless_frame_len(cfg);
        if (tail_ - head_ < frame_len) return ParseNeedMore;
        Bmi270FifoFrame frame;
        frame.has_aux = cfg.aux_en;
        frame.has_gyr = cfg.gyr_en;
        frame.has_acc = cfg.acc_en;
        int pos = head_;
        if (cfg.aux_en) {
            memcpy(frame.aux, buf_ + pos, cfg.aux_burst_len);
            frame.aux_len = cfg.aux_burst_len;
            // burst<4 は4バイトへパディングされている
            pos += (cfg.aux_burst_len < 4) ? 4 : cfg.aux_burst_len;
        }
        if (cfg.gyr_en) {
            parse_gyro<Backend>(state, buf_ + pos, frame);
            pos += 6;
        }
        if (cfg.acc_en) {
            parse_accel(buf_ + pos, frame);
            pos += 6;
        }
        attach_pending(frame);  // 通常は保留情報なし (制御フレーム無し)
        consume(frame_len);
        out = frame;
        return ParseDone;
    }

    template <typename Backend>
    static void parse_gyro(const typename Backend::State &state,
                           const uint8_t *p, Bmi270FifoFrame &frame) {
        const int16_t raw_x = detail::parse_le_i16(p[0], p[1]);
        frame.gyro_y = detail::parse_le_i16(p[2], p[3]);
        frame.gyro_z = detail::parse_le_i16(p[4], p[5]);
        frame.gyro_x = state.cas_valid
                           ? Backend::apply_cas(raw_x, frame.gyro_z,
                                                state.cas_factor)
                           : raw_x;
    }

    static void parse_accel(const uint8_t *p, Bmi270FifoFrame &frame) {
        frame.accel_x = detail::parse_le_i16(p[0], p[1]);
        frame.accel_y = detail::parse_le_i16(p[2], p[3]);
        frame.accel_z = detail::parse_le_i16(p[4], p[5]);
    }

    static uint32_t parse_sensor_time(const uint8_t *p) {
        return static_cast<uint32_t>(p[0]) |
               (static_cast<uint32_t>(p[1]) << 8) |
               (static_cast<uint32_t>(p[2]) << 16);
    }

    template <typename Transport, typename Backend>
    Error read_frame_impl(Transport &transport,
                          typename Backend::State &state,
                          const Bmi270FifoConfig &cfg,
                          Bmi270FifoFrame &out) {
        // 補充回数の上限。制御フレーム+部分フレームの組み合わせでも
        // 2回で足りるが、長さ表示が実態と食い違う場合の無限ループを
        // 防ぐ安全弁 (上限到達は一過性の NotReady として返す)。
        for (int refills = 0;;) {
            const ParseResult result =
                cfg.header_en
                    ? parse_header_frame<Backend>(state, cfg, out)
                    : parse_headerless_frame<Backend>(state, cfg, out);
            if (result == ParseDone) return Error::None;
            if (result == ParseConsumed) continue;
            if (result == ParseOverread) {
                head_ = 0;
                tail_ = 0;
                empty_confirmed_ = true;
                return Error::NotReady;  // 保留情報は保持
            }
            if (result == ParseInvalid) {
                head_ = 0;
                tail_ = 0;
                clear_pending();
                empty_confirmed_ = false;
                return Error::DeviceError;
            }
            // ParseNeedMore
            if (refills >= 4) return Error::NotReady;
            ++refills;
            const Error error = refill(transport, cfg);
            if (error != Error::None) return error;
        }
    }

    uint8_t buf_[Capacity];
    int head_;
    int tail_;
    uint16_t pending_skipped_;
    bool pending_config_changed_;
    uint8_t pending_config_change_;
    bool pending_has_sensor_time_;
    uint32_t pending_sensor_time_;
    bool empty_confirmed_;
};

} // namespace imustream

#endif // IMUSTREAM_BMI270_FIFO_H
