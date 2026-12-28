// IMUstreamBmi270Aux.h - BMI270 AUX インターフェース拡張 (opt-in, v0.2.1)
// BMI270 の AUX I2C マスター (外部センサーを BMI270 経由で
// 読む汎用輸送) を扱う。C++11 ヘッダオンリー。
// 動的確保・仮想関数なし。使わなければ 0 バイト。
//
// 輸送に要求する追加メソッド: delayMs
// (IMUstreamBmi270.h と同じ。指定 ms 以上待つこと)。
// Backend は Bmi270 系であること。
//
// 範囲: 汎用輸送のみ。BMM150 等のセンサー固有の初期化
// 手順・補償計算・データ解釈は範囲外で、利用者が
// bmi270_aux_read/write と bmi270_aux_sample の生バイトに
// 対して行うこと。
//
// モード:
// - setup mode: manual_en=1, APS=0, PWR_CTRL.aux_en=0,
//   IF_CONF.aux_en=1。bmi270_aux_read/write で手動アクセス
//   する (センサー初期化はこちらで行う)。
// - data mode: manual_en=0, PWR_CTRL.aux_en=1。設定した
//   ODR で周期的に「trigger 書き込み → data 読み」が走り、
//   結果が DATA_0..7 (0x04..0x0B) に入る。
//   bmi270_aux_sample で読む。
// 注: データシート本文の一部記述は PWR_CTRL.aux_en の扱いが
// モード表・API 例と矛盾する。本ヘッダはモード表と API 例に
// 従い、setup mode で 0 / data mode で 1 とする。
//
// APS (adv_power_save) は setup / start のどちらでも無効化
// したままにする (復元しない)。AUX 使用後に低電力へ戻す
// 場合は bmi270_aux_stop の後に電源モード設定をし直すこと。
//
// エラー意味論 (Imu::with_backend に準拠):
// - 輸送失敗は sticky fail (clear() → begin() で回復)。
// - 引数不正は輸送に触れず false、状態は good のまま
//   last_error() も変更しない。
// - aux_busy タイムアウトと「manual mode でないのに手動
//   アクセスした」等の状態不一致は一過性として
//   Error::NotReady (false だが sticky にならない)。
//   stop / setup し直して再試行できる。
#ifndef IMUSTREAM_BMI270_AUX_H
#define IMUSTREAM_BMI270_AUX_H

#include <stdint.h>

#include "IMUstream.h"
#include "IMUstreamBmi270.h"

namespace imustream {

// AUX 設定。setup / start の両方で使う。
struct Bmi270AuxConfig {
    uint8_t i2c_addr;   // 外部センサーの 7bit アドレス (1..127)
    uint8_t odr_code;   // 1..11 (1=0.78Hz, 以後倍々, 11=800Hz)
    uint8_t offset;     // 0..15。2.5ms 単位のサンプリング位相
                        // オフセット (加速度 ODR との位相調整)
    uint8_t burst_len;  // 1 / 2 / 6 / 8 バイト
                        // (data mode の読み長と手動読みの
                        //  1トランザクション長を兼ねる)
    bool fcu_write_en;  // FCU 書き込み許可 (通常 false。
                        // センサー側が要求する場合のみ true)
    uint8_t data_addr;     // data mode で読む先頭レジスタ
    uint8_t trigger_addr;  // data mode で毎周期書くレジスタ
    uint8_t trigger_data;  // その書き込み値
    // data mode では毎周期 trigger_addr へ trigger_data を
    // 書いてから data_addr を burst_len バイト読む。トリガ
    // 不要なセンサーでも書き込み自体は止められないため、
    // 無害なレジスタ (電源制御・測定開始等、センサーの
    // データシートが指定するもの) を指すこと。
    Bmi270AuxConfig()
        : i2c_addr(0), odr_code(0), offset(0), burst_len(0),
          fcu_write_en(false), data_addr(0), trigger_addr(0),
          trigger_data(0) {}
};

namespace detail {

static const uint8_t bmi270_reg_aux_conf    = 0x44;
static const uint8_t bmi270_reg_aux_dev_id  = 0x4B;
static const uint8_t bmi270_reg_aux_if_conf = 0x4C;
static const uint8_t bmi270_reg_aux_rd_addr = 0x4D;
static const uint8_t bmi270_reg_aux_wr_addr = 0x4E;
static const uint8_t bmi270_reg_aux_wr_data = 0x4F;
static const uint8_t bmi270_reg_if_conf     = 0x6B;
static const uint8_t bmi270_reg_aux_data    = 0x04;  // DATA_0

inline bool bmi270_aux_burst_code(uint8_t burst_len,
                                  uint8_t &code) {
    switch (burst_len) {
    case 1: code = 0; return true;
    case 2: code = 1; return true;
    case 6: code = 2; return true;
    case 8: code = 3; return true;
    default: return false;
    }
}

inline uint8_t bmi270_aux_burst_len_from_code(uint8_t code) {
    static const uint8_t lengths[4] = {1, 2, 6, 8};
    return lengths[code & 0x03];
}

inline bool bmi270_aux_config_valid(const Bmi270AuxConfig &cfg) {
    uint8_t code = 0;
    if (cfg.i2c_addr == 0 || cfg.i2c_addr > 0x7F) return false;
    if (cfg.odr_code < 1 || cfg.odr_code > 11) return false;
    if (cfg.offset > 15) return false;
    if (!bmi270_aux_burst_code(cfg.burst_len, code)) return false;
    return true;
}

// 1バイトレジスタの RMW。変更が無ければ書かない。
// old_value が非 NULL なら変更前の値を返す。
template <typename Transport>
inline Error bmi270_aux_rmw_reg(Transport &transport, uint8_t reg,
                                uint8_t mask, uint8_t value,
                                uint8_t *old_value) {
    uint8_t current = 0;
    if (!transport.readRegs(reg, &current, 1))
        return Error::Transport;
    if (old_value != 0) *old_value = current;
    const uint8_t next = static_cast<uint8_t>(
        (current & ~mask) | (value & mask));
    if (next != current && !transport.writeReg(reg, next))
        return Error::Transport;
    return Error::None;
}

// aux_busy (STATUS 0x03 bit2) が下りるまで待つ。
// 上限 100 回 × 1ms。超えたら NotReady (一過性)。
template <typename Transport>
inline Error bmi270_aux_wait_idle(Transport &transport) {
    for (int i = 0; i < 100; ++i) {
        uint8_t status = 0;
        if (!transport.readRegs(0x03, &status, 1))
            return Error::Transport;
        if ((status & 0x04) == 0) return Error::None;
        transport.delayMs(1);
    }
    return Error::NotReady;
}

// setup / start 共通の前段: data mode を止め、APS を落とし、
// AUX インターフェースとアドレス/ODR/バーストを設定する。
// manual_en は引数で決める (setup=1 / start=0)。
// AUX_RD_ADDR / AUX_WR_ADDR はここでは書かない
// (manual mode 中に書くと即時トランザクションが走るため)。
template <typename Transport>
inline Error bmi270_aux_configure(Transport &transport,
                                  const Bmi270AuxConfig &cfg,
                                  bool manual_en) {
    uint8_t burst_code = 0;
    bmi270_aux_burst_code(cfg.burst_len, burst_code);
    // APS 有効中は書き込み間隔の制約があるため、最初に APS を
    // 落として待ってから他のレジスタを書く。
    uint8_t old_conf = 0;
    Error error = bmi270_aux_rmw_reg(transport, 0x7C, 0x01, 0x00,
                                     &old_conf);  // APS=0
    if (error != Error::None) return error;
    if ((old_conf & 0x01) != 0) transport.delayMs(2);
    error = bmi270_aux_rmw_reg(transport, 0x7D, 0x01, 0x00,
                               0);  // PWR_CTRL.aux_en=0
    if (error != Error::None) return error;
    error = bmi270_aux_rmw_reg(transport, bmi270_reg_if_conf,
                               0x20, 0x20, 0);  // IF_CONF.aux_en=1
    if (error != Error::None) return error;
    // AUX_CONF: bit3:0 odr, bit7:4 offset
    if (!transport.writeReg(
            bmi270_reg_aux_conf,
            static_cast<uint8_t>((cfg.offset << 4) | cfg.odr_code)))
        return Error::Transport;
    // AUX_DEV_ID: bit7:1 addr
    if (!transport.writeReg(
            bmi270_reg_aux_dev_id,
            static_cast<uint8_t>(cfg.i2c_addr << 1)))
        return Error::Transport;
    // AUX_IF_CONF: bit1:0 aux_rd_burst, bit3:2 man_rd_burst,
    // bit6 fcu_write_en, bit7 manual_en。他ビットは保持。
    const uint8_t if_value = static_cast<uint8_t>(
        burst_code | (burst_code << 2) |
        (cfg.fcu_write_en ? 0x40 : 0x00) |
        (manual_en ? 0x80 : 0x00));
    return bmi270_aux_rmw_reg(transport, bmi270_reg_aux_if_conf,
                              0xCF, if_value, 0);
}

// 手動アクセス可能か確認し、man_rd_burst 長を返す。
// manual mode でない / AUX 無効なら NotReady。
template <typename Transport>
inline Error bmi270_aux_manual_burst_len(Transport &transport,
                                         uint8_t &burst_len) {
    uint8_t if_conf = 0;
    if (!transport.readRegs(bmi270_reg_if_conf, &if_conf, 1))
        return Error::Transport;
    uint8_t aux_if_conf = 0;
    if (!transport.readRegs(bmi270_reg_aux_if_conf, &aux_if_conf,
                            1))
        return Error::Transport;
    if ((if_conf & 0x20) == 0 || (aux_if_conf & 0x80) == 0)
        return Error::NotReady;
    burst_len = bmi270_aux_burst_len_from_code(
        static_cast<uint8_t>((aux_if_conf >> 2) & 0x03));
    return Error::None;
}

} // namespace detail

// setup mode へ入る: IF_CONF.aux_en 有効化、manual mode、
// アドレス/ODR/バースト設定。data mode は開始しない
// (PWR_CTRL.aux_en=0 のまま)。続けて bmi270_aux_read/write
// で外部センサーを初期化すること。
template <typename Transport, typename Backend>
inline bool bmi270_aux_setup(Imu<Transport, Backend> &imu,
                             const Bmi270AuxConfig &cfg) {
    static_assert(Backend::chip_id_value == 0x24 &&
                      Backend::reg_feat_page == 0x2F,
                  "IMUstream: bmi270_aux_* needs a Bmi270 backend");
    if (!detail::bmi270_aux_config_valid(cfg)) return false;
    return imu.with_backend(
        [&cfg](Transport &transport,
               typename Backend::State &) -> Error {
            return detail::bmi270_aux_configure(transport, cfg,
                                                true);
        });
}

// setup mode 手動読み。man_rd_burst 長ごとに分割し、
// レジスタアドレスを進めながら読む (外部センサー側が
// アドレス自動増加する前提。しないセンサーは 1 バイトずつ
// 呼ぶこと)。失敗時は buf の内容を保証しない (途中まで
// 書かれていることがある)。
template <typename Transport, typename Backend>
inline bool bmi270_aux_read(Imu<Transport, Backend> &imu,
                            uint8_t reg, uint8_t *buf, uint8_t len) {
    static_assert(Backend::chip_id_value == 0x24 &&
                      Backend::reg_feat_page == 0x2F,
                  "IMUstream: bmi270_aux_* needs a Bmi270 backend");
    if (buf == 0 || len == 0) return false;
    if (static_cast<uint16_t>(reg) + len > 256) return false;
    return imu.with_backend(
        [reg, buf, len](Transport &transport,
                        typename Backend::State &) -> Error {
            uint8_t burst_len = 0;
            Error error = detail::bmi270_aux_manual_burst_len(
                transport, burst_len);
            if (error != Error::None) return error;
            uint8_t done = 0;
            while (done < len) {
                uint8_t chunk =
                    static_cast<uint8_t>(len - done);
                if (chunk > burst_len) chunk = burst_len;
                error = detail::bmi270_aux_wait_idle(transport);
                if (error != Error::None) return error;
                if (!transport.writeReg(
                        detail::bmi270_reg_aux_rd_addr,
                        static_cast<uint8_t>(reg + done)))
                    return Error::Transport;
                // トランザクション開始と aux_busy 反映を待つ
                transport.delayMs(1);
                error = detail::bmi270_aux_wait_idle(transport);
                if (error != Error::None) return error;
                if (!transport.readRegs(
                        detail::bmi270_reg_aux_data, buf + done,
                        chunk))
                    return Error::Transport;
                done = static_cast<uint8_t>(done + chunk);
            }
            return Error::None;
        });
}

// setup mode 手動書き (1 バイト)。
template <typename Transport, typename Backend>
inline bool bmi270_aux_write(Imu<Transport, Backend> &imu,
                             uint8_t reg, uint8_t value) {
    static_assert(Backend::chip_id_value == 0x24 &&
                      Backend::reg_feat_page == 0x2F,
                  "IMUstream: bmi270_aux_* needs a Bmi270 backend");
    return imu.with_backend(
        [reg, value](Transport &transport,
                     typename Backend::State &) -> Error {
            uint8_t burst_len = 0;
            const Error check = detail::bmi270_aux_manual_burst_len(
                transport, burst_len);
            if (check != Error::None) return check;
            if (!transport.writeReg(detail::bmi270_reg_aux_wr_data,
                                    value))
                return Error::Transport;
            Error error = detail::bmi270_aux_wait_idle(transport);
            if (error != Error::None) return error;
            // AUX_WR_ADDR 書き込みが書き込みトランザクションを
            // 起動する
            if (!transport.writeReg(detail::bmi270_reg_aux_wr_addr,
                                    reg))
                return Error::Transport;
            transport.delayMs(1);
            return detail::bmi270_aux_wait_idle(transport);
        });
}

// data mode 開始: 設定適用後、AUX_WR_DATA / AUX_WR_ADDR /
// AUX_RD_ADDR を設定し、PWR_CTRL.aux_en=1 で周期動作を始める
// (PWR_CTRL の他ビットは保持)。
// manual mode 中に AUX_WR_ADDR を書くと即時書き込みが走る
// ため、先に manual_en=0 にしてからアドレス類を書く。
template <typename Transport, typename Backend>
inline bool bmi270_aux_start(Imu<Transport, Backend> &imu,
                             const Bmi270AuxConfig &cfg) {
    static_assert(Backend::chip_id_value == 0x24 &&
                      Backend::reg_feat_page == 0x2F,
                  "IMUstream: bmi270_aux_* needs a Bmi270 backend");
    if (!detail::bmi270_aux_config_valid(cfg)) return false;
    return imu.with_backend(
        [&cfg](Transport &transport,
               typename Backend::State &) -> Error {
            Error error = detail::bmi270_aux_configure(
                transport, cfg, false);  // manual_en=0
            if (error != Error::None) return error;
            if (!transport.writeReg(
                    detail::bmi270_reg_aux_wr_data,
                    cfg.trigger_data))
                return Error::Transport;
            if (!transport.writeReg(
                    detail::bmi270_reg_aux_wr_addr,
                    cfg.trigger_addr))
                return Error::Transport;
            if (!transport.writeReg(
                    detail::bmi270_reg_aux_rd_addr, cfg.data_addr))
                return Error::Transport;
            return detail::bmi270_aux_rmw_reg(
                transport, 0x7D, 0x01, 0x01, 0);  // aux_en=1
        });
}

// data mode 停止: PWR_CTRL.aux_en=0 とし manual mode へ戻す。
// IF_CONF.aux_en は有効のままなので、そのまま手動アクセス
// できる。
template <typename Transport, typename Backend>
inline bool bmi270_aux_stop(Imu<Transport, Backend> &imu) {
    static_assert(Backend::chip_id_value == 0x24 &&
                      Backend::reg_feat_page == 0x2F,
                  "IMUstream: bmi270_aux_* needs a Bmi270 backend");
    return imu.with_backend(
        [](Transport &transport,
           typename Backend::State &) -> Error {
            Error error = detail::bmi270_aux_rmw_reg(
                transport, 0x7D, 0x01, 0x00, 0);
            if (error != Error::None) return error;
            return detail::bmi270_aux_rmw_reg(
                transport, detail::bmi270_reg_aux_if_conf, 0x80,
                0x80, 0);  // manual_en=1
        });
}

// DATA_0..7 (0x04..0x0B) を読む。data mode では直近の周期
// 読み結果、手動読み直後はその結果が入っている。
// 新規データかどうか (STATUS drdy_aux) の判定は呼び出し側
// で行うこと (この読みで drdy_aux はクリアされる)。
// burst_len より先のバイトは未定義値であり得る。
template <typename Transport, typename Backend>
inline bool bmi270_aux_sample(Imu<Transport, Backend> &imu,
                              uint8_t out[8]) {
    static_assert(Backend::chip_id_value == 0x24 &&
                      Backend::reg_feat_page == 0x2F,
                  "IMUstream: bmi270_aux_* needs a Bmi270 backend");
    if (out == 0) return false;
    return imu.with_backend(
        [out](Transport &transport,
              typename Backend::State &) -> Error {
            uint8_t buf[8];
            if (!transport.readRegs(detail::bmi270_reg_aux_data,
                                    buf, 8))
                return Error::Transport;
            for (int i = 0; i < 8; ++i) out[i] = buf[i];
            return Error::None;
        });
}

} // namespace imustream

#endif // IMUSTREAM_BMI270_AUX_H
