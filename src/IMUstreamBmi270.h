// IMUstreamBmi270.h - BMI270 バックエンド (v0.2.0)
// Bosch Sensortec BMI270 (6軸)。C++11 ヘッダオンリー。
// 輸送に要求する追加メソッド: writeRegs / writeRegsProgmem / delayMs。
//   delayMs(ms): 指定 ms 以上待つこと (下回って戻らない)。
//   writeRegs/writeRegsProgmem: ChunkSize バイトを1トランザクション
//     で送れること (Wire 系の32バイトバッファ輸送では ChunkSize を
//     小さくすること。Wirestream は長さ制限なし)。
//   writeRegsProgmem: 非 AVR では PROGMEM=通常メモリとして読めること。
//
// config blob の扱い:
//   BMI270 は電源投入・ソフトリセットのたびに 8192 バイトの
//   config file 転送が必須で、転送前は測定できない (データシート
//   §4.4。転送は POR/ソフトリセットごとに1回まで)。公式 config
//   file (Bosch BMI270_SensorAPI、BSD-3-Clause) を
//   IMUstreamBmi270Config.h に同梱するので、利用者は何も用意せず
//   imu.begin() だけで初期化できる (Flash +8192 バイト実体1コピー、
//   BMI270 の begin() を使う場合のみ)。
//   転送済み判定は実デバイスの INTERNAL_STATUS で行うため、
//   センサーだけ電源断した場合も MCU だけ再起動した場合も
//   begin() が収束する (未初期化ならソフトリセットしてから転送、
//   初期化済みなら設定再適用のみ)。
//   Flash を避けたい場合は、このヘッダの include 前に
//     #define IMUSTREAM_BMI270_NO_BUNDLED_CONFIG
//   を定義する。同梱ヘッダは include されず、利用者が用意した
//   データを imu.beginWithConfig(data, len, progmem) で渡す方式に
//   戻る。その場合 blob なし begin() は、同一電源セッションで
//   初期化済みの場合のみ設定再適用として成功し、未初期化なら
//   DeviceError を返す (設定は書かない)。
//   マクロ状態は型タグとして Bmi270 型に含まれるため、TU 間で
//   マクロ定義が食い違っても ODR 違反にはならず別型になる
//   (型を共有するコードではリンクエラーとして検出できる)。
//   同梱時でも beginWithConfig() で自前の blob を渡すことはできる。
//
// ジャイロ X 軸は GYR_CAS クロス感度補正済みの値を返す
// (データシート §4.6.10: x -= factor_zx * z / 512、飽和付き。
//  補正係数は begin() 時にデバイスから読み取る)。生の未補正値が
// 必要な場合は State の cas_factor を使って逆算できる。
//
// 拡張機能 (opt-in、使わなければ 0 バイト):
//   IMUstreamBmi270Fifo.h    FIFO + 割り込み
//   IMUstreamBmi270Feature.h 特徴エンジン (base config)
//   IMUstreamBmi270Aux.h     AUX インターフェース (汎用輸送)
//   IMUstreamBmi270Calib.h   オフセット補償・FOC・自己診断・NVM保存
//   IMUstreamBmi270Spi.h     SPI 輸送アダプタ
// アドレス: SDO=GND で 0x68 / VDDIO で 0x69 (輸送側の型で決める)。
#ifndef IMUSTREAM_BMI270_H
#define IMUSTREAM_BMI270_H

#include <math.h>
#include <stdint.h>

#include "IMUstream.h"

#if !defined(IMUSTREAM_BMI270_NO_BUNDLED_CONFIG)
#include "IMUstreamBmi270Config.h"
#endif

namespace imustream {

namespace detail {
// opt-out マクロ状態を型に含めるためのタグ (ODR 違反防止)
template <bool Bundled>
struct Bmi270ConfigTag {};
} // namespace detail

// BMI270 拡張サンプル (opt-in)。センサータイムは 24bit、
// 39.0625us/LSB、約655.36秒でラップする。status は STATUS
// レジスタ (0x03) の生値で、drdy ビットはデータ読みでクリア
// されるため読み出し直前の値を保持する。
struct Bmi270Sample {
    RawSample raw;
    uint32_t sensor_time;
    uint8_t status;
    Bmi270Sample() : raw(), sensor_time(0), status(0) {}
};

// BMI270 ステータス一式 (opt-in)。ERR_REG と EVENT は
// clear-on-read のため、この読み出しで fifo_err/aux_err と
// por_detected はクリアされる (副作用を承知で使うこと)。
struct Bmi270Status {
    uint8_t status;           // STATUS 0x03
    uint8_t err_reg;          // ERR_REG 0x02
    uint8_t event;            // EVENT 0x1B
    uint8_t internal_status;  // INTERNAL_STATUS 0x21
    uint8_t saturation;       // SATURATION 0x4A
    Bmi270Status()
        : status(0), err_reg(0), event(0), internal_status(0),
          saturation(0) {}
    bool drdy_acc() const { return (status & 0x80) != 0; }
    bool drdy_gyr() const { return (status & 0x40) != 0; }
    bool drdy_aux() const { return (status & 0x20) != 0; }
    bool cmd_ready() const { return (status & 0x10) != 0; }
    bool aux_busy() const { return (status & 0x04) != 0; }
    bool fatal_err() const { return (err_reg & 0x01) != 0; }
    bool fifo_err() const { return (err_reg & 0x40) != 0; }
    bool aux_err() const { return (err_reg & 0x80) != 0; }
    bool por_detected() const { return (event & 0x01) != 0; }
    uint8_t config_error_code() const {
        return static_cast<uint8_t>((event >> 2) & 0x07);
    }
    uint8_t internal_message() const {
        return static_cast<uint8_t>(internal_status & 0x0F);
    }
    bool init_ok() const { return internal_message() == 0x01; }
    // 飽和ビット: bit0..2 acc x/y/z、bit3..5 gyr x/y/z。
    // フィルタ入力段の生サンプル飽和を示す (出力値がレールに
    // 達していなくても立つことがある)。
    bool saturated_acc() const { return (saturation & 0x07) != 0; }
    bool saturated_gyr() const { return (saturation & 0x38) != 0; }
};

// 電源モード (set_power 用)。
enum class Bmi270PowerMode : uint8_t {
    Suspend,       // 全センサー無効 + APS (約3.5uA)
    Configuration, // 全センサー無効、APS 無効 (約120uA)
    LowPower,      // APS 有効で測定 (filter_perf=0 が前提)
    Normal         // 設定再適用 + APS 無効
};

// AccelRangeG: 2/4/8/16、GyroRangeDps: 125/250/500/1000/2000、
// AccelOdrHz / GyroOdrHz: 25/50/100/200/400/800/1600
// (ジャイロのみ 3200 も可)。ChunkSize: config 分割転送の
// 1回あたりバイト数 (偶数、2..256)。
// AccelFilterPerf: true=性能最適 / false=電力最適 (平均化)。
// AccelBwp: filter_perf 時 0=OSR4/1=OSR2/2=normal/3=CIC、
//   電力最適時 0..7 (平均サンプル数 2^bwp)。
// GyroFilterPerf / GyroNoisePerf / GyroBwp (0=OSR4/1=OSR2/2=normal)。
// 既定値は v0.1.x と同じ (filter_perf=1, bwp=2, noise_perf=0)。
template <int AccelRangeG = 2, int GyroRangeDps = 2000,
          int AccelOdrHz = 100, int GyroOdrHz = 200,
          int ChunkSize = 32,
          bool AccelFilterPerf = true, int AccelBwp = 2,
          bool GyroFilterPerf = true, bool GyroNoisePerf = false,
          int GyroBwp = 2,
          typename ConfigTag = detail::Bmi270ConfigTag<
#if !defined(IMUSTREAM_BMI270_NO_BUNDLED_CONFIG)
              true> >
#else
              false> >
#endif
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
    static_assert(AccelFilterPerf ? (AccelBwp >= 0 && AccelBwp <= 3)
                                  : (AccelBwp >= 0 && AccelBwp <= 7),
                  "IMUstream Bmi270: AccelBwp out of range");
    // 電力最適時の平均サンプル数が ODR の周期に収まること
    // (skipped = 1600/ODR - averaged が負になる組合せを拒否)
    static_assert(AccelFilterPerf ||
                      ((1 << AccelBwp) * AccelOdrHz <= 1600),
                  "IMUstream Bmi270: averaging exceeds ODR period");
    static_assert(GyroBwp >= 0 && GyroBwp <= 2,
                  "IMUstream Bmi270: GyroBwp must be 0, 1 or 2");
    // ジャイロ低電力 (filter_perf=0) は 25/50/100Hz のみ
    static_assert(GyroFilterPerf || GyroOdrHz <= 100,
                  "IMUstream Bmi270: low-power gyro ODR must be "
                  "25, 50 or 100");

    struct State {
        bool config_loaded;
        bool transfer_attempted;
        bool settings_applied;
        bool cas_valid;
        int8_t cas_factor;  // GYR_CAS factor_zx (-64..63)
        bool fast_power_up;
        const uint8_t *last_config;
        bool last_config_progmem;
        // 直近の DeviceError 時の診断 (取得できた場合のみ valid)。
        // ソフトリセットで消える値を含むため、リセット前に取得する。
        bool diag_valid;
        uint8_t diag_internal_status;
        uint8_t diag_err_reg;
        uint8_t diag_event;
        State()
            : config_loaded(false), transfer_attempted(false),
              settings_applied(false), cas_valid(false), cas_factor(0),
              fast_power_up(false), last_config(0),
              last_config_progmem(false), diag_valid(false),
              diag_internal_status(0), diag_err_reg(0), diag_event(0) {}
    };

    static const uint8_t reg_chip_id        = 0x00;
    static const uint8_t reg_err_reg        = 0x02;
    static const uint8_t reg_status         = 0x03;
    static const uint8_t reg_data_start     = 0x0C;  // ACC X LSB
    static const uint8_t reg_sensor_time    = 0x18;
    static const uint8_t reg_event          = 0x1B;
    static const uint8_t reg_int_status_0   = 0x1C;
    static const uint8_t reg_int_status_1   = 0x1D;
    static const uint8_t reg_internal_status = 0x21;
    static const uint8_t reg_temperature    = 0x22;
    static const uint8_t reg_feat_page      = 0x2F;
    static const uint8_t reg_gyr_cas        = 0x3C;  // FEATURES page0
    static const uint8_t reg_acc_conf       = 0x40;
    static const uint8_t reg_acc_range      = 0x41;
    static const uint8_t reg_gyr_conf       = 0x42;
    static const uint8_t reg_gyr_range      = 0x43;
    static const uint8_t reg_saturation     = 0x4A;
    static const uint8_t reg_init_ctrl      = 0x59;
    static const uint8_t reg_init_addr_0    = 0x5B;
    static const uint8_t reg_init_data      = 0x5E;
    static const uint8_t reg_pwr_conf       = 0x7C;
    static const uint8_t reg_pwr_ctrl       = 0x7D;
    static const uint8_t reg_cmd            = 0x7E;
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
    static const uint8_t acc_conf_value = static_cast<uint8_t>(
        (AccelFilterPerf ? 0x80 : 0x00) | (AccelBwp << 4) |
        acc_odr_code);
    static const uint8_t gyr_conf_value = static_cast<uint8_t>(
        (GyroFilterPerf ? 0x80 : 0x00) |
        (GyroNoisePerf ? 0x40 : 0x00) | (GyroBwp << 4) | gyr_odr_code);

    static const int32_t accel_lsb_per_g =
        (AccelRangeG == 2) ? 16384 : (AccelRangeG == 4) ? 8192
                                 : (AccelRangeG == 8) ? 4096 : 2048;
    // 16.384 / 32.768 / 65.536 / 131.072 / 262.144 LSB/(deg/s) の×1000
    static const int32_t gyro_lsb_per_dps_x1000 =
        (GyroRangeDps == 2000) ? 16384 : (GyroRangeDps == 1000) ? 32768
        : (GyroRangeDps == 500) ? 65536 : (GyroRangeDps == 250) ? 131072
                                                                : 262144;

    // 温度: 1/512 degC/LSB、0 = 23 degC。raw = -32768 (0x8000) は
    // 無効値 (temperature_valid で確認すること)。
    static bool temperature_valid(int16_t raw) { return raw != -32768; }
    static float temperature_c(int16_t raw) {
        // 無効値 0x8000 は -41℃ に化けさせず NaN で返す
        if (!temperature_valid(raw)) return NAN;
        return static_cast<float>(raw) / 512.0f + 23.0f;
    }

    // センサータイム換算: 39.0625us/LSB
    static uint32_t sensor_time_us(uint32_t ticks) {
        return static_cast<uint32_t>(
            (static_cast<uint64_t>(ticks) * 1000000u) / 25600u);
    }

    static const bool accel_filter_perf = AccelFilterPerf;
    static const bool gyro_filter_perf = GyroFilterPerf;
    static const bool has_bundled_config =
#if !defined(IMUSTREAM_BMI270_NO_BUNDLED_CONFIG)
        true;
#else
        false;
#endif

    // 既定 (同梱 config あり): 実デバイスの INTERNAL_STATUS を見て、
    // 未初期化なら同梱 blob を自動転送、初期化済みなら設定再適用
    // のみ。opt-out 時: 初期化済みなら設定再適用、未初期化なら
    // DeviceError (設定は書かない)。
    template <typename Transport>
    static Error begin(Transport &transport, State &state) {
        const Error id_error = check_id(transport);
        if (id_error != Error::None) return id_error;
        bool init_ok = false;
        const Error status_error =
            read_init_ok(transport, init_ok);
        if (status_error != Error::None) return status_error;
        if (init_ok) {
            state.config_loaded = true;
            return apply_settings_and_cas(transport, state);
        }
        state.config_loaded = false;
        state.settings_applied = false;
#if !defined(IMUSTREAM_BMI270_NO_BUNDLED_CONFIG)
        return transfer_config(
            transport, state,
            detail::Bmi270BundledConfig<void>::data, true);
#else
        capture_diag(transport, state);
        return Error::DeviceError;
#endif
    }

    // config blob 付き初期化。len は 8192 必須 (部分転送や
    // INIT_ADDR ラップで once-per-POR の1回を無駄にしないため)。
    // 既に初期化済みのデバイスへ「自ら転送したものと異なる」
    // blob を渡した場合は、黙って無視せず DeviceError を返す
    // (同一ポインタ・同一 progmem 指定の再呼び出しのみ設定
    // 再適用として成功。初期化済みを受け入れるなら begin())。
    template <typename Transport>
    static Error beginWithConfig(Transport &transport, State &state,
                                 const uint8_t *data, uint16_t len,
                                 bool progmem) {
        if (data == 0 || len != config_file_bytes)
            return Error::DeviceError;
        const Error id_error = check_id(transport);
        if (id_error != Error::None) return id_error;
        bool init_ok = false;
        const Error status_error =
            read_init_ok(transport, init_ok);
        if (status_error != Error::None) return status_error;
        if (init_ok) {
            if (!state.config_loaded ||
                state.last_config != data ||
                state.last_config_progmem != progmem) {
                capture_diag(transport, state);
                return Error::DeviceError;
            }
            return apply_settings_and_cas(transport, state);
        }
        state.config_loaded = false;
        state.settings_applied = false;
        return transfer_config(transport, state, data, progmem);
    }

    // 加速度+ジャイロ 12バイト (0x0C、リトルエンディアン) と
    // 温度 2バイト (0x22) を読む。ジャイロ X は CAS 補正済み。
    // 注意: begin 後にセンサーだけ電源断・再投入されても、この
    // 読み自体はリセット値 (0) を正常サンプルとして返し得る。
    // 検出が必要な場合は Bmi270Status の por_detected /
    // internal_message を定期的に確認すること。
    template <typename Transport>
    static Error readSample(Transport &transport, State &state,
                            RawSample &out) {
        if (!state.settings_applied) return Error::NotReady;
        uint8_t buf[12];
        if (!transport.readRegs(reg_data_start, buf, 12))
            return Error::Transport;
        uint8_t tbuf[2];
        if (!transport.readRegs(reg_temperature, tbuf, 2))
            return Error::Transport;
        parse_acc_gyr(buf, state, out);
        out.temp = detail::parse_le_i16(tbuf[0], tbuf[1]);
        return Error::None;
    }

    // 拡張サンプル: STATUS + 加速度/ジャイロ/センサータイム
    // (0x0C から15バイト一括、シャドウイングで一貫) + 温度。
    template <typename Transport>
    static Error readExtension(Transport &transport, State &state,
                               Bmi270Sample &out) {
        if (!state.settings_applied) return Error::NotReady;
        uint8_t status = 0;
        if (!transport.readRegs(reg_status, &status, 1))
            return Error::Transport;
        uint8_t buf[15];
        if (!transport.readRegs(reg_data_start, buf, 15))
            return Error::Transport;
        uint8_t tbuf[2];
        if (!transport.readRegs(reg_temperature, tbuf, 2))
            return Error::Transport;
        parse_acc_gyr(buf, state, out.raw);
        out.raw.temp = detail::parse_le_i16(tbuf[0], tbuf[1]);
        out.sensor_time = static_cast<uint32_t>(buf[12]) |
                          (static_cast<uint32_t>(buf[13]) << 8) |
                          (static_cast<uint32_t>(buf[14]) << 16);
        out.status = status;
        return Error::None;
    }

    // ステータス一式 (ERR_REG/EVENT は clear-on-read)。
    template <typename Transport>
    static Error readExtension(Transport &transport, State &,
                               Bmi270Status &out) {
        uint8_t buf[3];
        if (!transport.readRegs(reg_err_reg, buf, 2))
            return Error::Transport;  // ERR_REG, STATUS
        out.err_reg = buf[0];
        out.status = buf[1];
        if (!transport.readRegs(reg_event, &out.event, 1))
            return Error::Transport;
        if (!transport.readRegs(reg_internal_status,
                                &out.internal_status, 1))
            return Error::Transport;
        if (!transport.readRegs(reg_saturation, &out.saturation, 1))
            return Error::Transport;
        return Error::None;
    }

    // 電源モード切替。Normal / LowPower は設定再適用
    // (ジャイロ起動待ち含む)。LowPower は filter_perf=0 前提
    // (そうでなければ DeviceError。利用者向けには引数不正を
    // 非 sticky で返す bmi270_set_power() を使うこと)。
    // Suspend / Configuration 後は readSample が NotReady を返す。
    template <typename Transport>
    static Error set_power(Transport &transport, State &state,
                           Bmi270PowerMode mode) {
        switch (mode) {
        case Bmi270PowerMode::Suspend:
            if (!transport.writeReg(reg_pwr_ctrl, 0x00))
                return Error::Transport;
            transport.delayMs(1);
            if (!transport.writeReg(
                    reg_pwr_conf,
                    static_cast<uint8_t>(0x03 |
                        (state.fast_power_up ? 0x04 : 0x00))))
                return Error::Transport;
            state.settings_applied = false;
            return Error::None;
        case Bmi270PowerMode::Configuration:
            if (!transport.writeReg(reg_pwr_ctrl, 0x00))
                return Error::Transport;
            transport.delayMs(1);  // APS 有効時の書き込み間隔
            if (!transport.writeReg(
                    reg_pwr_conf,
                    static_cast<uint8_t>(0x02 |
                        (state.fast_power_up ? 0x04 : 0x00))))
                return Error::Transport;
            state.settings_applied = false;
            return Error::None;
        case Bmi270PowerMode::LowPower: {
            if (AccelFilterPerf || GyroFilterPerf)
                return Error::DeviceError;
            const Error error =
                apply_settings_and_cas(transport, state);
            if (error != Error::None) return error;
            if (!transport.writeReg(
                    reg_pwr_conf,
                    static_cast<uint8_t>(0x03 |
                        (state.fast_power_up ? 0x04 : 0x00))))
                return Error::Transport;
            transport.delayMs(1);  // APS 有効化後の書き込み間隔
            return Error::None;
        }
        case Bmi270PowerMode::Normal:
            return apply_settings_and_cas(transport, state);
        default:
            return Error::DeviceError;
        }
    }

    // ジャイロ fast power-up (fup_en)。有効時はジャイロ起動が
    // 45ms から 2ms になる (消費電流は増える。数値は DS 未記載)。
    template <typename Transport>
    static Error set_fast_power_up(Transport &transport, State &state,
                                   bool enable) {
        uint8_t conf = 0;
        if (!transport.readRegs(reg_pwr_conf, &conf, 1))
            return Error::Transport;
        conf = static_cast<uint8_t>(
            enable ? (conf | 0x04) : (conf & ~0x04));
        if (!transport.writeReg(reg_pwr_conf, conf))
            return Error::Transport;
        if ((conf & 0x01) != 0) transport.delayMs(1);
        state.fast_power_up = enable;
        return Error::None;
    }

    // ソフトリセット (全設定デフォルト化、config 再転送が必要)。
    // 利用者向けには成功時に clear() まで行う
    // bmi270_soft_reset() を使うこと。
    template <typename Transport>
    static Error soft_reset(Transport &transport, State &state) {
        if (!transport.writeReg(reg_cmd, 0xB6))
            return Error::Transport;
        transport.delayMs(2);
        state.config_loaded = false;
        state.settings_applied = false;
        state.cas_valid = false;
        state.transfer_attempted = false;
        state.last_config = 0;
        return Error::None;
    }

    // 設定再適用 + CAS 係数読み取り (拡張ヘッダからも使う)。
    template <typename Transport>
    static Error apply_settings_and_cas(Transport &transport,
                                        State &state) {
        const bool wait_gyro = !state.settings_applied;
        const Error error = apply_settings(transport, state, wait_gyro);
        if (error != Error::None) {
            state.settings_applied = false;
            return error;
        }
        state.settings_applied = true;
        return read_cas(transport, state);
    }

    // GYR_CAS 係数読み取り (FEATURES page0, 0x3C bit6..0)。
    template <typename Transport>
    static Error read_cas(Transport &transport, State &state) {
        if (!transport.writeReg(reg_feat_page, 0x00))
            return Error::Transport;
        uint8_t value = 0;
        if (!transport.readRegs(reg_gyr_cas, &value, 1))
            return Error::Transport;
        const int factor = value & 0x7F;
        state.cas_factor = static_cast<int8_t>(
            (factor & 0x40) ? factor - 128 : factor);
        state.cas_valid = true;
        return Error::None;
    }

    // CAS 補正の適用 (FIFO パーサ等からも使う)。
    static int16_t apply_cas(int16_t gyro_x, int16_t gyro_z,
                             int8_t cas_factor) {
        const int32_t corrected =
            static_cast<int32_t>(gyro_x) -
            (static_cast<int32_t>(cas_factor) *
             static_cast<int32_t>(gyro_z)) / 512;
        if (corrected > 32767) return 32767;
        if (corrected < -32768) return -32768;
        return static_cast<int16_t>(corrected);
    }

private:
    static void parse_acc_gyr(const uint8_t *buf, const State &state,
                              RawSample &out) {
        out.accel_x = detail::parse_le_i16(buf[0], buf[1]);
        out.accel_y = detail::parse_le_i16(buf[2], buf[3]);
        out.accel_z = detail::parse_le_i16(buf[4], buf[5]);
        out.gyro_y  = detail::parse_le_i16(buf[8], buf[9]);
        out.gyro_z  = detail::parse_le_i16(buf[10], buf[11]);
        const int16_t raw_x = detail::parse_le_i16(buf[6], buf[7]);
        out.gyro_x = state.cas_valid
                         ? apply_cas(raw_x, out.gyro_z,
                                     state.cas_factor)
                         : raw_x;
    }

    // ID 照合。電源投入/ソフトリセット直後はブート中で STATUS 値が
    // 返ることがあるため、不一致時は少し待って数回読み直す。
    template <typename Transport>
    static Error check_id(Transport &transport) {
        for (int attempt = 0; attempt < 5; ++attempt) {
            uint8_t id = 0;
            if (!transport.readRegs(reg_chip_id, &id, 1))
                return Error::Transport;
            if (id == chip_id_value) return Error::None;
            if (attempt < 4) transport.delayMs(1);
        }
        return Error::IdentityMismatch;
    }

    template <typename Transport>
    static Error read_init_ok(Transport &transport, bool &init_ok) {
        uint8_t status = 0;
        if (!transport.readRegs(reg_internal_status, &status, 1))
            return Error::Transport;
        init_ok = ((status & 0x0F) == 0x01);
        return Error::None;
    }

    // DeviceError の診断取得 (失敗しても主エラーを変えない)。
    // ERR_REG/EVENT は clear-on-read のため失敗経路でのみ読む。
    template <typename Transport>
    static void capture_diag(Transport &transport, State &state) {
        uint8_t internal = 0, err = 0, event = 0;
        if (!transport.readRegs(reg_internal_status, &internal, 1))
            return;
        if (!transport.readRegs(reg_err_reg, &err, 1)) return;
        if (!transport.readRegs(reg_event, &event, 1)) return;
        state.diag_internal_status = internal;
        state.diag_err_reg = err;
        state.diag_event = event;
        state.diag_valid = true;
    }

    // config 転送 (データシート §4.4)。転送前に必ずソフトリセット
    // して既知状態から始める (前セッションのエラー状態・部分転送
    // 状態への2回目 upload を避ける)。失敗時は診断を取ってから
    // ソフトリセットして1回だけ再試行する。
    template <typename Transport>
    static Error transfer_config(Transport &transport, State &state,
                                 const uint8_t *data, bool progmem) {
        for (int attempt = 0; attempt < 2; ++attempt) {
            if (!transport.writeReg(reg_cmd, 0xB6))
                return Error::Transport;
            transport.delayMs(2);
            const Error id_error = check_id(transport);
            if (id_error != Error::None) return id_error;
            state.transfer_attempted = true;
            if (!transport.writeReg(reg_pwr_conf, 0x00))
                return Error::Transport;
            transport.delayMs(2);  // >= 450us (delay 粒度の余裕込み)
            if (!transport.writeReg(reg_init_ctrl, 0x00))
                return Error::Transport;
            bool transport_failed = false;
            for (uint16_t offset = 0; offset < config_file_bytes;) {
                uint16_t chunk =
                    static_cast<uint16_t>(config_file_bytes - offset);
                if (chunk > ChunkSize) chunk = ChunkSize;
                const uint16_t hw_addr =
                    static_cast<uint16_t>(offset / 2);
                const uint8_t addr_buf[2] = {
                    static_cast<uint8_t>(hw_addr & 0x0F),
                    static_cast<uint8_t>((hw_addr >> 4) & 0xFF)};
                if (!transport.writeRegs(reg_init_addr_0, addr_buf, 2)) {
                    transport_failed = true;
                    break;
                }
                const bool ok =
                    progmem ? transport.writeRegsProgmem(
                                  reg_init_data, data + offset, chunk)
                            : transport.writeRegs(reg_init_data,
                                                  data + offset, chunk);
                if (!ok) {
                    transport_failed = true;
                    break;
                }
                offset = static_cast<uint16_t>(offset + chunk);
            }
            if (transport_failed) return Error::Transport;
            if (!transport.writeReg(reg_init_ctrl, 0x01))
                return Error::Transport;
            transport.delayMs(20);
            // INTERNAL_STATUS をポーリング (上限 20ms + 余裕)。
            // message>=2 は全てエラーとして即失敗扱い。
            bool init_ok = false;
            bool init_err = false;
            for (int i = 0; i < 11; ++i) {
                uint8_t status = 0;
                if (!transport.readRegs(reg_internal_status, &status,
                                        1))
                    return Error::Transport;
                const uint8_t message =
                    static_cast<uint8_t>(status & 0x0F);
                if (message == 0x01) { init_ok = true; break; }
                if (message >= 0x02) { init_err = true; break; }
                transport.delayMs(1);
            }
            if (init_ok) {
                state.config_loaded = true;
                state.last_config = data;
                state.last_config_progmem = progmem;
                state.settings_applied = false;
                return apply_settings_and_cas(transport, state);
            }
            capture_diag(transport, state);
            if (!init_err && attempt == 1) return Error::DeviceError;
            // エラー/タイムアウト: 次ループでソフトリセット再試行
        }
        return Error::DeviceError;
    }

    // レンジ/ODR 設定と測定有効化 (PWR_CTRL=0x0E temp+acc+gyr、
    // PWR_CONF=0x02 fifo_self_wake_up、APS 無効)。
    // wait_gyro=true のときはジャイロ起動 (typ 45ms、fast power-up
    // 時 2ms) を待つ。
    template <typename Transport>
    static Error apply_settings(Transport &transport,
                                const State &state, bool wait_gyro) {
        // APS 有効中はレジスタ書き込み間に 450us 以上のアイドルが
        // 必要なため、最初に APS を落として待ってから設定する。
        if (!transport.writeReg(
                reg_pwr_conf,
                static_cast<uint8_t>(0x02 |
                    (state.fast_power_up ? 0x04 : 0x00))))
            return Error::Transport;
        transport.delayMs(1);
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
        if (wait_gyro)
            transport.delayMs(state.fast_power_up ? 2 : 45);
        return Error::None;
    }
};

// 電源モード切替 (利用者向け)。不正な mode と、filter_perf=1 の
// 型に対する LowPower は引数不正として輸送に触れず false
// (非 sticky、last_error 不変)。Suspend / Configuration 後は
// read() が NotReady (一過性) を返し、Normal / LowPower で再開する。
template <typename Transport, typename Backend>
bool bmi270_set_power(Imu<Transport, Backend> &imu,
                      Bmi270PowerMode mode) {
    static_assert(Backend::chip_id_value == 0x24 &&
                      Backend::reg_pwr_conf == 0x7C,
                  "IMUstream: bmi270_set_power needs a Bmi270 backend");
    if (mode != Bmi270PowerMode::Suspend &&
        mode != Bmi270PowerMode::Configuration &&
        mode != Bmi270PowerMode::LowPower &&
        mode != Bmi270PowerMode::Normal)
        return false;
    if (mode == Bmi270PowerMode::LowPower &&
        (Backend::accel_filter_perf || Backend::gyro_filter_perf))
        return false;
    return imu.with_backend(
        [mode](Transport &transport,
               typename Backend::State &state) -> Error {
            return Backend::set_power(transport, state, mode);
        });
}

// ジャイロ fast power-up (fup_en) の有効/無効。
template <typename Transport, typename Backend>
bool bmi270_set_fast_power_up(Imu<Transport, Backend> &imu,
                              bool enable) {
    static_assert(Backend::chip_id_value == 0x24 &&
                      Backend::reg_pwr_conf == 0x7C,
                  "IMUstream: bmi270_set_fast_power_up needs a "
                  "Bmi270 backend");
    return imu.with_backend(
        [enable](Transport &transport,
                 typename Backend::State &state) -> Error {
            return Backend::set_fast_power_up(transport, state,
                                              enable);
        });
}

// ソフトリセット。成功時は imu.clear() まで行うため、続けて
// imu.begin() で config 再転送から再初期化できる。失敗時は
// sticky fail のまま (clear しない)。
template <typename Transport, typename Backend>
bool bmi270_soft_reset(Imu<Transport, Backend> &imu) {
    static_assert(Backend::chip_id_value == 0x24 &&
                      Backend::reg_pwr_conf == 0x7C,
                  "IMUstream: bmi270_soft_reset needs a Bmi270 backend");
    const bool ok = imu.with_backend(
        [](Transport &transport,
           typename Backend::State &state) -> Error {
            return Backend::soft_reset(transport, state);
        });
    if (ok) imu.clear();
    return ok;
}

} // namespace imustream

#endif // IMUSTREAM_BMI270_H
