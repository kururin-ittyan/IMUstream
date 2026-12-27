// IMUstream.h - IMUstream コア (v0.2.1)
// BMI270 / BNO055 / MPU9xxx / MPU6xxx 系統を統一インターフェースで
// 扱うベース層。C++11 ヘッダオンリー。コアは Arduino / Wirestream
// 非依存。動的確保・仮想関数なし。
// 6原則: Low RAM / Low CPU / High Speed / High Quality / Low Storage /
//        Very Useful
//
// 位置付け: ドメイン層。レジスタ差異はバックエンド型
// (IMUstreamMpu6xxx.h 等) が吸収し、バス駆動は輸送型
// (IMUstreamWirestream.h のアダプタ、ホストではモック) が担う。
// 未使用バックエンドは include しなければ 0 バイト。
//
// 輸送概念 (Transport): 以下のメソッド集合を持つ小さな型。
//   bool writeReg(uint8_t reg, uint8_t value);
//   bool readRegs(uint8_t reg, uint8_t *buf, uint8_t len);
//       // reg から len バイトを一括読み (バースト)。成功で true。
//       // 失敗時は buf の内容を保証しない。
// バックエンドによっては以下の追加メソッドも要求する (要求する
// バックエンドのヘッダ冒頭に明記する。使わないバックエンドでは
// 実装不要で、コードにも乗らない):
//   bool writeRegs(uint8_t reg, const uint8_t *buf, uint16_t len);
//       // バースト書き込み (BMI270 の config 分割転送等)
//   bool writeRegsProgmem(uint8_t reg, const uint8_t *buf,
//                         uint16_t len);
//       // PROGMEM 上のデータのバースト書き込み (AVR では pgm 読み、
//       // PROGMEM が通常メモリの環境では通常読みでよい)
//   void delayMs(uint16_t ms);
//       // 必須待ち時間 (BNO055 のモード遷移、AK8975 の単発測定等)。
//       // 契約: 指定 ms 以上待つこと (下回って戻らない)。
//       // Arduino の delay への依存をコア/バックエンドに入れず、
//       // 輸送側 (アダプタ) が吸収するための抽象。
// 状態 (good/fail) は輸送ではなく Imu 側が持つ。輸送は成否だけを
// 返す (Wirestream の Status のような詳細はアダプタ側に保持してよい)。
//
// バックエンド概念 (Backend): 以下の静的メソッド・定数・型を持つ型。
//   struct State;  // バックエンド固有の保持状態 (無ければ空構造体)
//   static Error begin(Transport &, State &);
//   static Error readSample(Transport &, State &, RawSample &);
//   static const int32_t accel_lsb_per_g;
//   static const int32_t gyro_lsb_per_dps_x1000;
//   static float temperature_c(int16_t raw);  // opt-in 換算用
// 任意 (opt-in 拡張。使う場合のみ実装すればよい):
//   static Error beginWithConfig(Transport &, State &,
//                                const uint8_t *data, uint16_t len,
//                                bool progmem);   // BMI270
//   static Error readExtension(Transport &, State &, Sample &);
//       // バックエンド固有サンプル (磁気、フュージョン出力等)。
//       // Sample 型ごとにオーバーロードする。
// レンジ・モード等はテンプレート引数 = コンパイル時定数。不正値は
// static_assert で拒否する。
//
// 状態語彙は RAMstream / ROMstream と統一する:
// - good / fail、失敗は sticky。fail の間 begin() / read() / >> は
//   輸送に触れず false を返す (連続失敗時にバスを叩き続けない)。
// - clear() は状態をリセットし begun も落とす。センサー設定は
//   変えない。回復は clear() → begin() の明示的な再試行で行う
//   (clear() 後の begin() なし読みは NotBegun。電源断・再投入を
//   挟んだ未初期化デバイスの値を正常として返さないため)。
// - 例外: NotReady / Overflow は一過性
//   (データ未準備・そのサンプルだけ不正) なので sticky にしない。
//   false を返し last_error() に理由を残すが、状態は good のまま。
// - eof は IMU には意味を持たないため使わない (語彙だけ共通)。
#ifndef IMUSTREAM_H
#define IMUSTREAM_H

// AVR の avr-gcc には C++ 標準ヘッダ (<cstdint> 等) が無いため
// C ヘッダを使う
#include <stddef.h>
#include <stdint.h>

#define IMUSTREAM_VERSION "0.2.1"
#define IMUSTREAM_VERSION_MAJOR 0
#define IMUSTREAM_VERSION_MINOR 2
#define IMUSTREAM_VERSION_PATCH 1

namespace imustream {

// 状態ビット (RAMstream / ROMstream と共通の語彙)
enum StateBits {
    goodbit = 0,
    eofbit  = 1 << 0,  // IMUstream では使わない
    failbit = 1 << 1
};

// 失敗の内訳。通信失敗と「想定と違うデバイス」を区別できることが要点
// (配線・アドレス違いとセンサー違いでは対処が違うため)。
enum class Error : uint8_t {
    None,              // 成功
    Transport,         // 輸送失敗 (NACK / タイムアウト等)
    IdentityMismatch,  // 識別レジスタが想定と違う
    NotBegun,          // begin() 成功前に read() した
    DeviceError,       // デバイス自身がエラーを報告
                       // (BMI270 内部ステータス異常等)
    NotReady,          // データ未準備 (一過性。readExtension のみ
                       // sticky にしない)
    Overflow           // そのサンプルが範囲外で不正 (磁気 HOFL 等。
                       // 一過性。readExtension のみ sticky にしない)
};

// 共通サンプル (生値)。必要な軸だけを保持し、姿勢角やクォータニオン、
// 磁気は持たない (それらはバックエンド固有の opt-in 拡張型。
// 未使用データは 0 バイト)。
// 温度を持たない/読まない構成では temp は 0 とし、換算も使わないこと。
struct RawSample {
    int16_t accel_x;
    int16_t accel_y;
    int16_t accel_z;
    int16_t gyro_x;
    int16_t gyro_y;
    int16_t gyro_z;
    int16_t temp;
};

// 物理量サンプル (opt-in 換算の出力)。float を使うため、換算関数を
// 呼ばなければサイズに乗らない。
struct PhysicalSample {
    float accel_x_g;
    float accel_y_g;
    float accel_z_g;
    float gyro_x_dps;
    float gyro_y_dps;
    float gyro_z_dps;
    float temp_c;
};

namespace detail {
// 符号付き16bitの解析。符号拡張は実装定義に寄せず明示的に行う。
inline int16_t parse_be_i16(uint8_t hi, uint8_t lo) {
    const uint16_t bits =
        static_cast<uint16_t>((static_cast<uint16_t>(hi) << 8) | lo);
    return (bits & 0x8000)
               ? static_cast<int16_t>(static_cast<int32_t>(bits) - 0x10000)
               : static_cast<int16_t>(bits);
}
inline int16_t parse_le_i16(uint8_t lo, uint8_t hi) {
    return parse_be_i16(hi, lo);
}
} // namespace detail

// IMU 1個。輸送の寿命はユーザーが握る (参照保持のみ)。
// バックエンド状態 (Backend::State) はここに保持する
// (例: MPU9xxx の磁気感度調整値。状態不要なバックエンドでは
// 空構造体で実質 1 バイト)。
template <typename Transport, typename Backend>
class Imu {
public:
    explicit Imu(Transport &transport)
        : transport_(transport),
          backend_state_(),
          state_(goodbit),
          last_error_(Error::None),
          begun_(false) {}
    // 状態の二重管理を防ぐためコピー/ムーブ不可
    Imu(const Imu &) = delete;
    Imu &operator=(const Imu &) = delete;

    uint8_t state() const { return state_; }
    bool good() const { return state_ == goodbit; }
    bool fail() const { return (state_ & failbit) != 0; }
    explicit operator bool() const { return good(); }
    bool operator!() const { return !good(); }
    Error last_error() const { return last_error_; }
    bool begun() const { return begun_; }
    // バックエンド状態の読み取り専用アクセス (診断情報・補正係数等)
    const typename Backend::State &backend_state() const {
        return backend_state_;
    }

    // opt-in 拡張ヘッダ用: 輸送とバックエンド状態へのアクセスを
    // sticky / NotBegun / 一過性エラーの意味論付きで貸し出す。
    // f は Error f(Transport &, Backend::State &) の形。
    // 使わなければサイズに乗らない。
    template <typename F>
    bool with_backend(F f) {
        if (!good()) return false;
        if (!begun_) {
            set_fail(Error::NotBegun);
            return false;
        }
        const Error error = f(transport_, backend_state_);
        if (error != Error::None) {
            if (error == Error::NotReady || error == Error::Overflow) {
                last_error_ = error;
                return false;
            }
            set_fail(error);
            return false;
        }
        last_error_ = Error::None;
        return true;
    }

    // clear(): 状態をリセットし begun も落とす。センサー設定は
    // 変えない。回復は clear() の後に begin() を再試行する
    // (begin 済みでも再初期化してよい。冪等な初期化をバックエンドに
    // 要求する)。
    void clear() {
        state_ = goodbit;
        last_error_ = Error::None;
        begun_ = false;
    }

    // 識別照合と初期化。成功で true。fail 中は何もせず false (sticky)。
    bool begin() {
        if (!good()) return false;
        const Error error = Backend::begin(transport_, backend_state_);
        if (error != Error::None) {
            set_fail(error);
            begun_ = false;
            return false;
        }
        begun_ = true;
        last_error_ = Error::None;
        return true;
    }

    // config データ付き初期化 (BMI270 の config blob 等、opt-in)。
    // data/len は利用者が用意する。progmem=true なら PROGMEM 上の
    // データとして輸送へ渡す (AVR)。対応しないバックエンドで呼ぶと
    // コンパイルエラーになる (意図的。依存を隠さない)。
    bool beginWithConfig(const uint8_t *data, uint16_t len,
                         bool progmem) {
        if (!good()) return false;
        const Error error = Backend::beginWithConfig(
            transport_, backend_state_, data, len, progmem);
        if (error != Error::None) {
            set_fail(error);
            begun_ = false;
            return false;
        }
        begun_ = true;
        last_error_ = Error::None;
        return true;
    }

    // 生値サンプルを1件読む。成功で true。失敗時は out を変更しない。
    // fail 中・begin 前は輸送に触れず false (sticky / NotBegun)。
    bool read(RawSample &out) {
        if (!good()) return false;
        if (!begun_) {
            set_fail(Error::NotBegun);
            return false;
        }
        RawSample sample = RawSample();
        const Error error =
            Backend::readSample(transport_, backend_state_, sample);
        if (error != Error::None) {
            if (error == Error::NotReady || error == Error::Overflow) {
                last_error_ = error;
                return false;
            }
            set_fail(error);
            return false;
        }
        out = sample;
        last_error_ = Error::None;
        return true;
    }

    // バックエンド固有の拡張サンプルを読む (磁気、フュージョン等)。
    // 失敗時は out を変更しない。NotReady / Overflow は一過性として
    // sticky にしない (false + last_error のみ)。それ以外は sticky。
    template <typename Sample>
    bool readExtension(Sample &out) {
        if (!good()) return false;
        if (!begun_) {
            set_fail(Error::NotBegun);
            return false;
        }
        Sample sample = Sample();
        const Error error =
            Backend::readExtension(transport_, backend_state_, sample);
        if (error != Error::None) {
            if (error == Error::NotReady || error == Error::Overflow) {
                last_error_ = error;
                return false;
            }
            set_fail(error);
            return false;
        }
        out = sample;
        last_error_ = Error::None;
        return true;
    }

    // ストリーム演算子。成否は good()/fail()/last_error() で確認する。
    Imu &operator>>(RawSample &out) {
        read(out);
        return *this;
    }

    // 生値→物理量換算 (opt-in)。呼ばなければ float コードは乗らない。
    static void to_physical(const RawSample &raw, PhysicalSample &out) {
        const float accel_scale =
            1.0f / static_cast<float>(Backend::accel_lsb_per_g);
        const float gyro_scale =
            1000.0f / static_cast<float>(Backend::gyro_lsb_per_dps_x1000);
        out.accel_x_g = raw.accel_x * accel_scale;
        out.accel_y_g = raw.accel_y * accel_scale;
        out.accel_z_g = raw.accel_z * accel_scale;
        out.gyro_x_dps = raw.gyro_x * gyro_scale;
        out.gyro_y_dps = raw.gyro_y * gyro_scale;
        out.gyro_z_dps = raw.gyro_z * gyro_scale;
        out.temp_c = Backend::temperature_c(raw.temp);
    }

private:
    void set_fail(Error error) {
        state_ = static_cast<uint8_t>(state_ | failbit);
        last_error_ = error;
    }

    Transport &transport_;
    typename Backend::State backend_state_;
    uint8_t state_;
    Error last_error_;
    bool begun_;
};

} // namespace imustream

#endif // IMUSTREAM_H
