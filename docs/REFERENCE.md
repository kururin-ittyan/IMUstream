# IMUstream 使い方リファレンス

[English](REFERENCE.en.md) | 日本語

対象バージョン: v0.2.1（`IMUSTREAM_VERSION`）。
**実機未検証**です。検証範囲はホストテスト（モック輸送）と
実コンパイル（Arduino Nano / CI で XIAO ESP32-S3）までで、
実センサーでの動作確認はまだ行われていません。実機で使う場合は
[実機確認の要点](#実機確認の要点)を先に読んでください。

## 目次

- [インストール](#インストール)
- [対応センサー・ボード・配線](#対応センサー・ボード・配線)
- [基本の流れ](#基本の流れ)
- [最小スケッチ（4系統）](#最小スケッチ4系統)
- [コア API](#コア-api)
- [状態・エラー・回復](#状態・エラー・回復)
- [物理量換算](#物理量換算)
- [型パラメータ一覧](#型パラメータ一覧)
- [MPU6xxx](#mpu6xxx)
- [MPU9xxx（磁気拡張）](#mpu9xxx磁気拡張)
- [BNO055（フュージョン・磁気拡張）](#bno055フュージョン・磁気拡張)
- [BMI270](#bmi270)
- [BMI270 拡張: 診断・電源](#bmi270-拡張-診断・電源)
- [BMI270 拡張: FIFO と割り込み](#bmi270-拡張-fifo-と割り込み)
- [BMI270 拡張: 特徴エンジン](#bmi270-拡張-特徴エンジン)
- [BMI270 拡張: AUX](#bmi270-拡張-aux)
- [BMI270 拡張: 校正・自己診断・NVM](#bmi270-拡張-校正・自己診断・nvm)
- [BMI270 拡張: SPI](#bmi270-拡張-spi)
- [独自輸送の実装](#独自輸送の実装)
- [実機確認の要点](#実機確認の要点)
- [やらないこと](#やらないこと)
- [ライセンス](#ライセンス)

## インストール

### Arduino ライブラリマネージャ

ライブラリマネージャで `IMUstream` を検索してインストールすると、
依存ライブラリ [Wirestream](https://github.com/kururin-ittyan/Wirestream)
も一緒に入ります。同梱の輸送アダプタと全ての例スケッチは
Wirestream 前提です。

### 手動

1. [IMUstream](https://github.com/kururin-ittyan/IMUstream) と
   [Wirestream](https://github.com/kururin-ittyan/Wirestream) を
   Arduino の libraries フォルダへ置く（ZIP 展開でも可）。
2. スケッチで必要なヘッダだけを include する。

コア（`IMUstream.h`）とバックエンドは Arduino / Wirestream に
依存しません。独自輸送を実装すれば Wirestream なしでも使えます
（[独自輸送の実装](#独自輸送の実装)）。

## 対応センサー・ボード・配線

| 系統 | ヘッダ | 対象デバイス | I2C アドレス |
| :--- | :--- | :--- | :--- |
| MPU6xxx | `IMUstreamMpu6xxx.h` | MPU-6000 / 6050、MPU-6500、MPU-6886 | 0x68 / 0x69（AD0 ピン） |
| MPU9xxx | `IMUstreamMpu9xxx.h` | MPU-9150（AK8975）、MPU-9250（AK8963）、MPU-9255（二次資料） | 本体 0x68 / 0x69 + 磁気 0x0C 固定 |
| BMI270 | `IMUstreamBmi270.h` | BMI270 | 0x68 / 0x69（SDO ピン） |
| BNO055 | `IMUstreamBno055.h` | BNO055（フュージョン内蔵） | 0x28 / 0x29（COM3 ピン） |

- アドレスはバックエンドではなく輸送側の型
  （Wirestream の `Device<Addr7<...>>`）で決めます。
- 配線は SDA / SCL をボードの I2C ピンへ。プルアップ抵抗は
  モジュール側に無い場合に用意してください。
- BNO055 の COM3 が未接続の場合、内部プルアップでアドレスは
  0x29 側になります。BNO055 は I2C クロックストレッチを使うため、
  Wirestream のタイムアウトはストレッチを許容する長さに
  してください。
- MPU9xxx の磁気は I2C バイパス方式で主バスに 0x0C で現れます。
  同一バスに MPU9xxx を2個載せて両方バイパス有効化すると
  衝突します。
- 実コンパイル確認済みは AVR（Arduino Nano）。ESP32
  （XIAO ESP32-S3）は CI 対象です。それ以外のアーキテクチャは
  未検証です（`library.properties` の `architectures=avr,esp32`）。

未使用バックエンド・拡張は include しなければ 0 バイトです。

## 基本の流れ

1. バスを初期化する（`Bus::begin()`。利用側の責務）。
2. `imu.begin()` で識別照合と初期化を行う。本体の識別レジスタが
   想定と違う場合、設定は一切書きません。ただし MPU9xxx の
   磁気照合失敗時は、本体設定と I2C バイパス有効化が済んだ
   状態で失敗します。
3. `imu.read(raw)` で生値サンプルを読む。物理量が要る場合だけ
   `Imu::to_physical(raw, phys)` で換算します（opt-in。
   呼ばなければ float コードはサイズに乗りません）。
4. 磁気・フュージョン等の系統固有データは
   `imu.readExtension(sample)` で読みます。
5. 失敗したら `imu.last_error()` で内訳を確認し、
   `imu.clear()` → `imu.begin()` で回復します。

レンジ・モード・ODR 等は全てテンプレート引数＝コンパイル時
定数です。実行時に変更する API はありません。不正な値は
`static_assert` でコンパイル時に拒否されます。

## 最小スケッチ（4系統）

完全な例は `examples/` の Mpu6xxxBasic / Mpu9xxxBasic /
Bmi270Basic / Bno055Basic を参照してください。以下は型構成と
要点の抜粋です。include 順序（Wirestream → コア → バックエンド →
アダプタ）が重要です。

### MPU-6050（MPU6xxx）

```cpp
#include <Wirestream.h>
#include <IMUstream.h>
#include <IMUstreamMpu6xxx.h>
#include <IMUstreamWirestream.h>

typedef wirestream::Bus<400000> Bus;
typedef wirestream::Device<wirestream::Addr7<0x68>,
                           wirestream::DefaultTraits, Bus> Device;
typedef imustream::WirestreamTransport<Device> Transport;
typedef imustream::Mpu6050<2, 250> Backend;  // ±2g、±250 dps
typedef imustream::Imu<Transport, Backend> Imu;

static Transport transport;
static Imu imu(transport);

void setup() {
    Bus::begin();
    if (!imu.begin()) {
        // imu.last_error()、transport.last_status で内訳確認
    }
}
void loop() {
    imustream::RawSample raw;
    imu >> raw;                 // ストリーム演算子でも読める
    if (imu) {
        imustream::PhysicalSample phys;
        Imu::to_physical(raw, phys);  // g / deg/s / degC
    } else {
        imu.clear();
        imu.begin();            // 回復は clear() → begin()
    }
}
```

MPU-6500 / 6886 は `imustream::Mpu6xxx<imustream::Mpu6Chip::Mpu6500>`
のようにチップを明示します（別名型は `Mpu6050` のみ）。

### MPU-9250（MPU9xxx、磁気付き）

本体用と磁気用（0x0C）の2つの輸送を `Mpu9xxxTransport` で
束ねます。

```cpp
#include <Wirestream.h>
#include <IMUstream.h>
#include <IMUstreamMpu9xxx.h>
#include <IMUstreamWirestream.h>

typedef wirestream::Bus<400000> Bus;
typedef wirestream::Device<wirestream::Addr7<0x68>,
                           wirestream::DefaultTraits, Bus> MainDevice;
typedef wirestream::Device<wirestream::Addr7<0x0C>,
                           wirestream::DefaultTraits, Bus> MagDevice;
typedef imustream::WirestreamTransport<MainDevice> MainTransport;
typedef imustream::WirestreamTransport<MagDevice> MagTransport;
typedef imustream::Mpu9xxxTransport<MainTransport, MagTransport>
    Transport;
typedef imustream::Mpu9xxx<imustream::Mpu9Chip::Mpu9250, 2, 250, 100>
    Backend;  // ±2g、±250 dps、磁気 100Hz
typedef imustream::Imu<Transport, Backend> Imu;

static MainTransport main_transport;
static MagTransport mag_transport;
static Transport transport(main_transport, mag_transport);
static Imu imu(transport);
// setup: Bus::begin(); imu.begin();
// loop:  imu.read(raw); imu.readExtension(mag);
```

### BMI270

config file（8192バイト）は同梱されているので、`begin()` だけで
初期化できます（[BMI270](#bmi270)）。

```cpp
#include <Wirestream.h>
#include <IMUstream.h>
#include <IMUstreamBmi270.h>
#include <IMUstreamWirestream.h>

typedef wirestream::Bus<400000> Bus;
typedef wirestream::Device<wirestream::Addr7<0x68>,
                           wirestream::DefaultTraits, Bus> Device;
typedef imustream::WirestreamTransport<Device> Transport;
typedef imustream::Bmi270<2, 2000, 100, 200> Backend;
// ±2g、±2000 dps、加速度 100Hz、ジャイロ 200Hz
typedef imustream::Imu<Transport, Backend> Imu;

static Transport transport;
static Imu imu(transport);
// setup: Bus::begin(); imu.begin();  // config 自動転送
// loop:  imu.read(raw);
```

### BNO055（NDOF フュージョン）

電源投入直後は起動に約400msかかるため、`begin()` 失敗時は
`clear()` して再試行してください。

```cpp
#include <Wirestream.h>
#include <IMUstream.h>
#include <IMUstreamBno055.h>
#include <IMUstreamWirestream.h>

typedef wirestream::Bus<400000> Bus;
typedef wirestream::Device<wirestream::Addr7<0x28>,
                           wirestream::DefaultTraits, Bus> Device;
typedef imustream::WirestreamTransport<Device> Transport;
typedef imustream::Bno055<imustream::Bno055Mode::Ndof> Backend;
typedef imustream::Imu<Transport, Backend> Imu;

static Transport transport;
static Imu imu(transport);
// setup: Bus::begin();
//        for (int i = 0; i < 10 && !imu.begin(); ++i) {
//            if (i < 9) { imu.clear(); delay(100); }
//        }
// loop:  imustream::Bno055FusionSample fusion;
//        imu.readExtension(fusion);
//        Backend::fusion_to_physical(fusion, phys);
```

## コア API

全て `namespace imustream` 内です。

### `Imu<Transport, Backend>`

IMU 1個を表します。輸送の寿命は利用者が握り、`Imu` は参照だけを
保持します。コピー/ムーブは禁止です（状態の二重管理防止）。
同一デバイスに複数の `Imu` オブジェクトを併用しないでください。

| メソッド | 意味 |
| :--- | :--- |
| `explicit Imu(Transport&)` | 輸送を束ねる。バス初期化は別途利用側 |
| `bool begin()` | 識別照合と初期化。成功で true。fail 中は何もせず false |
| `bool beginWithConfig(const uint8_t* data, uint16_t len, bool progmem)` | config データ付き初期化（BMI270 のみ。対応しないバックエンドではコンパイルエラー） |
| `bool read(RawSample& out)` | 生値サンプルを1件読む。失敗時は `out` を変更しない |
| `bool readExtension(Sample& out)` | 系統固有の拡張サンプルを読む。失敗時は `out` を変更しない |
| `Imu& operator>>(RawSample& out)` | `read()` のストリーム演算子版。成否は `good()` 等で確認 |
| `void clear()` | 状態をリセットし begun も落とす。センサー設定は変えない |
| `bool good() / fail()` | 状態確認 |
| `explicit operator bool() / operator!()` | `good()` と同じ |
| `Error last_error() const` | 直近の失敗の内訳。成功時に `Error::None` へ戻る |
| `bool begun() const` | `begin()` 成功済みか |
| `uint8_t state() const` | 状態ビット（`goodbit` / `failbit`） |
| `const Backend::State& backend_state() const` | バックエンド状態の読み取り専用アクセス（診断・補正係数等） |
| `static void to_physical(const RawSample&, PhysicalSample&)` | 生値→物理量換算（opt-in） |

### サンプル型

```cpp
struct RawSample {          // 生値。全て int16_t
    int16_t accel_x, accel_y, accel_z;
    int16_t gyro_x, gyro_y, gyro_z;
    int16_t temp;
};
struct PhysicalSample {     // 物理量。全て float
    float accel_x_g, accel_y_g, accel_z_g;      // g
    float gyro_x_dps, gyro_y_dps, gyro_z_dps;   // deg/s
    float temp_c;                               // degC
};
```

温度を持たない/読まない構成では `temp` は 0 で、換算も使わない
でください。BMI270 のジャイロ X は GYR_CAS 補正済みの値です
（[BMI270](#bmi270)）。

### バージョン定数

`IMUSTREAM_VERSION`（文字列）、`IMUSTREAM_VERSION_MAJOR` /
`_MINOR` / `_PATCH`。

## 状態・エラー・回復

- 失敗は **sticky** です。`fail` の間 `begin()` / `read()` /
  `readExtension()` / `>>` は輸送に触れず false を返します
  （連続失敗時にバスを叩き続けないため）。
- 回復は `clear()` → `begin()` の明示的な再試行です。
  `clear()` は begun も落とすので、begin なしの読みは
  `Error::NotBegun` になります（電源断を挟んだ未初期化
  デバイスの値を正常として返さないため）。
- 例外: `Error::NotReady`（データ未準備）と
  `Error::Overflow`（そのサンプルだけ不正）は一過性のため
  sticky にしません。false を返し `last_error()` に理由を
  残しますが、状態は good のままなので、そのまま再試行できます。
- BMI270 拡張の引数不正は、輸送に触れず false を返し、sticky にも
  `last_error()` 変更もしない形に統一されています（呼び出し側の
  取り違えで再初期化を強制しないため）。

### `Error` 一覧

| 値 | 意味 | 対処の目安 |
| :--- | :--- | :--- |
| `None` | 成功 | — |
| `Transport` | 輸送失敗（NACK / タイムアウト等） | 配線・アドレス・プルアップ・バス速度。Wirestream 利用時は `transport.last_status` に詳細 |
| `IdentityMismatch` | 識別レジスタが想定と違う | センサー種別・チップ選択・アドレスの取り違え。MPU9xxx の磁気照合失敗時は本体設定が書かれている場合がある |
| `NotBegun` | `begin()` 成功前に読んだ | `clear()` → `begin()` |
| `DeviceError` | デバイス自身がエラーを報告 | BMI270 は `backend_state()` の `diag_*`、BNO055 は SYS_ERR 等。`clear()` → `begin()` |
| `NotReady` | データ未準備（一過性） | そのままポーリング再試行 |
| `Overflow` | そのサンプルが範囲外で不正（一過性、磁気 HOFL 等） | 次のサンプルを待つ |

## 物理量換算

`Imu::to_physical(raw, phys)` はバックエンドのコンパイル時定数
`accel_lsb_per_g` / `gyro_lsb_per_dps_x1000` と
`temperature_c(raw)` で換算します。呼ばなければ float コードは
サイズに乗りません。

系統固有の換算は各バックエンドの静的関数です。

- MPU9xxx: `Backend::mag_to_physical(mag, mphys)`（µT）
- BNO055: `Backend::fusion_to_physical(fusion, phys)`、
  `Backend::mag_to_physical(mag, mphys)`（µT）
- BMI270: `Backend::temperature_valid(raw)` /
  `temperature_c(raw)`（無効値は NaN）、
  `Backend::sensor_time_us(ticks)`


## 型パラメータ一覧

### `Mpu6xxx<Chip, AccelRangeG, GyroRangeDps>`

| パラメータ | 既定値 | 許容値 |
| :--- | :--- | :--- |
| `Chip`（`Mpu6Chip`） | `Mpu6050` | `Mpu6050`（6000 も同一扱い）/ `Mpu6500` / `Mpu6886` |
| `AccelRangeG` | 2 | 2 / 4 / 8 / 16 |
| `GyroRangeDps` | 250 | 250 / 500 / 1000 / 2000 |

別名: `Mpu6050<AccelRangeG, GyroRangeDps>`。

### `Mpu9xxx<Chip, AccelRangeG, GyroRangeDps, MagRateHz>`

| パラメータ | 既定値 | 許容値 |
| :--- | :--- | :--- |
| `Chip`（`Mpu9Chip`） | `Mpu9250` | `Mpu9150` / `Mpu9250` / `Mpu9255` |
| `AccelRangeG` | 2 | 2 / 4 / 8 / 16 |
| `GyroRangeDps` | 250 | 250 / 500 / 1000 / 2000 |
| `MagRateHz` | 100 | 8 / 100（AK8963 連続測定レート。AK8975 では無視されるが不正値は拒否） |

### `Bno055<Mode, AccelRangeG, GyroRangeDps>`

| パラメータ | 既定値 | 許容値 |
| :--- | :--- | :--- |
| `Mode`（`Bno055Mode`） | `Ndof` | 下表 |
| `AccelRangeG` | 4 | 2 / 4 / 8 / 16 |
| `GyroRangeDps` | 2000 | 125 / 250 / 500 / 1000 / 2000 |

フュージョンモード（`Imu` / `Compass` / `M4g` / `NdofFmcOff` /
`Ndof`）ではレンジが自動制御され実効値は ±4g / 2000 dps 固定
のため、それ以外の指定はコンパイル拒否されます。

`Bno055Mode`: `AccOnly` / `MagOnly` / `GyroOnly` / `AccMag` /
`AccGyro` / `MagGyro` / `Amg`（生値3センサー、フュージョンなし）/
`Imu`（加速度+ジャイロ）/ `Compass`・`M4g`（加速度+磁気）/
`NdofFmcOff`・`Ndof`（9軸フュージョン）。

### `Bmi270<...>`

```cpp
template <int AccelRangeG = 2, int GyroRangeDps = 2000,
          int AccelOdrHz = 100, int GyroOdrHz = 200,
          int ChunkSize = 32,
          bool AccelFilterPerf = true, int AccelBwp = 2,
          bool GyroFilterPerf = true, bool GyroNoisePerf = false,
          int GyroBwp = 2, typename ConfigTag = /* 自動 */>
struct Bmi270;
```

| パラメータ | 既定値 | 許容値・条件 |
| :--- | :--- | :--- |
| `AccelRangeG` | 2 | 2 / 4 / 8 / 16 |
| `GyroRangeDps` | 2000 | 125 / 250 / 500 / 1000 / 2000 |
| `AccelOdrHz` | 100 | 25 / 50 / 100 / 200 / 400 / 800 / 1600（25Hz 未満は未公開） |
| `GyroOdrHz` | 200 | 25 / 50 / 100 / 200 / 400 / 800 / 1600 / 3200 |
| `ChunkSize` | 32 | config 分割転送の1回分。偶数、2..256 |
| `AccelFilterPerf` | true | true=性能最適、false=電力最適（平均化） |
| `AccelBwp` | 2 | 性能最適時 0..3（0=OSR4、1=OSR2、2=normal、3=CIC）。電力最適時 0..7（平均サンプル数 2^AccelBwp）。電力最適では `(1<<AccelBwp) * AccelOdrHz <= 1600` が必須 |
| `GyroFilterPerf` | true | false（低電力）時は `GyroOdrHz <= 100` が必須 |
| `GyroNoisePerf` | false | ジャイロ noise_perf ビット |
| `GyroBwp` | 2 | 0=OSR4、1=OSR2、2=normal |
| `ConfigTag` | 自動 | 通常は指定しない。opt-out マクロ状態を型に含めるためのもの |

## MPU6xxx

- `begin()` は WHO_AM_I 照合（6050系 0x68 / 6500 0x70 /
  6886 0x19。不一致なら設定を一切書かず `IdentityMismatch`）→
  6886 固有初期化 → スリープ解除 → 100ms 起動待ち →
  残留状態の正規化（軸スタンバイ・DLPF・分周・FIFO・割り込み等）
  → レンジ設定、の順です。MCU のみ再起動してセンサー電源が
  残る構成でも既知状態へ収束します（ユーザオフセット等の
  前回設定は消しません）。
- DLPF は既定のまま（広帯域・ジャイロ 8kHz 出力）です。
  ポーリング読みではノイズとエイリアシングに注意してください。
  DRDY による鮮度保証はありません。
- 温度換算はチップ別です（6050系 `raw/340+36.53`、
  6500 `raw/333.87+21`、6886 `raw/326.8+25`）。
- 拡張サンプル（`readExtension`）はありません。
- 割り込み・DMP・FIFO・キャリブレーションは範囲外です。
- 6500 / 6886 のバースト読み同一サンプリング時刻保証は
  原典に明文が無く未確認です。

## MPU9xxx（磁気拡張）

- `begin()` は本体照合 → 6軸設定（MPU6xxx と同じ手順）→
  I2C バイパス有効化 → 磁気 WIA 照合（0x48）→ ASA 感度調整値
  読み取り → AK8963 の測定モード設定まで行います。
  **磁気初期化まで必須で、磁気が居ないと6軸も開けません。**
  磁気が不要な場合は MPU6xxx 系統として使ってください
  （ただし 9250 は WHO_AM_I が 6500 と違うため、そのままでは
  使えません）。
- 9255 の WHO_AM_I 0x73 は二次資料のみで、9250 として扱います。
  9150 の WHO_AM_I は 6050 と区別できません。

### `MagSample` / `MagPhysicalSample`

```cpp
struct MagSample {              // ASA 感度調整適用済みの生値
    int16_t x, y, z;
    bool data_skipped;          // 前回読みの間にサンプルが捨てられた
};
struct MagPhysicalSample { float x_ut, y_ut, z_ut; };  // µT
```

- `imu.readExtension(mag)` で読みます。換算は
  `Backend::mag_to_physical(mag, mphys)`
  （AK8963 0.15 µT/LSB、AK8975 0.3 µT/LSB）。
- 磁気軸は磁気ダイ座標系で、加速度/ジャイロ軸と一致しません
  （9250 では mag X = accel Y、mag Y = accel X、
  mag Z = −accel Z とされます）。軸変換はしないので、姿勢推定へ
  入れる場合は利用側で変換してください。9150 の対応は未確認です。
- AK8963 は DRDY が立っていないと `NotReady`（一過性）を返し、
  データには触れません。HOFL（磁気オーバーフロー）は
  `Overflow`（一過性）です。
- AK8975（9150）は単発測定を毎回起動し、最大約20ms
  ブロックします。タイムアウト時は `NotReady` です。

## BNO055（フュージョン・磁気拡張）

- 単位は mg / deg/s / deg / degC に固定です。加速度
  1 LSB = 1 mg、ジャイロ 16 LSB/(deg/s)、オイラー角
  16 LSB/deg、温度 1 LSB = 1 degC。方位は heading 0〜360deg、
  roll ±90deg、pitch ±180deg です。
- `begin()` は ID 応答を最大約500msポーリングし、CONFIG モードで
  単位・電源・ページ1レンジを設定してから動作モードへ移ります。
  設定の読み戻し検証と SYS_ERR 確認を行います。ページ1で
  失敗しても次回 `begin()` がページを戻して再試行できます。
- 軸リマップ・温度ソースは既定値へ正規化しますが、
  オフセット/キャリブレーション値と外部水晶選択は触りません。
- フュージョン時の加速度/ジャイロレジスタはオフセット補正済みの
  値で、厳密な生値ではありません。
- モードにより無効なセンサーの値が 0 か前回値保持かは
  データシートに明記が無く未確認です。温度ソースは加速度のため、
  加速度無効モードでは温度が更新されない可能性があります。

### `Bno055FusionSample` / `Bno055FusionPhysical`

```cpp
struct Bno055FusionSample {     // 生値
    int16_t quat_w, quat_x, quat_y, quat_z;        // 16384 = 1.0
    int16_t euler_heading, euler_roll, euler_pitch; // 16 LSB/deg
    int16_t linear_accel_x, linear_accel_y, linear_accel_z; // mg
    int16_t gravity_x, gravity_y, gravity_z;       // mg
    uint8_t calib_stat;  // [7:6]sys [5:4]gyro [3:2]accel [1:0]mag
};
struct Bno055FusionPhysical {   // 換算済み
    float quat_w, quat_x, quat_y, quat_z;
    float heading_deg, roll_deg, pitch_deg;
    float linear_accel_x_g, linear_accel_y_g, linear_accel_z_g;
    float gravity_x_g, gravity_y_g, gravity_z_g;
    uint8_t calib_sys, calib_gyro, calib_accel, calib_mag; // 各 0-3
};
```

`imu.readExtension(fusion)` で読み、
`Backend::fusion_to_physical(fusion, phys)` で換算します。
非フュージョンモードで呼ぶとコンパイルエラーになります。

### `Bno055MagSample` / `Bno055MagPhysical`

```cpp
struct Bno055MagSample { int16_t x, y, z; };        // 16 LSB/µT
struct Bno055MagPhysical { float x_ut, y_ut, z_ut; };
```

`imu.readExtension(mag)` で読み、
`Backend::mag_to_physical(mag, mphys)` で換算します。

## BMI270

### config file 同梱と無設定初期化

BMI270 は電源投入・ソフトリセットのたびに 8192バイトの
config file 転送が必須で、転送前は測定できません。公式
BMI270_SensorAPI（BSD-3-Clause）の `bmi270_config_file` を
同梱しているので、利用者は何も用意せず `imu.begin()` だけで
初期化できます。

- Flash 代償は +8192バイト実体1コピーで、BMI270 の `begin()` を
  使う場合のみ乗ります。複数 TU・異なる `Bmi270<...>` 型で
  使っても1コピーだけリンクされます。AVR では PROGMEM 配置で
  RAM 消費はありません。
- 転送要否は実デバイスの INTERNAL_STATUS で判定するため、
  センサーだけ電源断した場合も MCU だけ再起動した場合も、
  同じ `Imu` オブジェクトの `clear()` → `begin()` で収束します。
  初期化失敗時はソフトリセットして1回再試行します。
- `DeviceError` 時は `imu.backend_state()` の `diag_*` に
  INTERNAL_STATUS / ERR_REG / EVENT の診断が残る場合があります
  （`diag_valid` で確認）。

### opt-out（自前 blob）

Flash を避ける場合は、`IMUstreamBmi270.h` の include 前に
定義します。

```cpp
#define IMUSTREAM_BMI270_NO_BUNDLED_CONFIG
#include <IMUstreamBmi270.h>
// imu.beginWithConfig(data, len, progmem);  // len は 8192 必須
```

- opt-out 時の blob なし `begin()` は、同一電源セッションで
  初期化済みの場合のみ設定再適用として成功し、未初期化なら
  設定を書かず `DeviceError` を返します。
- 同梱時でも `beginWithConfig()` で自前の blob を渡せます。
  既に初期化済みのデバイスへ「自ら転送したものと異なる」blob を
  渡すと `DeviceError` になります（初期化済みを受け入れるなら
  `begin()` を使う）。
- マクロ状態は型タグとして `Bmi270` 型に含まれるため、TU 間で
  定義が食い違っても ODR 違反にはならず別型になり、型を共有する
  コードではリンクエラーとして検出できます。

### CAS 補正と温度

- ジャイロ X 軸は GYR_CAS クロス感度補正済みの値を返します
  （`x -= factor_zx * z / 512`、飽和付き。通常読み・拡張
  サンプル・FIFO の全経路）。係数は
  `imu.backend_state().cas_factor`（有効性は `cas_valid`）。
  未補正値が必要な場合は係数から逆算できますが、飽和と整数
  除算の切り捨てがあるため完全な逆算は保証されません。
- 温度は 1/512 degC/LSB、raw 0 が 23 degC。無効値
  `raw = -32768` は `Backend::temperature_valid(raw)` で判定し、
  `temperature_c(raw)` は NaN を返します。
- begin 後にセンサーだけ電源断・再投入された場合、`read()` 自体は
  リセット値を正常サンプルとして返し得ます。検出が必要なら
  `Bmi270Status` の `por_detected()` / `internal_message()` を
  定期確認してください。


## BMI270 拡張: 診断・電源

拡張サンプルと電源 API は `IMUstreamBmi270.h` 本体に含まれます。

### `Bmi270Sample` / `Bmi270Status`

```cpp
struct Bmi270Sample {
    RawSample raw;          // ジャイロ X は CAS 補正済み
    uint32_t sensor_time;   // 24bit、39.0625 µs/LSB、約655.36秒でラップ
    uint8_t status;         // STATUS 生値（読み出し直前の値）
};
struct Bmi270Status {       // 全て uint8_t 生値
    uint8_t status, err_reg, event, internal_status, saturation;
    // 判定メソッド:
    // drdy_acc() / drdy_gyr() / drdy_aux() / cmd_ready() / aux_busy()
    // fatal_err() / fifo_err() / aux_err()
    // por_detected() / config_error_code()
    // internal_message() / init_ok()
    // saturated_acc() / saturated_gyr()
};
```

```cpp
imustream::Bmi270Sample sample;
if (imu.readExtension(sample)) {
    uint32_t us = Backend::sensor_time_us(sample.sensor_time);
}
imustream::Bmi270Status st;
if (imu.readExtension(st)) {
    if (st.por_detected()) { /* 電源断・再投入を検出 */ }
}
```

注意: `Bmi270Status` の読み出しは ERR_REG / EVENT が
clear-on-read のため、その読みで `fifo_err` / `aux_err` と
`por_detected` がクリアされます。飽和フラグはフィルタ入力段の
生サンプル飽和を示し、出力値がレールに達していなくても立つ
ことがあります。センサータイムはサンプル時刻そのものではなく
読み開始時点の値です。

### 電源モード

```cpp
enum class Bmi270PowerMode : uint8_t {
    Suspend,        // 全センサー無効 + APS、約3.5 µA
    Configuration,  // 全センサー無効、APS 無効、約120 µA
    LowPower,       // APS 有効で測定。filter_perf=0 が前提
    Normal          // 設定再適用 + APS 無効
};

bool imustream::bmi270_set_power(imu, mode);
bool imustream::bmi270_set_fast_power_up(imu, enable);
bool imustream::bmi270_soft_reset(imu);
```

- `LowPower` には加速度・ジャイロ両方の `filter_perf=false` が
  必要です。満たさない型や列挙外の mode は、輸送に触れず
  false を返します（非 sticky）。
- Suspend / Configuration 中の `read()` は保持値を正常扱いせず
  `NotReady` を返します。再開は `Normal` / `LowPower` で行い、
  `clear()` / `begin()` は不要です。
- `bmi270_set_fast_power_up(true)` でジャイロ起動が 45ms から
  2ms になる代わり消費電流が増えます。
- `bmi270_soft_reset()` は成功時に `imu.clear()` まで行うので、
  続けて `imu.begin()` で config 再転送から再初期化してください。

## BMI270 拡張: FIFO と割り込み

`#include <IMUstreamBmi270Fifo.h>`（opt-in、使わなければ
0バイト）。

```cpp
using namespace imustream;
Bmi270FifoConfig cfg;              // acc+gyr、ヘッダ、time 有効（既定）
bmi270_fifo_configure(imu, cfg);
bmi270_fifo_flush(imu);            // 旧形式フレームを捨てる
Bmi270FifoReader<> reader;
reader.reset();
Bmi270FifoFrame frame;
if (reader.read_frame(imu, cfg, frame)) {
    if (frame.has_acc) { /* frame.accel_x/y/z */ }
    if (frame.has_gyr) { /* frame.gyro_x/y/z（x は CAS 補正済み） */ }
    if (frame.has_sensor_time) { /* frame.sensor_time */ }
}
// false かつ imu.last_error() == Error::NotReady は
// 「今はデータなし」（一過性、ポーリング可）
```

### `Bmi270FifoConfig`（主なフィールド）

| フィールド | 既定 | 意味・制約 |
| :--- | :--- | :--- |
| `acc_en` / `gyr_en` / `aux_en` | true / true / false | FIFO に入れるセンサー |
| `aux_burst_len` | 0 | `aux_en` 時は 1 / 2 / 6 / 8 必須。AUX 側設定と一致させる宣言 |
| `header_en` | true | ヘッダモード / ヘッダレス |
| `stop_on_full` | false | 満杯時停止 |
| `time_en` | true | sensortime 有効 |
| `watermark` | 512 | バイト単位、0..8191。FIFO 容量は標準 config で 2048バイト |
| `acc_downs` / `gyr_downs` | 0 | 間引き係数 2^k、k=0..7 |
| `acc_filt` / `gyr_filt` | true | フィルタ済みデータ |
| `tag_int1` / `tag_int2` | 0 | 0=int_edge、1=int_level、2=acc_sat、3=gyr_sat（ヘッダモードのみ） |

- `reader.read_frame()` に渡す `cfg` は実設定と一致させて
  ください（特に `header_en` と `aux_burst_len`）。形式を
  変えたら `bmi270_fifo_flush()` + `reader.reset()` が必須です。
- ヘッダレスは全有効センサーの ODR 一致が前提です。
- センサー自体の有効化は行いません（begin / AUX 拡張の仕事）。
  止まっているセンサーのフレームは来ません。
- FIFO は自己診断のストリーム保持とメモリを共有します。
  自己診断の実行中は FIFO を有効化せず、実行後は flush +
  reset から再開してください。
- `bmi270_fifo_length(imu, out)` で FIFO 内バイト数
  （sensortime フレーム分は含まない）が読めます。
- `Bmi270FifoReader<Capacity>` の `Capacity` は 21..2048、
  既定 128バイトです。1個の reader は1個の imu / 1つの設定に
  対応させてください。

### `Bmi270FifoFrame`

`has_acc` / `has_gyr` / `has_aux`、`accel_x/y/z`、`gyro_x/y/z`
（x のみ CAS 補正済み）、`aux[8]` + `aux_len`、`tag`、
`skipped`（直前の skip 合計）、`has_sensor_time` +
`sensor_time`、`config_changed` + `config_change` を持ちます。
温度フレームは存在しません。

### 割り込み

```cpp
Bmi270InterruptConfig icfg;
icfg.int1_output_en = true;
icfg.int1_active_high = true;
icfg.map_data = BMI270_INT_FWM1;                 // watermark → INT1
icfg.map_feat_int1 = BMI270_FEAT_INT_ANY_MOTION; // 要: 特徴有効化
bmi270_interrupt_configure(imu, icfg);

uint8_t s0 = 0, s1 = 0;
if (bmi270_interrupt_status(imu, s0, s1)) {      // clear-on-read
    if (s1 & BMI270_INT_STATUS1_FWM) { /* watermark 到達 */ }
}
```

- `Bmi270InterruptConfig` は INT1/INT2 の出力有効・極性・
  オープンドレイン・入力有効、`latched`、`map_data`
  （`BMI270_INT_*` の組み合わせ）、`map_feat_int1/2`
  （`BMI270_FEAT_INT_*` の組み合わせ）、`err_mask` を持ちます。
- 特徴割り込みは特徴エンジンが有効でないと発火しません。
- `bmi270_interrupt_status()` は clear-on-read です。
  `s0` は特徴側の `bmi270_int_*`、`s1` は
  `BMI270_INT_STATUS1_*` で解釈します。特徴ステータスは
  `bmi270_feature_int_status()` と二重に読まないでください
  （取りこぼします）。
- ピン制御自体は利用側の責務です。

## BMI270 拡張: 特徴エンジン

`#include <IMUstreamBmi270Feature.h>`（opt-in）。
`imu.begin()` 成功後、加速度センサーが有効であることが前提です。
`acc_filter_perf=0`（電力最適）のときは加速度 ODR 最低 50Hz が
必要です。

```cpp
using namespace imustream;
Bmi270AnyMotionConfig any;
any.duration_samples = 5;        // 20ms 単位 → 100ms 継続で発火
any.threshold = 100;             // 生値
any.select_x = any.select_y = any.select_z = true;
any.enable = true;
bmi270_feature_any_motion(imu, any);

Bmi270StepConfig step;
step.en_detector = true;
step.en_counter = true;
step.en_activity = true;
step.watermark_steps = 100;      // 20 の倍数のみ
bmi270_feature_step(imu, step);

uint8_t st = 0;
if (bmi270_feature_int_status(imu, st)) {   // clear-on-read
    if (st & bmi270_int_any_motion) { /* any-motion 発火 */ }
    if (st & bmi270_int_step) { /* 歩行検出 */ }
}
uint32_t count = 0;
bmi270_feature_step_count(imu, count);
```

| 関数 | 内容 |
| :--- | :--- |
| `bmi270_feature_any_motion(imu, cfg)` | any motion。`duration_samples`（0..8191、20ms単位）、`threshold`（0..2047 生値）、`select_x/y/z`（enable 時は最低1軸）、`enable` |
| `bmi270_feature_no_motion(imu, cfg)` | no motion。設定は同上（`Bmi270NoMotionConfig`） |
| `bmi270_feature_significant_motion(imu, enable, block_size_samples)` | significant motion |
| `bmi270_feature_step(imu, cfg)` | step detector / counter / activity。`watermark_steps` は 20 の倍数、0..20460 |
| `bmi270_feature_step_count(imu, out)` | 歩数（32bit） |
| `bmi270_feature_step_reset(imu)` | 歩数カウンタリセット |
| `bmi270_feature_activity_gesture(imu, activity, gesture)` | 活動分類（`Bmi270WristActivity`）とジェスチャ（`Bmi270WristGesture`） |
| `bmi270_feature_wrist_gesture(imu, enable, right_arm)` | wrist gesture |
| `bmi270_feature_wrist_wear_wakeup(imu, enable)` | wrist wear wakeup |
| `bmi270_feature_axis_remap(imu, map_x, sign_x, map_y, sign_y, map_z, sign_z)` | 特徴入力の軸リマップ（通常サンプル出力の軸は変わらない） |
| `bmi270_feature_int_status(imu, status0)` | INT_STATUS_0 読み（clear-on-read、`bmi270_int_*` ビット） |

- motion 閾値の mg 換算 `bmi270_motion_threshold_mg(threshold)`
  （約0.488 mg/LSB）は導出値の目安で、データシートが保証する
  換算ではありません。
- INT1/INT2 へのルーティングは FIFO 側の
  `bmi270_interrupt_configure()` で設定します。
- tap / orientation / flat / high-g / low-g は legacy config
  専用で、同梱 base config と排他なため未実装です。

## BMI270 拡張: AUX

`#include <IMUstreamBmi270Aux.h>`（opt-in）。
AUX I2C マスターの汎用輸送のみで、BMM150 等のセンサー固有
初期化・補償・解釈は利用側の仕事です。

```cpp
using namespace imustream;
Bmi270AuxConfig cfg;
cfg.i2c_addr = 0x10;        // 外部センサーの7bitアドレス（例）
cfg.odr_code = 8;           // 1..11（1=0.78Hz、以後倍々、11=800Hz）
cfg.offset = 0;             // 0..15、2.5ms 単位の位相オフセット
cfg.burst_len = 6;          // 1 / 2 / 6 / 8
cfg.data_addr = 0x42;       // data mode で読む先頭レジスタ（例）
cfg.trigger_addr = 0x4C;    // 毎周期書く無害なレジスタ（例）
cfg.trigger_data = 0x01;

bmi270_aux_setup(imu, cfg);                 // setup mode
bmi270_aux_write(imu, 0x4B, 0x01);          // センサー初期化（例）
uint8_t id = 0;
bmi270_aux_read(imu, 0x40, &id, 1);         // 手動読み（例）

bmi270_aux_start(imu, cfg);                 // data mode 開始
uint8_t sample[8];
if (bmi270_aux_sample(imu, sample)) {
    // 先頭 cfg.burst_len バイトが有効。それ以降は未定義
}
bmi270_aux_stop(imu);                       // manual mode へ戻る
```

- 流れ: `bmi270_aux_setup()` → 手動読み書きでセンサー初期化 →
  `bmi270_aux_start()` → `bmi270_aux_sample()` →
  `bmi270_aux_stop()`。
- data mode では毎周期「trigger 書き込み → data 読み」が走ります。
  トリガ不要なセンサーでも書き込み自体は止められないため、
  無害なレジスタを指してください。
- APS は setup / start どちらでも無効化したまま復元しません。
  低電力へ戻す場合は `bmi270_aux_stop()` の後に電源モードを
  設定し直してください。
- aux_busy タイムアウトとモード不一致は一過性 `NotReady` です。
- FIFO と組み合わせる場合は `burst_len` を FIFO 設定の
  `aux_burst_len` と一致させてください。


## BMI270 拡張: 校正・自己診断・NVM

`#include <IMUstreamBmi270Calib.h>`（opt-in）。
前提は `imu.begin()` 成功後です。引数不正は輸送に触れず
false を返します（非 sticky）。

### オフセット補償

```cpp
using namespace imustream;
Bmi270AccelOffset aoff;   // int8_t x/y/z、3.9 mg/LSB、±0.5g
bool aen = false;
bmi270_accel_offset_get(imu, aoff, aen);
bmi270_accel_offset_set(imu, aoff, true);

Bmi270GyroOffset goff;    // int16_t x/y/z、10bit、61 mdps/LSB、±31 dps
bool gen = false;
bmi270_gyro_offset_get(imu, goff, gen);
bmi270_gyro_offset_set(imu, goff, true);   // 範囲 -512..511
```

オフセット値はデータに加算されます。誤差を打ち消すには
符号反転した値を入れてください（FOC は符号反転済みの値を
返します / 書きます）。成功後の `clear()` / `begin()` は不要です。

### IOC / FOC

```cpp
bmi270_gyro_ioc_set(imu, true);    // ジャイロ自己オフセット補償

Bmi270AccelOffset aresult;
bmi270_accel_foc(imu, 2, false, aresult);  // z 軸 +1g 姿勢で静止
Bmi270GyroOffset gresult;
bmi270_gyro_foc(imu, gresult);             // 静止前提、約6.4秒
```

- IOC 有効中は `bmi270_gyro_offset_set()` と
  `bmi270_gyro_foc()` を呼んではいけません（デバイスが内部
  更新するため）。IOC 無効化時は手動オフセット補償も止まります。
- FOC は静止前提です。測定中（加速度約2.6秒、ジャイロ約6.4秒）に
  動かすと誤ったオフセットが入ります（NVM 保存しなければ
  電源断で消えます）。
- 加速度 FOC の `gravity_axis` は 0=x、1=y、2=z。`negative` で
  その軸に −1g が掛かる姿勢を指定します。選択軸が ±1g±2% の
  範囲外なら `DeviceError` でオフセットは書きません。
- 成功時はオフセット書込＋有効化済みで、`result` にも同じ値が
  入ります。そのまま測定を続けられます。

### 自己診断

```cpp
Bmi270SelfTestResult ares;
if (bmi270_accel_self_test(imu, ares)) {
    // ares.passed、ares.diff_x_mg / diff_y_mg / diff_z_mg
}
imu.begin();  // 成功時は clear() 済み。再初期化が必須

Bmi270GyroSelfTestResult gres;
if (bmi270_gyro_self_test(imu, gres)) {
    // gres.passed、axis_x_ok / axis_y_ok / axis_z_ok、
    // gres.g_trig_status
}
imu.begin();
```

- 終了後にセンサー設定が壊れた状態になります。**成功時は
  `imu.clear()` まで行うので、続けて `imu.begin()` が必須**です。
  失敗時は sticky fail のため `clear()` → `begin()` で復旧します。
- 不合格（`passed=false`）でも診断自体が正常完了すれば
  true で返ります。合格/不合格と API 成否は別です。
- ジャイロ自己診断はデバイスによって同梱 config blob の一部
  再ダウンロードが必要です。opt-out 時はその経路に入ると
  `DeviceError` を返します。

### ジャイロゲイン更新

```cpp
bmi270_gyro_gain_update(imu, 1.0f, 1.0f, 1.0f);  // 各軸 0.75..1.25
```

範囲外（NaN 含む）は輸送に触れず false を返します。
成功後の `clear()` / `begin()` は不要です。

### NVM 保存（危険）

```cpp
bmi270_nvm_save(imu, Bmi270NvmSaveConfirm(14));
imu.begin();  // 成功時は clear() 済み。再初期化が必須
```

- **NVM 書き込みは生涯14回まで**の不可逆操作です。誤呼び出し
  防止のため明示トークン `Bmi270NvmSaveConfirm(14)` が必須です。
- 保存対象は NVM 全体（`NV_CONF` / オフセット / AUX トリム /
  感度補正等）で、現在の `NV_CONF` がそのまま焼き付きます。
  `spi_en` 等の現在値次第ではインターフェースが意図せず
  固定される危険があるため、保存前に現在値を必ず確認して
  ください。
- 成功時は `imu.clear()` まで行うので、続けて `imu.begin()` が
  必須です。

## BMI270 拡張: SPI

`#include <IMUstreamBmi270Spi.h>`（opt-in）。4線 SPI 輸送
アダプタです。CS 制御・mode・速度は利用側の責任です
（mode 0 / mode 3 両対応、最大 10MHz、MSB first、
CS アイドル High）。

```cpp
struct MySpi {
    static uint8_t transfer(uint8_t byte);  // CS アサート中に1バイト全二重
    static void select(bool active);        // true で CS アサート
};

imustream::Bmi270SpiTransport<MySpi> transport;
imustream::Imu<imustream::Bmi270SpiTransport<MySpi>,
               imustream::Bmi270<> > imu(transport);
transport.begin();  // SPI 選択確定（推奨。省略時は初回アクセスで自動実行）
imu.begin();        // config blob 転送も SPI 経由で可能
```

- 共有バスでは `select(true)` で `SPI.beginTransaction(設定)`、
  `select(false)` で `SPI.endTransaction()` する実装を
  推奨します。
- 読み出し時のダミーバイト処理と、ソフトリセット後の SPI
  再選択はアダプタが吸収します。
- SPI には ACK が無いため輸送成否は常に true で、デバイス不在は
  CHIP_ID 照合で検出されます。
- 3線 SPI は初期切替手順が原典に無く検証できないため未対応です。
- 非 Arduino 環境では第2テンプレート引数に `delay_ms` を持つ
  Delay 型を明示してください
  （`Bmi270SpiTransport<MySpi, MyDelay>`）。

## 独自輸送の実装

輸送は以下のメソッド集合を持つ小さな型です。状態管理は `Imu` 側が
持ち、輸送は成否だけを返します。

```cpp
struct MyTransport {
    bool writeReg(uint8_t reg, uint8_t value);
    bool readRegs(uint8_t reg, uint8_t *buf, uint8_t len);
    // バースト読み。失敗時は buf の内容を保証しない

    // バックエンドによっては以下も要求する
    bool writeRegs(uint8_t reg, const uint8_t *buf, uint16_t len);
    bool writeRegsProgmem(uint8_t reg, const uint8_t *buf,
                          uint16_t len);
    void delayMs(uint16_t ms);  // 指定 ms 以上待つこと（契約）
};
```

- 追加メソッドは要求するバックエンドだけに課されます
  （BMI270: `writeRegs` / `writeRegsProgmem` / `delayMs`、
  BNO055・MPU 系: `delayMs`）。使わないバックエンドでは実装
  不要で、コードにも乗りません。
- `delayMs` の契約は「指定 ms 以上待つこと」です。短く戻ると
  初期化手順が壊れます。
- Wirestream アダプタ（`IMUstreamWirestream.h`）は
  `Wirestream.h` を先に include する必要があります
  （無条件 include はしません）。直近の Wirestream Status は
  `transport.last_status` に保持されます。非 Arduino 環境では
  コンパイルエラーになります。

## 実機確認の要点

**実機確認は全系統未実施です。** 実機で最初に確認すべき点:

- 配線・アドレス・プルアップと `begin()` 成功。静置で加速度
  合成約 1g、ジャイロ約 0、温度が室温付近。
- 動作中に外して fail → `clear()` → `begin()` で回復すること。
- MPU6xxx: 各チップの WHO_AM_I 実値（特に 6500 / 6886）、
  レンジ変更でスケールが追随すること。
- MPU9xxx: バイパスで 0x0C が応答すること、磁気ベクトルの
  大きさが地磁気（約25〜65 µT）付近であること、磁気軸と
  加速度軸の対応符号。
- BMI270: config 転送で初期化完了すること、転送時間、
  CAS 補正後の残留誤差（Z 軸回転時の X 混入）、FIFO /
  割り込み / 特徴 / AUX / 校正・自己診断 / SPI の各経路。
  NVM 保存は生涯14回制限があるため安易に試さないこと。
- BNO055: 起動待ち時間、クロックストレッチと Wirestream
  タイムアウトの相性、NDOF でキャリブレーションが進むこと、
  オイラー角の向きと軸定義、静置 1g の LSB 値（単位設定の
  確認）。

## やらないこと

姿勢推定フィルタ、一般的な軸変換（BMI270 特徴入力のリマップを
除く）、MPU / BNO055 の FIFO・DMP 等の細部、BMI270 legacy
config 特徴（tap / orientation / flat / high-g / low-g）、
6kB FIFO 用別 config、OIS 専用経路、3線 SPI、AUX 接続
センサー固有の初期化・補償。BMI270 加速度 ODR 25Hz 未満は
公開していません。

## ライセンス

Pinstream Low Copyright Custom License v2.4（名前のみ IMUstream に
置換）。日本語版 `LICENSE` が正、英語版 `LICENSE_EN.md` は
参考訳です。

例外: `src/IMUstreamBmi270Config.h` の BMI270 config file は
Bosch Sensortec の BSD-3-Clause で、著作権表示と全文を
`LICENSES/BSD-3-Clause-BoschSensortec.txt` に保持します。
