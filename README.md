# IMUstream

[English](README.en.md) | 日本語

BMI270 / BNO055 / MPU9xxx / MPU6xxx 系統を統一インターフェースで扱う
Arduino 向け C++11 ヘッダオンリーライブラリ。Stream シリーズの
ドメイン層。動的確保・仮想関数なし、レンジ/モードはコンパイル時
定数、物理量換算と拡張機能（磁気・フュージョン、BMI270 の
FIFO・特徴エンジン・AUX・校正・SPI 等）は opt-in。
輸送は抽象化され、Wirestream アダプタを opt-in で同梱する。

v0.2.1（実機未検証。検証状況は下記）。

使い方の詳細は [docs/REFERENCE.md](docs/REFERENCE.md)
（[English](docs/REFERENCE.en.md)）を参照。

## インストールと対応環境

Arduino ライブラリマネージャから IMUstream をインストールすると、
依存ライブラリ Wirestream も一緒に入る（輸送アダプタと全ての例が
Wirestream 前提。コア自体は輸送抽象で、独自輸送も実装できる）。
実コンパイル確認済みは AVR（Arduino Nano）。ESP32
（XIAO ESP32-S3）は CI 対象。それ以外のアーキテクチャは未検証。

## 対応系統

| 系統 | ヘッダ | 対象 | アドレス |
| :--- | :--- | :--- | :--- |
| MPU6xxx | `IMUstreamMpu6xxx.h` | MPU-6000/6050, MPU-6500, MPU-6886 | 0x68/0x69 |
| MPU9xxx | `IMUstreamMpu9xxx.h` | MPU-9150 (AK8975), MPU-9250 (AK8963), MPU-9255 (二次資料) | 本体 0x68/0x69 + 磁気 0x0C |
| BMI270 | `IMUstreamBmi270.h` | BMI270 | 0x68/0x69 |
| BNO055 | `IMUstreamBno055.h` | BNO055 (フュージョン内蔵) | 0x28/0x29 |

未使用バックエンドは include しなければ 0 バイト。

## 使い方 (MPU-6050 の例)

```cpp
#include <Wirestream.h>
#include <IMUstream.h>
#include <IMUstreamMpu6xxx.h>
#include <IMUstreamWirestream.h>

typedef wirestream::Bus<400000> Bus;
typedef wirestream::Device<wirestream::Addr7<0x68>,
                           wirestream::DefaultTraits, Bus> Device;
typedef imustream::WirestreamTransport<Device> Transport;
typedef imustream::Imu<Transport, imustream::Mpu6050<2, 250> > Imu;

Transport transport;
Imu imu(transport);

Bus::begin();
if (!imu.begin()) {
    // imu.last_error(): Transport / IdentityMismatch 等
    // transport.last_status: Wirestream Status の詳細
}
imustream::RawSample raw;
imu >> raw;
if (imu) {
    imustream::PhysicalSample phys;
    Imu::to_physical(raw, phys);  // opt-in 換算 (g / deg/s / degC)
}
```

系統ごとの最小例は `examples/`（Mpu6xxxBasic / Mpu9xxxBasic /
Bmi270Basic / Bno055Basic）。

### 状態の意味

- `good()` / `fail()`。失敗は **sticky** で、`fail` の間
  `begin()` / `read()` / `>>` は輸送に触れず失敗を返す。
- 回復は `clear()` の後に `begin()` を再試行（`clear()` は
  begun も落とすので、begin なしの読みはできない）。
- `last_error()` で内訳を区別: `Transport`、`IdentityMismatch`
  （識別不一致。本体の識別不一致時は設定は一切書かないが、
  MPU9xxx の磁気照合失敗時は本体設定・I2C バイパス有効化済み）、
  `NotBegun`、
  `DeviceError`（BMI270 内部ステータス異常等）、
  `NotReady` / `Overflow`（データ未準備・オーバーフロー。
  一過性のため sticky にしない）。BMI270 拡張の引数不正は
  輸送に触れず `false` を返し、sticky にも `last_error()` 変更も
  しない。
- 失敗時、読み出しの出力引数は変更しない。

### 系統ごとの要点

- **MPU6xxx**: チップは `Mpu6Chip` でコンパイル時選択
  （WHO_AM_I・温度式・6886 固有初期化が切り替わる）。
  DLPF は既定のまま（広帯域・ジャイロ 8kHz 出力）で、
  ポーリング読みではノイズに注意。begin() は起動待ちと
  残留状態の正規化を行う。
- **MPU9xxx**: 磁気は I2C バイパス方式（本体輸送＋磁気輸送 0x0C の
  束 `Mpu9xxxTransport`）。磁気は opt-in 拡張 `MagSample`
  （ASA 感度調整適用済み）。磁気軸は磁気ダイ座標系で
  加速度軸と一致しない（軸変換はしない）。begin() は磁気
  初期化まで必須。
- **BMI270**: 電源投入・ソフトリセットごとに 8192 バイトの
  config file 転送が必須。公式 BMI270_SensorAPI (BSD-3-Clause) の
  `bmi270_config_file` を同梱しているので、利用者は何も用意せず
  `imu.begin()` だけで初期化できる。blob 実体は複数 TU・異なる
  `Bmi270<...>` 型で使っても 1 コピーだけリンクされ、`begin()` を
  使わなければ載らない（AVR では PROGMEM 配置で RAM 消費なし）。
  転送要否は実デバイスの INTERNAL_STATUS で判定するため、センサー
  だけ電源断した場合も MCU だけ再起動した場合も同じ Imu
  オブジェクトの `clear()` → `begin()` で収束する。初期化失敗時は
  ソフトリセットして 1 回再試行し、DeviceError 時は
  `imu.backend_state()` の `diag_*` に INTERNAL_STATUS / ERR_REG /
  EVENT の診断が残る場合がある。
  Flash を避ける場合は include 前に
  `#define IMUSTREAM_BMI270_NO_BUNDLED_CONFIG` を定義し、
  `imu.beginWithConfig(data, len, progmem)` で自前 blob を渡す。
  マクロ状態は型タグとして `Bmi270` 型に含まれるため、TU 間で
  定義が食い違っても ODR 違反にはならず別型になり、型を共有する
  コードではリンクエラーとして検出できる。
  レンジ・ODR・ChunkSize に加え、加速度/ジャイロの
  `filter_perf`、`bwp`、ジャイロ `noise_perf` をコンパイル時選択
  できる（既定は従来どおり filter_perf=1、bwp=2、noise_perf=0。
  不正な組合せは `static_assert` で拒否）。加速度 ODR は
  25〜1600Hz、ジャイロ ODR は 25〜3200Hz を公開する。
  **ジャイロ X 軸は GYR_CAS クロス感度補正済み**の値を返す
  （v0.1.x の未補正生値から変わる。係数は
  `imu.backend_state().cas_factor`）。
  拡張サンプル `Bmi270Sample` は STATUS・センサータイム付き、
  `Bmi270Status` は ERR_REG / EVENT / INTERNAL_STATUS /
  SATURATION 付きで読める（ERR_REG / EVENT は clear-on-read）。
  電源は `bmi270_set_power()`（Suspend / Configuration /
  LowPower / Normal）、`bmi270_set_fast_power_up()`、
  `bmi270_soft_reset()` で扱う。Suspend / Configuration 中の
  `read()` は保持値を正常扱いせず `NotReady` を返す。
  ただし begin 後にセンサーだけ電源断・再投入された場合、
  `read()` 自体はリセット値を正常サンプルとして返し得る。
  検出が必要なら `Bmi270Status` の `por_detected()` /
  `internal_message()` を定期確認すること。同一デバイスに複数
  Imu オブジェクトを併用しないこと（状態と設定が競合する）。

  BMI270 拡張は opt-in 別ヘッダで、使わなければ 0 バイト:
  - `IMUstreamBmi270Fifo.h`: FIFO 設定・flush・長さ・フレーム
    解析（ヘッダ/ヘッダレス、skip / sensortime / input config、
    CAS 補正、AUX フレーム）と INT1/INT2 割り込み設定・
    ステータス。reader に渡す config は実設定と一致させること。
    ヘッダレスは全有効センサーの ODR 一致が前提。
  - `IMUstreamBmi270Feature.h`: base config の any/no/significant
    motion、step detector/counter、activity、wrist gesture、
    wrist wear wakeup、特徴入力の軸リマップ。tap / orientation /
    flat / high-g / low-g は legacy config 専用で同梱 base config
    と排他なため未実装。motion 閾値の mg 換算は導出値の目安。
  - `IMUstreamBmi270Aux.h`: AUX I2C マスターの汎用輸送
    （setup 手動読み書き、data mode 周期読み）。BMM150 等の
    センサー固有初期化・補償・解釈は利用側。
  - `IMUstreamBmi270Calib.h`: 加速度/ジャイロオフセット補償、
    ジャイロ IOC、FOC、加速度/ジャイロ自己診断、ジャイロ
    ゲイン更新、NVM 保存。自己診断と NVM 保存は成功時に
    `imu.clear()` まで行うため、続けて `imu.begin()` が必須。
    NVM 保存は生涯 14 回制限があり、全 NVM が更新され、
    `spi_en` 等の現在値が焼き付く危険があるため、明示トークン
    `Bmi270NvmSaveConfirm(14)` が必須。
  - `IMUstreamBmi270Spi.h`: 4 線 SPI 輸送アダプタ（mode 0/3、
    最大 10MHz は利用側設定、ダミーバイトとソフトリセット後の
    SPI 再選択を吸収）。3 線 SPI は初期切替手順が原典に無く
    検証できないため未対応。
- **BNO055**: モードは `Bno055Mode` でコンパイル時選択
  （既定 NDOF）。フュージョン出力は opt-in 拡張
  `Bno055FusionSample`。単位は mg / deg/s / deg / degC に固定。
  モード遷移の待ち時間は輸送の `delayMs` で吸収する。
  フュージョンモードではレンジが自動制御され実効値は
  ±4g / 2000dps 固定（非既定レンジ指定はコンパイル拒否）。
  電源投入直後は起動に約400msかかるため、begin() は ID 応答を
  ポーリングし、失敗したら clear() して再試行すること。
  COM3 未接続では内部プルアップでアドレスは 0x29 側になる。
  I2C クロックストレッチに注意。

## やらないこと (v0.2.1)

姿勢推定フィルタ、一般的な軸変換（BMI270 特徴入力のリマップを
除く）、MPU/BNO055 の FIFO・DMP 等の細部、BMI270 legacy config
特徴（tap / orientation / flat / high-g / low-g）、6kB FIFO 用
別 config、OIS 専用経路、3 線 SPI、AUX 接続センサー固有の
初期化・補償。BMI270 加速度 ODR 25Hz 未満は公開していない。

## 検証状況 (層を分けて記録)

- ①ホスト: モック輸送で ASan+UBSan 付き全通過。
  `host_test.cpp` **220 checks**（opt-out 時 217）、
  BMI270 FIFO/割り込み **341 checks**、特徴/AUX **223 checks**、
  校正/自己診断/NVM/SPI **205 checks**（opt-out 時 191）。
  不正設定 10 件のコンパイル拒否も確認。複数 TU・異なる
  `Bmi270<...>` 型で blob 実体がホスト/AVR とも 8192 バイト
  1 コピーになること、opt-out マクロ不一致がリンクエラーに
  なることも実測した。
- ②実コンパイル: Arduino Nano (AVR コア 1.8.8、Wirestream
  1.8.0) で全例成功。Nano: Mpu6xxx Flash 5,534B/RAM 324B、
  Mpu9xxx 6,646B/345B、Bno055 5,854B/346B、Bmi270
  14,538B/322B（うち 8,192B は同梱 config blob）。BMI270 以外の
  例は v0.1.1 準備時とサイズ不変。BMI270 拡張ヘッダも代表
  スケッチで Nano 実コンパイル確認済み。XIAO ESP32-S3 は CI の
  対象で、ローカル未実測のため push 後の CI 結果で確認する。
- ③実機: **未実施**。実機確認の要点: 配線・アドレス・プルアップと
  `begin()` 成功、静置で加速度合成約 1g・ジャイロ約 0、温度が
  室温付近、動作中に外して fail → `clear()` → `begin()` で回復。
  BMI270 は config 転送・CAS 補正・FIFO/割り込み・特徴・AUX・
  校正/自己診断・SPI の各経路も実機確認が残る。

## ライセンス

Pinstream Low Copyright Custom License v2.4（名前のみ IMUstream に
置換）。日本語版 `LICENSE` が正、英語版 `LICENSE_EN.md` は参考訳。
例外: `src/IMUstreamBmi270Config.h` の BMI270 config file は
Bosch Sensortec の BSD-3-Clause で、著作権表示と全文を
`LICENSES/BSD-3-Clause-BoschSensortec.txt` に保持する。
