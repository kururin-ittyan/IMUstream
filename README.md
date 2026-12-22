# IMUstream

[English](README.en.md) | 日本語

BMI270 / BNO055 / MPU9xxx / MPU6xxx 系統を統一インターフェースで扱う
Arduino 向け C++11 ヘッダオンリーライブラリ。Stream シリーズの
ドメイン層。動的確保・仮想関数なし、レンジ/モードはコンパイル時
定数、物理量換算と拡張サンプル（磁気・フュージョン）は opt-in。
輸送は抽象化され、Wirestream アダプタを opt-in で同梱する。

v0.1.0（実機未検証。検証状況は下記）。

## インストールと対応環境

Arduino ライブラリマネージャから IMUstream をインストールすると、
依存ライブラリ Wirestream も一緒に入る（輸送アダプタと全ての例が
Wirestream 前提。コア自体は輸送抽象で、独自輸送も実装できる）。
実コンパイル確認済みは AVR（Arduino Nano）と ESP32
（XIAO ESP32-S3）。それ以外のアーキテクチャは未検証。

## 対応系統

| 系統 | ヘッダ | 対象 | アドレス |
| :--- | :--- | :--- | :--- |
| MPU6xxx | `IMUstreamMpu6xxx.h` | MPU-6000/6050, MPU-6500, MPU-6886 | 0x68/0x69 |
| MPU9xxx | `IMUstreamMpu9xxx.h` | MPU-9150 (AK8975), MPU-9250/9255 (AK8963) | 本体 0x68/0x69 + 磁気 0x0C |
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
- 回復は `clear()`（状態のみリセット）の後に `begin()` を再試行。
- `last_error()` で内訳を区別: `Transport`、`IdentityMismatch`
  （識別不一致。この場合、設定は一切書かない）、`NotBegun`、
  `DeviceError`（BMI270 内部ステータス異常等）、
  `NotReady` / `Overflow`（磁気の未準備・オーバーフロー。
  一過性のため `readExtension` では sticky にしない）。
- 失敗時、読み出しの出力引数は変更しない。

### 系統ごとの要点

- **MPU6xxx**: チップは `Mpu6Chip` でコンパイル時選択
  （WHO_AM_I・温度式・6886 固有初期化が切り替わる）。
  DLPF / サンプルレート分周は世代で意味が違うため v0.1.0 では
  設定しない。
- **MPU9xxx**: 磁気は I2C バイパス方式（本体輸送＋磁気輸送 0x0C の
  束 `Mpu9xxxTransport`）。磁気は opt-in 拡張 `MagSample`
  （ASA 感度調整適用済み）。軸変換はしない（実機未検証）。
- **BMI270**: 電源投入ごとに 8192 バイトの config file 転送が必須。
  公式 BMI270_SensorAPI (BSD-3-Clause) の `bmi270_config_file` を
  `IMUstreamBmi270Config.h` に同梱しているので、利用者は何も
  用意せず `imu.begin()` だけで初期化できる（Flash +8192 バイト、
  BMI270 バックエンド使用時のみ。AVR では PROGMEM 配置で RAM は
  消費しない）。分割転送と INTERNAL_STATUS 確認はライブラリが行い、
  転送済みセッションでの `begin()` 再呼び出しは再転送しない。
  Flash を避けたい場合は `IMUstreamBmi270.h` の include 前に
  `#define IMUSTREAM_BMI270_NO_BUNDLED_CONFIG` を定義すると同梱
  blob が外れ、利用者が用意したデータを
  `imu.beginWithConfig(data, len, progmem)` で渡す方式に戻る
  （その場合 blob なし `begin()` は転送済みセッションでの
  設定再適用のみ）。同梱時でも `beginWithConfig()` で自前の
  blob を渡すことはできる。
- **BNO055**: モードは `Bno055Mode` でコンパイル時選択
  （既定 NDOF）。フュージョン出力は opt-in 拡張
  `Bno055FusionSample`。単位は mg / deg/s / deg / degC に固定。
  モード遷移の待ち時間（19ms / 7ms）は輸送の `delayMs` で吸収する。
  I2C クロックストレッチに注意。


## やらないこと (v0.1.0)

姿勢推定フィルタ、キャリブレーション、軸変換、DLPF/ODR の
細部チューニング（BMI270 の ODR 選択は除く）、FIFO、割り込み、
DMP、特徴エンジン、SPI 輸送、補助 I2C マスタ方式の磁気読み。

## 検証状況 (層を分けて記録)

- ①ホスト: モック輸送で **133 checks 全通過**
  （系統ごとに ID 不一致で設定を書かないこと、初期化シーケンス、
  符号/エンディアン解析、スケール換算、輸送エラーと sticky、
  clear 後再試行、BMI270 同梱 config の無設定転送・再転送なし・
  ステータス失敗（opt-out マクロ時は 131 checks で従来挙動も確認）、
  BNO055 モード/ページ/フュージョン解析、MPU9xxx 磁気解析）。
  ASan+UBSan 通過。不正設定 4 件のコンパイル失敗も確認。
- ②実コンパイル: Arduino Nano (AVR コア 1.8.8) と
  XIAO ESP32-S3 (ESP32 コア 4.0.0) で全例成功
  （Wirestream 1.8.0 と組み合わせ、バックエンドガード付き）。
  Nano: Mpu6xxx Flash 5,426B/RAM 324B、Mpu9xxx 6,268B/317B、
  Bno055 5,450B/346B、Bmi270 13,910B/310B
  （うち 8,192B は同梱 config blob。BMI270 を使わない例の
  サイズは同梱前と不変。opt-out 時の Bmi270 例は 5,222B/310B）。
  XIAO ESP32-S3: Bmi270 298,009B/22,176B、他例 Flash 約 290KB /
  RAM 約 22KB（ESP32 コアの土台を含む）。
- ③実機: **未実施**。実機確認の要点: 配線・アドレス・プルアップと
  `begin()` 成功、静置で加速度合成約 1g・ジャイロ約 0、温度が
  室温付近、動作中に外して fail → `clear()` → `begin()` で回復。
  系統別では、MPU9xxx のバイパス磁気応答と軸符号、BMI270 の
  config 転送後 INTERNAL_STATUS、BNO055 のクロックストレッチ相性と
  キャリブレーション進行が主な確認項目。

## ライセンス

Pinstream Low Copyright Custom License v2.4（名前のみ IMUstream に
置換）。日本語版 `LICENSE` が正、英語版 `LICENSE_EN.md` は参考訳。
例外: `src/IMUstreamBmi270Config.h` の BMI270 config file は
Bosch Sensortec の BSD-3-Clause で、著作権表示と全文を
`LICENSES/BSD-3-Clause-BoschSensortec.txt` に保持する。
