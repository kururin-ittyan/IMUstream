# Changelog

## 0.1.0 (2026-12-22)

- 初期開発版。MPU6xxx (6000/6050/6500/6886)、MPU9xxx
  (9150/9250/9255、磁気 opt-in 拡張)、BMI270 (公式 config blob
  同梱で `begin()` 無設定初期化、opt-out マクロあり)、
  BNO055 (モードコンパイル時選択、
  フュージョン opt-in 拡張) の4系統バックエンド。
- コア: sticky fail / clear / last_error 区別、ID 不一致で
  設定を書かない、不正設定 static_assert、opt-in 物理量換算。
- Wirestream アダプタ (opt-in、delayMs 抽象含む)。
- ホストテスト133件（opt-out 時131件）、Nano / XIAO ESP32-S3 実コンパイル確認。
  実機未検証。
