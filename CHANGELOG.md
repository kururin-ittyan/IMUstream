# Changelog

## 0.2.1 (2026-12-28)

外部レビュー指摘 2 件の修正。実機未検証。

- BNO055: `Mode` に有効値 (0x01〜0x0C) の列挙方式
  `static_assert` を追加し、CONFIG (0x00) を含む列挙外の値を
  コンパイル時に拒否するようにした。不正設定拒否テスト
  `tests/invalid_bno055_mode.cpp` を追加。
- ドキュメント: `IdentityMismatch` 時に「設定は一切書かない」と
  していた記述を、本体の識別不一致時に限定した。MPU9xxx の
  磁気照合失敗時は本体設定と I2C バイパス有効化が済んだ状態で
  失敗する (README / REFERENCE、日英)。

## 0.2.0 (2026-12-22)

BMI270 を中心に大幅拡張。既存の `Bmi270<...>` 型指定と
`begin()` / `read()` の使い方は後方互換だが、ジャイロ X 軸が
GYR_CAS 補正済み値に変わるため minor を上げた。0.1.1 は単独では
公開せず、その監査修正も本版に含む。実機未検証。

- 使い方リファレンス `docs/REFERENCE.md` / `docs/REFERENCE.en.md`
  を追加（インストール、配線、最小スケッチ、型パラメータ、
  状態・エラー意味論、系統別拡張、実機確認要点、ライセンス）。

- BMI270 測定・設定: GYR_CAS 補正を通常読み・拡張サンプル・
  FIFO の全経路へ適用。`Bmi270Sample`（STATUS・センサータイム）、
  `Bmi270Status`（ERR_REG / EVENT / INTERNAL_STATUS /
  SATURATION）、filter_perf / bwp / noise_perf のコンパイル時
  選択、電源モード・fast power-up・ソフトリセット API を追加。
  APS 有効時の書き込み間隔、Suspend 中読みの NotReady 化、
  DeviceError 診断保持を実装。
- BMI270 FIFO/割り込み: opt-in 別ヘッダで FIFO 設定・flush・
  長さ・ヘッダ/ヘッダレスフレーム解析（skip / sensortime /
  input config / AUX / CAS）と INT1/INT2 設定・ステータスを追加。
- BMI270 特徴/AUX: base config 特徴（any/no/significant motion、
  step/activity、wrist gesture/wear wakeup、軸リマップ）と
  AUX I2C マスター汎用輸送を opt-in 別ヘッダで追加。legacy
  config 特徴は同梱 base config と排他のため未実装。
- BMI270 校正/SPI: オフセット補償、ジャイロ IOC、FOC、
  加速度/ジャイロ自己診断（2kB ストリーム再ダウンロード含む）、
  ジャイロゲイン更新、明示トークン必須の NVM 保存、4 線 SPI
  輸送アダプタを opt-in 別ヘッダで追加。自己診断・NVM 保存・
  ソフトリセットは成功時に clear まで行い再 begin を強制する。
- 同梱 blob: クラステンプレート静的データメンバ化し、複数 TU・
  異なる Bmi270 型でも実体 1 コピー。opt-out マクロ状態を型に
  含め、TU 間不一致を別型化（共有時はリンクエラー）した。
- コア: opt-in 拡張用の `backend_state()` / `with_backend()` を
  追加。引数不正は非 sticky、NotReady / Overflow は一過性、
  その他は sticky という意味論を拡張 API で統一。
- 検証: ホスト 220 + FIFO 341 + 特徴/AUX 223 + 校正/SPI 205
  checks（opt-out 変種含む）、不正設定 10 件拒否、Nano 全例と
  BMI270 拡張代表スケッチの実コンパイル。実機未検証。

## 0.1.1 (2026-12-22、単独未公開。0.2.0 に含む)

監査で見つかった初期化・失敗時状態遷移のミスを修正 (実機未検証のまま)。

- コア: clear() で begun も落とし回復手順を強制、成功時に
  last_error を消去、Imu のコピー禁止、delayMs 契約
  (指定 ms 以上) を明記、ジャイロスケールを ×1000 化。
- MPU6xxx/9xxx: 起動待ち 100ms、残留状態の正規化
  (軸スタンバイ・DLPF・分周・FIFO・割り込み等)、不正チップ値の
  コンパイル拒否。MPU9xxx 磁気読みを通常読み手順に修正
  (DRDY 確認後にデータ読み、DOR を data_skipped に記録、
  AK8975 の DERR 検出とタイムアウト時の電源断)。
- BMI270: 転送済み判定を INTERNAL_STATUS 実測に変更
  (センサー電源断・MCU 再起動の両方向に対応)、len=8192 必須、
  初期化失敗時はソフトリセットして再試行、温度無効値は NaN。
- BNO055: ページ1残留からの回復、フュージョンモードで
  非既定レンジをコンパイル拒否 (実効値は 4g/2000dps 固定)、
  ID 照合を4バイトに拡大、設定正規化と読み戻し検証、
  起動待ちポーリング、磁気拡張サンプル追加。
- Wirestream アダプタ: 非 Arduino 環境ではコンパイルエラー、
  delayMs に 1ms 余裕。
- ホストテスト166件 (opt-out 時163件)、不正設定7件の
  コンパイル拒否確認。実機未検証。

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
