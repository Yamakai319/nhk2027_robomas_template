# nhk2027のロボマス制御用テンプレート

## 要件

- 絶縁ロボマスCAN基板のv3.1に対応

- 既存のコードから速度制御・角度(位置)制御・電流制御(定トルク回転)の機能を移行する

- 既存のものにはバグがあるようなので、改良する

## モーター制御テンプレート

`Motor` は設定、CANフィードバック、制御目標、位置・速度 PID、最終電流指令を分離して保持します。通常は `motors[i].mode` と `motors[i].target` を更新します。

- `MOTOR_CONTROL_CURRENT`: `target.current` をそのまま定トルク（電流）指令として送信
- `MOTOR_CONTROL_SPEED`: `target.speed_rpm` を速度 PID で電流指令へ変換
- `MOTOR_CONTROL_POSITION`: `target.position_count` を位置 PID、続いて速度 PID で電流指令へ変換
- `MOTOR_CONTROL_DISABLED`: 電流指令を 0 に固定

位置の内部単位は多回転エンコーダカウント、速度はモーターから受け取る rpm、電流は ESC に送る生の `int16_t` 指令値です。機構側の rad / deg / mm への変換は、CAN受信時または目標設定時の境界で行ってください。
