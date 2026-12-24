# cmd_vel_guard

[![test](https://github.com/A7TSUSH1/cmd_vel_guard/actions/workflows/test.yml/badge.svg)](https://github.com/A7TSUSH1/cmd_vel_guard/actions/workflows/test.yml)

移動ロボット向けの多段安全速度フィルタを提供する ROS 2 パッケージです。上位ノードからの速度指令（`cmd_vel_raw`）を受け取り、異常値除去、速度・加速度制限、タイムアウト停止、緊急停止を適用した安全な速度指令（`cmd_vel`）と診断状態を配信します。

## 主な機能

- 速度・角速度クリップ（`linear.x`、`linear.y`、`angular.z`）
- 加速度制限（スルーレート制限）による急発進・急停止の抑制
- 入力途絶時の自動減速停止（ウォッチドッグ監視）
- `NaN` / `Inf` を含む異常指令の拒否と目標速度のゼロ化
- 緊急停止サービス（`/emergency_stop`）による即時停止と解除後の安全待機
- 実行中の動的パラメータ変更と不正値の一括拒否
- 診断トピック（`/velocity_guard/status`）の配信および状態遷移監視ノードの提供

## 動作確認環境

GitHub Actions の `ros:jazzy` コンテナと同一の環境で動作を確認しています。ROS 2 標準パッケージ以外の追加ライブラリは不要です。

- OS: Ubuntu 24.04
- ROS 2: Jazzy Jalisco
- 依存パッケージ: `rclpy`、`rcl_interfaces`、`geometry_msgs`、`std_msgs`、`std_srvs`、`diagnostic_msgs`、`launch`、`launch_ros`

## ノードと通信仕様

### `velocity_guard`

生の速度指令を安全にフィルタリングして出力するメインノードです。`linear.z`、`angular.x`、`angular.y` は有限値チェックのみ行い、出力では `0.0` とします。

#### トピック・サービス

| 種別 | 名前 | メッセージ / サービス型 | 説明 |
| --- | --- | --- | --- |
| Sub | `cmd_vel_raw` | `geometry_msgs/msg/Twist` | 入力となる生の速度指令 |
| Pub | `cmd_vel` | `geometry_msgs/msg/Twist` | 制限・安全処理後の速度指令 |
| Pub | `velocity_guard/status` | `diagnostic_msgs/msg/DiagnosticStatus` | 現在の状態と目標・現在速度 |
| Srv | `emergency_stop` | `std_srvs/srv/SetBool` | `true` で緊急停止、`false` で解除 |

#### パラメータ

| 名前 | 型 | 初期値 | 有効範囲 | 説明 |
| --- | --- | --- | --- | --- |
| `publish_rate` | `double` | `20.0` | `1.0` 〜 `200.0` | 制御・配信周期（Hz） |
| `cmd_timeout` | `double` | `0.5` | `0.05` 以上 | 無入力時に停止へ移るまでの時間（s） |
| `max_linear_vel` | `double` | `1.0` | `0.0` 以上 | 最大並進速度（m/s） |
| `max_angular_vel` | `double` | `1.5` | `0.0` 以上 | 最大角速度（rad/s） |
| `max_linear_accel` | `double` | `2.0` | `0.01` 以上 | 最大並進加速度（m/s^2） |
| `max_angular_accel` | `double` | `3.0` | `0.01` 以上 | 最大角加速度（rad/s^2） |

範囲外の値、真偽値、非有限値（`NaN` / `Inf`）は拒否され、変更前の値が維持されます。上限を下げた場合は現在の目標速度も即座に再制限されます。

#### 状態一覧（`velocity_guard/status`）

`DiagnosticStatus` の `values` 内にある `state` キーは、優先度順に以下の値をとります。

| `state` | レベル | 条件 |
| --- | --- | --- |
| `ESTOP` | `ERROR` (2) | 緊急停止が有効（`cmd_vel` は即座に `0.0`） |
| `INVALID_CMD` | `WARN` (1) | `NaN` または `Inf` を含む指令を受信 |
| `TIMEOUT` | `WARN` (1) | `cmd_timeout` を超えて指令が途絶 |
| `IDLE` | `OK` (0) | 起動直後または緊急停止解除後の指令待機中 |
| `CLAMPED` | `WARN` (1) | 速度・角速度が上限値で制限中 |
| `ACTIVE` | `OK` (0) | 制限内の正常な指令で動作中 |

### `status_monitor`

`velocity_guard/status` を購読し、状態・レベル・メッセージが変化したときだけログ出力する監視ノードです。

| 種別 | 名前 | 型 / 初期値 | 説明 |
| --- | --- | --- | --- |
| Sub | `velocity_guard/status` | `diagnostic_msgs/msg/DiagnosticStatus` | 監視対象の診断ステータス |
| Param | `log_all` | `bool` / `false` | `true` にすると変化がなくても全件出力 |

## 使い方

ワークスペースに本パッケージを配置してビルドし、`install/setup.bash` を読み込んだ状態で実行します。

### `launch` ファイルで一括起動

`velocity_guard` と `status_monitor` を同時に起動します。`velocity_guard` の各パラメータおよび `use_monitor`（初期値 `true`）を引数で指定できます。

```bash
$ ros2 launch cmd_vel_guard cmd_vel_guard.launch.py max_linear_vel:=0.6
```

### 個別ノードの起動

```bash
$ ros2 run cmd_vel_guard velocity_guard
$ ros2 run cmd_vel_guard status_monitor
```

### 速度指令の送信と確認

別の端末で上限を超える速度指令を送信します。

```bash
$ ros2 topic pub -r 10 /cmd_vel_raw geometry_msgs/msg/Twist "{linear: {x: 2.0}}"
```

`status_monitor` 側の出力例（起動直後から指令送信、途絶、緊急停止まで）:

```text
[status_monitor-2] [INFO] [...] [status_monitor]: State: IDLE | Waiting for velocity command (vx=0.000, vy=0.000, wz=0.000)
[status_monitor-2] [WARN] [...] [status_monitor]: State: CLAMPED | Velocity command clamped (vx=0.100, vy=0.000, wz=0.000)
[velocity_guard-1] [WARN] [...] [velocity_guard]: cmd_vel_raw timed out; stopping safely
[status_monitor-2] [WARN] [...] [status_monitor]: State: TIMEOUT | Command timeout; stopping safely (vx=0.500, vy=0.000, wz=0.000)
[velocity_guard-1] [WARN] [...] [velocity_guard]: Emergency stop engaged
[status_monitor-2] [ERROR] [...] [status_monitor]: State: ESTOP | Emergency stop engaged (vx=0.000, vy=0.000, wz=0.000)
```

制限後の速度を確認する場合は以下を実行します。

```bash
$ ros2 topic echo /cmd_vel
```

### 緊急停止の有効化・解除

```bash
$ ros2 service call /emergency_stop std_srvs/srv/SetBool "{data: true}"
response:
std_srvs.srv.SetBool_Response(success=True, message='Emergency stop engaged')

$ ros2 service call /emergency_stop std_srvs/srv/SetBool "{data: false}"
response:
std_srvs.srv.SetBool_Response(success=True, message='Emergency stop released')
```

### 動的パラメータの変更

```bash
$ ros2 param set /velocity_guard max_linear_vel -1.0
Setting parameter failed: max_linear_vel must be >= 0.0

$ ros2 param set /velocity_guard max_linear_vel 0.4
Set parameter successful

$ ros2 param get /velocity_guard max_linear_vel
Double value is: 0.4
```

## テスト

`test/test.bash` はビルド、`test/test_logic.py` の単体テスト、`ros2 launch` 起動後の通信結合テスト（全状態遷移、速度制限、緊急停止中の指令遮断、動的パラメータ検証、ログ出力、終了時の `Traceback` 不在）を一括で実行します。パッケージのルートディレクトリで以下を実行します。

```bash
$ bash test/test.bash
```

## ライセンス

- このソフトウェアパッケージは、3条項BSDライセンス（`BSD-3-Clause`）の下、再頒布および使用が許可されます。詳細は `LICENSE` を参照してください。
- © 2026 Atsushi Yamatomi