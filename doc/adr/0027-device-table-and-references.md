---
status: Accepted
date: 2026-12-04
---

# 0027. 機器表を Devices ブロック型の配列の param にし、参照の ID を機器自身の ID にする

## Status

Accepted（2026-12-21）

## Context

[ADR 0025](0025-runtime-device-connection.md) は、機器の接続を起動時の param で決めると決めた。
機器表の形、RoboMaster の型番の持ち方、接続を変えたときの反映のしかたは、実装の ADR に残した（ADR 0025 の未決の項目）。

fibril_can は、接続の確定（CONFIGURE）を実装した（fibril_can の ADR-0025）。
生成した C++ のラッパは、ブロック型ごとに次の 2 つの口を持つ。

- `on_configure(count, enabled)`：接続の確定のたびに `fcan_poll` から呼ばれる。使わないインスタンスの `enabled` を false にする。param だけで決め、待たせない。
- `on_param_set_configured(param, value, len)`：確定した後の PARAM_SET を、書き込む前に見る。false を返すと、PARAM_SET 全体が `BAD_STATE` で断られる。

param は固定長の配列（`len`）にでき、getter は `std::array` を返す。
ブロック型あたりの param は 32 個までである（fibril_can の `static_validator.cpp`）。

## Decision

### 1. 機器表は Devices ブロック型にし、機種ごとに固定長の配列の param を持つ

機器表は、インスタンスが 1 つの `Devices` ブロック型（ns `devices`）にする。
topic と service は持たず、param だけを持つ。
機種ごとに、項目の属性を 1 つずつ配列の param にする。

```yaml
# ブリッジの起動 YAML の例（m3508 を ID 1〜4、m2006 を ID 5 に繋いだ）
devices:
  robomaster/motor: [1, 1, 1, 1, 2, 0, 0, 0]
```

配列の長さは `type.yaml` に書くので、ビルドの設定では変わらない。
ドライバの Kconfig の上限（ADR 0025 の決定 8）は、配列の長さ以下にする。

Devices は、機器を参照するブロック型（今は MdMotor）を載せるとき、`fibril,fcan-devices` ノードから 1 つ載る（決定 5）。

### 2. 参照の ID は、機器自身の ID かアドレス、ポートの番号にする

参照（`motor/id`、`encoder/id` など）の ID は、機器表の添字ではなく、機器の側で決まっている番号にする。

| 機種 | 参照の ID | 機器表の項目 |
|---|---|---|
| RoboMaster のモータ | ESC の ID（1〜8） | `robomaster/motor[ID − 1]` にモータの名前 |
| RoboMaster のロータ角 | ESC の ID（1〜8） | モータと共有する |
| qdec | ポートの番号（ENC0 なら 0） | 無い。ポートはボードの割り当てで決まる |
| AMT21 | ノードのアドレス（`0x54` など） | `amt21/address`、`amt21/resolution`、`amt21/multiturn`、`amt21/centered` の同じ添字 |

param のファイルを読むとき、機器に貼ったラベルや ESC の LED の点滅と、同じ番号で照らし合わせられる。
機器表の並びを変えても、参照は変わらない。

機器表に機種を足しても、既存の param の名前と意味は変わらない（ADR 0025 の未決の項目の基準）。

### 3. 機種とモータの名前の番号

番号は一度割り当てたら変えず、使わなくなっても再利用しない。
0 は割り当てない。0 で埋まったメモリを、有効な参照として読まないためである。
`0xFF` は未接続を表す（ADR 0025 の決定 4）。

| param | 番号 |
|---|---|
| `motor/kind` | 1 = RoboMaster |
| `encoder/kind` | 1 = RoboMaster のロータ角、2 = qdec、3 = AMT21、4 = 合成エンコーダ（[ADR 0030](0030-composite-encoder-block.md)） |
| `robomaster/motor` | 0 = 繋いでいない、1 = M3508、2 = M2006 |

`robomaster/motor` の 0 は「繋いでいない」という正当な値なので、既定値にする。

### 4. RoboMaster の型番は、モータの名前で持つ

`robomaster/motor` には、ESC（C610、C620）ではなくモータの名前を書く。
ESC と、MdMotor の duty 1.0 が表す電流は、モータの名前から決まる。

| モータ | ESC | duty 1.0 の電流 |
|---|---|---|
| M3508 | C620 | 12.207 A |
| M2006 | C610 | 10 A |

12.207 A は、CanMotorMbed が C620 に duty 1.0 で送っていたコード 10000 を、C620 の換算（16384 で 20 A）で電流にした値である。
利用者が知っているのは、機体に付けたモータの名前である。
ESC の名前で書かせると、名前と duty の満量の組み合わせを利用者が覚えることになる。

RoboMaster の安全の上限 `max-current-ma` は、devicetree に残す（ADR 0006 の決定 3 と同じ。RobStride の上限は決定 7）。
ドライバは、上限とモデルの満量の小さい方で切る。
RoboMaster のモータの devicetree の `model` は、機器表を持たないアプリ（`app/`）のための初期値として残し、機器表が上書きする（`robomaster_motor_set_model()`）。
MdMotor の devicetree の `motors`、`encoders`、`duty-full-scale-ma` は無くなる。

### 5. 基板の内側の割り当ては、fibril,fcan-devices ノードに書く

機器表の ID を device に変えるには、基板が何に届くかを知る必要がある。
ESC ID ごとの RoboMaster のモータとロータ角、ポートごとの qdec、AMT21 のバスである。
これはボードの割り当て（ADR 0025 の決定 1）なので、devicetree の `fibril,fcan-devices` ノードに phandle の並びで書く。
このノードが、Devices のインスタンスをスキーマに入れる。

AMT21 のドライバは、`CONFIG_ENCODER_AMT21_RUNTIME_SLOTS` の数の枠をバスごとに持つ。
枠はアドレスの無いエンコーダの device で、機器表の項目を、空きでない順に枠へ当てる。
当てるまでは巡回しないので、空きの枠はバスの時間を使わない。
子ノードで書く今の形も残す。

### 6. エンコーダの向きは、参照の側に持つ

qdec の `invert-direction`（devicetree）で合わせていたエンコーダの向きは、MdMotor の `encoder/invert` にする（ADR 0025 の Consequences）。
同じエンコーダを 2 台のモータが共有すると、向きはモータごとに違いうるので、機器表でなく参照の側に置く。
`invert` は指令と feedback とエンコーダをまとめて反転し、`encoder/invert` はエンコーダだけを反転する。

### 7. RobStride と ODrive の ID と型番は、それを駆動するブロック型に置く

RobStride と ODrive のモータは、RobstrideMotor と ODriveMotor がそれぞれ 1 台ずつ駆動し、ほかのブロックからは参照しない。
ADR 0025 の決定 2 が機器表を分けた理由（1 つの機器を複数のブロックが使う）が当たらないので、ID と型番は、そのブロック型のインスタンスの param に置く。
バスのホスト側の速度（ADR 0025 の決定 10）は、バスの全機器に共通なので、機器表に置く。

- RobstrideMotor：`can_id`（255 が未接続）、`model`（1 = RS00、2 = RS05）、`limits`（モータ側の電流、トルク、速度の上限の配列。0 は型番の値で、どれも型番の値で切る）。ROS 2 実装（`robstride_actuator_bridge_ros2`）が param で持っていた上限を、devicetree の `max-current-ma` に代えてここに置く。型番の値を超えられないので、安全の上限は型番が持つ。
- ODriveMotor：`node_id`（255 が未接続、63 は断る）、`motor_thermistor`。
- 機器表：`actuator_can/bitrate`。devicetree の `fibril,fcan-devices` の `actuator-cans` が指すコントローラを、接続の確定で、機器を当てる前に止めて、この速さで動かし直す。
- 機器は、ドライバの実行時の枠（`CONFIG_MOTOR_ROBSTRIDE_RUNTIME_SLOTS`、`CONFIG_MOTOR_ODRIVE_RUNTIME_SLOTS`）に当てる。
- RobStride と ODrive のバスは、複数のコントローラにまたがれる。機器が最初に返事をしたコントローラをドライバが覚えるので、ケーブルをどのポートに挿してもよい。RobStride は 29 bit、ODrive は 11 bit の ID だけを使うので、同じコントローラに両方を載せられる（Mini V4 の `miniv4-actuators`）。

### 8. 接続は最初の確定で当て、変えたらスレーブを再起動する

各ブロック型の `on_configure` は、接続の param を読み、検査し、ドライバに当て、当てた値を写しとして持つ。
当てるのは、起動して最初の確定のときだけである。

再 DISCOVER の後の確定で、接続の param が当てた値と違うインスタンスは、無効にし、警告を出す。
ROS からそのインスタンスが消えるので、反映されていないことが分かる。
スレーブを再起動すれば、新しい値で当たる。
当てた機器を再 DISCOVER で外して付け直す処理は、ドライバごとに確かめる必要があり、後回しにする（ADR 0025 の未決の項目「再 DISCOVER でのドライバの解放」）。

確定の後に接続の param（機器表の全部と、参照と `encoder/invert`）を変える PARAM_SET は、`on_param_set_configured` で断る。
ROS の `set_parameters` が失敗するので、運転中に変えても当たらないことが、その場で分かる。
制御の値（ゲインなど）は、これまでどおり運転中に変えられる。

### 9. 機器表は、最初に呼ばれた on_configure が当てる

fibril_can は、ブロック型ごとの `on_configure` を、ブロック配列の順に呼ぶ。
Devices の `on_configure` が MdMotor より先に呼ばれるとは限らない。
そこで、機器表を読んでドライバに当てる処理は、関数 1 つにまとめ、最初に呼んだ `on_configure` が実行する。
2 回目からは、当てた写しを返す。

### 10. 構造の検査と群の縮退

MdMotor の `on_configure` は、次のインスタンスを無効にする（ADR 0025 の決定 6 の段階 2、決定 7）。

- モータが未接続のもの。駆動するものが無い。
- 参照が誤っているもの。機種の番号が無い、ID が範囲の外、機器表の項目が「繋いでいない」、ビルドに入っていないポート。
- 同じモータを参照するもの（2 つとも）。1 台のモータに 2 つの指令を出すことになる。

エンコーダの共有は許す（ADR 0025 の決定 2）。
同じ機器に行き着くインスタンスは 1 つの群になり、群の中の 1 つが誤っていれば、群の全部を無効にする。
行き着く機器は、参照の番号から求める。

- 合成エンコーダは、その入力の機器にも行き着く。
- RoboMaster のモータとロータ角は、同じ ESC ID なら同じ機器である。
- 参照が誤っていて device に直せないインスタンスや、モータを書き忘れてエンコーダだけを書いたインスタンスも、群に入る。

再 DISCOVER の後の確定で、接続の param が当てた値と違うインスタンス（決定 8）も、誤ったものと同じく群の全部を無効にする。
このときは、当てた参照と新しい参照の両方をたどる。合成エンコーダの入力も同じである。新しく足したモータがエンコーダを共有していても、当たるまでは動かないからである。

無効にしたインスタンスのモータは DUTY 0 に保ち、届いた指令は捨てる。
CONFIGURE を送らないマスターは、無効になったことを知らずに指令を送り続けるためである。


エンコーダが未接続のインスタンスは有効にし、DUTY の指令だけを受け付ける（ADR 0025 の決定 4）。

## Consequences

- Mini V4 の `miniv4-md-qdec4`、`miniv4-md-rotor8`、`miniv4-md-amt4` は、`miniv4-md` の 1 つになる。RoboMaster のロータ角、qdec、AMT21 の組み合わせを param で選べる。ポートを持つ機器（qdec）は、そのポートをビルドに入れた snippet でしか選べない。
- `adc/port` の 255（モータ自身のポート）は、インスタンスの番号でなく、RoboMaster の ESC ID − 1 を指す。インスタンスの番号と ESC ID が組で決まらなくなったためである。
- MdMotor は、常に `CONFIG_FIBRIL_CAN_NODE_MD_MOTOR_MAX` の数のインスタンスで ANNOUNCE する。
- param のファイルに、機器表と参照の番号が並ぶ。誤りは、スレーブがインスタンスを無効にし、ログに理由を出すことで分かる。機体のリポジトリの CI で param のファイルを検査するのは、別に作る（ADR 0025 の決定 6 の段階 1）。
- MdMotor の param は 25 個から 31 個になる（接続の 5 個と `encoder/offset`）。上限の 32 個まで残りは 1 個である。
- RobstrideMotor の param は 29 個から 32 個になり、上限に達する。上限の 3 つを 1 つの配列の param にしたのは、このためである。
- RobstrideMotor と ODriveMotor の devicetree の `motors`、`axes` は、バスを指す `bus` になる。rc26 のデプロイ snippet も、機器を param で書く。
- 接続を変えるには、スレーブの再起動が要る。

## 却下した選択肢

### 参照の ID を機器表の添字にする

機器表の項目を、どのブロックからも同じ形で指せる。
しかし、param のファイルの番号と機器の番号が食い違い、機器表の並びを変えると参照が黙って別の機器を指す。

### 機種ごとに別のブロック型にする（RobomasterDevices、Amt21Devices など）

機種を足すと、ブロック型も増える。
ブロック型ごとに `fcan-ns` と ROS の名前空間が増えるが、得るものが無い。

### ESC の名前（`c620`、`c610`）を型番にする

ドライバの換算と 1 対 1 に対応する。
しかし、duty の満量は ESC の名前だけでは決まらず、別の param が要る（決定 4）。

### 接続を変えたとき、再 DISCOVER で付け直す

再起動が要らない。
しかし、ドライバごとに、当てた機器を外す処理と、その間の出力の扱いを確かめる必要がある。
まず再起動で反映し、要る場面が出てから足す。
