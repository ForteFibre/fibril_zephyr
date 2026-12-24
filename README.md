# fibril_zephyr

ForteFibre のロボット用基板で動く Zephyr ファームウェアを、1 つの workspace にまとめたリポジトリ。
自作ボードの定義、out-of-tree のモータ、エンコーダ、IMU のドライバ、CAN FD 通信フレームワーク [fibril_can](https://github.com/ForteFibre/fibril_can) を使ったサンプルが入っている。

Zephyr の [T2 topology][west_t2] に沿った **workspace application** で、このリポジトリ自身が west manifest（[west.yml](west.yml)）を提供し、Zephyr 本体と依存モジュールを取り込む。
Zephyr のバージョンは `west.yml` で v4.4.1 に固定してある。

構成の全体像は [doc/overview.md](doc/overview.md) にある。

## 対応ボード

いずれも STM32 系である。

| ボード | `west build -b` に渡す名前 | MCU | CAN | 文書 |
| --- | --- | --- | --- | --- |
| CanMotor Tourobo 2023 | `fibril_canmotor_tourobo2023` | STM32F407VG | MCP2517FD（SPI 外付け）1 本 | [doc](boards/fibril/canmotor_tourobo2023/doc/index.rst) |
| RoboMaster Mini V1 / V2 | `fibril_robomaster_miniv1` | STM32G474VE | FDCAN1 / 2 / 3 | [doc](boards/fibril/robomaster_miniv1/doc/index.rst) |
| RoboMaster Mini V3 | `fibril_robomaster_miniv3` | STM32G474ME（LQFP80） | FDCAN1 | [doc](boards/fibril/robomaster_miniv3/doc/index.rst) |
| RoboMaster Mini V4 | `fibril_robomaster_miniv4` | STM32G474VE | FDCAN1 / 2 / 3 | [doc](boards/fibril/robomaster_miniv4/doc/index.rst) |
| RC26 MainAir V01 | `fibril_rc26_mainair_v01` | STM32G474RE（LQFP64） | FDCAN2 / 3 | [doc](boards/fibril/rc26_mainair_v01/doc/index.rst) |

CAN の欄は、そのボードの devicetree がピンとクロックを設定しているコントローラである。
STM32G4 のボードは FDCAN を無効のままにしてあり、有効化とビットレートの指定は使う側の overlay に委ねている。
CanMotor の MCP2517FD は既定で有効である。

CanMotor と RoboMaster Mini の 4 枚は、ピン割り当てを先行ファームウェア CanMotorMbed の同名ターゲットから移してある。
既存のハードウェアを配線変更なしで動かせる。
RC26 MainAir V01 は KiCad の回路図から起こしてある。

Zephyr 標準のボードでも、必要な overlay を与えれば動く（`app/boards/nucleo_g474re.overlay` が例）。

## セットアップ

Zephyr の開発環境が未構築なら、先に公式の [Getting Started Guide][zephyr_gsg] に従う。
環境が既にあるなら、workspace の初期化は次のとおり。

```shell
west init -m https://github.com/ForteFibre/fibril_zephyr --mr main fibril_zephyr_ws
cd fibril_zephyr_ws
west update
```

`west update` は private リポジトリである `fibril_can` と `fibril_common` を clone する。
先に GitHub の認証を通しておく（`gh auth login` の後に `gh auth setup-git` を実行するか、SSH 鍵を登録して `insteadOf` を張る）。

## コーディングエージェントを開く場所

**workspace のルート**（このリポジトリの 1 つ上）で開く。

ドライバやサンプルを読むには、Zephyr 本体（`zephyr/`）と `modules/lib/fibril_can` のソースを参照する必要がある。
どちらもこのリポジトリの外にあるため、`fibril_zephyr/` の中で開くと読めない。

`west` 自身は `.west/` を上に辿るので、`fibril_zephyr/` の中からでもコマンドは通る。
制約になるのは、エージェントが読めるファイルの範囲である。

このリポジトリの中を触るときの約束事は [CLAUDE.md](CLAUDE.md) にある。

## ビルドと書き込み

実機に焼くファームウェアは `apps/` にある。
fibril_can スレーブはすべて `apps/node` 1 つで、何を担うかはビルド時に重ねる snippet が決める。
ボードがバスに出る経路を決めるトランスポート snippet と、そのボードが何を駆動するかを決めるデプロイ snippet を並べる。

```shell
cd fibril_zephyr
west build -b fibril_rc26_mainair_v01 apps/node -S rc26-mainair-usb -S rc26-air
west flash
```

| snippet | 層 | ボード | 内容 |
| --- | --- | --- | --- |
| `rc26-mainair-usb` | トランスポート | RC26 MainAir V01 | CAN0 を gs_usb で PC に見せ、自ノードを同じ論理バスに載せる |
| `rc26-air` | デプロイ | RC26 MainAir V01 | 6 系統の電磁弁を ROS Service で駆動する |
| `rc26-robstride` | デプロイ | RC26 MainAir V01 | CAN1 の RobStride アクチュエータを ROS から駆動する |
| `rc26-odrive` | デプロイ | RC26 MainAir V01 | CAN1 の ODrive（例は R1 の 6 軸）を ROS から駆動する。`fibril_odrive_adapter` の後継。CAN1 を取り合うので `rc26-robstride` と `rc26-main` には重ねられない |
| `rc26-main` | デプロイ | RC26 MainAir V01 | `rc26-air` の電磁弁と `rc26-robstride` のアクチュエータを、1 つのノード（`rc26_main0`）で駆動する |
| `rc26-odom` | デプロイ | RC26 MainAir V01 | 接地エンコーダ 2 本（J11、J12）と R6093U（J25）を、自己位置推定の入力として出す（PCMainFW の後継）。`rc26-main`、`rc26-air`、`rc26-robstride` のどれにも重ねられる |
| `rc26-odom-wt901` | デプロイ | RC26 MainAir V01 | `rc26-odom` の R6093U（J25）の代わりに、WT901（I2C、J26）を読む。`rc26-odom` とは重ねられない |
| `miniv1-can` | トランスポート | RoboMaster Mini V1 / V2 | 外部 CAN（FDCAN1）に直接つなぐ |
| `miniv1-usb` | トランスポート | RoboMaster Mini V1 / V2 | 外部 CAN（FDCAN1）を gs_usb で PC に見せ、自ノードを同じ論理バスに載せる。FDCAN1 には fibril_can のデバイスだけを繋ぐ |
| `miniv1-md` | デプロイ | RoboMaster Mini V1 / V2 | `miniv4-md` と同じ役割。V2 で使える直交エンコーダ入力は ENC1 と ENC2 だけ |
| `miniv4-can` | トランスポート | RoboMaster Mini V4 | 外部 CAN（FDCAN1）に直接つなぐ |
| `miniv4-usb` | トランスポート | RoboMaster Mini V4 | 外部 CAN（FDCAN1）を gs_usb で PC に見せ、自ノードを同じ論理バスに載せる。FDCAN1 には fibril_can のデバイスだけを繋ぐ |
| `miniv4-md` | デプロイ | RoboMaster Mini V4 | RoboMaster 8 台までを、ロータ角、基板の qdec、RS485 の AMT21x、AMT21x の 2 個組（バーニア）のどれかで閉ループ制御する（CanMotorMbed の後継）。組み合わせは起動時の param で決める |
| `miniv4-adc` | デプロイ | RoboMaster Mini V4 | キャリブレーションの入力を、基板で固定の 13 ポート（CanMotorMbed の並び、トルク 8、基板の ADC 5）で足す。`miniv4-md` に重ねる |
| `miniv4-actuators` | デプロイ | RoboMaster Mini V4 | RobStride と ODrive を、2 つのモータ用ポートのどちらにでもつなぐ（CanMotorMbed の `robomaster_miniv4_4` の後継）。どの機器が付いているかと、ポートのビットレートは起動時の param で決める |
| `miniv4-4` | ボードの違い | RoboMaster Mini V4（miniv4-4） | node_id を 3 bit の DIP スイッチから読む。miniv4-4 の基板では、どのデプロイ snippet にも重ねる |

ボード持ち込みの動作確認には `app/` を使う。fibril_can を使わない。

```shell
west build -b <ボード名> app
west build -b <ボード名> app -- -DEXTRA_CONF_FILE=debug.conf   # 診断用 Kconfig
```

`apps/node` のビルドには `fcan_codegen` が要る。
`ros-jazzy-fibril-can-codegen` パッケージが入っていれば自動で見つかる。
見つからなければ、`west.yml` が固定した fibril_can の木から host 向けにビルドする（ビルドディレクトリの `fcan_codegen_host/`）。
これには protobuf と yaml-cpp が要る。Mac（Apple Silicon）ではこれで `west build` が通る。

```shell
brew install protobuf yaml-cpp                                            # macOS
sudo apt install protobuf-compiler libprotobuf-dev libyaml-cpp-dev         # Ubuntu
```

deb の codegen は版が runtime とずれることがある（`west.yml` は fibril_can を v0.4.2 に固定している。古い codegen では MdMotor を含む `apps/node` の後送の応答が届かない）。
木からビルドした CLI を必ず使うときは `-- -DFCAN_CODEGEN_FROM_SOURCE=ON` を、手元の CLI を使うときは `-- -DFCAN_CODEGEN=/abs/path/fcan_codegen` を渡す。
理由は [doc/overview.md](doc/overview.md) にある。

構成の考え方と機能の足し方は [doc/apps.md](doc/apps.md) にある。

ccache が入っていれば、再ビルドと `west build -p` が速くなる（`sudo apt install ccache`、`brew install ccache`）。
Zephyr SDK でもキャッシュが効くように、このモジュールが ccache の設定を整える。
そのため、デバッグ情報のソースのパスは、`west build` を実行した場所からの相対になる。
詳細は [doc/overview.md](doc/overview.md) の「ccache」にある。

## ドライバ

| クラス | 実装 | 文書 |
| --- | --- | --- |
| エンコーダ | AMT21x アブソリュートエンコーダ（RS485） | [doc/drivers/amt21.md](doc/drivers/amt21.md) |
| エンコーダ | DJI RoboMaster のロータ角 | [doc/drivers/robomaster_encoder.md](doc/drivers/robomaster_encoder.md) |
| エンコーダ | バーニア（絶対値エンコーダ 2 個） | [doc/drivers/vernier.md](doc/drivers/vernier.md) |
| IMU | CruizCore R6093U ジャイロ（UART） | [doc/drivers/r6093u.md](doc/drivers/r6093u.md) |
| IMU | WitMotion WT901 姿勢センサ（I2C） | [doc/drivers/wt901.md](doc/drivers/wt901.md) |
| モータ | DJI RoboMaster C610 / C620（CAN） | [doc/drivers/robomaster.md](doc/drivers/robomaster.md) |
| モータ | ODrive Pro / S1 / Micro（CAN） | [doc/drivers/odrive.md](doc/drivers/odrive.md) |
| モータ | RobStride アクチュエータ（CAN） | [doc/drivers/robstride.md](doc/drivers/robstride.md) |

## サンプル

| パス | 内容 |
| --- | --- |
| [samples/drivers/amt21](samples/drivers/amt21) | AMT21x アブソリュートエンコーダの読み出し |
| [samples/drivers/qdec](samples/drivers/qdec) | STM32 タイマでデコードした直交エンコーダの読み出し |
| [samples/drivers/vernier](samples/drivers/vernier) | 絶対値エンコーダ 2 個による大ギヤの絶対位置の読み出し |
| [samples/drivers/can_router](samples/drivers/can_router) | fibril_can のルータを Zephyr の CAN デバイスとして使う |
| [samples/lib/fibril_can/example_node](samples/lib/fibril_can/example_node) | codegen 出力を使った fibril_can スレーブノード |
| [samples/lib/fibril_can/hub_gs_usb_self](samples/lib/fibril_can/hub_gs_usb_self) | CAN hub と self ノードを CANnectivity の `gs_usb` 経由で PC に見せる |
| [samples/lib/fibril_can/latency_probe_node](samples/lib/fibril_can/latency_probe_node) | E2E レイテンシ計測用のスレーブ |
| [samples/lib/fibril_can/hub_gs_usb_latency_probe](samples/lib/fibril_can/hub_gs_usb_latency_probe) | レイテンシ計測スレーブを hub + `gs_usb` 構成で動かす |

## テスト

```shell
west twister -T tests --integration
```

テストの構成と Kconfig の組み合わせは [doc/testing.md](doc/testing.md) にある。

## ドキュメント

| 知りたいこと | 参照先 |
| --- | --- |
| 全体像と workspace のどこに何があるか | [doc/overview.md](doc/overview.md) |
| アプリケーションの構成と機能の足し方 | [doc/apps.md](doc/apps.md) |
| ボードごとのピン配置とクロック | 上のボード表の「文書」列 |
| ドライバの使い方と配線の要件 | [doc/drivers/](doc/drivers) |
| テストの構成 | [doc/testing.md](doc/testing.md) |
| 設計判断の理由 | [doc/adr/](doc/adr) |

HTML 版と API リファレンス（Doxygen）は `doc/` でビルドする。

```shell
cd doc
pip install -r requirements.txt
doxygen
make html
```

出力は `doc/_build_doxygen` と `doc/_build_sphinx` に入る。

## ライセンス

Apache-2.0（[LICENSE](LICENSE)）

[west_t2]: https://docs.zephyrproject.org/latest/develop/west/workspaces.html#west-t2
[zephyr_gsg]: https://docs.zephyrproject.org/latest/develop/getting_started/index.html
