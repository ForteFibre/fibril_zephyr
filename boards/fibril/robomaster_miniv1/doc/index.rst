.. _fibril_robomaster_miniv1:

Fibril RoboMaster Mini V1 / V2
##############################

概要
****

RoboMaster モータを CAN で駆動するための小型基板。
MCU は STM32G474VE（LQFP100）で、外部 CAN 1 系統、モータ CAN 2 系統、AMT21x 用の RS485 バスを持つ。

ピン割り当ては先行ファームウェア CanMotorMbed の ``robomaster_miniv1`` ターゲットから移してある。
同じハードウェアを配線変更なしで動かせる。

Mini V2 も、このボード定義で動かす。
このボード定義が使う MCU のピンは、V1 と V2 の回路図で同じである。
V2 で変わるのは次の 2 点である。

- 直交エンコーダのコネクタが、6 本から 2 本（ENC1 と ENC2）に減っている。残りの入力は 0 のままになる。
- モータ CAN のトランシーバが絶縁型で、バス側の 5 V を外から給電する。

ハードウェア
************

- STM32G474VE、Flash 512 KB、SRAM 128 KB
- HSE 24 MHz 水晶。PLL を経て SYSCLK 160 MHz
- RGB ステータス LED（アクティブ Low）
- 4 ビット BCD ロータリ DIP スイッチ
- 外部 CAN 1 系統とモータ CAN 2 系統
- USB デバイスポート
- 独立ウォッチドッグ（IWDG）

クロック構成
============

FDCAN のカーネルクロックには PLL_Q を使い、80 MHz に置いている。
これは FDCAN の上限であると同時に、5 Mbps の FD データフェーズでビットあたりの time quanta が整数になる値でもある（1 Mbps で 80 tq、5 Mbps で 16 tq）。
HSE の 24 MHz を直接与えると 5 Mbps で 4.8 tq/bit となり表現できない。

HSI48 は有効にしてある。
USB など 48 MHz を要求するペリフェラルが CLK48_SEL 経由で参照できる。

対応機能
********

Twister が認識する機能は ``gpio``、``uart``、``dma``、``can`` である。

配線とピン
**********

.. list-table::
   :header-rows: 1

   * - 機能
     - ノード
     - ピン
     - 既定の状態
   * - コンソール / シェル
     - ``usart2``
     - TX=PD5、RX=PD6、115200 baud
     - 有効
   * - RS485（AMT21x エンコーダ）
     - ``usart3``
     - TX=PB10、RX=PE15、DE=PB14
     - 無効
   * - 外部 CAN
     - ``fdcan1``
     - RX=PD0、TX=PD1
     - 無効
   * - モータ CAN 0（MOTCAN0）
     - ``fdcan2``
     - RX=PB12、TX=PB13
     - 無効
   * - モータ CAN 1（MOTCAN1）
     - ``fdcan3``
     - RX=PA8、TX=PA15
     - 無効
   * - エンコーダ入力 ENC0（V1 だけ）
     - ``timers1`` CH1/CH2
     - A=PE9、B=PE11
     - 未定義
   * - エンコーダ入力 ENC1
     - ``timers2`` CH1/CH2（``timers5`` も可）
     - A=PA0、B=PA1
     - 未定義
   * - エンコーダ入力 ENC2
     - ``timers3`` CH1/CH2
     - A=PA6、B=PA7
     - 未定義
   * - エンコーダ入力 ENC3（V1 だけ）
     - ``timers4`` CH1/CH2
     - A=PD12、B=PD13
     - 未定義
   * - エンコーダ入力 ENC4（V1 だけ）
     - ``timers8`` CH1/CH2（``timers3`` も可）
     - A=PC6、B=PC7
     - 未定義
   * - エンコーダ入力 ENC5（V1 だけ）
     - ``timers20`` CH1/CH2
     - A=PB2、B=PC2
     - 未定義
   * - USB デバイス
     - ``usb`` （``zephyr_udc0``）
     - DM=PA11、DP=PA12
     - 無効
   * - ステータス LED
     - ``led_r`` / ``led_g`` / ``led_b``
     - PC10 / PC12 / PC11（アクティブ Low）
     - 有効
   * - ロータリ ID スイッチ
     - ``rotary_id`` の ROT1 / ROT2 / ROT4 / ROT8
     - PB1 / PA3 / PB0 / PA4（プルアップ、アクティブ Low）
     - 有効

``led0`` エイリアスは緑（``led_g``）、``watchdog0`` は ``iwdg`` を指す。

FDCAN と ``usart3``、``usb`` はピンとクロックだけを設定して無効のままにしてある。
使う側の overlay が ``status`` を ``"okay"`` にし、ボーレートやビットレート、DMA、子ノードを与える。
RS485 の設定例は :doc:`/drivers/amt21` を参照する。

fibril_can のデバイスにするときは、``apps/node`` に経路の ``miniv1-can`` か ``miniv1-usb`` と、機能の ``miniv1-md`` を重ねる（:doc:`/apps`）。
``miniv1-usb`` は ``usb`` を有効にし、gs_usb として外部 CAN（``fdcan1``）と hub で繋ぐ。
モータ CAN（``fdcan2``、``fdcan3``）は hub に入れない（:doc:`/adr/0015-hub-joins-fibril-can-only`）。
fibril_can の boot_id が使う ``rng`` は、ボードの devicetree で有効にしてある。

エンコーダ入力の番号は CanMotorMbed の ``PinNames.h`` に合わせてある。
回路図の Encoder1〜Encoder6 が ENC0〜ENC5 に当たるので、V2 に残る Encoder2 と Encoder3 は ENC1 と ENC2 である。
``dts/fibril/robomaster_miniv1/qdec-enc0.dtsi``〜``qdec-enc5.dtsi`` が、表の割り当てで入力 1 本ずつの ``fibril,stm32-qdec`` を定義し、その timer を確保する（ラベルは ``enc0``〜``enc5``、:doc:`/drivers/qdec_stm32`）。

ロータリスイッチは ``fibril,id-switch``（``rotary_id``）として記述し、``chosen`` の ``fibril,node-id`` がこれを指す。
4 ビットの値を、fibril_can の node_id にそのまま使う（``lib/node_id``）。

フラッシュのパーティション
==========================

.. list-table::
   :header-rows: 1

   * - ラベル
     - オフセット
     - サイズ
   * - ``mcuboot``
     - 0x00000000
     - 48 KB（読み出し専用）
   * - ``image-0``
     - 0x0000c000
     - 228 KB
   * - ``image-1``
     - 0x00045000
     - 228 KB
   * - ``storage``
     - 0x0007e000
     - 8 KB

ビルドと書き込み
****************

.. code-block:: shell

   west build -b fibril_robomaster_miniv1 apps/node -S miniv1-usb -S miniv1-md
   west flash

``west flash`` の runner は STM32CubeProgrammer、OpenOCD、pyOCD、J-Link に対応する。
既定以外を使うときは ``west flash -r jlink`` のように指定する。

``app/`` は ``robomaster_controller`` のノードを要し、それを書いた overlay は ``app/boards/nucleo_g474re.overlay`` にしか無い。
そのため、このボードでは ``app/`` をそのままビルドできない。
ドライバだけを確かめるときは、Zephyr の ``samples/hello_world`` にドライバのノードを書いた overlay を重ねる。
