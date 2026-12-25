.. _fibril_can_led_r24_v2:

Fibril CAN LED R24 V2
#####################

概要
****

アドレサブル LED（WS2812）のテープを 3 本まで駆動する基板。
ピン割り当ては、先行する mbed のファームウェアの ``r24_v2`` ターゲットから移してある。

.. note::

   基板で確かめたのは、水晶での起動、コンソール、FDCAN1 の初期化までである。
   CAN の通信と LED テープの出力は、まだ確かめていない。

ハードウェア
************

- STM32G431CB（LQFP48）、Flash 128 KB、SRAM 32 KB
- HSE 24 MHz 水晶。PLL を経て SYSCLK 160 MHz
- 外部 CAN 1 系統
- LED テープの出力 3 系統
- 独立ウォッチドッグ（IWDG）

ロータリスイッチなどの ID を読む入力は無い。
fibril_can の node_id は、イメージに書き込む。

SRAM が 32 KB と少ない。
``apps/node`` を載せるときは、``CONFIG_HEAP_MEM_POOL_SIZE`` と ``CONFIG_APP_FCAN_HEAP_SIZE`` を既定から下げる必要がある。
``CONFIG_CAN_STM32_FDCAN_MAX_EXT_ID_FILTERS`` も下げられるが、fibril_can の受信に 1 つ要る。

クロック構成
============

HSE 24 MHz の水晶から PLL で SYSCLK 160 MHz を作る。
FDCAN のカーネルクロックは PLL_Q の 80 MHz で、1 Mbps で 80 tq、5 Mbps で 16 tq になる。

先行ファームウェアは内蔵の HSI で動かしていた。
HSI の誤差は 1 % 程度で、CAN FD が求める精度には足りないので、この定義では水晶を使う。

HSI48 は、RNG のために有効にしてある。

対応機能
********

Twister が認識する機能は ``gpio``、``uart``、``dma``、``can``、``led_tape`` である。

配線とピン
**********

.. list-table::
   :header-rows: 1

   * - 機能
     - ノード
     - ピン
     - 既定の状態
   * - コンソール / シェル
     - ``usart1``
     - TX=PB6、RX=PB7、115200 baud
     - 有効
   * - 外部 CAN
     - ``fdcan1``
     - RX=PA11、TX=PA12
     - 無効
   * - LED テープ 0
     - ``tape0`` （``spi1``）
     - MOSI=PA7
     - 無効
   * - LED テープ 1
     - ``tape1`` （``spi2``）
     - MOSI=PB15
     - 無効
   * - LED テープ 2
     - ``tape2`` （``spi3``）
     - MOSI=PB5
     - 無効

``watchdog0`` エイリアスは ``iwdg`` を指す。

LED テープの使い方は :doc:`/drivers/ws2812` にある。
``dma1`` のチャネル 1〜3 を、テープ 0〜2 の順に使う。

先行ファームウェアのピン定義には、次のピンもある。
どれも使われておらず、極性が分からないので、devicetree には書いていない。

.. list-table::
   :header-rows: 1

   * - 名前
     - ピン
   * - RGB LED 0〜5（R / G / B）
     - PB14 / PB12 / PB13、PA15 / PB4 / PB3、PC13 / PC15 / PC14、PA0 / PA2 / PA1、PA3 / PA5 / PA4、PB11 / PB2 / PB10
   * - GPIO_LED0〜2
     - PB1、PB0、PA6
   * - DUAL_LED
     - PA8
   * - 赤いボタンとその LED
     - PA9、PA10

ビルドと書き込み
****************

.. code-block:: shell

   west build -b fibril_can_led_r24_v2 <アプリケーション>
   west flash

``west flash`` の runner は STM32CubeProgrammer、OpenOCD、pyOCD、J-Link に対応する。

BOOT0 ピンの対処
================

この基板は設計の誤りで BOOT0 ピンが常に High になっている。
出荷時のオプションバイト（nSWBOOT0 = 1）のままでは、書き込んだファームウェアではなく内蔵のブートローダが起動する。
nSWBOOT0 を 0 にして、BOOT0 ピンを無視させる。

.. code-block:: shell

   STM32_Programmer_CLI -c port=SWD -ob nSWBOOT0=0 nBOOT0=1

基板ごとに 1 回でよい。
先行ファームウェアを PlatformIO から書き込んだことのある基板は、そのときに設定されている。
