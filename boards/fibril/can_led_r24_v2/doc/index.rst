.. _fibril_can_led_r24_v2:

Fibril CAN LED R24 V2
#####################

概要
****

アドレサブル LED（WS2812）のテープを 3 本まで駆動する基板。
ピン割り当ては、先行する mbed のファームウェアの ``r24_v2`` ターゲットから移してある。

.. note::

   この定義はビルドまで確かめたもので、基板ではまだ動かしていない。

ハードウェア
************

- STM32G431CB（LQFP48）、Flash 128 KB、SRAM 32 KB
- 外部 CAN 1 系統
- LED テープの出力 3 系統
- 独立ウォッチドッグ（IWDG）

ロータリスイッチなどの ID を読む入力は無い。
fibril_can の node_id は、イメージに書き込む。

SRAM が 32 KB と少ない。
``apps/node`` を載せるときは、``CONFIG_HEAP_MEM_POOL_SIZE`` と ``CONFIG_APP_FCAN_HEAP_SIZE`` を既定から下げる必要がある。

クロック構成
============

内蔵の HSI（16 MHz）から PLL で SYSCLK 160 MHz を作る。
FDCAN のカーネルクロックは PLL_Q の 80 MHz で、1 Mbps で 80 tq、5 Mbps で 16 tq になる。

先行ファームウェアのターゲット定義には 24 MHz の水晶（HSE）も書かれているが、実際には HSI で動かしていた。
水晶が使えるかは確かめていないので、動いた実績のある HSI にしてある。
HSI の誤差は 1 % 程度で、CAN FD が求める精度には足りない。
水晶を確かめられたら、HSE（``div-m = <6>``）に替える。

HSI48 は、RNG のために有効にしてある。

対応機能
********

Twister が認識する機能は ``gpio``、``uart``、``dma``、``can``、``spi`` である。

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
     - ``spi1``
     - MOSI=PA7
     - 無効
   * - LED テープ 1
     - ``spi2``
     - MOSI=PB15
     - 無効
   * - LED テープ 2
     - ``spi3``
     - MOSI=PB5
     - 無効

``watchdog0`` エイリアスは ``iwdg`` を指す。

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
