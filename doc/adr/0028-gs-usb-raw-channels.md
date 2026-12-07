---
status: Proposed
date: 2026-12-07
---

# 0028. ハブに入れない CAN を、gs_usb の別のチャネルとしてホストに見せる

## Status

Proposed

## Context

RC26 MainAir V01 には CAN のコネクタが 2 つある（CAN0 = FDCAN3、CAN1 = FDCAN2）。
`rc26-mainair-usb` は、USB と CAN0 をハブで 1 本の論理バスにし、ホストには gs_usb のチャネル 1 本で見せる。
CAN1 は、ホストからは見えない。

これまで MainAir で動いていたファームウェアは、2 つのコネクタを gs_usb の 2 チャネルとしてホストに見せていた。
機体の配線とホストのソフトは、その形を前提にしている。
fibril_can の基板を CAN1 のコネクタにつないだ機体を、配線を変えずに移す要求がある（2026-12-07）。

[ADR 0015](0015-hub-joins-fibril-can-only.md) は、モータのバスを gs_usb の別のチャネルにする案を、要求が無いので作らないとしていた。

## Decision

1. **`fibril,gs-usb-raw-channels` の `cans` に書いた CAN を、ハブのチャネルの後に、gs_usb のチャネルとして足す。** ホストはそれを普通の CAN のアダプタとして扱い、ビットレートを決め、すべてのフレームを送受信する。ハブには入れない。
2. **この基板の node は、そのバスに参加しない。** ハブの外なので、node のフレームは流れず、そのバスのフレームも node に届かない。
3. **MainAir では、CAN1 を足す snippet `rc26-mainair-usb-can1` を置く。** FDCAN2 を確保するので、CAN1 でアクチュエータを駆動する snippet とは重ねられない。
4. **USB の製造者の文字列とシリアル番号を Kconfig で変えられるようにする**（`FCAN_TRANSPORT_GS_USB_MANUFACTURER`、`FCAN_TRANSPORT_GS_USB_SERIAL_FIXED`、`FCAN_TRANSPORT_GS_USB_SERIAL`）。既定は今までどおり CANnectivity と MCU の固有番号である。前のファームウェアと同じ文字列にすれば、ホストの udev の規則（インタフェースの名前の付け方）をそのまま使える。

## Consequences

- ホストに見える CAN が 2 本になり、fibril_can の bridge もバスごとに 1 つずつ要る。2 本のバスの node_id は重ねない（重ねるなら bridge の `name_remap` で頭を分ける）。
- 生のチャネルのビットレートは、ホストが開いたときに決める。devicetree の値は、開くまでの仮の値である。
- 固定のシリアル番号は、同じ文字列の基板を 2 枚同じホストにつなぐと、つないだ順でしか区別できない。

## 却下した選択肢

**ハブの相手（`peers`）に FDCAN2 を足し、2 つのコネクタを 1 本の論理バスにする。**
ホストには 1 本しか見えず、前のファームウェアの 2 本の形を前提にした配線とホストのソフトを直すことになる。
CAN0 と CAN1 の両方に fibril_can の基板があるときは、この形の方が bridge が 1 つで済むので、そのときに選べばよい。

**CAN1 の基板を CAN0 のコネクタにつなぎ替える。**
ファームウェアを変えずに済むが、機体ごとに配線を直す必要があり、CAN1 にあった基板を CAN0 の基板と同じバスにまとめることになる。
