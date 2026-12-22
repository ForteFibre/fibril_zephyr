# バーニアエンコーダの読み出し

絶対値エンコーダ 2 個から大ギヤの位置を求め、0.5 秒ごとに状態をログに出すサンプル。
モータには何も送らない。大ギヤは手で回す。

`boards/fibril_robomaster_miniv1.overlay` は、53 歯の大ギヤに 17 歯（アドレス 0x10）と 19 歯（0x14）のピニオンを噛み合わせた機構の設定である。

```shell
west build -b fibril_robomaster_miniv1 samples/drivers/vernier
west flash
```

## 出力

| 項目 | 中身 |
| --- | --- |
| `ret` | `encoder_get_feedback()` の戻り値。0 なら位置を使える |
| `pos`、`mdeg` | 大ギヤの位置。65536 counts/rev と、1/1000 度 |
| `vel` | 大ギヤの速度（counts/s） |
| `epoch` | 位置を採り直した回数 |
| `a`、`b` | 2 つの入力の `single_turn` |
| `mismatch`、`max` | 2 つの読みの食い違いと、その最大（1/1000 歯） |
| `skew_us` | A を読んでから B を読むまでの時間 |
| `rejects` | 捨てた数。食い違いが大きい / 別の回転になった |
| `failures` | 戻り値が 0 でなかった回数 |
| `errors` | 入力ごとの読み取りの失敗の数。A / B |

`ret` が 0 にならないときは、シェルの `amt21 stats encoder@10` と `amt21 stats encoder@14` で、どちらの入力が応答していないかを見る。

値の意味と零点の合わせ方は [doc/drivers/vernier.md](../../../doc/drivers/vernier.md) にある。
