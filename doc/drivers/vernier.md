# バーニアエンコーダ（`fibril,vernier-encoder`）

1 回転の中の角度しか分からない絶対値エンコーダ 2 個から、大ギヤの数回転ぶんの絶対位置を求めるドライバ。
範囲の中なら、電源を入れた直後から位置が分かる。

共通のエンコーダインタフェースは [include/drivers/encoder.h](../../include/drivers/encoder.h)、このドライバ固有の診断は [include/drivers/encoder/vernier.h](../../include/drivers/encoder/vernier.h) にある。
判断の理由と却下した案は [ADR 0029](../adr/0029-vernier-encoder-driver.md) にある。

## 原理

大ギヤに、歯数が nA と nB のピニオンを噛み合わせる。
大ギヤが t 歯ぶん動くと、2 つのピニオンは t を nA と nB で割った余りを示す。
両方の余りに合う t は lcm(nA, nB) 歯ごとに 1 つしかない。

| 大ギヤ | ピニオン | 一意に決まる範囲 | 大ギヤの回転数 |
| --- | --- | --- | --- |
| 53 | 17、19 | 323 歯 | 6.09 |
| 168 | 24、26 | 312 歯 | 1.86 |

起動したときの大ギヤは、零点からこの範囲の半分以内にいるとみなす。
通電中は範囲を超えて回っても追い続けるが、範囲の外で電源を切ると、次の起動で位置を誤る。

**何周でも回る軸では、lcm(nA, nB) が大ギヤの歯数で割り切れる組み合わせを選ぶ。**
割り切れないと、範囲を超えて回した後の再起動で、1 回転の中の角度まで誤る。
上の 2 つの組み合わせは、どちらもこの条件を満たさない。

## デバイスの構成

```devicetree
vernier: vernier-encoder {
        compatible = "fibril,vernier-encoder";
        inputs = <&pinion_a &pinion_b>;
        input-teeth = <17 19>;
        gear-teeth = <53>;
};
```

入力は、`single_turn` を 16 bit 以下で返す encoder クラスの device なら何でもよい。
2 つの入力は、大ギヤの同じ向きの回転で、どちらも値が増えるように取り付ける。
各プロパティの単位と範囲は [binding](../../dts/bindings/encoder/fibril,vernier-encoder.yaml) にある。

`gear-teeth` は、歯数を大ギヤの回転に換算するときにだけ使う。
間違えても故障としては検出されず、角度の倍率がずれる。

### 実行時に決める

`CONFIG_ENCODER_VERNIER_RUNTIME_SLOTS` を 1 以上にすると、入力も歯数も持たない device（枠）がその数だけできる。
`vernier_slot(index)` で取り、`vernier_slot_assign()` で入力と歯数を 1 回だけ当てる。
当てるまでは `-ENODATA` を返す。
fibril_can の `CompositeEncoder` が、起動時の param から当てるのに使う（[doc/apps.md](../apps.md) の「合成エンコーダ」）。

## 零点を合わせる

2 つのピニオンの読みは、大ギヤの零点でどちらも 0 になっている必要がある。
方法は 2 つある。

- **エンコーダに保存する**：大ギヤを零点に合わせて `encoder_set_zero()` を呼ぶ。両方の入力の `encoder_set_zero()` に渡る。
- **devicetree に書く**：大ギヤを零点に合わせて 2 つの入力の `single_turn` を読み、`input-zero-counts` に書く。このとき `encoder_set_zero()` は `-ENOTSUP` を返す。

合わせていないと、2 つの読みの食い違いにその分が上乗せされる。

## 値の意味

| フィールド | 中身 |
| --- | --- |
| `position` | 大ギヤの位置。65536 counts/rev |
| `velocity` | 2 つの入力の速度の平均を、大ギヤの counts/s に換算した値 |
| `single_turn` | 大ギヤの 1 回転の中の角度（0〜65535）。`encoder_set_position()` の影響を受けない |
| `sample_cycle`、`sample_interval_us` | 入力 A の値 |
| `error_count` | 捨てたサンプルの数。入力の読み取りの失敗は、入力の側で数える |

位置は 2 つのピニオンの示す位置の中間である。
片方だけのバックラッシは半分になって現れる。

## 誤りの扱い

ドライバはスレッドもタイマも持たない。
`encoder_get_feedback()` が呼ばれたときに、2 つの入力の最新の値を評価する。

| 起きたこと | 戻り値 | 位置 |
| --- | --- | --- |
| 起動の後、`confirm-samples` 回の一致を待っている | `-ENODATA` | 無い |
| 片方の入力が新しくない | `-EAGAIN` | 前の値のまま |
| 片方の入力がオフライン | `-EIO` | 前の値のまま |
| 2 つの読みの食い違いが `max-mismatch-millitooth` を超えた | `-EAGAIN` | 前の値のまま |
| ピニオン A が別の回転にいるという結果になった | `-EAGAIN` | 前の値のまま |
| 上の 2 つが `confirm-samples` 回続いた | `-EIO` | 前の値のまま |

別の回転という結果が `confirm-samples` 回続けて同じなら、それを新しい位置として採り、`position_epoch` を進める。
入力 A が途切れている間に、ピニオンが半回転以上動いたときに起きる。

**食い違いは、歯数の最大公約数の半分（17 と 19 なら 0.5 歯）を超えると、別の回転での小さい食い違いと区別できない。**
起動時にはこれを見分ける手がかりが無い。
既定の `max-mismatch-millitooth` の 250 は、本当の食い違いが 0.25〜0.75 歯のときに誤った位置を出さずに捨てる値である。

## 立ち上げ

`vernier_get_diagnostics()` の `max_mismatch_millitooth` を見ながら、大ギヤを範囲の端から端まで両方向に回す。
0 に近いほど余裕がある。
250 に近づくなら、零点の合わせ方、バックラッシ、ピニオンの偏心を疑う。

### 往復させて片寄りを消す

大ギヤを 1 か所で止めて零点を合わせると、その位置の偏心とバックラッシのぶんだけ、食い違いが片寄る。
範囲の端から端まで往復させて食い違いの最大と最小を取り、その中央を 0 に寄せると、許容までの余裕が両側で等しくなる。
中央が `m` 歯のとき、入力 B の `input-zero-counts` に `-m × 16384 / (B の歯数)` を足す（14 bit の入力の場合）。

`samples/drivers/vernier` の機構（53 / 17 / 19 歯）で測った値を示す。

| 条件 | 食い違い（歯） |
| --- | --- |
| 補正前、90 deg/s の往復 | -0.26〜+0.07 |
| 入力 B に 84 counts を足した後、90 deg/s の往復 | -0.17〜+0.16 |
| 同じ補正で 720 deg/s の往復 | 絶対値の最大 0.24（捨てた読みは 0 回） |
| 同じ補正で 1440 deg/s の往復 | 絶対値の最大 0.35（捨てた読みは 4 回） |

1440 deg/s で食い違いが増える原因は確かめていない。

`samples/drivers/vernier` が、これらの値を 0.5 秒ごとに出す。

## テスト

- [tests/drivers/encoder/vernier](../../tests/drivers/encoder/vernier/src/main.c) — 範囲の全体での復元、範囲を超えた追従、読み取りの時刻の差の補正、食い違いと誤った回転の棄却、入力の途絶からの復帰

```shell
west twister -T tests/drivers/encoder/vernier --integration
```
