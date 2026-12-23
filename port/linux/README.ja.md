# ta-link の Linux の HAL

[English](README.md)（英語版が正です）

USB の無線ドングルを、mac80211 のモニタモードで使い、ta-link のフレームを送受信する HAL です。コア（`core/`）はそのまま使います。

## 構成

| 場所 | 中身 |
|---|---|
| `include/ta_link_linux.h` | API と、ドングルの表の型 |
| `src/ta_link_linux.c` | HAL：radiotap＋802.11 のアクションフレームの注入（AF_PACKET）、受信（BPF でふるう）、timerfd、再帰的な mutex。受信とタイマーは 1 本のスレッド（epoll） |
| `src/ta_link_linux_dongle.c` | **ドングルの表**（ドライバー名ごとの、モニタモードの作り方、送る速さの既定、Ack を返すか、確かめた結果）と、IF の準備・後片付け |
| `tools/tl_linux_tool.c` | 道具 `tl-linux`（info、table、setup、restore、ping、listen、echo。SEC とリンク層の再送の選択肢） |
| `tools/cap.py`、`who.py`、`acktest.py` | 調べるための Python（ta-link のフレームを数える、送り手の一覧、Ack の向きの確認） |

## ビルドと使い方（Linux の上で）

```
make                       # build/tl-linux
./build/tl-linux info wlan1
sudo ./build/tl-linux setup wlan1 13          # NetworkManager から外し、モニタモード、ch13
sudo ./build/tl-linux ping wlan1 13 4d4c <相手の MAC> 300 20 --tack 2000 --quiet
sudo ./build/tl-linux listen wlan1 13 4d4c 30
sudo ./build/tl-linux echo wlan1 13 4d4c 60 --tack 2000     # ESP32 の tl_peer からの ping に答える
sudo ./build/tl-linux ping wlan1 13 4d4c <tl_peer の MAC> 500 20 --tack 2000 --echo --quiet
sudo ./build/tl-linux echo wlan1 13 4d4c 60 --peer <tl_peer の MAC> --sec <16 進 32 桁>   # SEC を使う
sudo ./build/tl-linux restore wlan1           # managed に戻し、NetworkManager に戻す
```

`ping`、`listen`、`echo` に共通の選択肢：`--hw-retries N`（相手宛てのフレームのリンク層の再送。0 = ドライバーに任せる、
-1 = 802.11 の ACK を求めない。-1 を勧める。下を見る）、`--peer MAC`（`listen` と `echo` の相手）、`--sec KEY`（その相手に、
この長期の鍵で SEC を求める）、`--sec-tag 16`（組 0x02）、`--sec-keyid N`。`--sec` を付けた `ping` は、セッションができるまで最大 3 秒待ってから送る。

`ping` は、ACK を求める 1 バイトの DATA（0x00）を送り、`DELIVERED` までの時間を測ります。mimuz-link の上の層は 1 バイトのデータを捨てるので、動いている mimuz-link のブリッジにも送れます。

## ドングルを差し替えるとき

1. `tl-linux info <if>` でドライバー名を見る。表になければ「Dongle not in the table」と出て、普通のモニタモードで動かす。
2. `sudo tl-linux setup <if> 13` のあと、`tools/who.py` で ESP32 のフレームが受けられるかを見る。
3. Ack の向きを確かめる（仕様 3 章の 2 番）。
   - ESP32 のブリッジの統計（シリアルで `s`）の `drv_fail` を読む。
   - `sudo python3 tools/acktest.py <if> <ブリッジの MAC> 4d4c 200 20` を実行し、`drv_fail` が増えないことを見る。
   - 対照として `SRC=02:11:22:33:44:55` を付けて実行し、`drv_fail` が増えることを見る（増えなければ、この確かめ方は使えない）。
   - active monitor でないと Ack を返さないドングルなら、表の `mon` を `TL_MON_ACTIVE` にする（ただし MT7612U では、active にすると注入が止まった）。
   - それでも Ack を返さないなら、`TL_MON_IBSS` を試す（IF を IBSS にしてチャンネルに参加させ、送受信は横に足したモニタの IF `<if>m` で行う。RTL8812AU の rtw88 はこれで返すようになった）。IBSS がなければ `TL_MON_AP`（AP を始める。MT7921AU はこれで返すようになった）。
4. `tl-linux ping` で往復を測る。`--rate` を変えて比べる。
5. 表（`src/ta_link_linux_dongle.c`）の行を書き直す（`ack_rx`、`tx_rate_500k`、`state`、`note`）。

## 分かっていること・まだのこと

- SEC（仕様の 10 章）：ESP32-C6 と確かめた（2026-12-23、`tl_peer` の `x` コマンド）。両方の組、両方の向き、鍵の違い（ハンドシェイクが失敗し、何も送られない）、通信中の鍵の取り替え。乱数は `getrandom()`（弱い値には落とさない）。

- MT7612U（mt76x2u）：確かめ済み（2026-12-22、Raspberry Pi 4、カーネル 6.12.75）。
  - ブリッジ（ESP32-S3）への ping、300 回、20 ms 間隔、`--tack 2000`：

    | 速さ | 届いた | 送ってから DELIVERED まで p50 / p95 / p99 / 最大（ms） |
    |---|---|---|
    | 指定なし（1 Mbps） | 300/300 | 1.097 / 1.448 / 3.500 / 8.421 |
    | 6 Mbps（`--rate 12`、表の既定） | 300/300 | 0.636 / 1.120 / 2.364 / 3.900 |
    | 24 Mbps（`--rate 48`） | 300/300 | 0.597 / 1.125 / 4.184 / 4.656 |
    | 54 Mbps（`--rate 108`） | 300/300 | 0.582 / 1.171 / 3.124 / 4.114 |

  - `--tack` を付けない（T_ack 0.8 ms）と、1 Mbps では往復が T_ack より長く、毎回むだな再送が出た（retry 338 回／300 回）。
- 送信の状態（仕様 3 章の 6 番）は出さない。mt76x2u は、注入したフレームの結果を返さない。コアの `hw_ack` は使えない。
- チャンネルの変更は `iw` を実行する（数 ms かかる。チャンネル移動のときだけ）。
- ESP32 から Linux への向き：確かめ済み（`tl-linux echo` と、テスト用のファームウェア `examples/tl_peer`）。アプリの往復は p50 約 1.5 ms。Linux が T-ACK を返すまでが ESP32 どうしより遅いので、ESP32 側の T_ack は 2 ms か自動の調整にする。
- Linux 側の再送（最初の試験で 3 割ほど）：`--hw-retries -1` で約 5% に減った（2026-12-23）。原因の多くは、ACK の遅れではなく、ドングル自身のリンク層の再送で待ち行列が遅れていたこと（下の「直したこと」）。
- MT7610U（mt76x0u）：確かめ済み（2026-12-22）。使えるが、MT7612U より p50 で約 0.35 ms 遅い。
- RTL8812AU（rtw88）：確かめ済み（2026-12-22）。カーネル 6.12 にはドライバーがないので、lwfinger/rtw88 をビルドして試す間だけ読み込んだ。普通のモニタでは Ack を返さないので、`TL_MON_IBSS`（IF を IBSS にして参加させ、送受信は横に足したモニタの IF `<if>m` で行う）を使う。p50 は MT7612U より約 0.6 ms 遅い。
  - 読み込み：ビルドした lwfinger/rtw88 のフォルダーで `make -j4 && for m in rtw_core rtw_usb rtw_88xxa rtw_8812a rtw_8812au; do sudo insmod $m.ko; done`
  - 外す：`tl-linux restore wlan1` のあと `for m in rtw_8812au rtw_8812a rtw_88xxa rtw_usb rtw_core; do sudo rmmod $m; done`
- MT7921AU（mt7921u）：確かめ済み（2026-12-22）。普通のモニタでは Ack を返さず、IBSS もないので、`TL_MON_AP`（IF で AP を始め、送受信は横に足したモニタの IF `<if>m` で行う）を使う。mimuz-link の PING 往復 p50 1.50 ms。
- RTL8188CUS（rtl8192cu）：使えない（2026-12-22）。普通のモニタでは ESP32 のフレームを受けられない。IBSS ＋ モニタなら Ack は返すが、受信が p50 11 ms 遅れ、全員宛ても届かない。

## 直したこと（2026-12-22）

- `tl_linux_init` は、`setup_if` を指定しないとき、始めのチャンネルを覚えるだけで、IF のチャンネルを変えていなかった。
  前の実行と同じチャンネルで始めるときは気付かなかったが、Linux 版のブリッジを ch 1 で始めたとき、IF は ch 13 のままだった
  （クライアントはつながっては切れるのを繰り返した）。今は、`setup_if` がなくても、必ず `tl_linux_if_set_channel` で合わせる
  （MT7612U では約 0.9 秒かかる）。

- 相手宛てのフレームの、ドングルのハードウェアの再送を選べるようにした（`tl_linux_opt_t.hw_retries`。0 = ドライバーに任せる、
  -1 = 802.11 の ACK を求めない、1〜15 = radiotap の DATA_RETRIES）。MT7612U で、信号の弱い相手へのハードウェアの再送により
  ドライバーの待ち行列に 222 個溜まり、送信が 1 秒ほど遅れて崩れた。-1 で直った。DATA_RETRIES は mt76 では効かなかった。
  ta-link の上のアプリ（mlink-bridge、mlink-port）は -1 を既定にした。HAL の既定（0）は、今までの試験と比べられるよう変えていない
