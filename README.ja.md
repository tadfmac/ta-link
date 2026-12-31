# ta-link

[English](README.md)（英語版が正です）

ta-link は、近距離の無線のための、遅延の小さい、コネクションのないトランスポートです。このリポジトリは、そのリファレンス実装です。

- 移植しやすい C99 のコア
- ESP32 の HAL（ESP-IDF と Arduino）
- Linux の HAL（USB の無線アダプター）
- IEEE 802.15.4 のフレームを使う HAL（250 kbit/s は ESP32-C6 と EFR32MG24、2 Mbit/s は nRF52840 と EFR32MG24）

フレームは、IEEE 802.11 のベンダー固有のアクションフレームか、IEEE 802.15.4 のフレームに入れて運びます。機器どうしが、アクセスポイントも、接続も、IP も使わずに、直接やり取りします。

- 仕様：[draft-kodama-talink-00](https://tadfmac.github.io/ta-link-spec-draft/)（英語と日本語訳）。原稿は [tadfmac/ta-link-spec-draft](https://github.com/tadfmac/ta-link-spec-draft)。下の節の番号は、この仕様のものです。
- 状態：**実験的**。API、ワイヤーの形、名前は、まだ変わることがあります。802.11 では、0.1.4 を、ESP32-S3、ESP32-C6、ESP32-C3、Linux（Raspberry Pi 4 と MT7612U のアダプター）の間で、実機で確かめました（各 1 台、短時間の試験）。0.1.5 と 0.1.6 は、この部分を変えていません。802.15.4 では、0.1.5 を、ESP32-C6 と EFR32MG24 の間で確かめました。2 Mbit/s では、0.1.6 を、1 つの机の上の nRF52840 2 台と EFR32MG24 の間で確かめました。別々に書かれた実装はまだありません。
- 上で動くアプリケーション：[mimuz-link](https://github.com/mimuz/mimuz-link)（遅延の小さい MIDI）は、ESP-NOW の代わりに ta-link を使えます。

## 版

| 実装 | 仕様 | ワイヤーの版（`TL_VERSION`） |
|---|---|---|
| 0.1.4〜0.1.6 | 0.1.6 は 0.1.12、0.1.5 は 0.1.11、0.1.4 は 0.1.11 の IEEE 802.11 の上だけ | 1（Company ID の EA:2D:31） |
| 0.1.2、0.1.3 | 0.1.10 | 1（プロトコル番号あり） |
| 0.1.1 | 0.1.8 | 1（プロトコル番号なし） |
| 0.1.0 | 0.1.6 | 4 |

行の違う版はフレームの形が違い、互いに通じません。すべての機器を一緒に更新してください。リンクアシストモードでは、違う版の機器に送ったデータでも、送信側が DELIVERED を通知することがあります。ta-link が破棄したフレームにも、Wi-Fi のハードウェアが ACK を返すためです。0.1.6 は、nRF52840 と EFR32MG24 での 2 Mbit/s を加えました。802.11 と、250 kbit/s の 802.15.4 の動作は変えていません。0.1.5 は、IEEE 802.15.4 への対応（[port/ieee802154](port/ieee802154/README.ja.md)）を加えました。802.11 の動作は変えていません。0.1.4 では、即時モードの T_ack の既定値を 0.8 ms から 2 ms に変え、不要な再送を大きく減らしました。また、仮の識別子 32:22:E5 を、IEEE が割り当てた Company ID の EA:2D:31 に替えました。0.1.3 は、確認済みのチップに ESP32-C3 を加えただけで、ほかは変えていません。0.1.2 から、フレームの識別子の後にプロトコル番号が入ります（仕様の 4.4 節）。仕様が早い段階の案なので、ワイヤーの版は 1 から付け直しました（仕様の変更の履歴 0.1.8）。プロトコル番号を加えたときは 1 のままにしたので、ワイヤーの版だけでは 0.1.1 と 0.1.2 を見分けられません。

0.1.0 と 0.1.1 には、任意の認証つき暗号化（SEC）も入っていました。仕様 0.1.10 とこの実装にはありません。古い版の SEC は使わないでください。ta-link はデータを守らないので、守りが要る上位層は自分で用意します。

3 つの番号は、互いに独立しています。

- 実装の版は、変更の大きさにかかわらず、リリースごとに 0.0.1 ずつ上げます。版の番号からは、通じるかどうかは分かりません。上の表で確かめてください。
- 仕様の版は、仕様の文が変わると上がります。仕様の文だけの直しでは、実装を出し直す必要はありません。
- ワイヤーの版は、フレームごとに入る値です。受け手は完全に一致するものだけを受け入れるので、ワイヤーの版が違う機器どうしは通じません。

コア、各 HAL、Arduino のライブラリーは、1 つの版と 1 つのタグ（`v0.1.6`）を共にします。コードには 3 つの番号を定義しています。

- `TL_LIB_VERSION`（"0.1.6"）
- `TL_SPEC_VERSION`（"0.1.12"）
- `TL_VERSION`（0x01）

`tl-linux` は使い方の表示に、例のスケッチは `m` のコマンドで、これらを表示します。

## 構成

| 場所 | 中身 |
|---|---|
| `core/include/ta_link.h` | 上位層の API（`tl_*`） |
| `core/include/ta_link_hal.h` | コアと無線の間の境界（HAL）。PHY に依存しない |
| `core/src/ta_link.c` | コア。C99、OS に頼らない、動的なメモリの確保をしない |
| `core/test/` | PC の上で動く単体テスト（偽の HAL を使う。`make`） |
| `port/esp32/ta_link/` | ESP-IDF のコンポーネント（コア＋ESP32 の HAL） |
| `port/linux/` | Linux の HAL（USB の無線アダプター、mac80211 のモニタモード＋注入）と道具 `tl-linux`。[port/linux/README.ja.md](port/linux/README.ja.md) を参照 |
| `port/ieee802154/` | IEEE 802.15.4 のフレームを使う HAL（250 kbit/s は ESP32-C6 と EFR32MG24、2 Mbit/s は nRF52840 と EFR32MG24）と、その単体テスト。[port/ieee802154/README.ja.md](port/ieee802154/README.ja.md) を参照 |
| `arduino/` | コアと、ESP32 と IEEE 802.15.4 の HAL から作る Arduino のライブラリー（`sync.sh` が `ta_link/src` に写す） |
| `examples/tl_peer/` | ESP32 の Arduino のスケッチ。ping、エコー、統計を、シリアルのコンソールから操作する。`tl-linux` との試験に使う |
| `examples/tl_peer_154/` | 同じ種類のスケッチの、IEEE 802.15.4 のフレームを使う版。ESP32-C6、XIAO MG24、XIAO nRF52840 用 |

## 使い始める

### 単体テスト（C のコンパイラーのある PC）

```
cd core/test
make
```

コアの試験をビルドして走らせます。802.15.4 の HAL の試験は、`port/ieee802154/test` で `make` を実行します。

### ESP32（ESP-IDF）

1. プロジェクトの `CMakeLists.txt` に `set(EXTRA_COMPONENT_DIRS <このリポジトリ>/port/esp32)` を加える。
2. `ta_link` を REQUIRES に入れる。
3. Wi-Fi を STA で起動したあと、`tl_esp32_start()` を呼ぶ。

先に、下の「版とチップの固定」を読んでください。

### ESP32（Arduino）

`arduino/sync.sh` を一度実行します。`core/` か `port/` を変えたときも、そのたびに実行します。そのあと `arduino/ta_link` をライブラリーとして使います。

```
sh arduino/sync.sh
arduino-cli core install esp32:esp32@3.3.8
arduino-cli compile --libraries arduino --fqbn esp32:esp32:esp32c6 examples/tl_peer
```

### Linux

```
cd port/linux
make
sudo ./build/tl-linux setup wlan1 13
sudo ./build/tl-linux ping wlan1 13 4d4c <相手の MAC> 300 20 --tack 2000 --hw-retries -1
sudo ./build/tl-linux restore wlan1
```

使える USB の無線アダプターは一部だけです。[port/linux/README.ja.md](port/linux/README.ja.md) の表を見てください。

### IEEE 802.15.4

[port/ieee802154/README.ja.md](port/ieee802154/README.ja.md) を見てください。

## コアがすること

- フレームの組み立てと確認（4 章）、受け取りの検査（5 章）。ネットワーク番号と宛先での選別を含む。
- ACK と再送（6 章）。
  - 受け手は、重複でも T-ACK をすぐ返し、返した後に上位層に渡す。
  - 送り手は、相手ごとに最大 `TL_WINDOW` 個まで ACK を待てる。
  - 結果は DELIVERED / SENT / NO_ACK / EXPIRED / TX_FAIL。
  - リンク層を使うやり方（`cfg.hw_ack`、6.4 節）：リンク層の Ack で早く確かめる。T-ACK は遅らせてまとめるか、DATA に載せる（6.7 節）。
- 重複の除去（相手ごとに 32 個の窓）と、送り手の起動ごとの値（7 章）。相手の値が変わったら重複の記録を作り直し、`TL_EV_PEER_RESTARTED` を出す。
- T_ack の自動の調整（任意。8.2 節）。
  - TCP と同じ計算（srtt＋4×rttvar）を使う。
  - 往復の時間は、RT の付いていない ACK からだけ測る。
  - 待つ時間に 0〜T_ack/4 のゆらぎを足す（`cfg.no_jitter` で止める）。
- 時計の守り（8.1 節）。HAL の時刻が戻ったら：
  - 戻った分を、止まっていた時間とみなす。
  - タイマーを設定し直す。
  - `TL_EV_CLOCK_BACK` で知らせる。

  HAL は、その時計とは別の手段で、定期的にコアを呼ぶ必要もある。ESP32 の HAL は、FreeRTOS のタイマーで 50ms ごとに `tl_now()` を呼ぶ。
- 止まる知らせ（CTRL 0x02、8.4 節）：`tl_announce_busy(ms, repeat)`。受けた側は、その相手への送信と再送を、回数に数えずに後へ回す。
- チャンネル移動の知らせと、それに従う移動（9.1 節）。
- 応答しない相手（6.9 節）。
  - `cfg.unresp_after` 回続けて NO_ACK なら、`TL_EV_PEER_UNRESPONSIVE` を出す。
  - そのあと ACK が来たら、`TL_EV_PEER_RESPONSIVE` を出す。
  - `tl_peer_info()` で状態を読める。
- ACK 待ちの枠（6.8 節）：全体のうち `TL_SLOT_RESERVE`（既定 2）個を、ACK を待っていない相手のために残す。`tl_set_slot_reserve()` で変えられる。
- 相手ごとの統計（「起動から」と「つながってから」）を `tl_peer_stats()` で読める。イベントの記録 `tl_event_log()` は、直近の `TL_LOG_N` 個を残す。
- `tl_peer_del()` は、相手を「追い出してよい」に戻すだけ。その相手について覚えている内容（統計、重複の記録）は残す。
- ESP32 では、受信、ACK、再送の関数を IRAM に置く（`TL_NO_IRAM` で止める）。

## ESP32（IEEE 802.11）

仕様は HAL を含まず、チップに依存しません。ESP32 に固有のことは、ここと `port/esp32/` に書きます。

### 仕様どおりに動かす設定

フレームの形は、HAL の設定にかかわらず、常にワイヤーの版 1 の形です。

| 設定 | 値 | 仕様 |
|---|---|---|
| `tl_esp32_opt_t.exp` | 32（受信のフック）。0 ならプロミスキャスで受ける | フレームの形には関係しない（ESP32 の受信の経路の選び方） |
| `tl_config_t.hw_ack` | true | 6.4 リンク層を使うやり方 |
| `tl_config_t.hw_result_late` | false（既定） | 6.4.3 早い知らせ |
| `tl_config_t.ack_delay_us` / `e2e_wait_us` | 0（既定：2000µs、相手ごとに測る） | 6.6、8.3 |

mimuz-link の ta-link 版は、この設定を使います。

### メモ

- **Address 3：** ESP32 のドライバーは、Address 3 が自分の MAC でないと、送信の関数と受信の処理が長くなった。往復は、ESP32-C6 どうしで 10〜24µs、ESP32-S3 がかかわる組で 29〜78µs 延びた。受信のフック（exp bit5）の経路では、全員宛てのフレームは Address 3 が FF でないと受けない。4.3 節の Address 3 の決まりは、この 2 つを満たすように選んだ。
- **リンク層の Ack の取り違え：** `esp_wifi_80211_tx` は、相手宛てのフレームについて、近くで聞こえたほかの送り手宛ての Ack を自分への Ack として、成功と知らせることがある。6.4.3 節が、リンク層の成功の後も T-ACK を求めるのは、このため。
- **送信の結果：** 混んでいると、`esp_wifi_80211_tx` の完了のコールバックの `info->data` が、別のフレームを指すことがあった。HAL は、送った順に記録した宛先と番号で照合する。
- **受信：**
  - 受信のフック（exp bit5）は、Wi-Fi ドライバーの公開されていない関数（`ieee80211_recv_action_register`）を使う。
  - RSSI は、MAC ヘッダーの前の `rx_ctrl` から読む。ESP32-C6 では 92 バイト前、ESP32-S3 と ESP32-C3 では 48 バイト前。
  - `esp_wifi_internal_configure_wake_window(1, 0xffff)` がないと、相手宛てのフレームにハードウェアが Ack を返さない。
- **時計：** ESP32-C6 で、`esp_timer` の時刻が後ろへ戻ったことがある（約 2,900 秒と約 340 秒）。HAL は、FreeRTOS のタイマーで 50ms ごとにコアを呼ぶ（8.1 節）。
- **止まる時間：** ESP32-C6 では、フラッシュへの書き込みと消去で最大 14ms 止まる。受信、ACK、再送の関数は IRAM に置く。
- **送信の断り：** HAL の立て直しの関数 `tl_esp32_restart_wifi(full)` は、前後の空きヒープを記録する。`tl_esp32_pause()` は送受信を止める。ドライバーが送信を断り続けたら、HAL は `TL_EV_TX_REFUSED` を出す（`opt.refuse_ms`、既定 1 秒。8.5 節）。
- **乱数：** `esp_random()`。無線が動いている間は真の乱数になる。

### 版とチップの固定

受信のフック（exp bit5）の経路で、ESP32 の HAL は次の 2 つの内部に頼っています。

- Wi-Fi ドライバーの公開されていない関数（`ieee80211_recv_action_register` など）
- MAC ヘッダーの前にある `rx_ctrl` の位置（チップで違う）

動作を確かめたのは次の組み合わせだけです。それ以外では、ビルドがエラーで止まります（`ta_link_esp32.c` の先頭を参照）。

| | 確かめた版 |
|---|---|
| ESP-IDF | 5.5.4 |
| Arduino | esp32 core 3.3.8（中身は ESP-IDF 5.5.4。`arduino-cli core install esp32:esp32@3.3.8`） |
| チップ | ESP32-C6（`rx_ctrl` は MAC ヘッダーの 92 バイト前）、ESP32-S3 と ESP32-C3（48 バイト前） |

別の版やチップで試すときは、`TL_ALLOW_UNTESTED_IDF` を定義します。エラーが警告になりますが、動作は保証しません。版を上げるときは、`TL_TESTED_IDF` を書き換える前に、次を確かめ直します。

- フックの関数の形
- `rx_ctrl` の位置
- 起床窓の設定（`esp_wifi_internal_configure_wake_window`）

これは ESP32 の実装の制約で、プロトコルの制約ではありません。フックを使わない受け方（プロミスキャス、ROC）は、公開の API だけで動きます。

## まだしていないこと

- **起動し直した後の待ち（7 章）：** 起動の後、前の起動の最後のフレームから T_BACKSTOP（30ms）たつまでは送らない決まりがある。コアはこれを強制しない。ESP32 は、再起動に数百 ms かかるので、自然に満たす。機器を再起動せずに `tl_init` をやり直すなら、30ms 待つこと。T_BACKSTOP は、802.15.4 では 60ms、2 Mbit/s では 20ms。
- 送信の速度を相手ごとに変えること。
- 電波を休ませること。
- Linux での IEEE 802.15.4。

## ライセンス

Copyright 2026 D.F.Mac. @TripArts Music

Apache License 2.0 で公開します。[LICENSE](LICENSE) と [NOTICE](NOTICE) を見てください。

仕様は、別に CC BY 4.0 で公開しています。
