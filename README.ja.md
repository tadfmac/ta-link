# ta-link

[English](README.md)（英語版が正です）

ta-link は、近距離の無線のための、遅延の小さい、コネクションのないトランスポートです。このリポジトリは、そのリファレンス実装です。

- 移植しやすい C99 のコア
- ESP32 の HAL（ESP-IDF と Arduino）
- Linux の HAL（USB の無線アダプター）

今は、フレームを IEEE 802.11 のベンダー固有のアクションフレームに入れて運びます。機器どうしが、アクセスポイントも、接続も、IP も使わずに、直接やり取りします。

- 仕様：[draft-kodama-talink-00](https://tadfmac.github.io/ta-link-spec-draft/)（英語と日本語訳）。原稿は [tadfmac/ta-link-spec-draft](https://github.com/tadfmac/ta-link-spec-draft)。下の節の番号は、この仕様のものです。
- 状態：**実験的**。API、ワイヤーの形、名前は、まだ変わることがあります。2 つの HAL の間では確かめましたが、別々に書かれた実装はまだありません。
- 上で動くアプリケーション：[mimuz-link](https://github.com/mimuz/mimuz-link)（遅延の小さい MIDI）は、ESP-NOW の代わりに ta-link を使えます。

## 版

| 実装 | 仕様 | ワイヤーの版（`TL_VERSION`） |
|---|---|---|
| 0.1.0 | 0.1.6 | 4 |

3 つの番号は、互いに独立しています。

- 実装は [セマンティック バージョニング](https://semver.org/lang/ja/) に従います（プロトコルが実験的な間は 0.MINOR.PATCH）。
  - PATCH：直し。API（`ta_link.h`）とワイヤーの形は変わらない。
  - MINOR：API が変わる、仕様の機能を足す、新しいワイヤーの版に対応する。
  - 1.0.0：仕様が実験的でなくなり、API とワイヤーの形を保つと決めたとき。
- 仕様の版は、仕様の文が変わると上がります。仕様の文だけの直しでは、実装を出し直す必要はありません。
- ワイヤーの版は、フレームごとに入る値です。受け手は完全に一致するものだけを受け入れるので、ワイヤーの版が同じ機器どうしだけが通じます。

コア、2 つの HAL、Arduino のライブラリーは、1 つの版と 1 つのタグ（`v0.1.0`）を共にします。コードには 3 つの番号を定義しています。

- `TL_LIB_VERSION`（"0.1.0"）
- `TL_SPEC_VERSION`（"0.1.6"）
- `TL_VERSION`（0x04）

`tl-linux` は使い方の表示に、例の `tl_peer` は `m` のコマンドで、これらを表示します。

## 構成

| 場所 | 中身 |
|---|---|
| `core/include/ta_link.h` | 上位層の API（`tl_*`） |
| `core/include/ta_link_hal.h` | コアと無線の間の境界（HAL）。PHY に依存しない |
| `core/src/ta_link.c` | コア。C99、OS に頼らない、動的なメモリの確保をしない |
| `core/include/tl_ascon.h`、`core/src/tl_ascon.c` | SEC のための Ascon-AEAD128 と Ascon-CXOF128（NIST SP 800-232） |
| `core/test/` | PC の上で動く単体テスト（偽の HAL を使う。`make`） |
| `port/esp32/ta_link/` | ESP-IDF のコンポーネント（コア＋ESP32 の HAL） |
| `port/linux/` | Linux の HAL（USB の無線アダプター、mac80211 のモニタモード＋注入）と道具 `tl-linux`。[port/linux/README.ja.md](port/linux/README.ja.md) を参照 |
| `arduino/` | コアと ESP32 の HAL から作る Arduino のライブラリー（`sync.sh` が `ta_link/src` に写す） |
| `examples/tl_peer/` | ESP32 の Arduino のスケッチ。ping、エコー、統計、SEC を、シリアルのコンソールから操作する。`tl-linux` との試験に使う |

## 使い始める

### 単体テスト（C のコンパイラーのある PC）

```
cd core/test
make
```

次をビルドして走らせます。

- コアの試験（SEC ありと、SEC なし `TL_SEC=0`）
- Ascon の既知の答えの試験
- SEC の試験（2 つのコアを 1 つのプログラムでつなぐ）

SEC の試験では、仕様の付録 A の保護したフレームの例と同じバイト列をコアが作ることも確かめます。

### ESP32（ESP-IDF）

1. プロジェクトの `CMakeLists.txt` に `set(EXTRA_COMPONENT_DIRS <このリポジトリ>/port/esp32)` を加える。
2. `ta_link` を REQUIRES に入れる。
3. Wi-Fi を STA で起動したあと、`tl_esp32_start()` を呼ぶ。

先に、下の「版とチップの固定」を読んでください。

### ESP32（Arduino）

`arduino/sync.sh` を一度実行します。`core/` か `port/esp32/` を変えたときも、そのたびに実行します。そのあと `arduino/ta_link` をライブラリーとして使います。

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

### SEC（10 章）

相手ごとに選べる認証つき暗号化。既定では使わない。`TL_SEC=0` でビルドから外せる。

| 項目 | 実装 |
|---|---|
| 有効にする | `tl_peer_set_sec(mac, &opt)` を、`opt.required = true` で呼ぶ。スイート（`TL_SEC_SUITE_ASCON_T64` = 0x01、必須。または `TL_SEC_SUITE_ASCON_T128` = 0x02）、鍵の ID、16 オクテットの長期の鍵を渡す。条件：相手を `tl_peer_add()` で足してあること、HAL に `rand32`（暗号に使える乱数）があること。最大 `TL_SEC_MAX_PEERS`（既定 8）台 |
| ハンドシェイク | SEC Init / Resp / Fin（CTRL 0x03〜0x05）。始めるのは、保護を有効にしたとき、セッションがないのに送ろうとしたとき、知らないセッションの保護されたフレームが来たとき、`tl_sec_rekey()` を呼んだとき。SEC Init が交差したら、MAC の小さい側が始め手のまま。イベントは `TL_EV_SEC_ESTABLISHED` と `TL_EV_SEC_FAILED` |
| 保護するフレーム | 相手宛ての DATA、ACK、CTRL。Busy とチャンネル移動も、セッションのある相手それぞれに保護した写しを送る。全員宛ては保護しない |
| セッションがないときの送信 | 保護が要る相手への `tl_send()` は `TL_ERR_NOSESSION` を返す。保護のないフレームには落とさない |
| 受信 | 保護が要る相手からの、保護のないフレームは捨てる。例外は、全員宛ての DATA（`tl_rx_info_t.sec = false` として渡す）と SEC Init / Resp。再生は捨てる（32 ビットの計数。ACK は増えていくこと） |
| 鍵の取り替え | 新しいセッションが有効になった後、両方の側が前のセッションを PREV_HOLD（1 秒）の間、受信用に残す。こうして、切り替えの前に送ったフレームの送り直しも受け入れる。計数が一周しないうちに新しいセッションを始める |
| 前もっての計算 | `tl_sec_idle()` が、次に来そうなフレームの Ascon の初期化を前もって計算する。優先度の低いタスクから呼ぶ。nonce が一致したときだけ使う |
| 上限 | `tl_get_limits()` の `max_payload_sec` |

## ESP32

仕様は HAL を含まず、チップに依存しません。ESP32 に固有のことは、ここと `port/esp32/` に書きます。

### 仕様どおりに動かす設定

フレームの形は、HAL の設定にかかわらず、常にワイヤーの版 4 の形です。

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
  - RSSI は、MAC ヘッダーの前の `rx_ctrl` から読む。ESP32-C6 では 92 バイト前、ESP32-S3 では 48 バイト前。
  - `esp_wifi_internal_configure_wake_window(1, 0xffff)` がないと、相手宛てのフレームにハードウェアが Ack を返さない。
- **時計：** ESP32-C6 で、`esp_timer` の時刻が後ろへ戻ったことがある（約 2,900 秒と約 340 秒）。HAL は、FreeRTOS のタイマーで 50ms ごとにコアを呼ぶ（8.1 節）。
- **止まる時間：** ESP32-C6 では、フラッシュへの書き込みと消去で最大 14ms 止まる。受信、ACK、再送の関数は IRAM に置く。
- **送信の断り：** HAL の立て直しの関数 `tl_esp32_restart_wifi(full)` は、前後の空きヒープを記録する。`tl_esp32_pause()` は送受信を止める。ドライバーが送信を断り続けたら、HAL は `TL_EV_TX_REFUSED` を出す（`opt.refuse_ms`、既定 1 秒。8.5 節）。
- **乱数：** `esp_random()`。無線が動いている間は真の乱数になる（SEC に要る）。

### 版とチップの固定

受信のフック（exp bit5）の経路で、ESP32 の HAL は次の 2 つの内部に頼っています。

- Wi-Fi ドライバーの公開されていない関数（`ieee80211_recv_action_register` など）
- MAC ヘッダーの前にある `rx_ctrl` の位置（チップで違う）

動作を確かめたのは次の組み合わせだけです。それ以外では、ビルドがエラーで止まります（`ta_link_esp32.c` の先頭を参照）。

| | 確かめた版 |
|---|---|
| ESP-IDF | 5.5.4 |
| Arduino | esp32 core 3.3.8（中身は ESP-IDF 5.5.4。`arduino-cli core install esp32:esp32@3.3.8`） |
| チップ | ESP32-C6（`rx_ctrl` は MAC ヘッダーの 92 バイト前）、ESP32-S3（48 バイト前） |

別の版やチップで試すときは、`TL_ALLOW_UNTESTED_IDF` を定義します。エラーが警告になりますが、動作は保証しません。版を上げるときは、`TL_TESTED_IDF` を書き換える前に、次を確かめ直します。

- フックの関数の形
- `rx_ctrl` の位置
- 起床窓の設定（`esp_wifi_internal_configure_wake_window`）

これは ESP32 の実装の制約で、プロトコルの制約ではありません。フックを使わない受け方（プロミスキャス、ROC）は、公開の API だけで動きます。

## まだしていないこと

- **起動し直した後の待ち（7 章）：** 起動の後、前の起動の最後のフレームから T_BACKSTOP（30ms）たつまでは送らない決まりがある。コアはこれを強制しない。ESP32 は、再起動に数百 ms かかるので、自然に満たす。機器を再起動せずに `tl_init` をやり直すなら、30ms 待つこと。
- **SEC：** ESP32-C6 と Linux の間では確かめた。ESP32 どうしの無線ではまだ。ESP32 の HAL そのものには、`tl_sec_idle()` を呼ぶタスクがない。アプリケーションが呼ぶ（`tl_peer` は呼ぶ）。
- 送信の速度を相手ごとに変えること。
- 電波を休ませること。
- IEEE 802.11 以外の下位層。

## ライセンス

Copyright 2026 D.F.Mac. @TripArts Music

Apache License 2.0 で公開します。[LICENSE](LICENSE) と [NOTICE](NOTICE) を見てください。

`core/test/test_ascon.c` の Ascon の試験の値は、[ascon-c](https://github.com/ascon/ascon-c)（CC0 1.0）から写したものです。仕様は、別に CC BY 4.0 で公開しています。
