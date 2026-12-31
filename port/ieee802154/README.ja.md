# IEEE 802.15.4 のフレームを使う ta-link

[English](README.md)（英語版が正です）

この HAL は、[仕様](https://tadfmac.github.io/ta-link-spec-draft/)に従って、ta-link を IEEE 802.15.4 のフレームで運びます。公開の API だけを使います。2.4 GHz 帯の 2 つの PHY のうち、どちらを使うかはビルドのときに決まります。

| | 250 kbit/s | 2 Mbit/s |
|---|---|---|
| 仕様 | 13 章 | 14 章 |
| 変調方式 | O-QPSK | GMSK |
| チップ | ESP32-C6、EFR32MG24 | nRF52840、EFR32MG24 |
| チャンネル | 11〜26 | 58、60、…、72（2410、2420、…、2480 MHz） |
| 10 オクテットの往復 | 約 5 ms | 約 1.1〜1.4 ms |
| モード | リンクアシスト（普通）または即時 | 即時だけ |
| 選び方 | 既定 | すべてのファイルに `TL_154_2M` を定義する。nRF52840 では常にこちら |

PHY が違う機器どうしと、802.11 の機器とは、互いに聞こえません。1 フレームで運べるデータは最大 92 オクテット（タイムスタンプありは 88）です。802.11 を使える機器なら、802.11 を使ってください。

| 場所 | 中身 |
|---|---|
| `include/ta_link_154.h` | API：`tl_154_start()`、統計 |
| `src/ta_link_154.c` | 共通の部分：フレームフォーマット、キュー、チャンネルアクセス。OS にもチップにも依存しない |
| `src/ta_link_154_port.h` | 共通の部分とチップごとの部分の境界 |
| `esp32/ta_link_154/` | ESP32-C6（`esp_ieee802154`）。ESP-IDF のコンポーネント |
| `src/ta_link_2m_codec.h` | 2 Mbit/s：ホワイトニングと FCS |
| `efr32/` | EFR32MG24（RAIL と FreeRTOS）。PHY ごとに 1 ファイル |
| `nrf52/` | nRF52840（無線のレジスターと FreeRTOS）。2 Mbit/s |
| `test/` | PC で動く、共通の部分の単体テスト（模擬の無線機を使う。`make`） |

## 確かめた版

| チップ | ボード | ビルド環境 |
|---|---|---|
| ESP32-C6 | Seeed Studio XIAO ESP32C6 | Arduino esp32 core 3.3.8。ESP-IDF 5.5.4 はビルドのみ |
| EFR32MG24 | Seeed Studio XIAO MG24 | Arduino Silicon Labs core 5.0.0、プロトコルスタックは「BLE (Silabs)」 |
| nRF52840 | Seeed Studio XIAO nRF52840 | Arduino Seeed nRF52 core 1.1.13 |

## ビルド

### Arduino

```
sh arduino/sync.sh
arduino-cli compile --libraries arduino --fqbn esp32:esp32:XIAO_ESP32C6 examples/tl_peer_154
arduino-cli compile --libraries arduino --fqbn SiliconLabs:silabs:xiao_mg24:protocol_stack=ble_silabs \
  --build-property "compiler.c.elf.extra_flags=-Wl,--wrap=sl_bt_rtos_init" examples/tl_peer_154

# 2 Mbit/s
arduino-cli compile --libraries arduino --fqbn Seeeduino:nrf52:xiaonRF52840 examples/tl_peer_154
arduino-cli compile --libraries arduino --fqbn SiliconLabs:silabs:xiao_mg24:protocol_stack=ble_silabs \
  --build-property "compiler.c.elf.extra_flags=-Wl,--wrap=sl_bt_rtos_init" \
  --build-property "compiler.c.extra_flags=-DTL_154_2M" --build-property "compiler.cpp.extra_flags=-DTL_154_2M" \
  examples/tl_peer_154
```

EFR32MG24 では、オプション `--wrap` が必要です。Arduino のコアは `setup()` の前に Bluetooth のスタックを起動し、そのままでは無線をそちらが使います。このオプションは、その起動を、この HAL にある空の関数に置き換えます。付け忘れると `tl_154_start()` が失敗し、`tl_154_error()` がその旨を返します。Arduino IDE にはこのオプションを書く欄がないので、`arduino-cli` を使ってください。

### ESP-IDF

1. プロジェクトの `CMakeLists.txt` に `set(EXTRA_COMPONENT_DIRS <このリポジトリ>/port/ieee802154/esp32)` を加える。
2. `ta_link_154` を REQUIRES に入れる。`port/esp32` は加えない（どちらのコンポーネントにもコアが入っているため）。

## 使い方

```c
#include "ta_link_154.h"

tl_154_opt_t o = {.channel = 20};
tl_config_t c = {.net_id = 0x4D4C, .hw_ack = true};
c.cb.on_recv = on_recv;
if (tl_154_start(&o, &c) != TL_OK) puts(tl_154_error());
```

そのあとは `ta_link.h` の API を使います。`tl_154_start()` は、設定が 0 の項目に、仕様の 13.7 節または 14.5 節の値を入れます。250 kbit/s では、`hw_ack`（リンクアシストモード）が普通のモードです。2 Mbit/s にはリンク層の ACK がありません。チャンネルは 62 などを指定します。`hw_ack` は `tl_154_start()` が外します。後から `tl_set_hw_ack()` で有効にしないでください。

- **送信出力：** `tx_power_ddbm`。既定値は、ESP32-C6 が 0 dBm、EFR32MG24 が −2 dBm です。nRF52840 は 0 dBm で固定です。地域の規制と、モジュールの認証の範囲を守ってください。
- **アドレス：** チップに割り当てられた 48 ビットのアドレス。ESP32-C6 では Wi-Fi のステーション用のものです。`mac` で別のものを指定できます。
- **アンテナ：** アンテナの切り替えスイッチがあるボードでは、起動の前にピンを設定します。XIAO MG24 の設定は例のスケッチを見てください。

## 注意

- コアは 1 つのプログラムに 1 つです。この HAL か Wi-Fi の HAL の、どちらか一方を使います。Zigbee、Thread、Bluetooth は、この HAL と同時には動きません。nRF52840 では、SoftDevice を有効にしないでください。この HAL は TIMER3 と PPI のチャンネル 10 も使います。
- **ESP32-C6 を Wi-Fi に戻すとき：** 私たちの試験では、802.15.4 を使った後の ESP32-C6 に Wi-Fi のプログラムを書き込むと、リセットしても通信できませんでした。その前にディープスリープを 1 回挟む（または電源を切る）と直りました。
- **コールバック**は、優先度の高い HAL のタスクで動きます。短く済ませてください。
- **キュー：** 最大 15 フレームをためます。T-ACK を先に送ります。35 ms（2 Mbit/s では 12 ms）たっても送信が始まらないフレームは送るのをやめます。どのフレームも T_BACKSTOP までに終わらせるためです（13.5、14.3、14.5 節）。
- **250 kbit/s の容量：** チャンネルは遅く、機器どうしで分け合います。2 台が同時に、10 オクテットを送って返事を受ける試験では、40 ms ごとならすべて届きました。25 ms ごとでは、すべて届く回と、返事の最大 22 % が欠ける回がありました。あふれた後は、自然に元へ戻ります。
- **2 Mbit/s の容量：** 2 台なら、互いに休みなく送り続けられます。3 台では、1 台あたり 10 ms ごとの往復なら動きます。5 ms ごとは多すぎます。

## 250 kbit/s での測定（0.1.5）

ESP32-C6 と XIAO MG24 を 1 台ずつ同じ机に置き、チャンネル 20 で、25 ms ごとにメッセージを送って返事を受けました。中央値（95 パーセンタイル）、単位は ms。すべて届きました（各 150 件または 200 件）。

| データ | モード | ESP32-C6 で測定 | EFR32MG24 で測定 |
|---|---|---|---|
| 10 オクテット | リンクアシスト | 5.48（5.57） | 4.85（4.86） |
| 92 オクテット | リンクアシスト | 10.67（10.71） | 10.17（10.17） |
| 10 オクテット | 即時 | 7.71（7.77） | 7.11（7.13） |
| 92 オクテット | 即時 | 13.01（13.06） | 12.40（12.41） |

受信したフレームの 10 % と 30 % をわざと捨てたときも、あふれさせたときも、同じデータが 2 回届くことはありませんでした。

3 台での試験と、離れた距離での試験は、この版より前の実験版だけで行いました。仕様の「実装の状況」を見てください。

## 2 Mbit/s での測定（0.1.6）

XIAO nRF52840 を 2 台と XIAO MG24 を 1 台、同じ机に置き、チャンネル 62 で、前の返事の 10 ms 後に次のメッセージを送りました。送信の要求から T-ACK まで／返事までの中央値、単位は ms。すべて届きました（各 300 件）。

| 機器 | 10 オクテット | 92 オクテット |
|---|---|---|
| nRF52840 から nRF52840 | 0.58 / 1.11 | 0.94 / 1.82 |
| EFR32MG24 から nRF52840 | 0.70 / 1.33 | 1.06 / 2.07 |
| nRF52840 から EFR32MG24 | 0.72 / 1.40 | 1.08 / 2.12 |

## 別のチップで使う

`ta_link_154_port.h` の「Provided for each chip」にある関数を書きます。時刻、乱数、チャンネルを 1 回確認してからの送信、チャンネルの変更、ロックです。無線機は、PAN ID と拡張アドレスでの選別と、L-ACK の返信を、自分で行える必要があります。
