# ta-link

[日本語](README.ja.md)

ta-link is a low-latency, connectionless transport for short-range radio links. This repository is its reference implementation:

- a portable C99 core;
- a HAL for ESP32 (ESP-IDF and Arduino);
- a HAL for Linux with USB Wi-Fi adapters.

Today the frames are carried in IEEE 802.11 vendor-specific Action frames. Devices talk directly, without an access point, a connection, or an IP stack.

- Specification: [draft-kodama-talink-00](https://tadfmac.github.io/ta-link-spec-draft/) (English, with a Japanese translation), source in [tadfmac/ta-link-spec-draft](https://github.com/tadfmac/ta-link-spec-draft). Section numbers below refer to it.
- Status: **experimental**. The API, the wire format, and the name may still change. Both HALs have been tested against each other, but no independently written implementation exists yet.
- An application on top: [mimuz-link](https://github.com/mimuz/mimuz-link) (low-latency MIDI) can use ta-link instead of ESP-NOW.

## Versions

| Implementation | Specification | Wire version (`TL_VERSION`) |
|---|---|---|
| 0.1.1 | 0.1.8 | 1 |
| 0.1.0 | 0.1.6 | 4 |

0.1.1 and 0.1.0 use different frame formats and do not interoperate: update all devices together. The wire version was numbered again from 1 while the specification is an early draft (specification, Change Log 0.1.8).

The three numbers are independent.

- The implementation version goes up by 0.0.1 with each release, whatever the size of the change. It does not tell whether releases are compatible: check the wire version in the table above.
- The specification version changes when its text changes. A text-only change of the specification does not require a new implementation release.
- The wire version is the value in each frame. Receivers accept only an exact match, so devices interoperate only if their wire versions are equal.

The core, both HALs, and the Arduino library share one version and one tag (`v0.1.1`). The code defines all three numbers:

- `TL_LIB_VERSION` ("0.1.1");
- `TL_SPEC_VERSION` ("0.1.8");
- `TL_VERSION` (0x01).

`tl-linux` prints them in its usage text. The example `tl_peer` prints them for the `m` command.

## Layout

| Path | Content |
|---|---|
| `core/include/ta_link.h` | API for the upper layer (`tl_*`) |
| `core/include/ta_link_hal.h` | Boundary between the core and the radio (HAL). Independent of the PHY |
| `core/src/ta_link.c` | The core. C99, no OS dependence, no dynamic memory |
| `core/include/tl_ascon.h`, `core/src/tl_ascon.c` | Ascon-AEAD128 and Ascon-CXOF128 (NIST SP 800-232) for SEC |
| `core/test/` | Unit tests on a PC with a fake HAL (`make`) |
| `port/esp32/ta_link/` | ESP-IDF component (core + ESP32 HAL) |
| `port/linux/` | Linux HAL (USB Wi-Fi adapters in mac80211 monitor mode with injection) and the tool `tl-linux`. See [port/linux/README.md](port/linux/README.md) |
| `arduino/` | Arduino library made from the core and the ESP32 HAL (`sync.sh` copies the files into `ta_link/src`) |
| `examples/tl_peer/` | Arduino sketch for an ESP32: ping, echo, statistics, and SEC, controlled from the serial console. Used to test against `tl-linux` |

## Getting started

### Unit tests (any PC with a C compiler)

```
cd core/test
make
```

This builds and runs:

- the core tests, with and without SEC (`TL_SEC=0`);
- the Ascon known-answer tests;
- the SEC tests, with two cores in one program.

The SEC tests also check that the core produces the protected example frames of the specification (Appendix A) byte for byte.

### ESP32 with ESP-IDF

1. Add `set(EXTRA_COMPONENT_DIRS <this repository>/port/esp32)` to the project's `CMakeLists.txt`.
2. Put `ta_link` in REQUIRES.
3. Start Wi-Fi in STA mode, then call `tl_esp32_start()`.

Read "Pinned versions and chips" below first.

### ESP32 with Arduino

Run `arduino/sync.sh` once, and again after every change to `core/` or `port/esp32/`. Then use `arduino/ta_link` as a library:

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
sudo ./build/tl-linux ping wlan1 13 4d4c <MAC of the peer> 300 20 --tack 2000 --hw-retries -1
sudo ./build/tl-linux restore wlan1
```

Only some USB Wi-Fi adapters work; see the table in [port/linux/README.md](port/linux/README.md).

## What the core does

- Builds and checks frames (Section 4) and applies the reception checks (Section 5), including Network ID and destination filtering.
- Acknowledgement and retransmission (Section 6).
  - The receiver returns the T-ACK at once, even for a duplicate, and delivers after acknowledging.
  - The sender can have up to `TL_WINDOW` outstanding sends per peer.
  - Results: DELIVERED / SENT / NO_ACK / EXPIRED / TX_FAIL.
  - Link-assisted mode (`cfg.hw_ack`, Section 6.4): the link-layer Ack confirms quickly. The T-ACK is deferred and aggregated, or piggybacked on a DATA frame (Section 6.7).
- Duplicate detection with a 32-entry window per peer, and the sender epoch (Section 7). When a peer's epoch changes, its duplicate record is reset and `TL_EV_PEER_RESTARTED` is emitted.
- Optional automatic T_ack (Section 8.2).
  - It uses the TCP estimator, srtt + 4 x rttvar.
  - Round-trip samples are taken only from ACKs without RT.
  - A jitter of 0 to T_ack/4 is added to the wait (`cfg.no_jitter` disables it).
- Clock guard (Section 8.1). If the HAL time goes back:
  - the step is treated as time that stood still;
  - the timer is set again;
  - `TL_EV_CLOCK_BACK` is emitted.

  The HAL must also call the core periodically by a means independent of that clock. The ESP32 HAL calls `tl_now()` every 50 ms from a FreeRTOS timer.
- Receiver Busy (CTRL 0x02, Section 8.4): `tl_announce_busy(ms, repeat)`. The receiving side defers sends and retransmissions to that peer without counting attempts.
- Channel move (Section 9.1) and following it.
- Unresponsive peers (Section 6.9).
  - After `cfg.unresp_after` consecutive NO_ACKs, the core emits `TL_EV_PEER_UNRESPONSIVE`.
  - When an ACK comes again, it emits `TL_EV_PEER_RESPONSIVE`.
  - `tl_peer_info()` reads the state.
- Outstanding-send slots (Section 6.8): `TL_SLOT_RESERVE` (default 2) of them are kept for peers without an outstanding send. `tl_set_slot_reserve()` changes it.
- Per-peer statistics, "since start" and "since connection" (`tl_peer_stats()`). The event log `tl_event_log()` keeps the last `TL_LOG_N` events.
- `tl_peer_del()` only makes the peer evictable again. What is remembered about it (statistics, duplicate record) is kept.
- On ESP32 the reception, acknowledgement, and retransmission paths are placed in IRAM (`TL_NO_IRAM` disables it).

### SEC (Section 10)

Optional authenticated encryption per peer, off by default. `TL_SEC=0` removes it at build time.

| Item | Implementation |
|---|---|
| Enable | Call `tl_peer_set_sec(mac, &opt)` with `opt.required = true`. Give the suite (`TL_SEC_SUITE_ASCON_T64` = 0x01, mandatory; or `TL_SEC_SUITE_ASCON_T128` = 0x02), the key ID, and the 16-octet long-term key. Requirements: the peer was added with `tl_peer_add()`, and the HAL provides `rand32` (random values suitable for cryptographic use). Up to `TL_SEC_MAX_PEERS` (default 8) peers |
| Handshake | SEC Init / Resp / Fin (CTRL 0x03 to 0x05). It starts when protection is enabled, when a send finds no session, when a protected frame with an unknown session arrives, and on `tl_sec_rekey()`. If SEC Inits cross, the lower MAC address stays the initiator. Events: `TL_EV_SEC_ESTABLISHED` and `TL_EV_SEC_FAILED` |
| Protected frames | Individually addressed DATA, ACK, and CTRL. Busy and Channel move are also sent as protected copies to each peer with a session. Group addressed frames are not protected |
| Sending without a session | `tl_send()` to a peer that requires protection returns `TL_ERR_NOSESSION`. It never falls back to unprotected frames |
| Receiving | Unprotected frames from a peer that requires protection are discarded. Exceptions: group addressed DATA (delivered with `tl_rx_info_t.sec = false`) and SEC Init / Resp. Replays are discarded (32-bit counter; ACKs must increase) |
| Rekeying | After a new session takes effect, both sides keep the previous session for receiving for PREV_HOLD (1 s). This way, retransmissions of frames sent before the change are still accepted. A new session is started before the counter can repeat |
| Precomputation | `tl_sec_idle()` computes in advance the Ascon initialization for the next expected frames. Call it from a low-priority task. The result is used only if the nonce matches |
| Limits | `tl_get_limits()` reports `max_payload_sec` |

## ESP32

The specification contains no HAL and does not depend on any chip. Things specific to ESP32 are written here and in `port/esp32/`.

### Settings for the specified behaviour

The frame format is always that of wire version 1, whatever the HAL settings.

| Setting | Value | Specification |
|---|---|---|
| `tl_esp32_opt_t.exp` | 32 (receive hook). 0 receives in promiscuous mode | Not related to the frame format (how the ESP32 receives) |
| `tl_config_t.hw_ack` | true | 6.4 Link-assisted mode |
| `tl_config_t.hw_result_late` | false (default) | 6.4.3 Early result |
| `tl_config_t.ack_delay_us` / `e2e_wait_us` | 0 (default: 2000 us, measured per peer) | 6.6, 8.3 |

The ta-link build of mimuz-link uses these settings.

### Notes

- **Address 3:** the ESP32 driver took longer in the send function and in reception when Address 3 was not its own MAC address. The round trip grew by 10 to 24 us between ESP32-C6s, and by 29 to 78 us in pairs with an ESP32-S3. On the receive hook path (exp bit 5), group addressed frames are received only if Address 3 is FF. The Address 3 rule of Section 4.3 was chosen to meet both.
- **Mistaken link-layer Acks:** `esp_wifi_80211_tx` may report success for an individually addressed frame when it hears an Ack meant for another sender nearby. This is why Section 6.4.3 requires the T-ACK after a link-layer success.
- **Transmit results:** under load, `info->data` of the `esp_wifi_80211_tx` completion callback sometimes pointed at another frame. The HAL matches results by destination and sequence number, recorded in sending order.
- **Reception:**
  - The receive hook (exp bit 5) uses an unpublished function of the Wi-Fi driver (`ieee80211_recv_action_register`).
  - RSSI is read from `rx_ctrl`, before the MAC header: 92 octets before it on ESP32-C6, and 48 on ESP32-S3.
  - Without `esp_wifi_internal_configure_wake_window(1, 0xffff)`, the hardware does not Ack individually addressed frames.
- **Clock:** on ESP32-C6, the `esp_timer` time was seen to go back, by about 2,900 s and about 340 s. The HAL calls the core every 50 ms from a FreeRTOS timer (Section 8.1).
- **Stalls:** flash writes and erases on ESP32-C6 stall for up to 14 ms. The reception, acknowledgement, and retransmission functions are placed in IRAM.
- **Transmit refusal:** the HAL's recovery function, `tl_esp32_restart_wifi(full)`, records the free heap before and after. `tl_esp32_pause()` stops sending and receiving. If the driver keeps refusing to send, the HAL emits `TL_EV_TX_REFUSED` (`opt.refuse_ms`, default 1 s; Section 8.5).
- **Random values:** `esp_random()`, which is a true random number while the radio is on (needed for SEC).

### Pinned versions and chips

On the receive hook path (exp bit 5), the ESP32 HAL depends on two internals:

- unpublished functions of the Wi-Fi driver, such as `ieee80211_recv_action_register`;
- the position of `rx_ctrl` before the MAC header, which differs between chips.

Only the following combinations have been tested. The build stops with an error on any other (see the top of `ta_link_esp32.c`).

| | Tested version |
|---|---|
| ESP-IDF | 5.5.4 |
| Arduino | esp32 core 3.3.8 (ESP-IDF 5.5.4 inside; `arduino-cli core install esp32:esp32@3.3.8`) |
| Chip | ESP32-C6 (`rx_ctrl` 92 octets before the MAC header), ESP32-S3 (48 octets before) |

To try other versions or chips, define `TL_ALLOW_UNTESTED_IDF`: the error becomes a warning, with no guarantee. When upgrading, check these again before changing `TL_TESTED_IDF`:

- the hook function's signature;
- the position of `rx_ctrl`;
- the wake window setting (`esp_wifi_internal_configure_wake_window`).

This is a limitation of the ESP32 implementation, not of the protocol. The receive paths without the hook (promiscuous, ROC) use only published APIs.

## Not done yet

- **Waiting after a restart (Section 7):** after a start, a device must not send until T_BACKSTOP (30 ms) has passed since the last frame of the previous start. The core does not enforce this. An ESP32 meets it anyway, because rebooting takes hundreds of milliseconds. If `tl_init` is run again without rebooting, wait 30 ms.
- **SEC:** tested between an ESP32-C6 and Linux, not yet between ESP32s over the air. The ESP32 HAL itself has no idle task that calls `tl_sec_idle()`; the application calls it (`tl_peer` does).
- Different PHY rates per peer.
- Letting the radio sleep.
- Lower layers other than IEEE 802.11.

## License

Copyright 2026 D.F.Mac. @TripArts Music

Licensed under the Apache License, Version 2.0. See [LICENSE](LICENSE) and [NOTICE](NOTICE).

The Ascon test vectors in `core/test/test_ascon.c` are copied from [ascon-c](https://github.com/ascon/ascon-c) (CC0 1.0). The specification is published separately, under CC BY 4.0.
