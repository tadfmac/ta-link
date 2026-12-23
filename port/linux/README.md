# ta-link Linux HAL

[日本語](README.ja.md)

A HAL that sends and receives ta-link frames with a USB Wi-Fi dongle in mac80211 monitor mode. The core (`core/`) is used as is.

## Layout

| Path | Content |
|---|---|
| `include/ta_link_linux.h` | API, and the types of the dongle table |
| `src/ta_link_linux.c` | HAL: injection of radiotap + 802.11 Action frames (AF_PACKET), reception (filtered by BPF), timerfd, a recursive mutex. Reception and the timer run in one thread (epoll) |
| `src/ta_link_linux_dongle.c` | **The dongle table** (per driver name: how to create monitor mode, the default TX rate, whether it returns Acks, test results), and preparing and restoring the interface |
| `tools/tl_linux_tool.c` | The tool `tl-linux` (info, table, setup, restore, ping, listen, echo; options for SEC and link-layer retries) |
| `tools/cap.py`, `who.py`, `acktest.py` | Python scripts for investigation (count ta-link frames, list senders, check the direction of Acks) |

## Building and using it (on Linux)

```
make                       # build/tl-linux
./build/tl-linux info wlan1
sudo ./build/tl-linux setup wlan1 13          # take it off NetworkManager, monitor mode, ch 13
sudo ./build/tl-linux ping wlan1 13 4d4c <MAC of the peer> 300 20 --tack 2000 --quiet
sudo ./build/tl-linux listen wlan1 13 4d4c 30
sudo ./build/tl-linux echo wlan1 13 4d4c 60 --tack 2000     # answer pings from tl_peer on an ESP32
sudo ./build/tl-linux ping wlan1 13 4d4c <MAC of tl_peer> 500 20 --tack 2000 --echo --quiet
sudo ./build/tl-linux echo wlan1 13 4d4c 60 --peer <MAC of tl_peer> --sec <32 hex digits>   # the same with SEC
sudo ./build/tl-linux restore wlan1           # back to managed, and back to NetworkManager
```

Options common to `ping`, `listen` and `echo`: `--hw-retries N` (link-layer retries of individually addressed frames:
0 = driver default, -1 = no 802.11 ACK requested; -1 is recommended, see below), `--peer MAC` (the peer for `listen`
and `echo`), `--sec KEY` (require SEC with this long-term key for the peer), `--sec-tag 16` (suite 0x02),
`--sec-keyid N`. With `--sec`, `ping` waits up to 3 s for the session before sending.

`ping` sends 1-octet DATA (0x00) requesting an ACK and measures the time until `DELIVERED`. The mimuz-link layer above discards 1-octet data, so it can also be sent to a running mimuz-link bridge.

## When changing the dongle

1. Read the driver name with `tl-linux info <if>`. If it is not in the table, "Dongle not in the table" is shown and plain monitor mode is used.
2. After `sudo tl-linux setup <if> 13`, check with `tools/who.py` that frames from an ESP32 are received.
3. Check the direction of Acks (specification Section 3, item 2).
   - Read `drv_fail` in the statistics of the ESP32 bridge (`s` on the serial console).
   - Run `sudo python3 tools/acktest.py <if> <bridge MAC> 4d4c 200 20` and check that `drv_fail` does not increase.
   - As a control, run it with `SRC=02:11:22:33:44:55` and check that `drv_fail` increases (if it does not, this check cannot be used).
   - For a dongle that returns Acks only in active monitor mode, set `mon` in the table to `TL_MON_ACTIVE` (but with MT7612U, active mode stopped injection).
   - If it still returns no Acks, try `TL_MON_IBSS` (the interface joins the channel in IBSS mode, and sending and receiving use an added monitor interface `<if>m`; rtw88 for RTL8812AU returns Acks this way). Without IBSS, try `TL_MON_AP` (starts an AP; MT7921AU returns Acks this way).
4. Measure the round trip with `tl-linux ping`. Compare different `--rate` values.
5. Update the row in the table (`src/ta_link_linux_dongle.c`): `ack_rx`, `tx_rate_500k`, `state`, `note`.

## Known facts and open items

- SEC (specification Section 10): tested with an ESP32-C6 (2026-12-23, `tl_peer` with the `x` command): both suites, both directions, a wrong key (the handshake fails and nothing is sent), and rekeying during traffic. Random values come from `getrandom()` (never a weak fallback).
- MT7612U (mt76x2u): tested (2026-12-22, Raspberry Pi 4, kernel 6.12.75).
  - Ping to the bridge (ESP32-S3), 300 times, 20 ms apart, `--tack 2000`:

    | Rate | Delivered | Send to DELIVERED p50 / p95 / p99 / max (ms) |
    |---|---|---|
    | Not set (1 Mbps) | 300/300 | 1.097 / 1.448 / 3.500 / 8.421 |
    | 6 Mbps (`--rate 12`, the table default) | 300/300 | 0.636 / 1.120 / 2.364 / 3.900 |
    | 24 Mbps (`--rate 48`) | 300/300 | 0.597 / 1.125 / 4.184 / 4.656 |
    | 54 Mbps (`--rate 108`) | 300/300 | 0.582 / 1.171 / 3.124 / 4.114 |

  - Without `--tack` (T_ack 0.8 ms), at 1 Mbps the round trip was longer than T_ack, causing a needless retransmission every time (338 retries for 300 sends).
- The transmit status (specification Section 3, item 6) is not reported. mt76x2u does not return the result of injected frames, so the core's `hw_ack` cannot be used.
- Changing the channel runs `iw` (takes a few milliseconds; only for channel moves).
- ESP32 to Linux: tested (`tl-linux echo` and the test firmware `examples/tl_peer`). Application round trip p50 about 1.5 ms. Linux returns the T-ACK later than an ESP32 does, so on the ESP32 side use T_ack 2 ms or automatic adjustment.
- Retransmissions on the Linux side (about 30% in the first test): with `--hw-retries -1` they fell to about 5% (2026-12-23). The cause was mostly the dongle's own link-layer retries delaying the queue (see "Fixes" below), not late ACKs.
- MT7610U (mt76x0u): tested (2026-12-22). Usable, but about 0.35 ms slower than MT7612U at p50.
- RTL8812AU (rtw88): tested (2026-12-22). Kernel 6.12 has no driver for it, so lwfinger/rtw88 was built and loaded only for the test. It returns no Acks in plain monitor mode, so `TL_MON_IBSS` is used (the interface joins in IBSS mode; sending and receiving use the added monitor interface `<if>m`). About 0.6 ms slower than MT7612U at p50.
  - Load: in the built lwfinger/rtw88 folder, `make -j4 && for m in rtw_core rtw_usb rtw_88xxa rtw_8812a rtw_8812au; do sudo insmod $m.ko; done`
  - Unload: after `tl-linux restore wlan1`, `for m in rtw_8812au rtw_8812a rtw_88xxa rtw_usb rtw_core; do sudo rmmod $m; done`
- MT7921AU (mt7921u): tested (2026-12-22). It returns no Acks in plain monitor mode and has no IBSS, so `TL_MON_AP` is used (the interface starts an AP; sending and receiving use the added monitor interface `<if>m`). mimuz-link PING round trip p50 1.50 ms.
- RTL8188CUS (rtl8192cu): unusable (2026-12-22). It cannot receive frames from an ESP32 in plain monitor mode. With IBSS + monitor it returns Acks, but reception is delayed by 11 ms at p50 and group addressed frames do not arrive.

## Fixes (2026-12-22)

- Without `setup_if`, `tl_linux_init` only remembered the initial channel and did not set the interface's channel.
  This went unnoticed while starting on the same channel as the previous run, but when the Linux bridge was started on ch 1, the
  interface stayed on ch 13 (clients kept connecting and dropping). Now the channel is always set with `tl_linux_if_set_channel`,
  even without `setup_if` (takes about 0.9 s on MT7612U).

- The dongle's hardware retries for individually addressed frames can now be chosen (`tl_linux_opt_t.hw_retries`: 0 = driver
  default, -1 = no 802.11 ACK requested, 1 to 15 = radiotap DATA_RETRIES). On MT7612U, hardware retries to a peer with a weak
  signal queued 222 frames in the driver, delaying sends by about 1 s until it collapsed. -1 fixed it. DATA_RETRIES had no
  effect on mt76. The applications on ta-link (mlink-bridge, mlink-port) use -1 by default. The HAL default (0) is unchanged so
  that results stay comparable with earlier tests.
