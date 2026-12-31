# ta-link in IEEE 802.15.4 frames

[日本語](README.ja.md)

This HAL carries ta-link in IEEE 802.15.4 frames, as defined in the [specification](https://tadfmac.github.io/ta-link-spec-draft/). It uses published APIs only. A build uses one of two PHYs in the 2.4 GHz band:

| | 250 kbit/s | 2 Mbit/s |
|---|---|---|
| Specification | Section 13 | Section 14 |
| Modulation | O-QPSK | GMSK |
| Chips | ESP32-C6, EFR32MG24 | nRF52840, EFR32MG24 |
| Channels | 11 to 26 | 58, 60, ... 72 (2410, 2420, ... 2480 MHz) |
| Round trip of 10 octets | about 5 ms | about 1.1 to 1.4 ms |
| Mode | link-assisted (usual) or immediate | immediate only |
| Selected by | default | `TL_154_2M` defined for all files; always on nRF52840 |

Devices with different PHYs, and devices on 802.11, do not hear each other. A frame carries at most 92 octets (88 with a timestamp). If the devices can use 802.11, use that.

| Path | Content |
|---|---|
| `include/ta_link_154.h` | API: `tl_154_start()`, statistics |
| `src/ta_link_154.c` | Common part: frame format, queue, channel access. No OS or chip dependence |
| `src/ta_link_154_port.h` | Boundary between the common part and the chips |
| `esp32/ta_link_154/` | ESP32-C6 (`esp_ieee802154`), as an ESP-IDF component |
| `src/ta_link_2m_codec.h` | 2 Mbit/s: whitening and FCS |
| `efr32/` | EFR32MG24 (RAIL and FreeRTOS), one file for each PHY |
| `nrf52/` | nRF52840 (registers of the radio, FreeRTOS), 2 Mbit/s |
| `test/` | Unit tests of the common part on a PC, with a simulated radio (`make`) |

## Tested versions

| Chip | Board | Built with |
|---|---|---|
| ESP32-C6 | Seeed Studio XIAO ESP32C6 | Arduino esp32 core 3.3.8; ESP-IDF 5.5.4 (build only) |
| EFR32MG24 | Seeed Studio XIAO MG24 | Arduino Silicon Labs core 5.0.0, protocol stack "BLE (Silabs)" |
| nRF52840 | Seeed Studio XIAO nRF52840 | Arduino Seeed nRF52 core 1.1.13 |

## Building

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

The option `--wrap` is required on EFR32MG24. The Arduino core starts its Bluetooth stack before `setup()`, and that stack would own the radio; the option replaces the start with an empty function of this HAL. Without it, `tl_154_start()` fails and `tl_154_error()` says so. The Arduino IDE has no field for this option; use `arduino-cli`.

### ESP-IDF

1. Add `set(EXTRA_COMPONENT_DIRS <this repository>/port/ieee802154/esp32)` to the project's `CMakeLists.txt`.
2. Put `ta_link_154` in REQUIRES. Do not add `port/esp32` as well: both components contain the core.

## Use

```c
#include "ta_link_154.h"

tl_154_opt_t o = {.channel = 20};
tl_config_t c = {.net_id = 0x4D4C, .hw_ack = true};
c.cb.on_recv = on_recv;
if (tl_154_start(&o, &c) != TL_OK) puts(tl_154_error());
```

Then use the API in `ta_link.h`. `tl_154_start()` fills in the values of Section 13.7 or 14.5 where the configuration has zeros. At 250 kbit/s, `hw_ack` (link-assisted mode) is the usual mode. At 2 Mbit/s there are no link-layer acknowledgements: use a channel such as 62; `tl_154_start()` clears `hw_ack`, and `tl_set_hw_ack()` must not set it again.

- **Output power:** `tx_power_ddbm`. The default is 0 dBm on ESP32-C6 and -2 dBm on EFR32MG24. On nRF52840 it is always 0 dBm. Keep to the limits of your region and of the module's certification.
- **Address:** the 48-bit address assigned to the chip, on ESP32-C6 the one of its Wi-Fi station interface. `mac` sets another one.
- **Antenna:** boards with an antenna switch need their pins set before the start; see the example for XIAO MG24.

## Notes

- The core exists once in a program: use either this HAL or a Wi-Fi HAL. Zigbee, Thread, and Bluetooth cannot run beside this HAL. On nRF52840, do not enable the SoftDevice; the HAL also uses TIMER3 and PPI channel 10.
- **Changing an ESP32-C6 back to Wi-Fi:** in our tests, after an ESP32-C6 had used 802.15.4, a Wi-Fi program written to it did not communicate, even after a reset. One deep sleep (or removing the power) before that restored it.
- **Callbacks** run in the HAL's task, which has a high priority. Keep them short.
- **Queue:** the HAL holds up to 15 frames. T-ACKs are sent first. A frame whose transmission has not started within 35 ms (12 ms at 2 Mbit/s) is given up, so that each frame ends within T_BACKSTOP (Sections 13.5, 14.3, and 14.5).
- **Capacity at 250 kbit/s:** the channel is slow, and several devices share it. Two devices that each sent 10 octets and got a reply at the same time were served completely every 40 ms; every 25 ms, some runs were complete and in others up to 22 % of the replies were missing. After an overload the link recovers by itself.
- **Capacity at 2 Mbit/s:** two devices can send to each other without a pause. With three devices, one exchange per device every 10 ms works; every 5 ms is too much.

## Measurements at 250 kbit/s, release 0.1.5

One ESP32-C6 and one XIAO MG24 on the same desk, channel 20, a message and its reply every 25 ms, median (95th percentile) in ms. All were delivered (150 or 200 each).

| Data | Mode | Measured at ESP32-C6 | Measured at EFR32MG24 |
|---|---|---|---|
| 10 octets | link-assisted | 5.48 (5.57) | 4.85 (4.86) |
| 92 octets | link-assisted | 10.67 (10.71) | 10.17 (10.17) |
| 10 octets | immediate | 7.71 (7.77) | 7.11 (7.13) |
| 92 octets | immediate | 13.01 (13.06) | 12.40 (12.41) |

With 10 % and 30 % of the received frames discarded on purpose, and under overload, no data was delivered twice.

Three devices and longer distances were tested only with the experimental version before this release; see the implementation status in the specification.

## Measurements at 2 Mbit/s, release 0.1.6

Two XIAO nRF52840 and one XIAO MG24 on the same desk, channel 62, each message 10 ms after the reply to the previous one. Median time in ms from the request until the T-ACK / until the reply. All were delivered (300 each).

| Devices | 10 octets | 92 octets |
|---|---|---|
| nRF52840 to nRF52840 | 0.58 / 1.11 | 0.94 / 1.82 |
| EFR32MG24 to nRF52840 | 0.70 / 1.33 | 1.06 / 2.07 |
| nRF52840 to EFR32MG24 | 0.72 / 1.40 | 1.08 / 2.12 |

## Another chip

Write the functions listed under "Provided for each chip" in `ta_link_154_port.h`: time, random numbers, one transmission after one check of the channel, the channel, and locks. The radio must filter by PAN ID and extended address, and return L-ACKs by itself.
