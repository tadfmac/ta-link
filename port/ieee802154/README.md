# ta-link over IEEE 802.15.4

[日本語](README.ja.md)

This HAL carries ta-link in IEEE 802.15.4 frames (2.4 GHz O-QPSK, 250 kbit/s), as defined in Section 13 of the [specification](https://tadfmac.github.io/ta-link-spec-draft/). It uses published APIs only.

Devices on 802.15.4 and devices on 802.11 do not hear each other. IEEE 802.15.4 is slower: a round trip takes about 5 ms instead of about 1 ms, and a frame carries at most 92 octets (88 with a timestamp). If the devices can use 802.11, use that.

| Path | Content |
|---|---|
| `include/ta_link_154.h` | API: `tl_154_start()`, statistics |
| `src/ta_link_154.c` | Common part: frame format, queue, channel access. No OS or chip dependence |
| `src/ta_link_154_port.h` | Boundary between the common part and the chips |
| `esp32/ta_link_154/` | ESP32-C6 (`esp_ieee802154`), as an ESP-IDF component |
| `efr32/` | EFR32MG24 (RAIL and FreeRTOS) |
| `test/` | Unit tests of the common part on a PC, with a simulated radio (`make`) |

## Tested versions

| Chip | Board | Built with |
|---|---|---|
| ESP32-C6 | Seeed Studio XIAO ESP32C6 | Arduino esp32 core 3.3.8; ESP-IDF 5.5.4 (build only) |
| EFR32MG24 | Seeed Studio XIAO MG24 | Arduino Silicon Labs core 5.0.0, protocol stack "BLE (Silabs)" |

## Building

### Arduino

```
sh arduino/sync.sh
arduino-cli compile --libraries arduino --fqbn esp32:esp32:XIAO_ESP32C6 examples/tl_peer_154
arduino-cli compile --libraries arduino --fqbn SiliconLabs:silabs:xiao_mg24:protocol_stack=ble_silabs \
  --build-property "compiler.c.elf.extra_flags=-Wl,--wrap=sl_bt_rtos_init" examples/tl_peer_154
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

Then use the API in `ta_link.h`. `tl_154_start()` fills in the values of Section 13.7 where the configuration has zeros. `hw_ack` (link-assisted mode) is the usual mode here.

- **Output power:** `tx_power_ddbm`. The default is 0 dBm on ESP32-C6 and -2 dBm on EFR32MG24. Keep to the limits of your region and of the module's certification.
- **Address:** the 48-bit address assigned to the chip, on ESP32-C6 the one of its Wi-Fi station interface. `mac` sets another one.
- **Antenna:** boards with an antenna switch need their pins set before the start; see the example for XIAO MG24.

## Notes

- The core exists once in a program: use either this HAL or a Wi-Fi HAL. Zigbee, Thread, and Bluetooth cannot run beside this HAL.
- **Changing an ESP32-C6 back to Wi-Fi:** in our tests, after an ESP32-C6 had used 802.15.4, a Wi-Fi program written to it did not communicate, even after a reset. One deep sleep (or removing the power) before that restored it.
- **Callbacks** run in the HAL's task, which has a high priority. Keep them short.
- **Queue:** the HAL holds up to 15 frames. T-ACKs are sent first. A frame whose transmission has not started within 35 ms is given up, so that each frame ends within T_BACKSTOP (Section 13.5).
- **Capacity:** the channel is slow, and several devices share it. Two devices that each sent 10 octets and got a reply at the same time were served completely every 40 ms; every 25 ms, some runs were complete and in others up to 22 % of the replies were missing. After an overload the link recovers by itself.

## Measurements with release 0.1.5

One ESP32-C6 and one XIAO MG24 on the same desk, channel 20, a message and its reply every 25 ms, median (95th percentile) in ms. All were delivered (150 or 200 each).

| Data | Mode | Measured at ESP32-C6 | Measured at EFR32MG24 |
|---|---|---|---|
| 10 octets | link-assisted | 5.48 (5.57) | 4.85 (4.86) |
| 92 octets | link-assisted | 10.67 (10.71) | 10.17 (10.17) |
| 10 octets | immediate | 7.71 (7.77) | 7.11 (7.13) |
| 92 octets | immediate | 13.01 (13.06) | 12.40 (12.41) |

With 10 % and 30 % of the received frames discarded on purpose, and under overload, no data was delivered twice.

Three devices and longer distances were tested only with the experimental version before this release; see the implementation status in the specification.

## Another chip

Write the functions listed under "Provided for each chip" in `ta_link_154_port.h`: time, random numbers, one transmission after one check of the channel, the channel, and locks. The radio must filter by PAN ID and extended address, and return L-ACKs by itself.
