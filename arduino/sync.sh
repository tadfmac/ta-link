#!/bin/sh
#
#  sync.sh: copy the ta-link core and the HALs for ESP32 (802.11) and 802.15.4 (250 kbit/s and 2 Mbit/s) into the Arduino library (ta_link/src)
#
#  Programmed by Claude Code
#  Copyright 2026 D.F.Mac. @TripArts Music
#  SPDX-License-Identifier: Apache-2.0
#
#  An Arduino library builds only the files under src, so we copy them there. The originals are in core and port.
#  Usage: sh arduino/sync.sh (run before every build)
set -e
D=$(cd "$(dirname "$0")" && pwd)
I="$D/.."
S="$D/ta_link/src"
mkdir -p "$S"
cp "$I/core/include/ta_link.h" "$I/core/include/ta_link_hal.h" "$I/core/src/ta_link.c" "$S/"
cp "$I/port/esp32/ta_link/include/ta_link_esp32.h" "$I/port/esp32/ta_link/ta_link_esp32.c" "$S/"
P="$I/port/ieee802154"
cp "$P/include/ta_link_154.h" "$P/src/ta_link_154_port.h" "$P/src/ta_link_154.c" "$P/esp32/ta_link_154/ta_link_154_esp32.c" "$P/efr32/ta_link_154_efr32.c" "$S/"
cp "$P/src/ta_link_2m_codec.h" "$P/efr32/ta_link_2m_efr32.c" "$P/nrf52/ta_link_2m_nrf52.c" "$S/"
# Copies from older versions that are no longer part of the library (authenticated encryption)
rm -f "$S/ascon_aead128.h" "$S/ascon_aead128.c" "$S/tl_ascon.h" "$S/tl_ascon.c"
echo "synced to $S"
