#!/bin/sh
#
#  sync.sh: copy the ta-link core and the ESP32 HAL into the Arduino library (ta_link/src)
#
#  Programmed by Claude Code
#  Copyright 2026 D.F.Mac. @TripArts Music
#  SPDX-License-Identifier: Apache-2.0
#
#  An Arduino library builds only the files under src, so we copy them there. The originals are in core and port/esp32.
#  Usage: sh arduino/sync.sh (run before every build)
set -e
D=$(cd "$(dirname "$0")" && pwd)
I="$D/.."
S="$D/ta_link/src"
mkdir -p "$S"
cp "$I/core/include/ta_link.h" "$I/core/include/ta_link_hal.h" "$I/core/src/ta_link.c" "$S/"
cp "$I/core/include/tl_ascon.h" "$I/core/src/tl_ascon.c" "$S/"
cp "$I/port/esp32/ta_link/include/ta_link_esp32.h" "$I/port/esp32/ta_link/ta_link_esp32.c" "$S/"
# Copies from older versions that are no longer part of the library (the mimuz-link MLTL_CRYPT prototype now uses
# the core SEC with tl_ascon)
rm -f "$S/ascon_aead128.h" "$S/ascon_aead128.c"
echo "synced to $S"
