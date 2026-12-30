# Programmed by Claude Code
# Copyright 2026 D.F.Mac. @TripArts Music
# SPDX-License-Identifier: Apache-2.0
# ESP-IDF component for ta-link over IEEE 802.15.4 (ESP32-C6): the C99 core and the 802.15.4 HAL.
# Use it instead of the component ta_link (port/esp32), which contains the core as well.
idf_component_register(
    SRCS "../../../../core/src/ta_link.c" "../../src/ta_link_154.c" "ta_link_154_esp32.c"
    INCLUDE_DIRS "../../include" "../../../../core/include"
    PRIV_INCLUDE_DIRS "../../src"
    PRIV_REQUIRES ieee802154 esp_timer esp_hw_support freertos)
