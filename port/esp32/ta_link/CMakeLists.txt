# Programmed by Claude Code
# Copyright 2026 D.F.Mac. @TripArts Music
# SPDX-License-Identifier: Apache-2.0
# ESP-IDF component for ta-link (working name): the C99 core (core/) and the ESP32 HAL
idf_component_register(
    SRCS "../../../core/src/ta_link.c" "../../../core/src/tl_ascon.c" "ta_link_esp32.c"
    INCLUDE_DIRS "include" "../../../core/include"
    PRIV_REQUIRES esp_wifi esp_timer freertos heap)
