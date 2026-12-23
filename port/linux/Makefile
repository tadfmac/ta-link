# Programmed by Claude Code
# Copyright 2026 D.F.Mac. @TripArts Music
# SPDX-License-Identifier: Apache-2.0
#
# ta-link Linux HAL and tool (tl-linux). Run make on Linux.
#   make            → build/tl-linux
#   make clean
CC ?= cc
CFLAGS ?= -O2 -g
CFLAGS += -std=c11 -Wall -Wextra -Werror -Iinclude -I../../core/include
LDLIBS += -lpthread

SRC = ../../core/src/ta_link.c ../../core/src/tl_ascon.c src/ta_link_linux.c src/ta_link_linux_dongle.c
BIN = build/tl-linux

all: $(BIN)

$(BIN): $(SRC) tools/tl_linux_tool.c include/ta_link_linux.h ../../core/include/ta_link.h ../../core/include/ta_link_hal.h ../../core/include/tl_ascon.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(SRC) tools/tl_linux_tool.c -o $@ $(LDLIBS)

clean:
	rm -rf build

.PHONY: all clean
