# Programmed by Claude Code
# Copyright 2026 D.F.Mac. @TripArts Music
# SPDX-License-Identifier: Apache-2.0
#
# Unit tests of the ta-link core on a PC (any C99 compiler).
#   make        build and run all tests
#   make clean
CC ?= cc
CFLAGS ?= -O1 -g
CFLAGS += -std=c99 -Wall -Wextra -pedantic -Werror -I../include
B = build

all: test

test: $(B)/test_core
	./$(B)/test_core

$(B)/test_core: ../src/ta_link.c test_core.c | $(B)
	$(CC) $(CFLAGS) $^ -o $@

$(B):
	mkdir -p $(B)

clean:
	rm -rf $(B)

.PHONY: all test clean
