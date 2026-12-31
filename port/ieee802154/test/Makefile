# Programmed by Claude Code
# Copyright 2026 D.F.Mac. @TripArts Music
# SPDX-License-Identifier: Apache-2.0
#
# Unit tests of the common part of the 802.15.4 HAL on a PC (any C99 compiler), with a simulated radio.
#   make        build and run all tests
#   make clean
CC ?= cc
CFLAGS ?= -O1 -g
CFLAGS += -std=c99 -Wall -Wextra -pedantic -Werror -DTL_154_FAKE -I../include -I../src -I../../../core/include
B = build

all: test

test: $(B)/test_154 $(B)/test_2m_codec $(B)/test_2m_access
	./$(B)/test_154
	./$(B)/test_2m_codec
	./$(B)/test_2m_access

$(B)/test_154: ../../../core/src/ta_link.c ../src/ta_link_154.c test_154.c ../src/ta_link_154_port.h | $(B)
	$(CC) $(CFLAGS) $(filter %.c,$^) -o $@

$(B)/test_2m_codec: test_2m_codec.c ../src/ta_link_2m_codec.h | $(B)
	$(CC) $(CFLAGS) $< -o $@

$(B)/test_2m_access: ../../../core/src/ta_link.c ../src/ta_link_154.c test_2m_access.c ../src/ta_link_154_port.h ../src/ta_link_2m_codec.h | $(B)
	$(CC) $(CFLAGS) -DTL_154_2M $(filter %.c,$^) -o $@

$(B):
	mkdir -p $(B)

clean:
	rm -rf $(B)

.PHONY: all test clean
