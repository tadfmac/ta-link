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

test: $(B)/test_core $(B)/test_core_nosec $(B)/test_ascon $(B)/test_sec
	./$(B)/test_core
	./$(B)/test_core_nosec
	./$(B)/test_ascon
	./$(B)/test_sec

$(B)/test_core: ../src/ta_link.c ../src/tl_ascon.c test_core.c | $(B)
	$(CC) $(CFLAGS) $^ -o $@

# The core without SEC (TL_SEC=0); tl_ascon is not needed
$(B)/test_core_nosec: ../src/ta_link.c test_core.c | $(B)
	$(CC) $(CFLAGS) -DTL_SEC=0 $^ -o $@

$(B)/test_ascon: ../src/tl_ascon.c test_ascon.c | $(B)
	$(CC) $(CFLAGS) $^ -o $@

# Two TLEs in one program: the core is compiled twice, the second copy renamed to tlb_* (tl_rename_b.h)
$(B)/ta_a.o: ../src/ta_link.c | $(B)
	$(CC) $(CFLAGS) -DTL_TEST -c $< -o $@
$(B)/ta_b.o: ../src/ta_link.c tl_rename_b.h | $(B)
	$(CC) $(CFLAGS) -DTL_TEST -include tl_rename_b.h -c $< -o $@
$(B)/test_sec: $(B)/ta_a.o $(B)/ta_b.o ../src/tl_ascon.c test_sec.c | $(B)
	$(CC) $(CFLAGS) $^ -o $@

$(B):
	mkdir -p $(B)

clean:
	rm -rf $(B)

.PHONY: all test clean
