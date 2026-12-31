/*
 * Programmed by Claude Code
 * Copyright 2026 D.F.Mac. @TripArts Music
 * SPDX-License-Identifier: Apache-2.0
 *
 * Unit test of the whitening and the FCS against the examples of IEEE Std 802.15.4-2024 (17.2.3 and 7.2.11). Two devices with
 * the same mistake would understand each other, so a test over the air does not show it.
 */
#include <stdio.h>
#include <string.h>

#include "../src/ta_link_2m_codec.h"

int main(void)
{
    static const char pn[] = "000011110111000010110011011011", fcs[] = "0010011110011110";
    int bad = 0, n = 0;
    uint8_t f[TL_2M_PSDU_MAX + 1], o[TL_2M_PSDU_MAX + 1];
    tl_2m_tables();
    for (int i = 0; i < 30; i++, n++) bad += ((tl_2m_pn9[i / 8] >> (i % 8)) & 1) != pn[i] - '0';
    const uint8_t ack[4] = {5, 0x02, 0x00, 0x6A}; /* 0100 0000 0000 0000 0101 0110 in the order of transmission */
    tl_2m_seal(o, ack);
    for (int i = 0; i < 16; i++, n++) bad += (((o[4 + i / 8] ^ tl_2m_pn9[3 + i / 8]) >> (i % 8)) & 1) != fcs[i] - '0';
    for (int l = 5; l <= TL_2M_PSDU_MAX; l++, n++) { /* the parts of a reception at every length */
        f[0] = (uint8_t)l;
        for (int i = 1; i <= l; i++) f[i] = (uint8_t)(i * 7 + l);
        tl_2m_seal(o, f);
        int k = l / 2;
        if (tl_2m_open(o, k, l, tl_2m_open(o, 0, k, 0)) || memcmp(o, f, (size_t)l - 1)) bad++;
        tl_2m_seal(o, f);
        o[1 + l / 3] ^= 0x10;
        if (!tl_2m_open(o, 0, l, 0)) bad++;
    }
    printf("%s: %d checks, %d failed\n", bad ? "NG" : "OK", n, bad);
    return bad != 0;
}
