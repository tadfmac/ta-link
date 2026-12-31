/*
 * Programmed by Claude Code
 * Copyright 2026 D.F.Mac. @TripArts Music
 * SPDX-License-Identifier: Apache-2.0
 *
 * 2 Mbit/s: whitening (PN9) and FCS (2 octets) of the PSDU, computed by software. The radios offer neither in this form.
 * Both run at several octets per microsecond, faster than the radio needs them (one octet in 4 us), so that a transmission is
 * started first and its octets are written while the transmitter starts.
 */
#ifndef TA_LINK_2M_CODEC_H
#define TA_LINK_2M_CODEC_H

#include <stdbool.h>
#include <stdint.h>

#define TL_2M_SYNC 0x0B675555u /* the last 2 octets of the preamble and the SFD; the lowest octet is transmitted first */
#define TL_2M_PSDU_MAX 127

static uint16_t tl_2m_crc[256];
static uint8_t tl_2m_pn9[TL_2M_PSDU_MAX];

static void tl_2m_tables(void)
{
    uint16_t r = 0x1FF;
    for (int i = 0; i < TL_2M_PSDU_MAX; i++) {
        uint8_t b = 0;
        for (int j = 0; j < 8; j++) {
            uint16_t n = (uint16_t)((r ^ (r >> 5)) & 1u);
            b = (uint8_t)(b | (n << j));
            r = (uint16_t)((r >> 1) | (n << 8));
        }
        tl_2m_pn9[i] = b;
    }
    for (int i = 0; i < 256; i++) {
        uint16_t c = (uint16_t)i;
        for (int j = 0; j < 8; j++) c = (uint16_t)((c & 1) ? (c >> 1) ^ 0x8408 : c >> 1);
        tl_2m_crc[i] = c;
    }
}

/* in: length octet (PSDU with the FCS), PSDU without the FCS. out: the octets after the SFD, in[0] + 1 in all */
static inline void tl_2m_seal(uint8_t *restrict out, const uint8_t *restrict in)
{
    int n = in[0] - 2;
    uint16_t c = 0;
    out[0] = in[0];
    for (int i = 0; i < n; i++) {
        uint8_t b = in[1 + i];
        out[1 + i] = b ^ tl_2m_pn9[i];
        c = (uint16_t)((c >> 8) ^ tl_2m_crc[(c ^ b) & 0xFF]);
    }
    out[1 + n] = (uint8_t)(c ^ tl_2m_pn9[n]);
    out[2 + n] = (uint8_t)((c >> 8) ^ tl_2m_pn9[n + 1]);
}
/* Reception, in parts while the octets arrive: undoes the whitening of octets [from, to) of the PSDU in place and continues
 * the FCS. f: as received, with the length octet. Start with from = 0 and c = 0; the frame is good if the result for the
 * whole PSDU is 0 */
static inline uint16_t tl_2m_open(uint8_t *f, int from, int to, uint16_t c)
{
    for (int i = from; i < to; i++) {
        uint8_t b = f[1 + i] ^ tl_2m_pn9[i];
        f[1 + i] = b;
        c = (uint16_t)((c >> 8) ^ tl_2m_crc[(c ^ b) & 0xFF]);
    }
    return c;
}
#endif /* TA_LINK_2M_CODEC_H */
