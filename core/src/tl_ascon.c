/*
 * Programmed by Claude Code
 * Copyright 2026 D.F.Mac. @TripArts Music
 * SPDX-License-Identifier: Apache-2.0
 *
 * Ascon-AEAD128 and Ascon-CXOF128 (NIST SP 800-232) for ta-link SEC.
 * Written for clarity with 64-bit lanes. Verified against known-answer tests from the
 * reference implementation (ascon-c); see core/test/test_ascon.c.
 */
#include "tl_ascon.h"

#include <string.h>

/* On ESP32, place the code in internal RAM: running it from flash through the cache was measured to cost
 * more than the cryptography itself. TL_NO_IRAM disables this. */
#ifndef TL_ASCON_FAST
#if defined(ESP_PLATFORM) && !defined(TL_NO_IRAM)
#include "esp_attr.h"
#define TL_ASCON_FAST IRAM_ATTR
#else
#define TL_ASCON_FAST
#endif
#endif

#define AEAD_IV 0x00001000808C0001ull
#define CXOF_IV 0x0000080000CC0004ull
#define DSEP 0x8000000000000000ull
#define ROR(x, n) (((x) >> (n)) | ((x) << (64 - (n))))
#define PAD(i) (0x01ull << (8 * (i)))

typedef struct {
    uint64_t x[5];
} st_t;

/* Loads n octets (0..8) as a little-endian lane. */
TL_ASCON_FAST static uint64_t ld(const uint8_t *b, size_t n)
{
    uint64_t v = 0;
    for (size_t i = 0; i < n; i++) v |= (uint64_t)b[i] << (8 * i);
    return v;
}
TL_ASCON_FAST static void st(uint8_t *b, uint64_t v, size_t n)
{
    for (size_t i = 0; i < n; i++) b[i] = (uint8_t)(v >> (8 * i));
}

static inline void round_(st_t *s, uint8_t c)
{
    uint64_t x0 = s->x[0], x1 = s->x[1], x2 = s->x[2] ^ c, x3 = s->x[3], x4 = s->x[4];
    x0 ^= x4; x4 ^= x3; x2 ^= x1;
    uint64_t t0 = ~x0 & x1, t1 = ~x1 & x2, t2 = ~x2 & x3, t3 = ~x3 & x4, t4 = ~x4 & x0;
    x0 ^= t1; x1 ^= t2; x2 ^= t3; x3 ^= t4; x4 ^= t0;
    x1 ^= x0; x0 ^= x4; x3 ^= x2; x2 = ~x2;
    s->x[0] = x0 ^ ROR(x0, 19) ^ ROR(x0, 28);
    s->x[1] = x1 ^ ROR(x1, 61) ^ ROR(x1, 39);
    s->x[2] = x2 ^ ROR(x2, 1) ^ ROR(x2, 6);
    s->x[3] = x3 ^ ROR(x3, 10) ^ ROR(x3, 17);
    s->x[4] = x4 ^ ROR(x4, 7) ^ ROR(x4, 41);
}

/* The permutation with 12 or 8 rounds. Unrolling (-DTL_ASCON_UNROLL) was about 2% faster on ESP32-C6
 * but twice the size, so it is off by default. */
TL_ASCON_FAST static void perm(st_t *s, int rounds)
{
#ifdef TL_ASCON_UNROLL
#pragma GCC unroll 12
#endif
    for (int i = 12 - rounds; i < 12; i++) round_(s, (uint8_t)(0xF0 - 0x0F * i));
}

/* ---- Ascon-AEAD128 ---- */

TL_ASCON_FAST static void aead_init(st_t *s, const uint8_t n[16], const uint8_t k[16])
{
    uint64_t k0 = ld(k, 8), k1 = ld(k + 8, 8);
    s->x[0] = AEAD_IV; s->x[1] = k0; s->x[2] = k1; s->x[3] = ld(n, 8); s->x[4] = ld(n + 8, 8);
    perm(s, 12);
    s->x[3] ^= k0; s->x[4] ^= k1;
}

/* Initialization (or the precomputed state) and the domain separation for empty associated data. */
TL_ASCON_FAST static void aead_start(st_t *s, const uint8_t n[16], const uint8_t k[16], const tl_ascon_pre_t *pre)
{
    if (pre) memcpy(s->x, pre->x, sizeof s->x);
    else aead_init(s, n, k);
    s->x[4] ^= DSEP;
}

TL_ASCON_FAST static void aead_final(st_t *s, uint8_t tag[16], const uint8_t k[16])
{
    uint64_t k0 = ld(k, 8), k1 = ld(k + 8, 8);
    s->x[2] ^= k0; s->x[3] ^= k1;
    perm(s, 12);
    st(tag, s->x[3] ^ k0, 8); st(tag + 8, s->x[4] ^ k1, 8);
}

TL_ASCON_FAST void tl_ascon_aead_pre(tl_ascon_pre_t *p, const uint8_t nonce[16], const uint8_t key[16])
{
    st_t s;
    aead_init(&s, nonce, key);
    memcpy(p->x, s.x, sizeof s.x);
}

TL_ASCON_FAST void tl_ascon_aead_seal(uint8_t *c, uint8_t *tag, size_t taglen, const uint8_t *m, size_t mlen,
                                      const uint8_t nonce[16], const uint8_t key[16], const tl_ascon_pre_t *pre)
{
    st_t s;
    aead_start(&s, nonce, key, pre);
    /* Each block is read before it is written, so c == m is allowed. */
    for (; mlen >= 16; m += 16, c += 16, mlen -= 16) {
        s.x[0] ^= ld(m, 8); s.x[1] ^= ld(m + 8, 8);
        st(c, s.x[0], 8); st(c + 8, s.x[1], 8);
        perm(&s, 8);
    }
    if (mlen >= 8) {
        s.x[0] ^= ld(m, 8); s.x[1] ^= ld(m + 8, mlen - 8);
        st(c, s.x[0], 8); st(c + 8, s.x[1], mlen - 8);
        s.x[1] ^= PAD(mlen - 8);
    } else {
        s.x[0] ^= ld(m, mlen);
        st(c, s.x[0], mlen);
        s.x[0] ^= PAD(mlen);
    }
    uint8_t t[16];
    aead_final(&s, t, key);
    if (taglen < 8 || taglen > 16) taglen = 16;
    memcpy(tag, t, taglen);
}

TL_ASCON_FAST int tl_ascon_aead_open(uint8_t *m, const uint8_t *c, size_t clen, const uint8_t *tag, size_t taglen,
                                     const uint8_t nonce[16], const uint8_t key[16], const tl_ascon_pre_t *pre)
{
    st_t s;
    aead_start(&s, nonce, key, pre);
    uint8_t *m0 = m;
    size_t len0 = clen;
    for (; clen >= 16; m += 16, c += 16, clen -= 16) {
        uint64_t c0 = ld(c, 8), c1 = ld(c + 8, 8);
        st(m, s.x[0] ^ c0, 8); st(m + 8, s.x[1] ^ c1, 8);
        s.x[0] = c0; s.x[1] = c1;
        perm(&s, 8);
    }
    if (clen >= 8) {
        uint64_t c0 = ld(c, 8), c1 = ld(c + 8, clen - 8);
        st(m, s.x[0] ^ c0, 8); st(m + 8, s.x[1] ^ c1, clen - 8);
        s.x[0] = c0;
        uint64_t keep = ~((clen - 8) ? (~0ull >> (64 - 8 * (clen - 8))) : 0); /* upper octets not replaced by ciphertext */
        s.x[1] = (s.x[1] & keep) ^ c1 ^ PAD(clen - 8);
    } else {
        uint64_t c0 = ld(c, clen);
        st(m, s.x[0] ^ c0, clen);
        uint64_t keep = ~(clen ? (~0ull >> (64 - 8 * clen)) : 0);
        s.x[0] = (s.x[0] & keep) ^ c0 ^ PAD(clen);
    }
    uint8_t t[16];
    aead_final(&s, t, key);
    if (taglen < 8 || taglen > 16) taglen = 16;
    uint8_t d = 0;
    for (size_t i = 0; i < taglen; i++) d |= (uint8_t)(t[i] ^ tag[i]); /* constant-time compare */
    if (d) {
        memset(m0, 0, len0);
        return -1;
    }
    return 0;
}

/* ---- Ascon-CXOF128 ---- */

/* Absorbs a whole input with the 10* padding of the last (possibly empty) block, permuting after each block. */
static void xof_absorb(st_t *s, const uint8_t *in, size_t len)
{
    for (; len >= 8; in += 8, len -= 8) {
        s->x[0] ^= ld(in, 8);
        perm(s, 12);
    }
    s->x[0] ^= ld(in, len) ^ PAD(len);
    perm(s, 12);
}

void tl_ascon_cxof128(uint8_t *out, size_t outlen, const uint8_t *in, size_t inlen, const uint8_t *z, size_t zlen)
{
    st_t s = {{CXOF_IV, 0, 0, 0, 0}};
    perm(&s, 12);
    s.x[0] ^= (uint64_t)zlen * 8; /* length of the customization string in bits */
    perm(&s, 12);
    xof_absorb(&s, z, zlen);
    xof_absorb(&s, in, inlen);
    while (outlen > 8) {
        st(out, s.x[0], 8);
        out += 8;
        outlen -= 8;
        perm(&s, 12);
    }
    st(out, s.x[0], outlen);
}
