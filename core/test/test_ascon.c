/*
 * Programmed by Claude Code
 * Copyright 2026 D.F.Mac. @TripArts Music
 * SPDX-License-Identifier: Apache-2.0
 *
 * Known-answer tests for tl_ascon (Ascon-AEAD128 and Ascon-CXOF128, NIST SP 800-232).
 * Vectors are copied from the reference implementation ascon-c (https://github.com/ascon/ascon-c, CC0 1.0;
 * main branch, read on 2026-12-23):
 *   crypto_aead/asconaead128/LWC_AEAD_KAT_128_128.txt  (Key = 00..0F, Nonce = 10..1F, PT = 20.., AD empty)
 *   crypto_cxof/asconcxof128/LWC_CXOF_KAT_128_512.txt  (Msg = 00 01 .., Z = 10 11 .., MD = 64 octets)
 *   cc -std=c99 -Wall -Wextra -pedantic -Werror -I../include ../src/tl_ascon.c test_ascon.c -o test_ascon && ./test_ascon
 */
#include <stdio.h>
#include <string.h>

#include "tl_ascon.h"

static int fails, checks;
#define CHECK(c)                                                              \
    do {                                                                      \
        checks++;                                                             \
        if (!(c)) {                                                           \
            fails++;                                                          \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);             \
        }                                                                     \
    } while (0)

static void hex(char *out, const uint8_t *b, size_t n)
{
    for (size_t i = 0; i < n; i++) sprintf(out + 2 * i, "%02X", b[i]);
    out[2 * n] = 0;
}

static void test_aead_kat(void)
{
    /* Count 1 (PT empty) and Count 34 (PT = 20). CT is the ciphertext followed by the 16-octet tag. */
    static const struct { int ptlen; const char *ct; } kat[] = {
        {0, "4F9C278211BEC9316BF68F46EE8B2EC6"},
        {1, "E8DD576ABA1CD3E6FC704DE02AEDB79588"},
    };
    uint8_t k[16], n[16], pt[64], c[64], t[16], m[64];
    char h[200];
    for (int i = 0; i < 16; i++) { k[i] = (uint8_t)i; n[i] = (uint8_t)(0x10 + i); }
    for (int i = 0; i < 64; i++) pt[i] = (uint8_t)(0x20 + i);
    for (unsigned j = 0; j < sizeof kat / sizeof kat[0]; j++) {
        int L = kat[j].ptlen;
        tl_ascon_aead_seal(c, t, 16, pt, (size_t)L, n, k, NULL);
        memcpy(c + L, t, 16);
        hex(h, c, (size_t)L + 16);
        CHECK(strcmp(h, kat[j].ct) == 0);
        CHECK(tl_ascon_aead_open(m, c, (size_t)L, t, 16, n, k, NULL) == 0 && memcmp(m, pt, (size_t)L) == 0);
    }
}

static void test_aead_props(void)
{
    uint8_t k[16], n[16], pt[64], c[64], c2[64], t[16], t2[16], m[64];
    for (int i = 0; i < 16; i++) { k[i] = (uint8_t)(0xA0 + i); n[i] = (uint8_t)(0x55 ^ i); }
    for (int i = 0; i < 64; i++) pt[i] = (uint8_t)(i * 7 + 3);
    tl_ascon_pre_t pre;
    tl_ascon_aead_pre(&pre, n, k);
    for (size_t L = 0; L <= 48; L++) {
        /* precomputed initialization gives the same result */
        tl_ascon_aead_seal(c, t, 16, pt, L, n, k, NULL);
        tl_ascon_aead_seal(c2, t2, 16, pt, L, n, k, &pre);
        CHECK(memcmp(c, c2, L) == 0 && memcmp(t, t2, 16) == 0);
        /* in place */
        memcpy(c2, pt, L);
        tl_ascon_aead_seal(c2, t2, 8, c2, L, n, k, NULL);
        CHECK(memcmp(c, c2, L) == 0 && memcmp(t, t2, 8) == 0);
        /* truncated tag (8 octets) verifies; a changed octet does not */
        CHECK(tl_ascon_aead_open(m, c, L, t, 8, n, k, &pre) == 0 && memcmp(m, pt, L) == 0);
        uint8_t bad[16];
        memcpy(bad, t, 16);
        bad[7] ^= 1;
        CHECK(tl_ascon_aead_open(m, c, L, bad, 8, n, k, NULL) == -1);
        if (L) {
            c[L - 1] ^= 0x80;
            CHECK(tl_ascon_aead_open(m, c, L, t, 8, n, k, NULL) == -1);
            c[L - 1] ^= 0x80;
        }
        /* in-place decryption */
        memcpy(c2, c, L);
        CHECK(tl_ascon_aead_open(c2, c2, L, t, 16, n, k, NULL) == 0 && memcmp(c2, pt, L) == 0);
    }
    /* a different nonce gives a different tag */
    uint8_t n2[16];
    memcpy(n2, n, 16);
    n2[15] ^= 1;
    tl_ascon_aead_seal(c, t, 16, pt, 4, n, k, NULL);
    tl_ascon_aead_seal(c2, t2, 16, pt, 4, n2, k, NULL);
    CHECK(memcmp(t, t2, 16) != 0);
}

static void test_cxof_kat(void)
{
    static const struct { int count, mlen, zlen; const char *md; } kat[] = {
        {1, 0, 0, "4F50159EF70BB3DAD8807E034EAEBD44C4FA2CBBC8CF1F05511AB66CDCC529905CA12083FC186AD899B270B1473DC5F7EC88D1052082DCDFE69FB75D269E7B74"},
        {2, 0, 1, "0C93A483E7D574D49FE52CCE03EE646117977D57A8AA57704AB4DAF44B501430FF6AC11A5D1FD6F2154B5C65728268270C8BB578508487B8965718ADA6272FD6"},
        {67, 2, 0, "7B4CB4BA9C09355D1EA4A32845E61018C7AF3419D5E1F20F65DFC216DEDE3C462C5011D5C60DAF7602AEC08F2528B504BA441729DB39E46883879E5D15937667"},
        {763, 23, 3, "9F2CA8BAC9836D813DA4031307364F1513C19DA9EE3B54E70D42F1477F85F5F1F177B9137017A84782ADCDF29BBD133FD6E3562CD07339E687EBCC5FBCA3A091"},
    };
    uint8_t msg[64], z[64], out[64];
    char h[200];
    for (int i = 0; i < 64; i++) { msg[i] = (uint8_t)i; z[i] = (uint8_t)(0x10 + i); }
    for (unsigned j = 0; j < sizeof kat / sizeof kat[0]; j++) {
        tl_ascon_cxof128(out, 64, msg, (size_t)kat[j].mlen, z, (size_t)kat[j].zlen);
        hex(h, out, 64);
        CHECK(strcmp(h, kat[j].md) == 0);
        if (strcmp(h, kat[j].md) != 0) printf("  CXOF Count %d: got %s\n", kat[j].count, h);
    }
    /* a shorter output is a prefix of a longer one */
    uint8_t o48[48];
    tl_ascon_cxof128(o48, 48, msg, 23, z, 3);
    tl_ascon_cxof128(out, 64, msg, 23, z, 3);
    CHECK(memcmp(o48, out, 48) == 0);
}

int main(void)
{
    test_aead_kat();
    test_aead_props();
    test_cxof_kat();
    printf("%s: %d/%d checks passed\n", fails ? "FAIL" : "OK", checks - fails, checks);
    return fails ? 1 : 0;
}
