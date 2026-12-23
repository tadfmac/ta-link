/*
 * Programmed by Claude Code
 * Copyright 2026 D.F.Mac. @TripArts Music
 * SPDX-License-Identifier: Apache-2.0
 *
 * Ascon primitives used by ta-link SEC (NIST SP 800-232):
 *   - Ascon-AEAD128 (128-bit key, 128-bit nonce, tag truncated to 8..16 octets)
 *   - Ascon-CXOF128 (customized extendable-output function), used to derive session keys
 *
 * Byte order follows SP 800-232 (little-endian lanes). Plain C99, no dynamic memory.
 * Encryption and decryption may work in place (c == m).
 */
#ifndef TL_ASCON_H
#define TL_ASCON_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* State after the AEAD initialization, which depends only on the key and the nonce.
 * It can be computed in advance (for example while the CPU is idle) when the next nonce is known. */
typedef struct {
    uint64_t x[5];
} tl_ascon_pre_t;

void tl_ascon_aead_pre(tl_ascon_pre_t *p, const uint8_t nonce[16], const uint8_t key[16]);

/* Encrypts mlen octets of m into c (same length) and writes the leftmost taglen octets (8..16) of the tag.
 * pre may be NULL; if given, it must have been computed with the same key and nonce. No associated data. */
void tl_ascon_aead_seal(uint8_t *c, uint8_t *tag, size_t taglen, const uint8_t *m, size_t mlen,
                        const uint8_t nonce[16], const uint8_t key[16], const tl_ascon_pre_t *pre);

/* Verifies the truncated tag (taglen octets, 8..16, constant-time compare) and decrypts clen octets of c into m.
 * Returns 0 on success; -1 on failure, in which case m is zeroed. pre may be NULL. No associated data. */
int tl_ascon_aead_open(uint8_t *m, const uint8_t *c, size_t clen, const uint8_t *tag, size_t taglen,
                       const uint8_t nonce[16], const uint8_t key[16], const tl_ascon_pre_t *pre);

/* Ascon-CXOF128: writes outlen octets of output for message in[0..inlen) and customization string z[0..zlen). */
void tl_ascon_cxof128(uint8_t *out, size_t outlen, const uint8_t *in, size_t inlen, const uint8_t *z, size_t zlen);

#ifdef __cplusplus
}
#endif
#endif /* TL_ASCON_H */
