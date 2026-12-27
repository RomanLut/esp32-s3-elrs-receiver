// SPDX-License-Identifier: GPL-3.0-or-later
// The filter of stream.h, 16 -> 1.625 MS/s, in two stages so that two cores can share one block of memory: together they would otherwise ask for more words than it
// can deliver. No hardware here; also builds on a PC (tests/).
#pragma once
#include <stdbool.h>
#include <stdint.h>
#ifndef ESP_PLATFORM
#define DRAM_ATTR
#define IRAM_ATTR
#endif
#include "stream_taps.h"
enum { SFIR_SHIFT = 16 };                                         // a result is 16 times the samples of 10 bits
// 8 MS/s: y[m] = x[2m] - 3j x[2m+1] - 3 x[2m+2] + j x[2m+3], the conjugate, one half word each, for m in [m0, m1). Sample: I in bits 0 to 9, -Q in 10 to 19.
static void __attribute__((noinline)) sfir_half(const uint32_t *w, int m0, int m1, uint32_t *y) {
    uint32_t flip = 0x02000200u, high = 0x03ff0000u; __asm__("" : "+r"(flip), "+r"(high)); const uint32_t *r = w + 2 * m0;       // in registers: the compiler would take two steps instead of one
#define SFIR_IN(v) ((((v) << 6 & high) | ((v) & 1023)) ^ flip)
#define SFIR_OUT(a, b, c, e, k) { const uint32_t d = 3 * b - e; y[k] = a - 3 * c + (d << 16) - (d >> 16); }
    uint32_t a = SFIR_IN(r[0]), b = SFIR_IN(r[1]), c, e; r += 2; int n = m1 - m0;
    for (; n > 1; n -= 2) {
        c = r[0]; e = r[1]; c = SFIR_IN(c); e = SFIR_IN(e); SFIR_OUT(a, b, c, e, 0)
        a = r[2]; b = r[3]; a = SFIR_IN(a); b = SFIR_IN(b); r += 4; SFIR_OUT(c, e, a, b, 1) y += 2;
    }
    if (n > 0) { c = SFIR_IN(r[0]); e = SFIR_IN(r[1]); SFIR_OUT(a, b, c, e, 0) }
}
static inline int32_t sfir_plain(const uint32_t *y, const int16_t *c, int high) { int32_t a = 0; for (int i = 0; i < SFIR_L; i++) a += (int32_t)(int16_t)(high ? y[i] >> 16 : y[i]) * c[i]; return a; }
#if defined(ESP_PLATFORM) && defined(__XTENSA__)
#define SFIR_ASM(half) __asm__ volatile("wsr.acclo %4\n wsr.acchi %4\n addi %1, %1, -4\n addi %2, %2, -4\n ldinc m0, %1\n ldinc m1, %1\n ldinc m2, %2\n ldinc m3, %2\n loopnez %3, 1f\n" \
        " mula.dd." half "l.ldinc m0, %1, m0, m2\n mula.dd." half "h.ldinc m1, %1, m1, m2\n ldinc m2, %2\n mula.dd." half "l.ldinc m0, %1, m0, m3\n mula.dd." half "h.ldinc m1, %1, m1, m3\n ldinc m3, %2\n1:\n rsr.acclo %0\n" \
        : "=a"(a), "+a"(y), "+a"(c) : "a"(SFIR_L / 4), "a"(0) : "memory", "acc")
static inline int32_t __attribute__((always_inline)) sfir_low(const uint32_t *y, const int16_t *c) { int32_t a; SFIR_ASM("l"); return a; }
static inline int32_t __attribute__((always_inline)) sfir_high(const uint32_t *y, const int16_t *c) { int32_t a; SFIR_ASM("h"); return a; }
#else
static inline int32_t sfir_low(const uint32_t *y, const int16_t *c) { return sfir_plain(y, c, 0); }
static inline int32_t sfir_high(const uint32_t *y, const int16_t *c) { return sfir_plain(y, c, 1); }
#endif
// Place of a result: x is its centre less SFIR_AT, in 1/13 sample, even. Returns the first of its SFIR_L values of 8 MS/s.
static inline int sfir_place(int x, int *phase) { const int s = (x + 19 + 26 * 4) / 26 - 4, e = (26 * s - x) / 2; if (phase) *phase = e < 0 ? e + 13 : e; return s; }
// table: sfir_c, or a copy of it in another part of the memory: two cores at once lose a third of their time if they read the same one.
// n results from y, whose first word is value y0 of 8 MS/s; the first result is at x. quarter: turn by -90 degrees that many times. mirror: for the other kind of LoRa signal.
static void __attribute__((noinline)) sfir_run(const uint32_t *y, int y0, int x, int n, int quarter, bool mirror, const int16_t (*table)[SFIR_L], int16_t *dst) {
    int p, s = sfir_place(x, &p); y += s - y0; quarter &= 3;
    const int swap = quarter & 1, nr = s ^ (quarter == 1 || quarter == 2), ni = s ^ (quarter < 2) ^ mirror; int turn = 0;       // every second value of 8 MS/s has the wrong sign
    for (; n > 0; n--) {
        int a = (sfir_low(y, table[p]) - sfir_bias[p]) >> SFIR_SHIFT, b = sfir_high(y, table[p]) >> SFIR_SHIFT; if (swap) { const int t = a; a = b; b = t; }
        const int u = -((nr ^ turn) & 1), v = -((ni ^ turn) & 1); dst[0] = (int16_t)((a ^ u) - u); dst[1] = (int16_t)((b ^ v) - v); dst += 2;
        y += sfir_adv[p]; turn += sfir_adv[p]; if (++p == 13) p = 0;
    }
}
