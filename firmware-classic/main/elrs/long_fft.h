// SPDX-License-Identifier: GPL-3.0-or-later
// Fourier transform of 32 to 256 complex values for long_lora.h: natural order in, bit-reversed order out, as dsps_fft2r_fc32 of esp-dsp, whose results it repeats.
// Two steps are done in one (radix 4): that saves half of the loads and stores and a quarter of the multiplications, and where the factor is 1 there are none. The two inner loops with
// factors are written in assembly for the floating-point unit of the ESP32 (it has no vector instructions): 16 registers hold everything, results are used only when they are ready.
// Runs from RAM. The C versions of the same loops are for the PC, and for the comparison on the chip (bench command SPEED).
#pragma once
#include <math.h>
#ifndef HOT
#define HOT
#endif
typedef struct { float r, i; } lcf_t;
typedef struct { float c1, s1, c2, s2, c3, s3; } lfft_tw_t;           // factors of a block: w, its root, and the product of both
static lfft_tw_t lfft_tw[64];
static void long_fft_init(void) {
    for (int j = 0; j < 64; j++) {                                    // block j turns by half of its bit-reversed number
        int r = 0; for (int b = 0; b < 6; b++) r |= (j >> b & 1) << (5 - b); const float a = (float)M_PI * (float)r / 64;
        lfft_tw[j] = (lfft_tw_t){cosf(a), sinf(a), cosf(a / 2), sinf(a / 2), cosf(a * 1.5f), sinf(a * 1.5f)};
    }
}
// One radix-4 step: x0 to x3 with the factors 1, w2, w1, w3 (x1 and x2 change places in the order of the results).
#define LFFT_STEP(x0, x1, x2, x3, w) { \
    const float ar = (x2)->r * (w)->c1 + (x2)->i * (w)->s1, ai = (x2)->i * (w)->c1 - (x2)->r * (w)->s1, br = (x1)->r * (w)->c2 + (x1)->i * (w)->s2, bi = (x1)->i * (w)->c2 - (x1)->r * (w)->s2; \
    const float cr = (x3)->r * (w)->c3 + (x3)->i * (w)->s3, ci = (x3)->i * (w)->c3 - (x3)->r * (w)->s3, pr = (x0)->r + ar, pi = (x0)->i + ai, qr = (x0)->r - ar, qi = (x0)->i - ai; \
    const float sr = br + cr, si = bi + ci, dr = br - cr, di = bi - ci; \
    (x0)->r = pr + sr; (x0)->i = pi + si; (x1)->r = pr - sr; (x1)->i = pi - si; (x2)->r = qr + di; (x2)->i = qi - dr; (x3)->r = qr - di; (x3)->i = qi + dr; }
static inline void lfft_block_c(lcf_t *x, int q, const lfft_tw_t *w) { for (int n = 0; n < q; n++, x++) LFFT_STEP(x, x + q, x + 2 * q, x + 3 * q, w) }      // one block, the same factors
static inline void lfft_last_c(lcf_t *x, int blocks, const lfft_tw_t *w) { for (; blocks > 0; blocks--, x += 4, w++) LFFT_STEP(x, x + 1, x + 2, x + 3, w) }       // blocks of 4, each with its own
#if defined(ESP_PLATFORM) && defined(__XTENSA__)
// f0..f5: factors c1 s1 c2 s2 c3 s3. L and S: load and store value number n, part p (r or i).
#define LFFT_ASM(L, S) \
    L(f6, 2, r) L(f7, 2, i) L(f8, 1, r) L(f9, 1, i) \
    " mul.s f10, f6, f0\n mul.s f11, f7, f0\n mul.s f12, f8, f2\n mul.s f13, f9, f2\n" \
    " madd.s f10, f7, f1\n msub.s f11, f6, f1\n madd.s f12, f9, f3\n msub.s f13, f8, f3\n" \
    L(f6, 3, r) L(f7, 3, i) L(f8, 0, r) L(f9, 0, i) \
    " mul.s f14, f6, f4\n mul.s f15, f7, f4\n" \
    " madd.s f14, f7, f5\n msub.s f15, f6, f5\n" \
    " add.s f6, f8, f10\n add.s f7, f9, f11\n sub.s f8, f8, f10\n sub.s f9, f9, f11\n"          /* p in f6 f7, q in f8 f9 */ \
    " add.s f10, f12, f14\n add.s f11, f13, f15\n sub.s f12, f12, f14\n sub.s f13, f13, f15\n"  /* s in f10 f11, d in f12 f13 */ \
    " add.s f14, f6, f10\n add.s f15, f7, f11\n sub.s f6, f6, f10\n sub.s f7, f7, f11\n" \
    " add.s f10, f8, f13\n sub.s f11, f9, f12\n" S(f14, 0, r) S(f15, 0, i) " sub.s f8, f8, f13\n add.s f9, f9, f12\n" \
    S(f6, 1, r) S(f7, 1, i) S(f10, 2, r) S(f11, 2, i) S(f8, 3, r) S(f9, 3, i)
#define LFFT_F "f0", "f1", "f2", "f3", "f4", "f5", "f6", "f7", "f8", "f9", "f10", "f11", "f12", "f13", "f14", "f15", "memory"
static inline void __attribute__((always_inline)) lfft_block(lcf_t *x, int q, const lfft_tw_t *w) {
    lcf_t *x1 = x + q, *x2 = x1 + q, *x3 = x2 + q;
#define LFFT_OFF_r "0"
#define LFFT_OFF_i "4"
#define LFFT_LA(f, n, p) " lsi " #f ", %" #n ", " LFFT_OFF_##p "\n"
#define LFFT_SA(f, n, p) " ssi " #f ", %" #n ", " LFFT_OFF_##p "\n"
    __asm__ volatile(" lsi f0, %5, 0\n lsi f1, %5, 4\n lsi f2, %5, 8\n lsi f3, %5, 12\n lsi f4, %5, 16\n lsi f5, %5, 20\n loopnez %4, 1f\n" LFFT_ASM(LFFT_LA, LFFT_SA)
        " addi.n %0, %0, 8\n addi.n %1, %1, 8\n addi.n %2, %2, 8\n addi.n %3, %3, 8\n1:\n" : "+a"(x), "+a"(x1), "+a"(x2), "+a"(x3) : "a"(q), "a"(w) : LFFT_F);
}
static inline void __attribute__((always_inline)) lfft_last(lcf_t *x, int blocks, const lfft_tw_t *w) {
#define LFFT_AT_0r "0"
#define LFFT_AT_0i "4"
#define LFFT_AT_1r "8"
#define LFFT_AT_1i "12"
#define LFFT_AT_2r "16"
#define LFFT_AT_2i "20"
#define LFFT_AT_3r "24"
#define LFFT_AT_3i "28"
#define LFFT_LB(f, n, p) " lsi " #f ", %0, " LFFT_AT_##n##p "\n"
#define LFFT_SB(f, n, p) " ssi " #f ", %0, " LFFT_AT_##n##p "\n"
    __asm__ volatile(" loopnez %2, 1f\n lsi f0, %1, 0\n lsi f1, %1, 4\n lsi f2, %1, 8\n lsi f3, %1, 12\n lsi f4, %1, 16\n lsi f5, %1, 20\n addi %1, %1, 24\n" LFFT_ASM(LFFT_LB, LFFT_SB)
        " addi %0, %0, 32\n1:\n" : "+a"(x), "+a"(w) : "a"(blocks) : LFFT_F);
}
#else
#define lfft_block lfft_block_c
#define lfft_last lfft_last_c
#endif
static inline void __attribute__((always_inline)) lfft_run(lcf_t *x, int n, bool plain) {
    int q = n / 4, blocks = 1;
    if ((n & 0x55555555) == 0) {                                      // 32 and 128: one simple step first
        lcf_t *a = x, *b = x + n / 2; for (int k = n / 2; k > 0; k--, a++, b++) { const float ar = a->r, ai = a->i, br = b->r, bi = b->i; a->r = ar + br; a->i = ai + bi; b->r = ar - br; b->i = ai - bi; }
        q = n / 8; blocks = 2;
    }
    for (; q > 0; q >>= 2, blocks <<= 2) {
        for (lcf_t *y = x, *const end = x + q; y < end; y++) {        // the first block: all factors are 1
            lcf_t *const b = y + q, *const c = b + q, *const d = c + q; const float pr = y->r + c->r, pi = y->i + c->i, qr = y->r - c->r, qi = y->i - c->i, sr = b->r + d->r, si = b->i + d->i, dr = b->r - d->r, di = b->i - d->i;
            y->r = pr + sr; y->i = pi + si; b->r = pr - sr; b->i = pi - si; c->r = qr + di; c->i = qi - dr; d->r = qr - di; d->i = qi + dr;
        }
        if (q == 1) { if (plain) lfft_last_c(x + 4, blocks - 1, lfft_tw + 1); else lfft_last(x + 4, blocks - 1, lfft_tw + 1); }
        else for (int j = 1; j < blocks; j++) { if (plain) lfft_block_c(x + 4 * q * j, q, lfft_tw + j); else lfft_block(x + 4 * q * j, q, lfft_tw + j); }
    }
}
static void HOT __attribute__((noinline)) long_fft(lcf_t *x, int n) {
#ifdef LONG_COUNT
    LONG_COUNT;                                                       // tests: takes time
#endif
    lfft_run(x, n, false);
}
