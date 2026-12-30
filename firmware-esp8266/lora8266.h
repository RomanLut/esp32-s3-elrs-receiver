// SPDX-License-Identifier: GPL-3.0-or-later
// Integer-only decoder for ELRS 2.4 GHz 250 Hz packets (LoRa SF6, 812.5 kHz, long interleaver 4/8, 8 bytes) from 1.25 MS/s samples.
// Same code on the ESP8266 and on a PC. Time unit: 1/13 input sample; one chip = 20 units, one symbol = 1280 units (78.77 us).
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include "lora_tables.h"
#ifdef __XTENSA__
#define L_ORDER __attribute__((optimize("O3", "no-schedule-insns")))     // loads moved up by the compiler need more registers than there are
#else
#define L_ORDER
#endif
#ifndef HOT
#define HOT
#define HOT_CALL
#define HOTTEST
#endif
enum { SYM = 1280, CHIP = 20 };
typedef struct { uint8_t p[13]; int sfd, cfo, cfo16, nsym, par_ok, par_n, fixed, init; bool sure; } lora_pkt_t;      // sfd: start of the first down-chirp, units; cfo in bins
// ELRS mirrors its LoRa signal (inverted I/Q) for the binding phrases whose last UID byte is odd. This decoder was made for that kind;
// L_mirror turns the samples of the other kind around. Frequency offsets then come out with the opposite sign.
static bool L_mirror;
static const uint32_t *L_buf; static int L_n;                                      // the recording and its number of samples
// L_pack: samples of two signed bytes instead of two words of 16 bits, for the long packets of 50 Hz and 100 Hz Full. Strong signals are cut off then, which a chirp does not mind.
static bool L_pack; static int L_sf = 6, L_nb = 8;           // spreading factor, bytes in a packet: 8, or 13 in the Full modes
static void HOT lora_sample(int i, int32_t *a, int32_t *b) {
    if (L_pack) { const int16_t v = ((const int16_t *)L_buf)[i]; *b = (int8_t)v; *a = (v - *b) >> 8; } else { *a = (int32_t)L_buf[i] >> 16; *b = (int16_t)L_buf[i]; }
}
static int32_t L_re[128]; static int32_t *const L_im = L_re + 64; static int L_rot;              // fractional frequency offset removed from up-chirps, 1/8 bin

// The interpolation filter for each 1/13 sample. A sample holds I and Q in one word, so with coefficients this small one multiplication does both: the two sums
// stay below 16 bits (samples up to 1656, coefficients of one row at most 19 together). That saves a third of the time. Chosen for the least noise with that
// limit, 0.3 dB better than the most exact ones.
static const int16_t L_FIR[13][8] = {{0,-1,3,7,3,-1,0,1}, {0,-1,3,7,4,-1,0,1}, {0,-1,2,7,4,-1,-1,1}, {0,-1,2,7,5,-1,-1,1}, {0,-1,1,7,5,0,-1,1}, {1,-1,1,7,6,0,-1,1}, {1,-1,1,6,6,0,-1,1},
    {1,-1,0,6,6,1,-1,1}, {1,-1,0,6,7,1,-1,1}, {1,-1,0,5,7,1,-1,0}, {1,-1,-1,5,7,2,-1,0}, {1,-1,-1,4,7,2,-1,0}, {1,0,-1,4,7,3,-1,0}};
// The amplifiers add a constant to the samples, 45 at one gain step, as strong as the signal in the next room: without this half the packets there were lost.
// So take the mean away, over many symbols, as each chirp has a mean of nearly nothing. In 1/16, multiplied with the sum of each filter row.
static uint32_t L_OFF[13]; static int L_sh = 3;           // L_sh: bits dropped before squaring; none for weak signals, whose noise would become 0
static void HOT lora_offset(int from, int to) {                   // once in a packet
    int32_t a = 0, b = 0, x, y; const int step = (to - from) >> 8; for (int k = 0; k < 256; k++, from += step) { lora_sample(from, &x, &y); a += x; b += y; }
    a >>= 4; b >>= 4; uint32_t e = 0; from -= 256 * step;
    for (int k = 0; k < 64; k++, from += 4 * step) { lora_sample(from, &x, &y); x -= a >> 4; y -= b >> 4; e += (uint32_t)(x * x + y * y) >> 6; }
    L_sh = e < 100 * 100 ? 0 : 3;
    for (int p = 0; p < 13; p++) { int32_t h = 0; for (int j = 0; j < 8; j++) h += L_FIR[p][j]; L_OFF[p] = ((uint32_t)((a * h) >> 4) << 16) + (uint32_t)((b * h) >> 4); }
}
// The filter for the 13 places of a chip between two samples, each written out with its own shifts and additions (addx2, subx8, ... of the processor, one cycle each)
// instead of 8 loads and 8 multiplications. 13 chips are 20 samples.
#define L_1(x) (x)
#define L_2(x) ((x) << 1)
#define L_3(x) ((x) + ((x) << 1))
#define L_4(x) ((x) << 2)
#define L_5(x) ((x) + ((x) << 2))
#define L_6(x) (((x) + ((x) << 1)) << 1)
#define L_7(x) (((x) << 3) - (x))
static void HOTTEST lora_filter(const uint32_t *x, int ph, uint32_t *o) {
    static const uint8_t order[13] = {0, 2, 4, 6, 8, 10, 12, 1, 3, 5, 7, 9, 11}; const uint32_t *off = L_OFF, *const end = o + 64;      // place 7 k mod 13 comes as number k
#define L_ROW(k, p, sum, next) case k: { *o++ = (sum) - off[p]; x += next; if (o == end) return; }
    switch (order[ph]) { default: for (;;) {
        L_ROW(0, 0, L_3(x[2] + x[4]) + L_7(x[3]) + x[7] - x[1] - x[5], 1)
        L_ROW(1, 7, x[0] + L_6(x[3] + x[4]) + x[5] + x[7] - x[1] - x[6], 2)
        L_ROW(2, 1, L_3(x[2]) + L_7(x[3]) + L_4(x[4]) + x[7] - x[1] - x[5], 1)
        L_ROW(3, 8, x[0] + L_6(x[3]) + L_7(x[4]) + x[5] + x[7] - x[1] - x[6], 2)
        L_ROW(4, 2, L_2(x[2]) + L_7(x[3]) + L_4(x[4]) + x[7] - x[1] - x[5] - x[6], 1)
        L_ROW(5, 9, x[0] + L_5(x[3]) + L_7(x[4]) + x[5] - x[1] - x[6], 2)
        L_ROW(6, 3, L_2(x[2]) + L_7(x[3]) + L_5(x[4]) + x[7] - x[1] - x[5] - x[6], 1)
        L_ROW(7, 10, x[0] + L_5(x[3]) + L_7(x[4]) + L_2(x[5]) - x[1] - x[2] - x[6], 2)
        L_ROW(8, 4, x[2] + L_7(x[3]) + L_5(x[4]) + x[7] - x[1] - x[6], 1)
        L_ROW(9, 11, x[0] + L_4(x[3]) + L_7(x[4]) + L_2(x[5]) - x[1] - x[2] - x[6], 2)
        L_ROW(10, 5, x[0] + x[2] + L_7(x[3]) + L_6(x[4]) + x[7] - x[1] - x[6], 1)
        L_ROW(11, 12, x[0] + L_4(x[3]) + L_7(x[4]) + L_3(x[5]) - x[2] - x[6], 2)
        L_ROW(12, 6, x[0] + x[2] + L_6(x[3] + x[4]) + x[7] - x[1] - x[6], 2)
    } }
#undef L_ROW
}
// One symbol of 64 chips starting at time t: interpolate, multiply with the chirp (up: remove an up-chirp). Of a word with I and Q the multiplier takes the lower half
// as it is, and adding half of its range corrects the borrow in the upper half.
static uint32_t L_w[256];                                 // filtered chips: 64, more at SF7 and SF8
static void HOTTEST lora_fetch(int32_t t, bool up) {
    const int32_t i = t / 13; if (i < 3 || i + 104 > L_n) { for (int k = 0; k < 128; k++) L_re[k] = 0; return; }
    lora_filter(L_buf + i - 3, t - 13 * i, L_w); const uint32_t *x = L_w, *const end = L_w + 64; const int16_t *c = up ? L_UP[L_rot][0] : L_CH[0]; const uint8_t *rev = L_REV;
    if (up != L_mirror) for (; x < end; c += 2) {                  // the product with the chirp, or with its mirror image: the same with the other sign of Q
        const uint32_t s = *x++; const int16_t b = (int16_t)s, a = (int16_t)((s + 0x8000u) >> 16), u = c[0], v = c[1]; int32_t *const r = L_re + *rev++; r[0] = (a * u - b * v) >> 16; r[64] = (a * v + b * u) >> 16;
    } else for (; x < end; c += 2) {
        const uint32_t s = *x++; const int16_t b = (int16_t)s, a = (int16_t)((s + 0x8000u) >> 16), u = c[0], v = c[1]; int32_t *const r = L_re + *rev++; r[0] = (a * u + b * v) >> 16; r[64] = (a * v - b * u) >> 16;
    }
    if (!up) for (int32_t *r = L_im; r < L_im + 64; r++) *r = -*r;
}
// 64 points in three stages of four. Inputs come in the order of L_REV. Of the 48 butterflies 21 have no factors at all, the others three each: 324 multiplications
// in place of the 512 of the same thing in stages of two. The result is the same, up to the rounding.
static void HOTTEST L_ORDER lora_fft(void) {
    for (int h = 1, st = 32; h < 64; h *= 4, st /= 4) for (int32_t *p = L_re, *const end = L_re + 64; p < end;) {
        int32_t *a = p; const int32_t xr = a[0], xi = a[64]; a += h; const int32_t br = a[0], bi = a[64]; a += h; const int32_t cr = a[0], ci = a[64]; a += h; const int32_t dr = a[0], di = a[64];
        const int32_t sr = xr + br, si = xi + bi, tr = xr - br, ti = xi - bi, ur = cr + dr, ui = ci + di, vr = cr - dr, vi = ci - di;
        a[0] = tr - vi; a[64] = ti + vr; a -= h; a[0] = sr - ur; a[64] = si - ui; a -= h; a[0] = tr + vi; a[64] = ti - vr; p[0] = sr + ur; p[64] = si + ui; p = a + 3 * h;
        if (h == 1) continue;
        const int16_t *w = L_TW[0]; const int32_t *const stop = p - 3 * h;                       // the h - 1 others of this group
        for (int32_t *o = a - h + 1; o < stop; o++) {
            w += st; a = o + h; const int16_t *v = w + (w - L_TW[0]); int32_t x = a[0], y = a[64], c = v[0], s = v[1]; const int32_t fr = (x * c - y * s) >> 12, fi = (x * s + y * c) >> 12;
            a += h; x = a[0]; y = a[64]; c = w[0]; s = w[1]; const int32_t gr = (x * c - y * s) >> 12, gi = (x * s + y * c) >> 12;
            a += h; v += w - L_TW[0]; x = a[0]; y = a[64]; c = v[0]; s = v[1]; const int32_t hr = (x * c - y * s) >> 12, hi = (x * s + y * c) >> 12;
            x = o[0]; y = o[64]; const int32_t kr = x + fr, ki = y + fi, lr = x - fr, li = y - fi, mr = gr + hr, mi = gi + hi, nr = gr - hr, ni = gi - hi;
            a[0] = lr - ni; a[64] = li + nr; a -= h; a[0] = kr - mr; a[64] = ki - mi; a -= h; a[0] = lr + ni; a[64] = li - nr; o[0] = kr + mr; o[64] = ki + mi;
        }
    }
}
// How far a tone is from the middle of its bin, in 1/256 bin: from the bin and its two neighbours with their phases, not from their strengths only. With noise that is
// several times as exact, and the start of a packet a third of a chip off loses half of the weak ones.
static int HOT lora_between(const int32_t *re, int b) {
    const int32_t *const c = re + b, *const u = re + ((b + 1) & 63), *const l = re + ((b - 1) & 63);
    int32_t dr = 2 * c[0] - u[0] - l[0], di = 2 * c[64] - u[64] - l[64], nr = l[0] - u[0], ni = l[64] - u[64]; int s = 0;
    for (const uint32_t m = (uint32_t)(abs(dr) | abs(di) | abs(nr) | abs(ni)); m >> s >= 8192;) s++;
    dr >>= s; di >>= s; nr >>= s; ni >>= s; const int r = (nr * dr + ni * di) / (((dr * dr + di * di) >> 8) + 1); return r > 192 ? 192 : r < -192 ? -192 : r;
}
// Strongest bin; *q = its share of the symbol's energy, 0 ... 256. The energy of all bins goes to L_pw, their sum to L_sum.
static uint32_t L_any[256], *L_pw = L_any, L_sum;
static int HOTTEST lora_peak(int32_t t, bool up, int *q) {
    lora_fetch(t, up); lora_fft();
    uint32_t m = 0, e = 0, *p = L_pw; const int32_t *r = L_re, *best = r; const int sh = L_sh;
    for (; r < L_re + 64; r++) { const int32_t x = r[0] >> sh, y = r[64] >> sh; const uint32_t v = (uint32_t)(x * x + y * y) >> 4; *p++ = v; e += v; if (v > m) { m = v; best = r; } }
    const int b = best - L_re; L_sum = e; *q = (int)(m / ((e >> 8) + 1)); if (*q > 256) *q = 256;
    return b;
}
// Tone of the last symbol in 1/16 bin, from the strengths of the two strongest bins only. For the search: there the symbols are not cut at their start, so the tone jumps in
// phase somewhere inside, and lora_between() would be wrong.
static int lora_pos(int b) {
    const int u = (b + 1) & 63, d = (b - 1) & 63, sh = L_sh; const int32_t mu = abs(L_re[u] >> sh) + abs(L_im[u] >> sh), md = abs(L_re[d] >> sh) + abs(L_im[d] >> sh), mb = abs(L_re[b] >> sh) + abs(L_im[b] >> sh);
    return 16 * b + (mu > md ? 16 * mu / (mb + mu + 1) : -(16 * md / (mb + md + 1)));
}
// CRC start value that makes the packet valid. The step is invertible, so run it backwards.
static int lora_init(const uint8_t *p) {
    uint8_t d[7]; memcpy(d, p, 7); d[0] &= 3; uint32_t c = ((uint32_t)(p[0] >> 2) << 8 | p[7]) & 0x3fff;
    for (int i = 6; i >= 0; i--) { for (int b = 0; b < 8; b++) c = c & 1 ? ((c ^ 0x2E57) & 0x3fff) >> 1 | 0x2000 : c >> 1; c ^= (uint32_t)d[i] << 6; c &= 0x3fff; }
    return (int)c;
}
// The same for the 13-byte packets: CRC-16 with the polynomial 0x3D65 over the first 11 bytes.
static int lora_init16(const uint8_t *p) {
    uint32_t c = p[11] | (uint32_t)p[12] << 8;
    for (int i = 10; i >= 0; i--) { for (int b = 0; b < 8; b++) c = c & 1 ? (c ^ 0x3D65) >> 1 | 0x8000 : c >> 1; c ^= (uint32_t)p[i] << 8; }
    return (int)c;
}
static void HOT lora_bytes(const uint32_t *pl, lora_pkt_t *o) {       // from four data planes of 16 or 26 bits
    uint8_t w = 255;
    for (int j = 0; j < L_nb; j++) {
        unsigned b = 0;
        for (int k = 0; k < 4; k++) { b |= (pl[k] >> 2 * j & 1u) << k; b |= (pl[k] >> (2 * j + 1) & 1u) << (k + 4); }
        o->p[j] = b ^ w; w = (uint8_t)(w << 1 | ((w >> 7 ^ w >> 5 ^ w >> 4 ^ w >> 3) & 1));
    }
    o->init = L_nb == 13 ? lora_init16(o->p) : lora_init(o->p);
}
static void HOT lora_bits(const uint8_t *g, int nsym, lora_pkt_t *o) {
    uint16_t pl[8] = {0}, have[8] = {0};
    for (int j = 0; j < nsym; j++) {
        const unsigned v = g[j] ^ g[j] >> 1;
        for (int k = 0; k < 6; k++) { const int bit = 6 * j + k; if (bit >= 128) break; have[bit / 16] |= 1u << bit % 16; pl[bit / 16] |= (v >> k & 1u) << bit % 16; }
    }
    const uint16_t want[4] = {(uint16_t)(pl[0] ^ pl[1] ^ pl[2]), (uint16_t)(pl[1] ^ pl[2] ^ pl[3]), (uint16_t)(pl[0] ^ pl[1] ^ pl[3]), (uint16_t)(pl[0] ^ pl[2] ^ pl[3])};
    o->par_ok = o->par_n = o->fixed = 0; uint16_t syn[4];
    for (int i = 0; i < 4; i++) { syn[i] = (want[i] ^ pl[4 + i]) & have[4 + i]; o->par_n += __builtin_popcount(have[4 + i]); o->par_ok += __builtin_popcount((uint16_t)(~syn[i] & have[4 + i])); }
    if (nsym >= 22) {                                              // one wrong bit of eight: three failing checks point to it
        const uint16_t s0 = syn[0], s1 = syn[1], s2 = syn[2], s3 = syn[3];
        const uint16_t f0 = s0 & ~s1 & s2 & s3, f1 = s0 & s1 & s2 & ~s3, f2 = s0 & s1 & ~s2 & s3, f3 = ~s0 & s1 & s2 & s3;
        pl[0] ^= f0; pl[1] ^= f1; pl[2] ^= f2; pl[3] ^= f3; o->fixed = __builtin_popcount(f0) + __builtin_popcount(f1) + __builtin_popcount(f2) + __builtin_popcount(f3);
    }
    const uint32_t d[4] = {pl[0], pl[1], pl[2], pl[3]}; lora_bytes(d, o);
}
// Decode a packet whose first fixed up-chirp starts near t (within a few chips). Returns the timing correction in units, or -999.
static int HOT lora_data(int32_t t, int maxsym, lora_pkt_t *o) {
    int best = -1, bd = 0, q, q2, f = 0;
    for (int d = -8; d <= 8; d += 4) {                             // centre the tone in its bin
        const int b = lora_peak(t + d, true, &q), b2 = lora_peak(t + SYM + d, true, &q2);
        if (b == b2 && q + q2 > best) { best = q + q2; bd = d; f = b; }
    }
    if (best < 100) return -999;
    uint8_t g[22]; int n = 0; t += bd;
    for (; n < maxsym && (t + (n + 3) * SYM) / 13 + 5 < L_n; n++) g[n] = (uint8_t)((lora_peak(t + (n + 2) * SYM, true, &q) - f) & 63);
    o->nsym = n; o->cfo = f > 32 ? f - 64 : f;
    if (n < 11) return -999;
    lora_bits(g, n, o); return bd;
}
// Angle of (x, y), 256 per turn, at most one unit off.
static int HOT lora_angle(int32_t x, int32_t y) {
    const int32_t ax = abs(x), ay = abs(y), hi = ax > ay ? ax : ay, lo = ax > ay ? ay : ax; if (!hi) return 0;
    const int32_t r = hi > 0x7ffff ? lo / (hi >> 12) : (lo << 12) / hi, a = (r * (32 * 4096 + 11 * (4096 - r)) / 4096 + 2048) >> 12;      // r: 0 ... 4096, 4096 = 45 degrees = 32
    const int v = ax > ay ? a : 64 - a, u = x < 0 ? 128 - v : v; return y < 0 ? -u : u;
}
// Timing already known to a few chips and the frequency offset c16 (1/16 bin) known: two fixed symbols and 11 data symbols only.
// The two fixed symbols together give this packet's own timing error, *err in 1/16 chip (+: the packet started earlier than expected). Measured on an ELRS transmitter:
// packets come within a third of a chip of the clock, or else 3 chips late, one in five of them.
// A change of the frequency looks like a timing error too, and the caller's timing follows it. But half a chip of wrong timing breaks the data symbols: their
// chirp jumps back at the band edge, and the parts before and after the jump then have opposite phases. So half a bin (6.3 kHz, 2.6 ppm: a crystal that warms
// up) lost every packet although the signal was as strong as before. The phase from the first fixed symbol to the second depends on the frequency only: *drift
// is how far c16 is off, in 1/256 bin, -128 ... 127 (a whole bin does no harm and is not seen). The caller corrects c16 with it. Both are taken at the same place.
// Interference hits single symbols. So each of the two counts with the shares of its own energy, not with its strength.
// From SF7 on (lora7.h) the first 8 symbols carry two bits less than the others.
static struct { int32_t t; int f, have, max; uint8_t g[32], q[32]; uint32_t sum[32]; } R16;         // the symbols of the last packet, for lora_repair() and lora_soft()
// The energies of all bins of the 16 symbols, for lora_soft(): 1024 words from the caller, who has them at the end of its buffer while it follows a link. NULL: without lora_soft().
static uint32_t *L_keep;
static void lora7_symbol(int n); static bool lora7_more(int n); static void lora5_symbols(int n);
static inline int lora7_kept(int j) { return L_sf < 7 ? j << L_sf : j < 8 ? j << (L_sf - 2) : (j - 6) << L_sf; }     // where the shares of symbol j are in L_keep
static inline int lora_width(int j) { return L_sf >= 7 && j < 8 ? L_sf - 2 : L_sf; }        // bits in symbol j, and the number of its first bit
static int HOT lora_first(int j) { return L_sf < 7 ? L_sf * j : j < 8 ? (L_sf - 2) * j : L_sf * j - 16; }
static int HOT lora_symbols(int bits) { return L_sf < 7 ? (bits + L_sf - 1) / L_sf : (bits + 16 + L_sf - 1) / L_sf; }          // that hold the first `bits` bits (at least 8 of them)
static void HOT lora_symbol(int n, int32_t t, int f) {
    int q; if (L_keep) L_pw = L_keep + 64 * n; const int b = lora_peak(t + (n + 2) * SYM, true, &q); L_pw = L_any; R16.sum[n] = L_sum; R16.g[n] = (uint8_t)((b - f) & 63); R16.q[n] = (uint8_t)(q > 255 ? 255 : q);
}
static uint32_t HOT lora_scale(uint32_t e, int *s) { *s = 0; while (e >> *s > 65535) ++*s; return (1u << 26) / ((e >> *s) + 1); }      // (v >> s) * this >> 16 = v in 1/1024 of e
static int lora_two(int32_t t, int32_t *one, int *a1, int *a2) {                        // strongest bin of the two fixed symbols; its shares, of 1024
    static uint32_t p1[64]; int q, s1, s2; L_pw = p1; (void)lora_peak(t, true, &q); L_pw = L_any; const uint32_t m1 = lora_scale(L_sum, &s1); memcpy(one, L_re, sizeof L_re);
    (void)lora_peak(t + SYM, true, &q); const uint32_t m2 = lora_scale(L_sum, &s2); int b = 0, top = -1;
    for (int k = 0; k < 64; k++) { const int x = (int)((p1[k] >> s1) * m1 >> 16), y = (int)((L_any[k] >> s2) * m2 >> 16); if (x + y > top) { top = x + y; b = k; *a1 = x; *a2 = y; } }
    return b;
}
static bool HOT_CALL lora_track(int32_t t, int c16, lora_pkt_t *o, int *err, int *drift) {
    const int want = ((c16 + 1) >> 4) + 1, f = want & 63; L_rot = ((c16 + 1) & 15) >> 1;       // the fixed chirps carry code 1
    lora_offset(t / 13, L_n);
    static int32_t one[128]; int a1, a2, b, e, late = 0;
    for (int again = 0;; again++) {
        b = lora_two(t, one, &a1, &a2); if (a1 + a2 < 112) return false;       // noise: passes once in 3 times
        e = 16 * (((b - want + 32) & 63) - 32) + (((lora_between(one, b) * a1 + lora_between(L_re, b) * a2) / (a1 + a2) + 8) >> 4);
        if (abs(late + e) > 448) return false;                                  // single packets come up to 17 us (222) late from some transmitters
        t -= e * CHIP / 16; late += e; if (abs(e) <= 96 || again) break;        // far off: a part of each symbol was outside, so look once more
    }
    if (drift) {
        *drift = 0;
        if (a1 >= 40 && a2 >= 40 && a1 + a2 >= 160) {
            int32_t r1 = one[b], i1 = one[b + 64], r2 = L_re[b], i2 = L_im[b]; while ((abs(r1) | abs(i1) | abs(r2) | abs(i2)) >= 8192) { r1 >>= 1; i1 >>= 1; r2 >>= 1; i2 >>= 1; }
            *drift = (int8_t)(lora_angle(r2 * r1 + i2 * i1, i2 * r1 - r2 * i1) - 16 * c16);
        }
    }
    for (int n = 0; n < 11; n++) lora_symbol(n, t, f);
    R16.t = t; R16.f = f; R16.have = 11;
    o->nsym = 11; o->cfo = f; *err = late; lora_bits(R16.g, 11, o); return true;
}
// Symbols 11 to 15, the first redundancy, up to `to`, as long as early() allows another transform.
static void HOT lora_more(bool (*early)(void), int to) {
    if (L_sf == 5) { while (R16.have < to && R16.have < R16.max && early()) lora5_symbols(R16.have); return; }
    for (; R16.have < to && early(); R16.have++) {               // a symbol behind the end of the recording stays unknown: it must not count as redundancy
        if (L_sf >= 7) { if (!lora7_more(R16.have)) break; lora7_symbol(R16.have); } else { if ((R16.t + (R16.have + 2) * SYM) / 13 + 104 > L_n) break; lora_symbol(R16.have, R16.t, R16.f); }
    }
}
// The packet fits with its first 11 symbols. That alone is only a checksum of 14 bits: at the edge of the range 1 in 25000 was wrong, and those were nearly all the wrong
// packets there are. So compare the next five symbols with what they have to be: three of them are right by chance once in 26000. It stops at the third, as each
// costs 130 us. False: wrong, very weak, or no time to look.
static bool lora7_check(bool (*early)(void));
static bool HOT lora_check(bool (*early)(void)) {
    if (L_sf != 6) return lora7_check(early);
    uint32_t d[3] = {0};
    for (int j = 0; j < 11; j++) { const uint32_t v = R16.g[j] ^ R16.g[j] >> 1; const int b = 6 * j, w = b >> 5, s = b & 31; d[w] |= v << s; if (s > 26) d[w + 1] |= v >> (32 - s); }
    const uint32_t mid = d[0] >> 16 ^ (d[1] & 0xffffu), sums = ((d[0] ^ mid) & 0xffffu) | (mid ^ d[1] >> 16) << 16; int right = 0;       // planes 0+1+2 and 1+2+3
    for (int j = 11; j < 16 && right < 3 && right + 16 - j >= 3; j++) { lora_more(early, j + 1); if (R16.have <= j) break; right += ((R16.g[j] ^ R16.g[j] >> 1) & 63u) == (sums >> (6 * j - 64) & 63u); }
    return right >= 3;
}
// The packet did not fit: rebuild it with the redundancy. ELRS sends 8 planes of 16 bits, six bits per symbol: four planes of data (symbols 0 to 10), then the sums of
// planes 0+1+2 and 1+2+3 (to symbol 15), then two more that come too late for us. The symbols with the least energy in one bin are taken as unknown, one more each
// time, and computed from the sums; the sums left over must be right. o->sure: at least 14 of them were left, together with the checksum 28 bits: no wrong packet in 9 million. With 8 left it was 1 in 90000. early(): time for one more transform? Without it the rest counts as unknown.
static uint32_t HOT lora_plane(const uint32_t *d, int p) { const int b = 2 * L_nb * p, w = b >> 5, s = b & 31; return s ? d[w] >> s | d[w + 1] << (32 - s) : d[w]; }      // plane p of the bits in d
static bool HOT_CALL lora_repair(lora_pkt_t *o, bool (*early)(void), bool (*fits)(const lora_pkt_t *)) {
    const int nib = 2 * L_nb, all = lora_symbols(6 * nib); lora_more(early, all);        // 16 or 26 bits in a plane
    if (R16.have < lora_symbols(4 * nib) + (L_sf < 7 ? 2 : 1)) return false;
    const uint32_t full = (1u << nib) - 1; uint32_t gone = (uint32_t)((1ull << all) - (1ull << R16.have));
    for (int k = 0; k < 5; k++) {
        if (L_sf != 6 && !early()) return false;                                // 26 bits take as long as a symbol, 200 us
        if (k) { int low = -1; for (int j = 0; j < all; j++) if (!(gone >> j & 1) && (low < 0 || R16.q[j] < R16.q[low])) low = j; gone |= 1u << low; }
        uint32_t bits[6] = {0}, miss[6] = {0};                                  // 96 or 156 bits, in words of 32
        for (int j = 0; j < all; j++) {
            const uint32_t v = (gone >> j & 1) ? 0 : R16.g[j] ^ R16.g[j] >> 1, x = (gone >> j & 1) ? (1u << lora_width(j)) - 1 : 0; const int b = lora_first(j), w = b >> 5, s = b & 31;
            bits[w] |= v << s; miss[w] |= x << s; if (s > 24) { bits[w + 1] |= v >> (32 - s); miss[w + 1] |= x >> (32 - s); }
        }
        uint32_t pl[6], no[6]; for (int p = 0; p < 6; p++) { pl[p] = lora_plane(bits, p) & full; no[p] = lora_plane(miss, p) & full; }
        static const uint8_t in[2][4] = {{0, 1, 2, 4}, {1, 2, 3, 5}}; uint32_t used[2] = {0, 0};
        for (int pass = 0; pass < 4; pass++) for (int i = 0; i < 4; i++) {
            const uint8_t *a = in[pass & 1]; const int p = a[i], x = a[(i + 1) & 3], y = a[(i + 2) & 3], z = a[(i + 3) & 3];
            const uint32_t only = no[p] & ~(no[x] | no[y] | no[z]); pl[p] = (pl[p] & ~only) | ((pl[x] ^ pl[y] ^ pl[z]) & only); no[p] &= ~only; used[pass & 1] |= only;
        }
        if (no[0] | no[1] | no[2] | no[3]) return false;                        // too many unknown
        const uint32_t c0 = full & ~(used[0] | no[4]), c1 = full & ~(used[1] | no[5]);
        if (__builtin_popcount(c0) + __builtin_popcount(c1) < 4) return false;  // nothing left that would notice a wrong guess
        if (((pl[0] ^ pl[1] ^ pl[2] ^ pl[4]) & c0) | ((pl[1] ^ pl[2] ^ pl[3] ^ pl[5]) & c1)) continue;
        lora_bytes(pl, o); if (fits(o)) { o->fixed = k; o->sure = __builtin_popcount(c0) + __builtin_popcount(c1) >= 14; return true; }
    }
    return false;
}
// The last try for a packet that lora_repair() gave up. It does not take the strongest bin of a symbol for certain: each of the 96 bits gets a weight, how much stronger
// the best bin with a 0 is than the best one with a 1. Each column of the six planes is one of 16 words. The word that fits best with all six weights wins, and
// the two least certain columns are tried both ways. These packets always count as doubtful: one in 4000 wrong ones fits.
static uint32_t HOT lora_root(uint32_t v) { uint32_t r = 0; for (uint32_t b = 1u << 14; b; b >>= 2) { if (v >= r + b) { v -= r + b; r = (r >> 1) + b; } else r >>= 1; } return r; }
static bool lora_soft(lora_pkt_t *o, bool (*fits)(const lora_pkt_t *)) {
    if (!L_keep) return false;
    int l[156]; memset(l, 0, sizeof l); const int nib = 2 * L_nb, lim = 6 * nib;
    for (int j = 0; j < R16.have; j++) {
        int s; const uint32_t m = L_sf != 6 ? 1024 : lora_scale(R16.sum[j], &s), *const p = L_keep + 64 * j; uint32_t a[128], m0 = 0, m1 = 0; int *const to = l + lora_first(j), top = lora_width(j) - 1;
        if (L_sf != 6) {                                             // kept as shares already, in the order of the values
            s = 0; const uint16_t *x = (const uint16_t *)L_keep + lora7_kept(j), *y = x + (2 << top) - 1;
            for (int k = 0; k < 1 << top; k++) { const int g = k ^ k >> 1; const uint32_t u = *x++, v = *y--; if (u > m0) m0 = u; if (v > m1) m1 = v; a[g] = u > v ? u : v; }
        } else
        for (int k = 0; k < 32; k++) { const int g = k ^ k >> 1; const uint32_t x = p[(k + R16.f) & 63], y = p[(63 - k + R16.f) & 63]; if (x > m0) m0 = x; if (y > m1) m1 = y; a[g] = x > y ? x : y; }     // Gray code: 63 - k differs from k in the highest bit only
        if (to + top < l + lim) to[top] = (int)lora_root((m0 >> s) * m >> 12) - (int)lora_root((m1 >> s) * m >> 12);                    // strengths, up to 128; the mean of noise is 14
        for (int b = top - 1; b >= 0; b--) {
            m0 = m1 = 0; const int h = 1 << b;
            for (uint32_t *x = a, *y = a + h, *const end = y; x < end; x++, y++) { const uint32_t u = *x, v = *y; if (u > m0) m0 = u; if (v > m1) m1 = v; if (v > u) *x = v; }
            if (to + b < l + lim) to[b] = (int)lora_root((m0 >> s) * m >> 12) - (int)lora_root((m1 >> s) * m >> 12);
        }
    }
    uint8_t best[26], other[26]; int gap[26];
    for (int i = 0; i < nib; i++) {                                 // the bits of planes 1 and 2 in all four ways; those of 0 and 3 then follow, each from its own weight and one sum
        const int *w = l + i; int top = -100000, next = -100000; best[i] = other[i] = 0;
        for (int c = 0; c < 8; c += 2) {
            const int x = (c >> 1 ^ c >> 2) & 1, y = w[0] + (x ? -w[4 * nib] : w[4 * nib]), z = w[3 * nib] + (x ? -w[5 * nib] : w[5 * nib]), ay = abs(y), az = abs(z), v = (c & 2 ? -w[nib] : w[nib]) + (c & 4 ? -w[2 * nib] : w[2 * nib]) + ay + az;
            const int word = c | (y < 0) | (z < 0) << 3, near = v - 2 * (ay < az ? ay : az), flip = word ^ (ay < az ? 1 : 8);
            if (v > top) { if (top > next) { next = top; other[i] = best[i]; } top = v; best[i] = (uint8_t)word; } else if (v > next) { next = v; other[i] = (uint8_t)word; }
            if (near > next) { next = near; other[i] = (uint8_t)flip; }
        }
        gap[i] = top - next;
    }
    int u = 0, v = -1; for (int i = 1; i < nib; i++) { if (gap[i] < gap[u]) { v = u; u = i; } else if (v < 0 || gap[i] < gap[v]) v = i; }
    for (int k = 0; k < 4; k++) {
        uint32_t pl[4] = {0};
        for (int i = 0; i < nib; i++) { const uint32_t c = (i == u && (k & 1)) || (i == v && (k & 2)) ? other[i] : best[i]; for (int p = 0; p < 4; p++) pl[p] |= (c >> p & 1) << i; }
        lora_bytes(pl, o); if (fits(o)) { o->fixed = 5; o->sure = false; return true; }
    }
    return false;
}
// Find a packet again whose frequency offset c16 is known from before. lora_find() needs a signal 4 to 6 dB stronger than lora_track(): a link lost far away came back only at
// half the distance. This adds up five symbols of the preamble, takes the start of the symbols from the sum, looks for the two down-chirps at each of the next places,
// and lets the error correction decide. rec: the recording is from 0 to L_n. True: *o, with sfd.
static uint16_t *L_part;                                    // 640 words of 32 bits from the caller for lora7_seek(), 160 for lora_seek()
static bool lora_always(void) { return true; }
static bool lora_seek(int32_t *pos, int c16, lora_pkt_t *o, bool (*fits)(const lora_pkt_t *)) {
    uint16_t (*const part)[64] = (uint16_t (*)[64])L_part; uint32_t sum[64] = {0}; memset(L_part, 0, 2 * 5 * 64); lora_offset(0, L_n); L_rot = 0;
    uint32_t top = 0; int at = 0, up = 0, age = 0; const int32_t end = (L_n - 8) * 13; int n = 0;
    for (int32_t t = *pos; t + 21 * SYM < end; t += 2 * SYM, n++) {
        lora_fetch(t, true); lora_fft(); uint32_t v[64], e = 0, m = 0; int b = 0; uint16_t *old = part[n % 5];
        for (int k = 0; k < 64; k++) { const int32_t x = L_re[k] >> L_sh, y = L_im[k] >> L_sh; v[k] = (uint32_t)(x * x + y * y) >> 4; e += v[k]; }
        e = (e >> 10) + 1; for (int k = 0; k < 64; k++) { const uint32_t p = v[k] / e; sum[k] += p - old[k]; old[k] = (uint16_t)p; if (sum[k] > m) { m = sum[k]; b = k; } }
        if (m > 330 && m > top) { top = m; at = t; up = b; age = 0; continue; }         // noise: 80, the highest of 64 bins about 200
        if (!top || (++age < 2 && m > 330)) continue;
        const int delay = (16 * up - c16) & 1023, bin = c16 >> 4; int32_t s0 = at - delay * CHIP / 16; int d[18] = {0}, best = 0, bm = -1;
        for (int k = 0; k < 18; k++) {
            const int32_t s = s0 + k * SYM; if (s < 40 || s + 20 * SYM > end) continue;
            int q; (void)lora_peak(s, false, &q); uint32_t w = 0; for (int j = 0; j < 2; j++) { const int32_t x = L_re[(bin + j) & 63] >> L_sh, y = L_im[(bin + j) & 63] >> L_sh; const uint32_t z = (uint32_t)(x * x + y * y) >> 4; if (z > w) w = z; }
            uint32_t all = 0; for (int j = 0; j < 64; j++) { const int32_t x = L_re[j] >> L_sh, y = L_im[j] >> L_sh; all += (uint32_t)(x * x + y * y) >> 4; }
            d[k] = (int)(w / ((all >> 8) + 1)); if (k && d[k] + d[k - 1] > best) { best = d[k] + d[k - 1]; bm = k - 1; }
        }
        static const int8_t alt[3] = {0, -1, 1};
        for (int a = 0; a < 3 && bm >= 0; a++) {
            const int32_t s = s0 + (bm + alt[a]) * SYM; int err; if (s < 40 || s + 21 * SYM > end) continue;
            if (lora_track(s + 9 * SYM / 4, c16, o, &err, NULL) && lora_repair(o, lora_always, fits)) { o->sfd = s - err * CHIP / 16; o->cfo16 = c16; *pos = s + 26 * SYM; return true; }
        }
        top = 0; age = 0; memset(sum, 0, sizeof sum); memset(L_part, 0, 2 * 5 * 64); L_rot = 0; lora_offset(0, L_n);
    }
    return false;
}
// The search measures the frequency offset c16 in windows that begin anywhere in a symbol, and it can be more than half a tone step off then. lora_track() brings it back from less than that; from
// farther away it settles a whole step beside the right one. No packet is lost that way, but the synthesizer is trimmed by this offset (trim.h). So measure again where the symbols are known to begin:
// up and down are the tones of an up-chirp and of a down-chirp of the packet, 1/16 bin, without the value of the symbol. An offset moves both the same way, a wrong start turns them apart.
// step: 16 where lora_track() has already found the part of a step.
static void lora_settle(lora_pkt_t *o, int up, int down, int step) {
    const int wide = 16 << L_sf; int x = (up + down - 2 * o->cfo16) & (wide - 1); if (x >= wide / 2) x -= wide;
    const int c = o->cfo16 + (step > 1 ? ((x + step) >> 5) * 16 : x >> 1); int late = (up - c) & (wide - 1); if (late >= wide / 2) late -= wide;
    if (abs(x) > 64 || abs(late) > 64) return;                     // over two bins off: not the tones of this packet
    o->cfo16 = c; o->sfd -= late * CHIP / 16;
}
// Find the next packet from time *pos on. *pos moves on. Returns false at the end of the recording.
static bool lora_find(int32_t *pos, lora_pkt_t *o) {
    lora_offset(0, L_n); L_rot = 0; int run = 0, last = -9, q; const int32_t end = (L_n - 8) * 13;
    for (int32_t t = *pos; t + 24 * SYM < end; t += 2 * SYM) {                    // the preamble has 12 symbols: every second one is enough, in half the time
        const int b = lora_peak(t, true, &q), step = (b - last + 1) & 63;
        run = q > 90 ? (step <= 2 && run ? run + 1 : 1) : 0; last = b;
        if (run < 3) continue;
        const int up16 = lora_pos(b); int bq = 0, bd = 0; int32_t bt = 0;     // the SFD must follow within 15 symbols
        for (int m = 1; m <= 16 && t + (m + 1) * SYM < end; m++) { const int x = lora_peak(t + m * SYM, false, &q); if (q > bq) { bq = q; bd = lora_pos(x); bt = t + m * SYM; } }
        if (bq < 60) { *pos = t + 2 * SYM; run = 0; continue; }
        // up tone = delay + offset, down tone = offset - delay (1/16 bins); the half is known modulo 32 bins only
        int c = (up16 + bd) & 1023; if (c >= 512) c -= 1024; c >>= 1;
        const int delay = (up16 - c) & 1023; int s1 = -1; int32_t sfd = 0; L_rot = 0;
        for (int32_t s = bt - delay * CHIP / 16 - 2 * SYM; s <= bt + 2 * SYM; s += SYM / 2) {
            int qa, qb; if (s < 0 || s + 2 * SYM > end) continue; (void)lora_peak(s, false, &qa); (void)lora_peak(s + SYM, false, &qb); if (qa + qb > s1) { s1 = qa + qb; sfd = s; }
        }
        L_rot = ((c + 1) & 15) >> 1; o->cfo16 = c;
        *pos = sfd + 3 * SYM;
        // Down-chirps repeat, so a start half a symbol off looks almost as good. The parity decides.
        static const int8_t alt[3] = {0, -1, 1}; lora_pkt_t z; int top = -1;
        for (int a = 0; a < 3 && s1 > 100; a++) {
            const int32_t s = sfd + alt[a] * (SYM / 2); const int d = s < 0 ? -999 : lora_data(s + 2 * SYM + SYM / 4, 22, &z); if (d == -999) continue;
            const int r = z.par_n ? z.par_ok * 100 / z.par_n : 0; if (r > top) { top = r; *o = z; o->sfd = s + d; o->cfo16 = c; }
            if (r >= 90) break;
        }
        L_rot = 0;
        if (top >= 0) {
            const int32_t s = o->sfd; if (s >= 40 && s + 4 * SYM < end) { lora_offset(0, L_n); const int u = lora_peak(s + 9 * SYM / 4, true, &q), up = 16 * u - 16 + (lora_between(L_re, u) >> 4), d = lora_peak(s, false, &q); lora_settle(o, up, 16 * d + (lora_between(L_re, d) >> 4), 1); }
            *pos = o->sfd + 26 * SYM; return true;
        }
        t = *pos - 2 * SYM; run = 0;
    }
    return false;
}
