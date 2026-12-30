// SPDX-License-Identifier: GPL-3.0-or-later
// Decoder for whole ELRS LoRa packets of any rate, for the long recordings of the classic (stream.h): SF5 to SF8, 8 or 13 bytes, long interleaver 4/6 or 4/8.
// Input: int16 I/Q at 1.625 MS/s, two samples per chip, from the two sync chirps before the SFD on. From those two up-chirps (values 8 and 16) and the two down-chirps after them
// it gets the time and the frequency offset exactly. Then every symbol is one transform with one sample per chip, taken at the right moments, if need be between the samples:
// all of its energy lands in one place. That needs half the time of a transform over both samples, and hears weaker signals.
// Every symbol gives soft bits, every codeword takes the best of its 16 candidates (as elrs_slow.h of the ESP32-S3). Also builds on a PC (tests/).
#pragma once
#ifndef HOT
#define HOT                                       // on the chip: runs from RAM
#endif
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
enum { LONG_M = 256, LONG_LEAD = 24 };                            // chips of the longest symbol; samples a recording should begin before the first sync chirp
#include "long_fft.h"
typedef struct { int sf, cr, nb; } long_fmt_t;                    // spreading factor, coding 4/cr, packet bytes
typedef struct { float t, cfo, score; int nsym, spare, wrong; uint8_t p[16]; } long_out_t;       // t: start of the first sync chirp, samples; cfo: Hz; score: mean of best over average power; nsym: data symbols used; spare: bits of redundancy among them, -1: none was needed; wrong: bits the correction changed
static bool long_mirrored;                                        // the recording was turned around (elrs_mirror), and with it the sign of the frequency offset
static float long_trim;                                           // of the synthesizer, as a part of the frequency: the transmitter's crystal is off by this and by cfo
static bool (*long_late)(void);                                   // true: no time for more symbols; the message itself is always read to its end
static int long_symbols(const long_fmt_t *f) { const int bits = f->cr * 2 * f->nb; return f->sf < 7 ? (bits + f->sf - 1) / f->sf : 8 + (bits - 8 * (f->sf - 2) + f->sf - 1) / f->sf; }
static int long_data(int sf) { return (17 << sf) / 2 + (sf < 7 ? 4 << sf : 0); }        // samples from the first sync chirp to the first data symbol: 2 up, 2.25 down, below SF7 2 fixed ones
static int long_whole(const long_fmt_t *f) { return long_data(f->sf) + long_symbols(f) * (2 << f->sf); }
static int long_message(const long_fmt_t *f) { return f->sf < 7 ? (8 * f->nb + f->sf - 1) / f->sf : 8 + (8 * f->nb - 8 * (f->sf - 2) + f->sf - 1) / f->sf; }      // data symbols up to the end of the message itself; the redundancy follows

static lcf_t long_chirps[2 * LONG_M], *long_chirp, long_up[LONG_M], long_down[LONG_M], long_buf[LONG_M]; static float long_pw[LONG_M], long_frac; static uint8_t long_revs[2 * LONG_M], *long_rev; static int long_sf;      // those of all spreading factors stay: at 1 << sf
// Tables that turn an up-chirp and a down-chirp into a tone and take away the part of the frequency offset between two tones; the whole tones are only a matter of counting.
static void HOT long_mix(float frac) {
    const int M = 1 << long_sf; const float w = -2 * (float)M_PI * frac / M, sr = cosf(w), si = sinf(w); float r = 1, i = 0; long_frac = frac;
    for (int n = 0; n < M; n++) {
        const float a = long_chirp[n].r, b = long_chirp[n].i, ar = a * r, bi = b * i, ai = a * i, br = b * r;
        long_up[n].r = ar - bi; long_up[n].i = ai + br; long_down[n].r = ar + bi; long_down[n].i = ai - br; const float t = r * sr - i * si; i = r * si + i * sr; r = t;
    }
}
static void HOT long_init(int sf) {
    if (long_sf == sf) return;
    if (!long_sf) long_fft_init();
    const int M = 1 << sf; static unsigned made; long_sf = sf; long_chirp = long_chirps + M; long_rev = long_revs + M;
    if (!(made >> sf & 1)) for (int n = 0; n < M; n++) {
        const float ph = 2 * (float)M_PI * ((float)n * n / (2.0f * M) - n * .5f); long_chirp[n] = (lcf_t){cosf(ph), -sinf(ph)};       // turns an up-chirp into a tone
        int r = 0; for (int b = 0; b < sf; b++) r |= (n >> b & 1) << (sf - 1 - b); long_rev[n] = (uint8_t)r;
    }
    made |= 1u << sf; long_mix(0);
}
// The powers of one symbol that starts at sample t, into long_pw (with `add`: on top). Returns the strongest tone; a symbol outside the recording gives -1. long_next: the second strongest power.
// Between two samples is good enough: at most 1/8 chip off, which costs 0.7 dB for the worst value. The interpolation is a cubic, -1 9 9 -1.
static float long_sum, long_next;
static int HOT long_symbol(const int16_t *q, int ny, float t, bool up, bool add) {
    const int M = 1 << long_sf, half = (int)(2 * t + 65536.5f) - 65536, at = half >> 1;        // rounded, also below 0
    if (at < 1 || at + 2 * M + 1 > ny) { long_sum = 1; if (!add) memset(long_pw, 0, sizeof *long_pw * (size_t)M); return -1; }
    const int16_t *x = q + 2 * at; const lcf_t *c = up ? long_up : long_down; lcf_t *b = long_buf;
    // Two values at a time: the results of the floating-point unit come a few cycles later, and meanwhile it works on the other value
#define LONG_TURN(b, c, r0, i0, r1, i1) { \
        const float ar = (r0), ai = (i0), cr = (c)[0].r, ci = (c)[0].i, br = (r1), bi = (i1), dr = (c)[1].r, di = (c)[1].i; \
        const float ur = ar * cr, ui = ar * ci, vr = br * dr, vi = br * di; (b)[0].r = ur - ai * ci; (b)[0].i = ui + ai * cr; (b)[1].r = vr - bi * di; (b)[1].i = vi + bi * dr; }
    if (half & 1) {
        int p0 = x[-2], q0 = x[-1], p1 = x[0], q1 = x[1];             // every value needs four samples, two of them again for the next one
        for (int n = M / 2; n > 0; n--, b += 2, c += 2, x += 8) {
            const int p2 = x[2], q2 = x[3], p3 = x[4], q3 = x[5], p4 = x[6], q4 = x[7], p5 = x[8], q5 = x[9];
            LONG_TURN(b, c, (float)(9 * (p1 + p2) - p0 - p3) * .0625f, (float)(9 * (q1 + q2) - q0 - q3) * .0625f, (float)(9 * (p3 + p4) - p2 - p5) * .0625f, (float)(9 * (q3 + q4) - q2 - q5) * .0625f)
            p0 = p4; q0 = q4; p1 = p5; q1 = q5;
        }
    } else for (int n = M / 2; n > 0; n--, b += 2, c += 2, x += 8) LONG_TURN(b, c, (float)x[0], (float)x[1], (float)x[4], (float)x[5])
    long_fft(long_buf, M);
    float sum = 1, best = -1, next = 0; int k0 = 0; const uint8_t *v = long_rev; float *pw = long_pw;
    if (add) for (int k = 0; k < M; k++) { const lcf_t *y = long_buf + v[k]; const float p = pw[k] + y->r * y->r + y->i * y->i; pw[k] = p; sum += p; if (p > best) { best = p; k0 = k; } }
    else for (int n = M / 2; n > 0; n--, v += 2, pw += 2) {
        const lcf_t *y = long_buf + v[0], *z = long_buf + v[1]; const float yr = y->r, zr = z->r, yi = y->i, zi = z->i, a = yr * yr, e = zr * zr, p = a + yi * yi, s = e + zi * zi; pw[0] = p; pw[1] = s; sum += p + s;
        if (__builtin_expect(p > next, 0)) { if (p > best) { next = best; best = p; k0 = (int)(v - long_rev); } else next = p; }
        if (__builtin_expect(s > next, 0)) { if (s > best) { next = best; best = s; k0 = (int)(v - long_rev) + 1; } else next = s; }
    }
    long_sum = sum; long_next = next; return k0;
}
static float long_clear(int k, int sf) { return k < 0 ? 0 : long_pw[k] * (float)(1 << sf) / long_sum; }      // power of tone k over the average
// The place of a peak between the tones, from its larger neighbour.
static float HOT long_peak(int k, int sf) {
    const int m = (1 << sf) - 1; const float a = sqrtf(long_pw[(k - 1) & m]), b = sqrtf(long_pw[k]), c = sqrtf(long_pw[(k + 1) & m]), d = c > a ? c / (b + c + 1e-9f) : -a / (a + b + 1e-9f);
    float x = (float)k + d; const float M = (float)(m + 1); if (x >= M / 2) x -= M; return x;
}
// The two sync chirps and the two down-chirps, expected at sample t with the frequency offset cfo (tone steps): corrects both. Returns how clear they are: noise gives about half of sf, a
// signal much more.
static float HOT long_time(const int16_t *q, int ny, float *t, float *cfo) {
    const int sf = long_sf, M = 1 << sf, N = 2 * M, whole = (int)floorf(*cfo + .5f); float up[LONG_M], sum = 0; if (fabsf(*cfo - (float)whole - long_frac) > .05f) long_mix(*cfo - (float)whole);
    long_symbol(q, ny, *t, true, false); memcpy(up, long_pw, sizeof(float) * (size_t)M); sum = long_sum; long_symbol(q, ny, *t + N, true, false);
    int ku = 0; float best = 0; for (int k = 0; k < M; k++) { const float p = long_pw[k] + up[(k - 8) & (M - 1)]; up[(k - 8) & (M - 1)] = p; if (p > best) { best = p; ku = k; } }       // their values are 8 and 16
    for (int k = 0; k < M; k++) long_pw[k] = up[(k - 8) & (M - 1)];
    long_sum += sum; const float a = long_clear(ku, sf); float pu = long_peak(ku, sf) - 16 - (float)whole;
    long_symbol(q, ny, *t + 2 * N, false, false); const int kd = long_symbol(q, ny, *t + 3 * N, false, true); if (kd < 0) return 0;
    const float b = long_clear(kd, sf); float pd = long_peak(kd, sf) - (float)whole; while (pu < -M / 2) pu += M; while (pd < -M / 2) pd += M; while (pd > M / 2) pd -= M; while (pu > M / 2) pu -= M;
    // a window that begins too late raises the tone of an up-chirp and lowers that of a down-chirp; the frequency offset raises both
    *t -= pu - pd; *cfo = (float)whole + long_frac + (pu + pd) / 2; return a < b ? a : b;
}
static float long_unit(int sf) { return 812500.f / (float)(1 << sf); }                // Hz per tone step
enum { LONG_CFO_MAX = 170000 };                                   // Hz. The next channel, 1 MHz away, would show up at +-187500
static int HOT long_codewords(const long_fmt_t *f, float soft[8][26], int planes, uint8_t *p) {       // the best message for these soft bits. Returns how many of them it contradicts
    static const uint8_t cw[16] = {0x00, 0xd1, 0x72, 0xa3, 0xb4, 0x65, 0xc6, 0x17, 0xe8, 0x39, 0x9a, 0x4b, 0x5c, 0x8d, 0x2e, 0xff};
    int wrong = 0; uint8_t w = 255; memset(p, 0, 16);
    for (int k = 0; k < 2 * f->nb; k++) {
        float best = -1e9f; int bc = 0; unsigned hard = 0; for (int i = 0; i < planes; i++) hard |= (unsigned)(soft[i][k] > 0) << i;
        if (hard == (cw[hard & 15] & ((1u << planes) - 1))) bc = hard & 15;      // already a codeword: no other can score higher. Bits 0 to 3 of a codeword are its number
        else {
            for (int n = 0; n < 16; n++) { float a = 0; for (int i = 0; i < planes; i++) a += cw[n] >> i & 1 ? soft[i][k] : -soft[i][k]; if (a > best) { best = a; bc = n; } }
            for (int i = 0; i < planes; i++) wrong += soft[i][k] != 0 && (soft[i][k] > 0) != (cw[bc] >> i & 1);
        }
        p[k / 2] |= (uint8_t)(bc << (k & 1 ? 4 : 0));
    }
    for (int j = 0; j < f->nb; j++) { p[j] ^= w; w = (uint8_t)(w << 1 | (((w >> 7) ^ (w >> 5) ^ (w >> 4) ^ (w >> 3)) & 1)); }
    return wrong;
}
// Decodes the packet whose first sync chirp is expected at sample t, up to `win` samples away, with the frequency offset cfo (Hz). False: not there. A recording that ends early is
// fine as long as it holds the message itself (long_message).
// known: cfo comes from the packets before; one packet alone gives it to about 0.15 tone steps, so it moves only a part of the way.
// fits: the checksum. If all symbols of the message are beyond doubt and it fits, the redundancy is not looked at. That halves the time.
static bool HOT long_decode(const int16_t *q, int ny, const long_fmt_t *f, float t, float win, float cfo, bool known, bool (*fits)(const uint8_t *), long_out_t *o) {
    const int sf = f->sf, M = 1 << sf, N = 2 * M, nib = 2 * f->nb, total = f->cr * nib, message = long_message(f); const float unit = long_unit(sf), t0 = t; float c = cfo / unit;
    long_init(sf); memset(o, 0, sizeof *o);
    float clear = long_time(q, ny, &t, &c); if (fabsf(t - t0) > win + 4 || fabsf(c * unit) > LONG_CFO_MAX) return false;
    if (fabsf(t - t0) > 2.f || !known) { clear = long_time(q, ny, &t, &c); if (fabsf(t - t0) > win + 4 || fabsf(c * unit) > LONG_CFO_MAX) return false; }
    if (clear < .7f * (float)sf) return false;
    o->t = t; o->cfo = c * unit; if (known) c = cfo / unit + (c - cfo / unit) * (sf < 7 ? .15f : .4f);
    const int whole = (int)floorf(c + .5f); if (fabsf(c - (float)whole - long_frac) > .04f) long_mix(c - (float)whole);
    // One crystal makes the transmitter's carrier and its chips: the symbols are shorter by the same fraction as the carrier is higher
    const float ppm = (long_mirrored ? -o->cfo : o->cfo) / 2440e6f + long_trim, len = (float)N * (1 - ppm), first = t + (float)long_data(sf) * (1 - ppm);
    float soft[8][26]; memset(soft, 0, sizeof soft); const int ns = long_symbols(f); int used = 0, bits = 0; float score = 0; bool sure = fits != NULL;
    for (int j = 0, bit = 0; j < ns; j++) {
        if (j == message && sure && !long_codewords(f, soft, 4, o->p) && fits(o->p)) { o->nsym = used; o->spare = -1; o->score = score / (float)used; return true; }
        if (j >= message && long_late && long_late()) break;
        const int k = long_symbol(q, ny, first + (float)j * len, true, false); if (k < 0) break;
        const float top = long_pw[k]; score += long_clear(k, sf); used++;
        const int w = sf >= 7 && j < 8 ? sf - 2 : sf, L = 1 << w, off = whole + 1;       // bits in this symbol; + 1: the value 0 is sent as 1
        bool clear_one = top > 6 * long_next;                     // a tone that lies between two places is strong in both: then all others count, and the second of the two needs to be clearly weaker
        if (sure && !clear_one && top > 2.5f * long_next) { float m = 0; for (int i = 2; i < M - 1; i++) { const float p = long_pw[(k + i) & (M - 1)]; if (p > m) m = p; } clear_one = top > 6 * m; }
        if (sure && clear_one) {                                  // beyond doubt: the bits of this one value
            int z = (k - off) & (M - 1); z ^= z >> 1; if (w < sf) z >>= 2;
            const float v = sqrtf(top / long_sum); for (int b = 0; b < w; b++) { int i = bit + b; if (i >= total) i -= total - 1; soft[i / nib][i % nib] += z >> b & 1 ? v : -v; }
        } else {
            sure = false; float *const v = (float *)long_buf;    // power by transmitted (Gray-coded) value
            for (int g = 0; g < L; g++) { int z = w < sf ? g << 2 | (__builtin_popcount((unsigned)g) & 1) << 1 : g; z ^= z >> 1; z ^= z >> 2; z ^= z >> 4; v[g] = long_pw[(z + off) & (M - 1)]; }
            const float s = 1 / sqrtf(long_sum);
            for (int b = 0, l = L; b < w; b++, l >>= 1) {         // strongest tone with this bit 0 and 1, then merge pairs for the next bit
                float m0 = 0, m1 = 0; for (int n = 0; n < l; n += 2) { const float x = v[n], y = v[n + 1]; if (x > m0) m0 = x; if (y > m1) m1 = y; v[n / 2] = x > y ? x : y; }
                int i = bit + b; if (i >= total) i -= total - 1;
                soft[i / nib][i % nib] += (sqrtf(m1) - sqrtf(m0)) * s;
            }
        }
        bit += w; bits = bit < total ? bit : total;
    }
    o->wrong = long_codewords(f, soft, f->cr, o->p); o->spare = bits - 4 * nib; o->nsym = used; o->score = used ? score / (float)used : 0; return used >= message;
}
// Is the packet confirmed by more than its checksum? Noise leaves a third or more of the redundant bits wrong.
static bool long_sure(const long_out_t *o) { return o->spare < 0 || (o->spare >= 16 && 5 * o->wrong <= o->spare); }
// Looks for the preamble of spreading factor sf in a short recording: the same tone in two or more windows in a row, or a very clear one in the only window that fits.
static bool long_probe(const int16_t *q, int ny, int sf) {
    const int M = 1 << sf, N = 2 * M, fit = (ny - 3) / N, n = fit > 4 ? 4 : fit; const float least = .1f * (float)M > 9 ? .1f * (float)M : 9; int last = -9, run = 0; long_init(sf); if (long_frac != 0) long_mix(0);
    for (int j = 0; j < n; j++) {
        const int k = long_symbol(q, ny, (float)(1 + (n < fit ? j * (fit - 1) / (n - 1) : j) * N), true, false), d = (k - last) & (M - 1); if (long_clear(k, sf) < least) { last = -9; run = 0; continue; }
        run = d <= 1 || d == M - 1 ? run + 1 : 1; last = k; if (run >= (n > 1 ? 2 : 1)) return true;
    }
    return false;
}
// Looks for the start of a packet anywhere in the recording: first the same up-chirp several times in a row, then the pattern of long_time(). Returns the first sync chirp's sample and the
// frequency offset (Hz), or false. from: where to begin; moved behind the place found.
static bool long_find(const int16_t *q, int ny, int sf, int *from, float *t, float *cfo) {
    const int M = 1 << sf, N = 2 * M; const float unit = long_unit(sf); static float acc[LONG_M]; int n = 0; long_init(sf); long_mix(0); memset(acc, 0, sizeof acc);
    for (int a = *from < 1 ? 1 : *from; a + 6 * N < ny; a += N) {
        long_symbol(q, ny, (float)a, true, false); long_symbol(q, ny, (float)(a + 1), true, true);       // both kinds of samples: the time is not known yet
        float sum = 0, best = 0; int k0 = 0; for (int k = 0; k < M; k++) { acc[k] += .3f * (long_pw[k] - acc[k]); sum += acc[k]; if (acc[k] > best) { best = acc[k]; k0 = k; } }
        if (++n < 4 || best * (float)M < (n < 7 ? 3.6f : 2.9f) * sum) continue;
        // a chirp of the preamble: its tone is the frequency offset plus the time by which the window is late. Move the windows by that, then go on symbol by symbol to the sync chirps
        float x = (float)(k0 >= M / 2 ? k0 - M : k0), top = 0; int at = -9, end = 99;
        for (int j = -2; j < 15; j++) {
            if (top > 0 && j > at + 2) break;                      // well behind the best place
            float s = (float)a - 2 * x + (float)(j * N), c = 0; if (s < 1) continue; if (s + 4 * N + 2 > ny) { end = j; break; }
            const float e = long_time(q, ny, &s, &c); if (e < .8f * (float)sf || e < .5f * top) continue;       // with the start one symbol off half of the pattern fits too, so compare after the correction
            if (fabsf(c * unit) > LONG_CFO_MAX || fabsf(s - ((float)a - 2 * x + (float)(j * N))) > N / 2) continue;
            const float e2 = long_time(q, ny, &s, &c); if (e2 < 1.1f * (float)sf || e2 < 1.2f * top || fabsf(c * unit) > LONG_CFO_MAX) continue;
            top = e2; at = j; *t = s; *cfo = c * unit;
        }
        if (top > 0 && at < end - 1) { *from = (int)*t + 4 * N; return true; }       // else the right start may be the one that is no longer in the recording
        a += 3 * N; n = 0; memset(acc, 0, sizeof acc);
    }
    return false;
}
