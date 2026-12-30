// SPDX-License-Identifier: GPL-3.0-or-later
// The decoder for the slow rates: 150 Hz and 100 Hz Full (LoRa SF7), 50 Hz (SF8), 812.5 kHz, long interleaver 4/8, 8 or 13 bytes. lora8266.h with symbols of 128 or 256 chips.
// Same code on the ESP8266 and on a PC. SF7 reaches 3 dB further than SF6, SF8 another 3 dB.
// A packet: 12 up-chirps, two sync chirps of value 8 and 16, 2.25 down-chirps, the data symbols. There are no fixed chirps after the down-chirps as at SF6, so the sync chirps give
// the start. The first 8 data symbols carry two bits less, their values are multiples of 4. The recording ends where the first two sums of the redundancy are complete, as at 250 Hz.
#pragma once
#include "lora8266.h"
static int L_ways = 2;                                       // transforms of 64 points in one symbol: 2 at SF7, 4 at SF8
#define L_CHIPS (64 * L_ways)
#define L_SYM (SYM * L_ways)
// A transform of 128 points is two of 64: for the even bins from the sums of the samples 64 apart, for the odd ones from the differences. With 256 points it is four, for the bins
// 4 k + r. The parts of the chirp 64 chips apart differ by whole quarter turns only, so one multiplication per place is enough, and a symbol whose value is a multiple of 4 needs only
// one of the transforms.
static struct { int rot, turn[4][2]; } L7_set[2] = {{-1}, {-1}}, *L7_at = L7_set; static int16_t L7_mul7[2][64][2], L7_mul8[4][64][2], (*L7_mul)[64][2] = L7_mul7;      // chirp for the bins of each kind; turns of the other parts, for the fraction of a bin. For SF7 and SF8
#define L7_turn L7_at->turn
static int32_t *L7_work;                                      // from the caller, for lora7_track(): 640 words at SF7, 1280 at SF8
static int HOT lora7_sin(int a) {                                // 1024 per turn, 4096 = 1
    a &= 1023; const int k = a & 256 ? 256 - (a & 255) : a & 255, v = (int16_t)L_FLASH16(L_SIN + k); return a & 512 ? -v : v;
}
static int lora7_part(int c16) { return L_ways == 4 ? (c16 + 2) >> 2 << 1 : (c16 + 1) >> 1; }      // the frequency offset in 1/8 bin; at SF8 in steps of 1/4
static void HOT lora7_tables(int rot) {                         // rot: fraction of a bin to take away, 1/8 bin. Changes now and then with the temperature
    L7_at = L7_set + (L_ways == 4); L7_mul = L_ways == 4 ? L7_mul8 : L7_mul7; if (rot == L7_at->rot) return;
    L7_at->rot = rot; const int q = 4 / L_ways, z = 2 * q;                      // of a turn / 1024
    for (int j = 1; j < L_ways; j++) { const int a = -32 * q * rot * j; L7_turn[j][0] = lora7_sin(a + 256); L7_turn[j][1] = lora7_sin(a); }
    for (int h = 0; h < L_ways; h++) for (int n = 0; n < 64; n++) { const int a = -(z * n * n + 512 * n + rot * n * q / 2 + 4 * q * h * n); L7_mul[h][n][0] = (int16_t)lora7_sin(a + 256); L7_mul[h][n][1] = (int16_t)lora7_sin(a); }
}
static bool HOT lora7_inside(int32_t t) { return t >= 39 && (t + L_SYM) / 13 + 8 <= L_n; }
static bool HOT lora7_more(int n) { return lora7_inside(R16.t + 17 * L_SYM / 4 + n * L_SYM); }      // is data symbol n in the recording?
static bool HOT lora7_fetch(int32_t t) {
    if (!lora7_inside(t)) { memset(L_w, 0, 4 * L_CHIPS); return false; }
    for (int j = 0; j < L_ways; j++, t += SYM) {
        const int32_t i = t / 13; const uint32_t *x = L_buf + i - 3;
        if (L_pack) {
            static uint32_t w[108]; const int16_t *p = (const int16_t *)L_buf + i - 3; for (uint32_t *o = w, *const end = w + 108; o < end; p++) { const int v = *p, q = (int8_t)v; *o++ = (uint32_t)(v - q) << 8 | (q & 0xffff); }
            x = w;
        }
        lora_filter(x, t - 13 * i, L_w + 64 * j);
    }
    return true;
}
// Bins L_ways * k + r of the symbol in L_w to L_re and L_im. turn: the samples are mirrored (one of up and L_mirror). A down-chirp comes out with the bins L_ways * k - r.
static void HOTTEST lora7_half(int r_, bool turn, bool up) {
    const uint32_t *x = L_w, *const end = L_w + 64; const int16_t *c = L7_mul[r_][0]; const uint8_t *rev = L_REV; const int m = turn ? -1 : 0;
#define L_A(w) ((int16_t)(((w) + 0x8000u) >> 16))
#define L_B(w) (((int16_t)(w) ^ m) - m)
    if (L_ways == 2) {
        int gr = L7_turn[1][0], gi = L7_turn[1][1]; if (r_) { gr = -gr; gi = -gi; }
        for (; x < end; x++, c += 2) {
            uint32_t s = x[64]; const int32_t b = L_B(s), a = L_A(s); int32_t p = (a * gr - b * gi) >> 12, q = (a * gi + b * gr) >> 12; gr = -gr; gi = -gi;
            s = x[0]; p += L_A(s); q += L_B(s);
            const int32_t u = c[0], v = c[1]; int32_t *const r = L_re + *rev++; r[0] = (p * u - q * v) >> 16; r[64] = (p * v + q * u) >> 16;
        }
    } else for (int k = r_; x < end; x++, c += 2, k++) {       // part j counts with (-i)^(j k)
        uint32_t s = x[128]; int32_t a = L_A(s), b = L_B(s), g = L7_turn[2][0], h = L7_turn[2][1], p = (a * g - b * h) >> 12, q = (a * h + b * g) >> 12; if (k & 1) { p = -p; q = -q; }
        s = x[0]; p += L_A(s); q += L_B(s);
        s = x[64]; a = L_A(s); b = L_B(s); g = L7_turn[1][0]; h = L7_turn[1][1]; const int32_t e = (a * g - b * h) >> 12, f = (a * h + b * g) >> 12;
        s = x[192]; a = L_A(s); b = L_B(s); g = L7_turn[3][0]; h = L7_turn[3][1]; const int32_t y = (a * g - b * h) >> 12, z = (a * h + b * g) >> 12;
        switch (k & 3) { case 0: p += e + y; q += f + z; break; case 1: p += f - z; q += y - e; break; case 2: p -= e + y; q -= f + z; break; default: p += z - f; q += e - y; }
        const int32_t u = c[0], v = c[1]; int32_t *const r = L_re + *rev++; r[0] = (p * u - q * v) >> 16; r[64] = (p * v + q * u) >> 16;
    }
    if (!up) for (int32_t *r = L_im; r < L_im + 64; r++) *r = -*r;
    lora_fft();
}
// Energies of the bins from `first` on, every L_ways-th, to L_any; returns their sum.
static uint32_t HOTTEST lora7_power(int first) {
    uint32_t e = 0, *p = L_any + first; const int sh = L_sh, step = L_ways; const int32_t *r = L_re;
    for (int turn = 0; turn < 2; turn++) { for (const int32_t *const end = turn ? L_re + 64 : L_re + 1; r < end; r++, p += step) { const int32_t x = r[0] >> sh, y = r[64] >> sh; const uint32_t v = (uint32_t)(x * x + y * y) >> 4; *p = v; e += v; } if (first >= step) p -= 64 * step; }
    return e;
}
static uint32_t lora7_all(int32_t t, bool up) {
    (void)lora7_fetch(t); uint32_t e = 0; for (int r = 0; r < L_ways; r++) { lora7_half(r, up == L_mirror, up); e += lora7_power(up || !r ? r : L_CHIPS - r); }
    return e;
}
// Data symbol n of the packet at R16.t (its first sync chirp). R16.f: bin of the value 1. L_keep: shares of 1/65536 for lora_soft(): 640 words for 150 Hz, 1216 for 100 Hz Full, 1024 for 50 Hz.
static void HOT lora7_symbol(int n) {
    (void)lora7_fetch(R16.t + 17 * L_SYM / 4 + n * L_SYM); const int f = R16.f, step = n < 8 ? 4 : 1, mask = L_CHIPS - 1, count = L_CHIPS / step; uint32_t e = 0, a = 0, b = 0; int top = 0, sh;
    if (n < 8) { const int r = f & (L_ways - 1); lora7_half(r, L_mirror, true); e = lora7_power(r); } else for (int r = 0; r < L_ways; r++) { lora7_half(r, L_mirror, true); e += lora7_power(r); }
    for (int k = 0, at = f; k < count; k++, at += step) { const uint32_t v = L_any[at & mask]; if (v > a) { b = a; a = v; top = k; } else if (v > b) b = v; }
    if (n < 8) e += (uint32_t)(L_ways - 1) * (e - a);           // the other bins have the same noise
    const uint32_t m = lora_scale(e, &sh); R16.g[n] = (uint8_t)top; R16.sum[n] = e;
    R16.q[n] = (uint8_t)(lora_root((a >> sh) * m >> 12) - lora_root((b >> sh) * m >> 12));      // how far the best is ahead: comparable between the two kinds
    if (L_keep) {
        uint16_t *to = (uint16_t *)L_keep + lora7_kept(n);
        for (int k = 0, at = f; k < count; k++, at += step) { const uint32_t v = (L_any[at & mask] >> sh) * m >> 10; *to++ = (uint16_t)(v > 65535 ? 65535 : v); }
    }
}
static void HOT lora7_words(int n, uint32_t *d) {                   // the bits of the first n symbols: 6 words
    memset(d, 0, 24);
    for (int j = 0; j < n; j++) { const uint32_t v = R16.g[j] ^ R16.g[j] >> 1; const int b = lora_first(j), w = b >> 5, s = b & 31; d[w] |= v << s; if (s > 24) d[w + 1] |= v >> (32 - s); }
}
static void HOT lora7_plain(lora_pkt_t *o) {
    uint32_t d[6], pl[4]; const int nib = 2 * L_nb; lora7_words(lora_symbols(4 * nib), d); for (int p = 0; p < 4; p++) pl[p] = lora_plane(d, p) & ((1u << nib) - 1);
    o->par_ok = o->par_n = o->fixed = 0; lora_bytes(pl, o);
}
// As lora_check(). The symbols after the data are known by then: all of them follow from the data. So for each only the transform with the expected bin is made, half of the work at SF7 and
// a quarter at SF8, and that bin has to be the strongest of its 64. Three such symbols are right by chance once in 65000 (150 and 50 Hz) or 7500 times (100 Hz Full, whose checksum has two bits
// more). The last symbol with data does not count: its sums fit as well when it belongs to another packet. At SF5 whole symbols come in pairs, of 32 bins, and four have to be right.
// There a slot can be too short for that, and at 500 Hz the recording before a reply has no redundancy at all. Then each data symbol has to stand out, and no redundancy that was seen may be wrong: noise does not do that, and one strong wrong
// symbol, as another transmitter makes them, never passes the checksum (tests/fast8266_test.c).
static bool L7_cheap;                                         // for early(): such a transform, not a whole symbol
static bool HOT lora7_expected(int j, int g) {                    // is g the value of symbol j, by one transform?
    if (!lora7_fetch(R16.t + 17 * L_SYM / 4 + j * L_SYM)) return false;
    const int bin = (R16.f + g) & (L_CHIPS - 1), r = bin & (L_ways - 1); lora7_half(r, L_mirror, true); (void)lora7_power(r);
    const uint32_t v = L_any[bin]; for (int k = r; k < L_CHIPS; k += L_ways) if (L_any[k] > v) return false; return v > 0;
}
static bool HOT_CALL lora7_check(bool (*early)(void)) {
    const int nib = 2 * L_nb, data = lora_symbols(4 * nib), end = lora_symbols(6 * nib), need = L_sf == 5 ? 4 : 3;
    int all = end; if (L_sf == 5) { all = L_nb == 8 ? end - 1 : end; if (R16.max < all) all = R16.max; }      // 4/6: the last symbol starts again with the first bits, which count already
    bool strong = L_sf == 5; for (int j = 0; strong && j < data; j++) strong = R16.q[j] >= 16;
    uint32_t d[6], pl[8]; lora7_words(data, d); for (int p = 0; p < 4; p++) pl[p] = lora_plane(d, p) & ((1u << nib) - 1);
    pl[4] = pl[0] ^ pl[1] ^ pl[2]; pl[5] = pl[1] ^ pl[2] ^ pl[3]; pl[6] = pl[0] ^ pl[1] ^ pl[3]; pl[7] = pl[0] ^ pl[2] ^ pl[3];
    int right = 0; const uint32_t *row = pl + 4; int col = lora_first(data) - 4 * nib;
    for (int j = data; j < all && (strong || right + all - j >= need); j++) {
        int g = 0; for (int k = 0; k < L_sf; k++) { g |= (int)(*row >> col & 1) << k; if (++col == nib) { col = 0; row++; } }
        g ^= g >> 1; g ^= g >> 2; g ^= g >> 4;
        if (L_sf == 5) lora_more(early, j + 1);
        if (R16.have > j) { const bool same = R16.g[j] == g; right += same; strong &= same; }
        else { if (L_sf == 5) return strong; L7_cheap = true; const bool time = early(); L7_cheap = false; if (!time) break; right += lora7_expected(j, g); }
        if (right == need) return true;
    }
    return strong && all < data + need;
}
static inline const int32_t *lora7_at(int s, int bin) { return L7_work + 128 * (L_ways * s + (bin & (L_ways - 1))) + (bin & (L_CHIPS - 1)) / L_ways; }       // sync chirp s, one bin: real part, imaginary part 64 words on
static int HOT lora7_between(int s, int b) {                      // as lora_between()
    const int32_t *const c = lora7_at(s, b), *const u = lora7_at(s, b + 1), *const l = lora7_at(s, b - 1);
    int32_t dr = 2 * c[0] - u[0] - l[0], di = 2 * c[64] - u[64] - l[64], nr = l[0] - u[0], ni = l[64] - u[64]; int k = 0;
    for (const uint32_t m = (uint32_t)(abs(dr) | abs(di) | abs(nr) | abs(ni)); m >> k >= 8192;) k++;
    dr >>= k; di >>= k; nr >>= k; ni >>= k; const int r = (nr * dr + ni * di) / (((dr * dr + di * di) >> 8) + 1); return r > 192 ? 192 : r < -192 ? -192 : r;
}
// As lora_track(), t: start of the first sync chirp; c16, *drift and *err in the same parts of a bin or chip. far: how far off the start may be, 1/16 chip.
static bool HOT_CALL lora7_track(int32_t t, int c16, lora_pkt_t *o, int *err, int *drift, int far) {
    const int part = lora7_part(c16), zero = part >> 3, mask = L_CHIPS - 1, sf7 = L_ways == 2; lora7_tables(part & 7); lora_offset(t / 13, L_n);
    uint32_t *const p1 = (uint32_t *)L7_work + 256 * L_ways; int a1 = 0, a2 = 0, b = 0, e, late = 0;
    for (int again = 0;; again++) {
        uint32_t m[2]; int sh[2];
        for (int s = 0; s < 2; s++) {
            (void)lora7_fetch(t + s * L_SYM); uint32_t sum = 0; for (int h = 0; h < L_ways; h++) { lora7_half(h, L_mirror, true); sum += lora7_power(h); memcpy(L7_work + 128 * (L_ways * s + h), L_re, sizeof L_re); }
            m[s] = lora_scale(sum, &sh[s]); if (!s) memcpy(p1, L_any, 4 * L_CHIPS);
        }
        int top = -1; for (int k = 0; k <= mask; k++) { const int x = (int)((p1[(k + 8) & mask] >> sh[0]) * m[0] >> 16), y = (int)((L_any[(k + 16) & mask] >> sh[1]) * m[1] >> 16); if (x + y > top) { top = x + y; b = k; a1 = x; a2 = y; } }
        if (a1 + a2 < (sf7 ? 50 : 26)) return false;            // noise
        e = 16 * (((b - zero + L_CHIPS / 2) & mask) - L_CHIPS / 2) + (((lora7_between(0, b + 8) * a1 + lora7_between(1, b + 16) * a2) / (a1 + a2) + 8) >> 4);
        if (abs(late + e) > far) return false;
        t -= e * CHIP / 16; late += e; if (abs(e) <= 96 || again) break;
    }
    if (drift) {
        *drift = 0;
        if (a1 >= (sf7 ? 30 : 16) && a2 >= (sf7 ? 30 : 16) && a1 + a2 >= (sf7 ? 110 : 60)) {
            const int32_t *x = lora7_at(0, b + 8), *y = lora7_at(1, b + 16); int32_t r1 = x[0], i1 = x[64], r2 = y[0], i2 = y[64]; while ((abs(r1) | abs(i1) | abs(r2) | abs(i2)) >= 8192) { r1 >>= 1; i1 >>= 1; r2 >>= 1; i2 >>= 1; }
            *drift = (int8_t)(lora_angle(r2 * r1 + i2 * i1, i2 * r1 - r2 * i1) - 16 * c16 - (sf7 ? e : e / 2));      // the two chirps have different values, so a wrong start turns them apart as well
        }
    }
    const int data = lora_symbols(8 * L_nb); R16.t = t; R16.f = (zero + 1) & mask; for (int n = 0; n < data; n++) lora7_symbol(n);
    R16.have = data; o->nsym = data; o->cfo = zero; *err = late; lora7_plain(o); return true;
}
static int lora7_place(int b) {                              // of a tone, 1/16 bin, from the strengths in L_any
    const int mask = L_CHIPS - 1; const uint32_t u = lora_root(L_any[(b + 1) & mask] >> 4), d = lora_root(L_any[(b - 1) & mask] >> 4), m = lora_root(L_any[b] >> 4) + 1; return 16 * b + (u > d ? (int)(16 * u / (m + u)) : -(int)(16 * d / (m + d)));
}
static int lora7_share(uint32_t e, int b) { const int mask = L_CHIPS - 1; const uint32_t x = L_any[b & mask], y = L_any[(b + 1) & mask]; return (int)((x > y ? x : y) / ((e >> 10) + 1)); }      // of 1024, between two bins
// Find a packet in a recording: its first down-chirp starts at *pos afterwards. A packet is longer than the recording, so this looks only for the preamble and the down-chirps, and the
// caller records the next packet, one slot later, if lora7_direct() cannot do it. fast: looks at one symbol of four and adds nothing up, half the time, enough down to -9 dB. known: the frequency offset *c16 is known, which works with weaker signals; else it is measured. As lora_seek(). L_part: 640 words.
static int L7_good;                                          // strength of the find, of 3072. 0: without the sync chirps, the frequency can be 4 bins off (they were taken for the preamble)
static bool lora7_seek(int32_t *pos, int *c16, bool known, bool fast) {
    const int chips = L_CHIPS, wide = 16 * chips - 1, sf7 = L_ways == 2, want = fast ? sf7 ? 75 : 42 : sf7 ? 140 : 80; uint32_t sum[256]; memset(sum, 0, sizeof sum); memset(L_part, 0, 10 * chips); lora7_tables(0); lora_offset(0, L_n);
    const int32_t end = (L_n - 8) * 13; int32_t at = 0; int up = 0, age = 0, n = 0; uint32_t top = 0;
    for (int32_t t = *pos; t + L_SYM < end; t += (fast ? 4 : 2) * L_SYM, n++) {
        const uint32_t e = (lora7_all(t, true) >> 10) + 1; uint16_t *old = L_part + n % 5 * chips; uint32_t m = 0; int b = 0;
        if (fast) { for (int k = 0; k < chips; k++) if (L_any[k] > m) { m = L_any[k]; b = k; } m /= e; }
        else for (int k = 0; k < chips; k++) { const uint32_t p = L_any[k] / e; sum[k] += p - old[k]; old[k] = (uint16_t)p; if (sum[k] > m) { m = sum[k]; b = k; } }
        if (m > (uint32_t)want && m > top) { top = m; at = t; up = lora7_place(b); age = 0; if (!fast) continue; }
        if (!top || (!fast && (++age < 2 && m > (uint32_t)want))) continue;
        int c = *c16;
        if (!known) {                                           // up tone = delay + offset, down tone = offset - delay: the half is known modulo half of the bins only
            uint32_t was[256], best = 0; memset(was, 0, sizeof was); int down = 0;
            for (int32_t s = at + L_SYM, k = 0; k < 16 && s + L_SYM < end; k++, s += L_SYM) {
                const uint32_t e = (lora7_all(s, false) >> 10) + 1;
                for (int j = 0; j < chips; j++) { const uint32_t p = L_any[j] / e; if (p + was[j] > best) { best = p + was[j]; down = lora7_place(j); } was[j] = p; }
            }
            c = (up + down) & wide; if (c > wide / 2) c -= wide + 1; c >>= 1;
        }
        const int delay = (up - c) & wide, zero = c >> 4; const int32_t s0 = at - delay * CHIP / 16; int was = 0, best = 0, bm = -1;
        for (int k = 0; k < 18; k++) {                          // both down-chirps, and the sync chirps before them: a start one symbol off has only half of each
            const int32_t s = s0 + k * L_SYM; if (s < 2 * L_SYM + 40) continue;
            if (s + L_SYM > end) break;
            const int d = lora7_share(lora7_all(s, false), zero); if (d + was > best) { best = d + was; bm = k - 1; } was = d;
        }
        int32_t found = 0; int good = 0; bool sync = false;
        for (int a = -1; a < 2 && best > (sf7 ? 90 : 50); a++) {
            const int32_t s = s0 + (bm + a) * L_SYM; if (s < 2 * L_SYM + 40 || s + L_SYM > end) continue;
            const int d = lora7_share(lora7_all(s, false), zero), x = lora7_share(lora7_all(s - 2 * L_SYM, true), zero + 8), y = lora7_share(lora7_all(s - L_SYM, true), zero + 16), v = d + x + y;
            if (v > good) { good = v; found = s; sync = (x < y ? x : y) > d / 4; }
        }
        L7_good = sync ? good : 0; if (good > (sf7 ? 130 : 75)) { *pos = found; *c16 = c; return true; }
        top = 0; age = 0; memset(sum, 0, sizeof sum); memset(L_part, 0, 10 * chips);
    }
    return false;
}
// The same in a quarter of the time, for the search on one channel: the transmitter is there for four slots only, and the next slot has to be recorded, at 150 Hz 2.7 ms after the end
// of this recording at the latest. One symbol of four is looked at, which is enough down to -11 dB, and for the down-chirps, whose bin is known, one transform each. c16 has to be known
// within 1/4 bin. The start can be one symbol off; the caller tries the neighbours.
static bool lora7_quick(int32_t *pos, int c16) {
    const int part = lora7_part(c16), rot = -part & 7, bin = (part + rot) >> 3, mask = L_CHIPS - 1, wide = 16 * L_CHIPS - 1, r = -bin & (L_ways - 1), sf7 = L_ways == 2; lora7_tables(rot); lora_offset(0, L_n);      // this turn puts a down-chirp's tone on a whole bin
    const int32_t end = (L_n - 8) * 13;
    for (int32_t t = *pos; t + L_SYM < end; t += 4 * L_SYM) {
        const uint32_t e = (lora7_all(t, true) >> 10) + 1; uint32_t m = 0; int b = 0; for (int k = 0; k <= mask; k++) if (L_any[k] > m) { m = L_any[k]; b = k; }
        if (m / e < (sf7 ? 70 : 40)) continue;                  // of 1024; the highest of 128 bins of noise is above this once in 60 times
        const int delay = (lora7_place(b) + 2 * rot - c16) & wide; int was = 0;
        for (int32_t s = t - delay * CHIP / 16, k = 0; k < 16 && s + L_SYM < end; k++, s += L_SYM) {
            if (s < 40) continue;
            (void)lora7_fetch(s); lora7_half(r, !L_mirror, false); const uint32_t sum = lora7_power(r ? L_CHIPS - r : 0), v = L_any[bin & mask], all = v + (uint32_t)L_ways * (sum - v); const int d = (int)(v / ((all >> 10) + 1));
            if (was > (sf7 ? 30 : 17) && d > (sf7 ? 30 : 17) && was + d > (sf7 ? 90 : 50)) { *pos = s - L_SYM; return true; }
            was = d;
        }
    }
    return false;
}
// The first packet of a link: its number is not known, so only 6 bits of the checksum count (8 in the Full modes), and noise passes. Each wrong one costs the receiver 1 to 2 s. So the
// redundancy has to confirm it, or, where that is not in the recording, the symbols must stand out well: 100 on average near the transmitter, 1 to 9 in noise.
static bool lora7_first(lora_pkt_t *o, bool (*early)(void), bool (*fits)(const lora_pkt_t *)) {
    int q = 0; const int data = lora_symbols(8 * L_nb); for (int j = 0; j < data; j++) q += R16.q[j];
    if (L_sf == 5) { q = 0; for (int j = 0; j < data; j++) if (R16.q[j] > 15) R16.q[j] = 15; }      // a strong packet of the other size would pass, so always ask the redundancy: it is in this recording
    if (fits(o)) return q >= 24 * data || lora7_check(early);
    return lora_repair(o, early, fits) && (q >= 24 * data || o->sure);
}
// lora_settle() for a packet whose sync chirps and down-chirps are in the recording. Two of each added up, and only the tones up to 3 bins from the expected ones: weak signals.
static int lora7_tone(int32_t s, bool up, int zero) {                // of the symbols at s and one later. The sync chirps have the values 8 and 16
    const int mask = L_CHIPS - 1; uint32_t sum[7] = {0}; int b = 0;
    for (int n = 0; n < 2; n++) { const uint32_t e = (lora7_all(s + n * L_SYM, up) >> 10) + 1; for (int k = 0; k < 7; k++) sum[k] += L_any[(zero + k - 3 + (up ? 8 + 8 * n : 0)) & mask] / e; }
    for (int k = 1; k < 7; k++) if (sum[k] > sum[b]) b = k;
    const uint32_t u = b < 6 ? lora_root(sum[b + 1]) : 0, d = b ? lora_root(sum[b - 1]) : 0, m = lora_root(sum[b]) + 1; return 16 * (zero + b - 3) + (u > d ? (int)(16 * u / (m + u)) : -(int)(16 * d / (m + d)));
}
static void lora7_settle(lora_pkt_t *o) {
    const int32_t s = o->sfd; if (s < 2 * L_SYM + 40 || s + 2 * L_SYM > (L_n - 8) * 13) return;
    lora7_tables(0); lora_offset(0, L_n); const int zero = (o->cfo16 + 8) >> 4, up = lora7_tone(s - 2 * L_SYM, true, zero); lora_settle(o, up, lora7_tone(s, false, zero), 16);
}
// A packet found by the two above, if all of it up to the first redundancy is in the same recording. *pos as they leave it, the right place afterwards.
static bool lora7_direct(int32_t *pos, int c16, lora_pkt_t *o, bool (*early)(void), bool (*fits)(const lora_pkt_t *)) {
    static const int8_t alt[3] = {0, -1, 1}; const int32_t need = (17 * L_SYM) / 4 + lora_symbols(8 * L_nb) * L_SYM;
    for (int a = 0; a < 3; a++) {
        const int32_t s = *pos + (alt[a] - 2) * L_SYM; int err, drift; if (s < 40 || s + need > (L_n - 10) * 13) continue;
        if (!lora7_track(s, c16, o, &err, &drift, 100)) continue;
        if (!lora7_more(lora_symbols(8 * L_nb) - 1)) continue;      // the start was corrected, and the last symbol now ends behind the recording
        *pos = s + 2 * L_SYM - err * CHIP / 16; o->sfd = *pos; o->cfo16 = c16 + ((drift + 8) >> 4); if (!lora7_first(o, early, fits)) return false;
        lora7_settle(o); return true;
    }
    return false;
}
#include "lora5.h"
// Which preamble is in a short recording: 5, 6, 7, 8 (spreading factor) or 0. At least 262 samples, 412 with deep, which also looks for SF8. The whole preamble is one tone after the
// transform, wherever the symbols start, so one window is enough: down to about -9 dB at SF7. Noise passes once in 30 times.
static int lora_probe(bool deep) {
    uint32_t p[64]; int q, s1, s2, m = 0; L_rot = 0; lora_offset(0, L_n);
    (void)lora_peak(39, true, &q); const uint32_t m1 = lora_scale(L_sum, &s1); memcpy(p, L_any, sizeof p); (void)lora_peak(39 + SYM, true, &q); const uint32_t m2 = lora_scale(L_sum, &s2);
    for (int k = 0; k < 64; k++) { const int v = (int)((p[k] >> s1) * m1 >> 16) + (int)((L_any[k] >> s2) * m2 >> 16); if (v > m) m = v; }
    if (m > 178) return 6;                                      // of 2048
    lora5_tables(0); m = 0;
    for (int w = 0; w < 2; w++) {
        lora5_fft(39 + w * SYM, false, true); uint32_t e = 0; for (int k = 0; k < 64; k++) { const int32_t x = L_re[k] >> L_sh, y = L_im[k] >> L_sh; const uint32_t v = (uint32_t)(x * x + y * y) >> 4; e += v; L_any[k] = v; }
        e = (e >> 10) + 1; for (int k = 0; k < 64; k++) { const int v = (int)(L_any[k] / e); if (!w) p[k] = (uint32_t)v; else if (v + (int)p[k] > m) m = v + (int)p[k]; }
    }
    if (m > 178) return 5;
    for (L_ways = 2; L_ways <= (deep ? 4 : 2); L_ways *= 2) {
        lora7_tables(0); const uint32_t e = (lora7_all(39, true) >> 10) + 1; uint32_t top = 0; for (int k = 0; k < L_CHIPS; k++) if (L_any[k] > top) top = L_any[k];
        if (top / e > (L_ways == 2 ? 73u : 40u)) return L_ways == 2 ? 7 : 8;
    }
    return 0;
}
static void lora7_format(int sf, int nb) { L_sf = sf; L_nb = nb; L_ways = sf == 8 ? 4 : 2; }
