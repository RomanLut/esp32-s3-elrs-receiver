// SPDX-License-Identifier: GPL-3.0-or-later
// The decoder for the fast rates: 500 Hz (LoRa SF5, long interleaver 4/6, 8 bytes) and 333 Hz Full (4/8, 13 bytes). Included by lora7.h.
// Same code on the ESP8266 and on a PC. The shortest range of all rates: 3 dB less than SF6, and at 500 Hz less redundancy as well.
// A packet is built as at SF6: 12 up-chirps, two sync chirps, 2.25 down-chirps, two fixed chirps of value 1, the data symbols. A symbol has 32 chips and 39 us, half of what the filter and
// the transform of lora8266.h take at once. So two symbols go through together: the first one in the even places of the transform, the second one in the odd places. Of the result Y,
// Y[k] + Y[k + 32] is twice the first symbol and Y[k] - Y[k + 32] twice the second one, turned by k / 64. That costs hardly more than one symbol of 64 chips.
#pragma once
enum { SYM5 = SYM / 2 };
static int16_t L5_c[32][2]; static int L5_rot = -1;          // chirp to remove, with L5_rot/8 bin
static void HOT lora5_tables(int rot) {
    if (rot == L5_rot) return;
    L5_rot = rot;
    for (int n = 0; n < 32; n++) { const int a = -(16 * n * n + 512 * n + 4 * rot * n); L5_c[n][0] = (int16_t)lora7_sin(a + 256); L5_c[n][1] = (int16_t)lora7_sin(a); }
}
// 64 chips from time t. pair: two symbols as above. Else one window over both: a preamble, or the two down-chirps, is a single tone in it, in steps of half a bin.
static void HOT lora5_fft(int32_t t, bool pair, bool up) {
    const int32_t i = t / 13; const uint32_t *from = L_buf + i - 3; if (i < 3 || i + 53 > L_n) { memset(L_re, 0, sizeof L_re); return; }
    if (i + 104 > L_n) {                                        // the second of two symbols can be behind the end: zeros then, not what is in memory there
        uint32_t *const w = L_w + 128; for (int k = 0; k < 108; k++) w[k] = i - 3 + k < L_n ? from[k] : 0; from = w;
    }
    lora_filter(from, t - 13 * i, L_w); const int m = up == L_mirror ? -1 : 0; const uint32_t *x = L_w; const uint8_t *rev = L_REV;
    for (int half = 0; half < 2; half++) {
        const int16_t *c = L5_c[0]; const uint8_t *to = pair ? L_REV + half : rev; const int step = pair ? 2 : 1;
        for (const uint32_t *const end = x + 32; x < end; x++, c += 2, to += step) {
            const uint32_t s = *x; const int32_t b = ((int16_t)s ^ m) - m, a = (int16_t)((s + 0x8000u) >> 16), u = c[0], v = c[1]; int32_t *const r = L_re + *to; r[0] = (a * u - b * v) >> 16; r[64] = (a * v + b * u) >> 16;
        }
        rev += 32;
    }
    if (!up) for (int32_t *r = L_im; r < L_im + 64; r++) *r = -*r;
    lora_fft();
}
static uint32_t HOT lora5_power(int s, uint32_t *p) {             // energies of symbol s (0 or 1) of a pair, returns their sum
    uint32_t e = 0; const int sh = L_sh; for (const int32_t *r = L_re, *const end = r + 32; r < end; r++) { int32_t x = r[32], y = r[96]; if (s) { x = -x; y = -y; } x = (r[0] + x) >> sh; y = (r[64] + y) >> sh; const uint32_t v = (uint32_t)(x * x + y * y) >> 4; *p++ = v; e += v; } return e;
}
// Data symbols n and n + 1 (n even) of the packet at R16.t. R16.max: so many are in the recording. There is hardly any time at these rates, so both go through one loop, nothing is kept for
// lora_soft(), and R16.q is just how far the best bin is ahead of the second one, in 1/128 of the energy of the symbol.
static void HOT L_ORDER lora5_symbols(int n) {
    lora5_fft(R16.t + (n + 2) * SYM5, true, true); const int sh = L_sh, f = R16.f; uint32_t a = 0, b = 0, c = 0, d = 0, e = 0, g = 0; const int32_t *top = L_re, *top2 = L_re;
    for (const int32_t *r = L_re, *const end = r + 32; r < end; r++) {
        const int32_t p = r[0] >> sh, q = r[32] >> sh, u = r[64] >> sh, v = r[96] >> sh; int32_t x = p + q, y = u + v; uint32_t w = (uint32_t)(x * x + y * y) >> 4; e += w; if (w > b) { if (w > a) { b = a; a = w; top = r; } else b = w; }
        x = p - q; y = u - v; w = (uint32_t)(x * x + y * y) >> 4; g += w; if (w > d) { if (w > c) { d = c; c = w; top2 = r; } else d = w; }
    }
    R16.g[n] = (uint8_t)((top - L_re - f) & 31); R16.q[n] = (uint8_t)((a - b) / ((e >> 7) + 1)); R16.have = n + 1; if (n + 1 >= R16.max) return;
    R16.g[n + 1] = (uint8_t)((top2 - L_re - f) & 31); R16.q[n + 1] = (uint8_t)((c - d) / ((g >> 7) + 1)); R16.have = n + 2;
}
static int HOT lora5_between(const int32_t *x, int b) {           // as lora_between()
    const int32_t *const c = x + b, *const u = x + ((b + 1) & 31), *const l = x + ((b - 1) & 31);
    int32_t dr = 2 * c[0] - u[0] - l[0], di = 2 * c[32] - u[32] - l[32], nr = l[0] - u[0], ni = l[32] - u[32]; int k = 0;
    for (const uint32_t m = (uint32_t)(abs(dr) | abs(di) | abs(nr) | abs(ni)); m >> k >= 8192;) k++;
    dr >>= k; di >>= k; nr >>= k; ni >>= k; const int r = (nr * dr + ni * di) / (((dr * dr + di * di) >> 8) + 1); return r > 192 ? 192 : r < -192 ? -192 : r;
}
// As lora_track(): t is the start of the first fixed chirp.
static bool HOT_CALL lora5_track(int32_t t, int c16, lora_pkt_t *o, int *err, int *drift) {
    const int want = ((c16 + 1) >> 4) + 1, data = lora_symbols(8 * L_nb), all = lora_symbols(12 * L_nb); lora5_tables(((c16 + 1) & 15) >> 1); lora_offset(t / 13, L_n);
    int32_t x[2][64]; int a1 = 0, a2 = 0, b = 0, e, late = 0;
    for (int again = 0;; again++) {
        uint32_t p[2][32]; int s1, s2, top = -1; lora5_fft(t, true, true); const uint32_t m1 = lora_scale(lora5_power(0, p[0]), &s1), m2 = lora_scale(lora5_power(1, p[1]), &s2);
        for (int k = 0; k < 32; k++) { const int y = (int)((p[0][k] >> s1) * m1 >> 16), z = (int)((p[1][k] >> s2) * m2 >> 16); if (y + z > top) { top = y + z; b = k; a1 = y; a2 = z; } }
        if (top < 215) return false;                            // of 2048; noise passes once in 4 times
        for (int k = 0; k < 32; k++) {
            const int32_t r = L_re[k] - L_re[k + 32], i = L_im[k] - L_im[k + 32], c = L_TW[k][0], s = L_TW[k][1]; x[0][k] = L_re[k] + L_re[k + 32]; x[0][k + 32] = L_im[k] + L_im[k + 32]; x[1][k] = (r * c + i * s) >> 12; x[1][k + 32] = (i * c - r * s) >> 12;
        }
        e = 16 * (((b - want + 16) & 31) - 16) + (((lora5_between(x[0], b) * a1 + lora5_between(x[1], b) * a2) / (a1 + a2) + 8) >> 4);
        t -= e * CHIP / 16; late += e; if (abs(e) <= 48 || again) break;
    }
    if (drift) {
        *drift = 0;
        if (a1 >= 70 && a2 >= 70 && a1 + a2 >= 260) {
            int32_t r1 = x[0][b], i1 = x[0][b + 32], r2 = x[1][b], i2 = x[1][b + 32]; while ((abs(r1) | abs(i1) | abs(r2) | abs(i2)) >= 8192) { r1 >>= 1; i1 >>= 1; r2 >>= 1; i2 >>= 1; }
            *drift = (int8_t)(lora_angle(r2 * r1 + i2 * i1, i2 * r1 - r2 * i1) - 16 * c16);
        }
    }
    const int in = (int)(((L_n - 4) * 13 - t) / SYM5) - 2; if (in < data) return false;
    R16.t = t; R16.f = want & 31; R16.have = 0; R16.max = in < all ? in : all; while (R16.have < data) lora5_symbols(R16.have);
    o->nsym = data; o->cfo = R16.f; *err = late; lora7_plain(o); return true;
}
// Find a packet in a recording that has all of it. *pos: from here on, moves on. The preamble: four windows of 64 chips, one after the other, added up. known: the frequency offset c16
// is known, which works with weaker signals. both: the packet may also have the other size, L_nb changes then. L_part: 256 words of 16 bits.
static bool lora5_find(int32_t *pos, int c16, bool known, bool both, lora_pkt_t *o, bool (*early)(void), bool (*fits)(const lora_pkt_t *)) {
    uint32_t sum[64], top = 0; int up = 0, age = 0, n = 0; int32_t at = 0; const int32_t end = (L_n - 8) * 13; memset(sum, 0, sizeof sum); memset(L_part, 0, 2 * 4 * 64); lora5_tables(0); lora_offset(0, L_n);
    for (int32_t t = *pos; t + 18 * SYM5 < end; t += 2 * SYM5, n++) {
        lora5_fft(t, false, true); uint32_t v[64], e = 0, m = 0; int b = 0; uint16_t *const old = L_part + 64 * (n & 3);
        for (int k = 0; k < 64; k++) { const int32_t x = L_re[k] >> L_sh, y = L_im[k] >> L_sh; v[k] = (uint32_t)(x * x + y * y) >> 4; e += v[k]; }
        e = (e >> 10) + 1; for (int k = 0; k < 64; k++) { const uint32_t p = v[k] / e; sum[k] += p - old[k]; old[k] = (uint16_t)p; if (sum[k] > m) { m = sum[k]; b = k; } }
        if (m > 260 && m > top) { top = m; at = t; up = lora_pos(b) >> 1; age = 0; continue; }      // of 4096; noise: 64, the highest of 64 bins about 170
        if (!top || (++age < 2 && m > 260)) continue;
        int c = c16;
        if (!known) {                                           // up tone = delay + offset, down tone = offset - delay: the half is known modulo 16 bins only
            uint32_t best = 0; int down = 0;
            for (int k = 1; k < 17 && at + (k + 2) * SYM5 < end; k++) {
                lora5_fft(at + k * SYM5, false, false); uint32_t s = 0, h = 0; int w = 0; for (int j = 0; j < 64; j++) { const int32_t x = L_re[j] >> L_sh, y = L_im[j] >> L_sh; const uint32_t z = (uint32_t)(x * x + y * y) >> 4; s += z; if (z > h) { h = z; w = j; } }
                h /= (s >> 10) + 1; if (h > best) { best = h; down = lora_pos(w) >> 1; }
            }
            c = (up + down) & 511; if (c > 255) c -= 512; c >>= 1;
        }
        const int delay = (up - c) & 511, bin = (c >> 3) & 63; const int32_t s0 = at - delay * CHIP / 16; int best = 0, bm = -1;
        for (int k = 0; k < 18; k++) {                          // both down-chirps in one window: half a bin of 64 is a whole bin here
            const int32_t s = s0 + k * SYM5; if (s < 40) continue;
            if (s + 18 * SYM5 > end) break;
            lora5_fft(s, false, false); uint32_t all = 0, w = 0; for (int j = 0; j < 64; j++) { const int32_t x = L_re[j] >> L_sh, y = L_im[j] >> L_sh; const uint32_t z = (uint32_t)(x * x + y * y) >> 4; all += z; if (((j - bin) & 63) < 2 && z > w) w = z; }
            const int d = (int)(w / ((all >> 10) + 1)); if (d > best) { best = d; bm = k; }
        }
        static const int8_t alt[3] = {0, -1, 1};
        for (int a = 0; a < 3 && bm >= 0; a++) for (int way = 0; way < (both ? 2 : 1); way++) {
            const int32_t s = s0 + (bm + alt[a]) * SYM5; int err, drift; if (s >= 40 && lora5_track(s + 9 * SYM5 / 4, c, o, &err, &drift)) {
                if (abs(drift) > 64) { const int c2 = c + ((drift + 8) >> 4); int d2; if (lora5_track(R16.t, c2, o, &err, &d2)) { o->cfo16 = c2 + ((d2 + 8) >> 4); drift = 999; } }
                if (drift != 999) o->cfo16 = c + ((drift + 8) >> 4);
                o->sfd = R16.t - 9 * SYM5 / 4; if (lora7_first(o, early, fits)) { *pos = o->sfd + 20 * SYM5; return true; }
            }
            if (both) L_nb ^= 8 ^ 13;
        }
        top = 0; age = 0; memset(sum, 0, sizeof sum); memset(L_part, 0, 2 * 4 * 64); lora5_tables(0); lora_offset(0, L_n);
    }
    return false;
}
