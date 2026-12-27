// The decoder of the classic ESP32 receiver (firmware-classic, long_lora.h) with made-up packets in noise: how many are decoded, and how many starts of packets are found.
// The signal-to-noise ratio is that of the 812.5 kHz channel.
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#define HOT
#define HOT_CALL
static unsigned elrs_crc14(const uint8_t *d, int n, unsigned init) { (void)d; (void)n; (void)init; return 0; }
#include "long_lora.h"
#include "telemetry.h"
enum { ALL = 20000 };
static int16_t q[2 * ALL];
static double any(double range) { return (rand() / (double)RAND_MAX - .5) * range; }
static double gauss(void) { const double u = (rand() + 1.) / (RAND_MAX + 2.), v = rand() / (double)RAND_MAX; return sqrt(-2 * log(u)) * cos(2 * M_PI * v); }
static void noise(void) { for (int s = 0; s < 2 * ALL; s++) q[s] = (int16_t)lrint(100 * gauss()); }
// The first sync chirp begins at sample t (1.625 MS/s).
static void packet(const uint16_t *v, int n, int sf, int pre, double t, double cfo, double a) {
    const int M = 1 << sf; const double scale = 1 + cfo / 2440e6, begin = t * scale / 2 - pre * M;
    for (int s = 0; s < ALL; s++) {
        const double u = s * scale / 2 - begin, sy = u / M; if (u < 0) continue;
        double x, val = 0, p; bool up = true; int k;
        if (sy < pre + 2) { k = (int)sy; x = u - k * M; val = k < pre ? 0 : k == pre ? 8 : 16; }
        else if (sy < pre + 4.25) { const double z = u - (pre + 2) * M; x = z - (int)(z / M) * M; up = false; }
        else { const double z = u - (pre + 4.25) * M; k = (int)(z / M); if (k >= n) continue; x = z - k * M; val = v[k]; }
        const double w = x + val >= M ? x + val - M : x + val; p = up ? 2 * M_PI * (w * w / (2 * M) - w * .5) : -2 * M_PI * (x * x / (2 * M) - x * .5);
        p += 2 * M_PI * cfo * s / 1.625e6; q[2 * s] += (int16_t)lrint(a * cos(p)); q[2 * s + 1] += (int16_t)lrint(a * sin(p));
    }
}
static uint8_t want[13]; static int bytes;
static bool fits(const uint8_t *p) { return !memcmp(p, want, (size_t)bytes); }
int main(void) {
    static const struct { const char *name; int sf, nb, cr, pre, snr, least, find; } T[] = {      // least: % decoded and % of starts found at this ratio
        {"250 Hz", 6, 8, 8, 14, -2, 95, 85}, {"150 Hz", 7, 8, 8, 12, -6, 92, 80}, {"100 Hz Full", 7, 13, 8, 12, -6, 90, 80}, {"50 Hz", 8, 8, 8, 12, -8, 94, 80}, {"500 Hz", 5, 8, 6, 12, 2, 88, 80}, {"333 Hz Full", 5, 13, 8, 12, 4, 94, 85}};
    enum { TRIALS = 200 }; int bad = 0;
    for (int f = 0; f < 6; f++) for (int strong = 0; strong < 2; strong++) {
        const long_fmt_t fm = {.sf = T[f].sf, .cr = T[f].cr, .nb = T[f].nb}; int ok = 0, found = 0; const double a = 100 * pow(10, (strong ? 15 : T[f].snr) / 20.); bytes = fm.nb;
        for (int i = 0; i < TRIALS; i++) {
            uint16_t b[80] = {1, 1}; int n = fm.sf < 7 ? 2 : 0; for (int k = 0; k < 13; k++) want[k] = (uint8_t)(rand() >> 7); n += encode_li(want, fm.nb, b + n, fm.sf, fm.cr);
            const double cfo = any(200000), t = 40 + any(40); long_out_t o; noise(); packet(b, n, fm.sf, T[f].pre, t, cfo, a);
            ok += long_decode(q, long_whole(&fm) + 70, &fm, 40, 30, (float)(cfo + any(800)), true, i & 1 ? fits : NULL, &o) && !memcmp(o.p, want, (size_t)fm.nb);
            const double at = 600 + rand() % (fm.sf == 8 ? 2000 : 4000) + T[f].pre * (2 << fm.sf); int from = 0; float ft, fc; noise(); packet(b, n, fm.sf, T[f].pre, at, cfo, a);
            if (long_find(q, 11500, fm.sf, &from, &ft, &fc)) { const int M = 2 << fm.sf; const double d = fabs(ft - at); found += d < 4 || fabs(d - (M - 8)) < 4; }      // one chirp early happens, job_start() knows it
        }
        const bool fail = 100 * ok / TRIALS < (strong ? 99 : T[f].least) || 100 * found / TRIALS < (strong ? 97 : T[f].find); bad += fail;
        printf("%s  decoder %-11s at %3d dB: %3d %% decoded, %3d %% of the starts found\n", fail ? "FAILED" : "ok    ", T[f].name, strong ? 15 : T[f].snr, 100 * ok / TRIALS, 100 * found / TRIALS);
    }
    return bad > 0;
}
