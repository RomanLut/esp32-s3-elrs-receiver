// SPDX-License-Identifier: GPL-3.0-or-later
// The ESP8266 decoder at the edge of the range, with the timing measured on an ELRS transmitter: packets within a third of a chip of the clock, one in five 3 chips late.
// Before the start of a packet was taken from both fixed symbols with their phases, and before lora_soft(), the signal had to be almost 2 dB stronger.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "../firmware-esp8266/lora8266.h"
unsigned elrs_crc14(const uint8_t *d, int n, unsigned crc) {
    for (int i = 0; i < n; i++) { crc ^= (unsigned)d[i] << 6; for (int b = 0; b < 8; b++) crc = crc & 0x2000 ? (crc << 1) ^ 0x2E57 : crc << 1; crc &= 0x3fff; }
    return crc;
}
#include "../firmware-esp8266/telemetry.h"
enum { N = 1850 }; static uint32_t rec[N];
static double gauss(void) { const double u = (rand() + 1.) / (RAND_MAX + 2.), v = rand() / (double)RAND_MAX; return sqrt(-2 * log(u)) * cos(2 * M_PI * v); }
// The recording the receiver makes: the first fixed chirp starts at t0 chips, the frequency is off/16 bins too high. Each sample is a sum over 8 of 32 ADC samples.
static double dc;                                        // constant offset of the samples, from the amplifiers
static double burst;                                     // share of packets hit by a Wi-Fi frame of 0.1 to 0.4 ms, as strong as the signal or stronger
static void packet(const uint8_t *p, double t0, double off, double amp, double noise, double clip) {
    const bool hit = rand() < burst * RAND_MAX; const int from = rand() % (N + 400) - 400, to = from + 125 + rand() % 375; const double loud = amp * (1 + 3. * rand() / RAND_MAX);
    uint8_t s[25] = {1, 1}; encode_li_any(p, s + 2, 6, 8);
    for (int k = 0; k < N; k++) {
        double a = 0, b = 0;
        for (int w = 0; w < 8; w++) {
            const double t = (k * 32 + w - 3.5) / 40e6 * 812500 - t0; if (t < -20 || t >= 24 * 64) continue;
            const int n = t < 0 ? 0 : (int)(t / 64); const double c = n < 24 ? s[n] : 0, x = t - 64 * n, y = x + c;
            const double turn = (x * x / 2 + (c - 32) * x) / 64 - (y >= 64 ? y - 64 : 0) + off / 16 * t / 64;
            a += amp / 8 * cos(2 * M_PI * turn); b += amp / 8 * sin(2 * M_PI * turn);
        }
        if (hit && k >= from && k < to) { a += loud * gauss(); b += loud * gauss(); }
        if (L_mirror) b = -b;
        a = fmax(-clip, fmin(clip, a - dc + noise * gauss())); b = fmax(-clip, fmin(clip, b + dc / 5 + noise * gauss()));
        rec[k] = (uint32_t)(int32_t)lrint(a) << 16 | ((uint32_t)(int32_t)lrint(b) & 0xffff);
    }
}
static bool always(void) { return true; }
static bool fits(const lora_pkt_t *o) { return o->init == 0x123; }
int main(void) {
    static uint32_t keep[1024]; L_buf = rec; L_n = N; L_keep = keep; int bad = 0; enum { ALL = 2500 };
    for (int m = 0; m < 2; m++) for (int k = 0; k < 3; k++) {
        L_mirror = m; const int db[3] = {-6, -8, -9}, want[3] = {995, 980, 900}; int ok[4] = {0}, wrong = 0, sure = 0;
        for (int i = 0; i < ALL; i++) {
            uint8_t p[8]; for (int b = 0; b < 8; b++) p[b] = (uint8_t)rand();
            p[0] &= 3; const unsigned c = elrs_crc14(p, 7, 0x123); p[0] |= (c >> 8) << 2; p[7] = (uint8_t)c;
            packet(p, 30 * 0.65 + .25 * gauss() + (rand() % 5 ? 0 : 3.1), 23, 70 * pow(10, db[k] / 20.) * sqrt(2), 70, 1656);
            lora_pkt_t o; int e, drift; if (!lora_track(30 * 13, 23, &o, &e, &drift)) continue;
            const int way = fits(&o) ? 1 : lora_repair(&o, always, fits) ? 2 : lora_soft(&o, fits) ? 3 : 0; if (!way) continue;
            const bool good = !memcmp(o.p, p, 8); ok[way] += good; wrong += !good; sure += !good && way > 1 && o.sure; if (way == 3 && o.sure) bad++;       // the second try is never sure
        }
        const int r = 1000 * (ok[1] + ok[2] + ok[3]) / ALL, no = r < want[k] || wrong > 3 || sure; bad += no;
        printf("%s weak8266: mirror %d, signal %d dB to the noise: %d.%d %% (at once %d, repaired %d, second try %d of %d), wrong %d, wrong and sure %d\n", no ? "FAIL   " : "ok     ", m, db[k], r / 10, r % 10, ok[1], ok[2], ok[3], ALL, wrong, sure);
    }
    return bad != 0;
}
