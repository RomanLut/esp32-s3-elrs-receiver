// SPDX-License-Identifier: GPL-3.0-or-later
// The ESP8266 decoder while the crystal warms up: a link of 60 seconds whose frequency moves by 3 bins (38 kHz), followed as firmware-esp8266.ino does it.
// With weak signals and with Wi-Fi frames over single symbols, which the error correction has to make good.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "../firmware-esp8266/lora8266.h"
unsigned elrs_crc14(const uint8_t *d, int n, unsigned crc) {
    for (int i = 0; i < n; i++) { crc ^= (unsigned)d[i] << 6; for (int b = 0; b < 8; b++) crc = crc & 0x2000 ? (crc << 1) ^ 0x2E57 : crc << 1; crc &= 0x3fff; }
    return crc;
}
#include "../firmware-esp8266/telemetry.h"
#ifndef REPAIR
#define REPAIR 1
#endif
#ifndef TRACK
#define TRACK 1
#endif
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
static int repaired, wrong; static uint8_t sent[8]; static bool early(void) { return true; }
static bool fits(const lora_pkt_t *o) { return o->init == 0x123; }
static int link(double amp, double noise, double start, double rate) {
    int ok = 0; const int n = 60 * 188 / 4; double t = 0; int c16 = (int)lrint(start) + 3; int32_t fine = 256 * c16;      // the search is a little off; every fourth packet, to save time
    for (int i = 0; i < n; i++) {
        uint8_t p[8]; for (int k = 0; k < 8; k++) p[k] = (uint8_t)rand();
        p[0] &= 3; const unsigned c = elrs_crc14(p, 7, 0x123); p[0] |= (c >> 8) << 2; p[7] = (uint8_t)c;
        const double jitter = (rand() % 97 - 48) / 16.;                                          // the transmitter's packets come up to 3 chips early or late
        packet(p, 30 * 0.65 + t + jitter, start + rate * i / n, amp, noise, 1656);
        lora_pkt_t o; int e = 0, drift = 0; if (!lora_track(30 * 13, c16, &o, &e, &drift)) continue;
        if (o.init != 0x123) { if (!REPAIR || !lora_repair(&o, early, fits)) continue; repaired++; }
        memcpy(sent, p, 8); wrong += memcmp(o.p, sent, 8) != 0;
        ok++; t += e / 16. / 4;                                                                  // the timing loop
        if (TRACK) { fine += drift / 4; c16 = (fine + 128) >> 8; }
    }
    return 1000 * ok / n;
}
int main(void) {
    L_buf = rec; L_n = N; int bad = 0;
    for (int m = 0; m < 2; m++) {
        L_mirror = m; const struct { const char *name; double amp, noise, burst; int want; double dc; } k[] = {{"clean", 700, 20, 0, 999}, {"weak", 350, 350, 0, 960}, {"weaker", 350, 440, 0, 900}, {"overloaded", 8000, 20, 0, 999}, {"half the packets disturbed", 500, 30, .5, 940}, {"offset as strong as the signal", 40, 12, 0, 990, 45}};
        for (int i = 0; i < 6; i++) for (int s = -1; s < 2; s++) { burst = k[i].burst; dc = k[i].dc; const int r = link(k[i].amp, k[i].noise, 23, 48 * s); if (r < k[i].want) bad++; printf("%s drift8266: mirror %d, %s, drift %+d kHz: %d.%d %%\n", r < k[i].want ? "FAIL" : "ok", m, k[i].name, 38 * s, r / 10, r % 10); }
    }
    printf("%d packets repaired, %d wrong\n", repaired, wrong); return bad != 0 || wrong;
}
