// SPDX-License-Identifier: GPL-3.0-or-later
// The ESP8266 finds a link again: how weak may the signal be for the first search, for the search with a known frequency offset, and for packets of a link that is held?
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "../firmware-esp8266/lora8266.h"
unsigned elrs_crc14(const uint8_t *d, int n, unsigned crc) {
    for (int i = 0; i < n; i++) { crc ^= (unsigned)d[i] << 6; for (int b = 0; b < 8; b++) crc = crc & 0x2000 ? (crc << 1) ^ 0x2E57 : crc << 1; crc &= 0x3fff; }
    return crc;
}
#include "../firmware-esp8266/telemetry.h"
enum { N = 5200 }; static uint32_t rec[N];
static double gauss(void) { const double u = (rand() + 1.) / (RAND_MAX + 2.), v = rand() / (double)RAND_MAX; return sqrt(-2 * log(u)) * cos(2 * M_PI * v); }
// Packets every 4 ms, as sampled without gaps: a sample is the sum of the 32 values of the converter. first: start of the first packet, chips. off: 1/16 bins.
static void air(const uint8_t p[2][8], double first, double off, double amp, double noise) {
    uint8_t s[2][43]; for (int j = 0; j < 2; j++) { memset(s[j], 0, 14); const uint8_t mid[7] = {8, 16, 64, 64, 65, 1, 1}; memcpy(s[j] + 14, mid, 7); encode_li_any(p[j], s[j] + 21, 6, 8); }
    for (int k = 0; k < N; k++) {
        double a = 0, b = 0;
        for (int w = 0; w < 32; w += 4) for (int j = 0; j < 2; j++) {
            double t = (k * 32 + w - 14) / 40e6 * 812500 - first - j * 3250; if (t < 0) continue;
            int n; double x; if (t < 18 * 64) { n = (int)(t / 64); x = t - 64 * n; } else if (t < 18.25 * 64) { n = 18; x = t - 64 * 18; } else { n = 19 + (int)((t - 18.25 * 64) / 64); x = t - 18.25 * 64 - 64 * (n - 19); }
            if (n >= 43) continue;
            const int c = s[j][n]; const double off_turn = off / 16 * t / 64; double turn;
            if (c >= 64) turn = -(x * x / 2 - 32 * x) / 64 + off_turn; else { const double y = x + c; turn = (x * x / 2 + (c - 32.) * x) / 64 - (y >= 64 ? y - 64 : 0) + off_turn; }
            a += amp / 8 * cos(2 * M_PI * turn); b += amp / 8 * sin(2 * M_PI * turn);
        }
        if (L_mirror) b = -b;
        rec[k] = (uint32_t)(int32_t)lrint(a + noise * gauss() + 9) << 16 | ((uint32_t)(int32_t)lrint(b + noise * gauss() - 6) & 0xffff);
    }
}
static bool fits(const lora_pkt_t *o) { return ((o->init ^ 0x1200) & 0x3f00) == 0; }           // as good(): the packet number is not known yet
static bool exact(const lora_pkt_t *o) { return o->init == 0x1200; }      // as fix_fits(): a lost link at its old place, only the next number fits
int main(void) {
    enum { TRIES = 300 }; int bad = 0; static uint16_t part[5 * 64]; L_part = part; L_buf = rec; L_n = N;
    for (int m = 0; m < 2; m++) for (int lvl = 0; lvl < 6; lvl++) {
        static const double amp[6] = {40, 10, 7, 5.9, 5, 0}; int found[4] = {0}, wrong[4] = {0}, beside[2] = {0}; L_mirror = m;                        // noise 7 as measured at the highest gain
        for (int i = 0; i < TRIES; i++) {
            uint8_t p[2][8]; for (int j = 0; j < 2; j++) { for (int k = 0; k < 8; k++) p[j][k] = (uint8_t)rand(); p[j][0] &= 3; const unsigned c = elrs_crc14(p[j], 7, 0x1200 + j); p[j][0] |= (c >> 8) << 2; p[j][7] = (uint8_t)c; }
            const double off = 20 + rand() % 16 - 8, first = 30 + rand() % 60 + rand() / (double)RAND_MAX; air(p, first, off, amp[lvl], 7);        // the whole first packet is in the recording
            const double sfd = (first + 16 * 64) / 812500 * 1.25e6 * 13; lora_pkt_t o; int32_t pos = 40;
            for (int way = 0; way < 4; way++) {
                memset(&o, 0, sizeof o); pos = 40; bool ok; int err;
                if (way == 0) ok = lora_find(&pos, &o) && fits(&o); else if (way & 1) ok = lora_seek(&pos, (int)lrint(off) + i % 3 - 1, &o, way == 1 ? fits : exact); else ok = lora_track((int32_t)sfd + 9 * SYM / 4, (int)lrint(off), &o, &err, NULL) && lora_repair(&o, lora_always, fits);
                if (ok && memcmp(o.p, p[0], 8) && memcmp(o.p, p[1], 8)) { wrong[way]++; continue; }
                if (ok && (way & 1) && fabs(o.sfd - sfd) > 60 && fabs(o.sfd - sfd - 4e-3 * 1.25e6 * 13) > 60) { wrong[way]++; continue; }        // 3 chips
                found[way] += ok; if (ok && way < 2) beside[way] += abs(o.cfo16 - (int)lrint(off)) > 5;      // half a tone step is 8: from there on lora_track() settles a whole step beside it, and so would the trim
            }
        }
        // Number not known: only 6 bits are left to check, a few wrong ones get through, and the receiver asks for 12 more packets that fit. Number known: 14 bits.
        const bool good = wrong[1] <= TRIES / 50 && !wrong[3] && (lvl > 2 || (found[1] >= TRIES * 9 / 10 && found[3] >= TRIES * 9 / 10)) && found[1] >= found[2] * 8 / 10 && found[3] >= found[2] * 8 / 10 && beside[0] + beside[1] <= (lvl < 2 ? 0 : TRIES / 100); bad += !good;
        printf("%s seek8266: mirror %d, signal %+5.1f dB to the noise: first search %3d %%, search again %3d %% (wrong %d), at the old place %3d %% (wrong %d), held %3d %%, frequency not right %d and %d\n", good ? "ok     " : "FAIL   ", m, amp[lvl] ? 20 * log10(amp[lvl] / 7 / sqrt(2)) : -99, found[0] * 100 / TRIES, found[1] * 100 / TRIES, wrong[1], found[3] * 100 / TRIES, wrong[3], found[2] * 100 / TRIES, beside[0], beside[1]);
    }
    return bad != 0;
}
