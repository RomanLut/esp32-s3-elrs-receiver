// SPDX-License-Identifier: GPL-3.0-or-later
// The ESP8266 at 500 Hz and 333 Hz Full (firmware-esp8266/lora5.h): packets at the edge of the range, a crystal that is off, wrong packets with a right checksum, the search for a link.
// Signal levels are per sample at 1.25 MS/s, as in slow8266_test.c. An argument (500 or 333) runs only that rate.
#include <stdio.h>
#include <stdlib.h>
#include "../firmware-esp8266/lora7.h"
unsigned elrs_crc14(const uint8_t *d, int n, unsigned crc) {
    for (int i = 0; i < n; i++) { crc ^= (unsigned)d[i] << 6; for (int b = 0; b < 8; b++) crc = crc & 0x2000 ? (crc << 1) ^ 0x2E57 : crc << 1; crc &= 0x3fff; }
    return crc;
}
#include "../firmware-esp8266/telemetry.h"
#include "../firmware-esp8266/channels.h"
#include "air7.h"
enum { LONG = 5200, LEAD = 30, LOOK = 5200 };                  // as in the firmware
static uint32_t rec[LONG]; static double re[LONG], im[LONG];
static bool always(void) { return true; }
static bool never(void) { return false; }
static bool fits(const lora_pkt_t *o) { return o->init == 0x123; }
static bool looks(const lora_pkt_t *o) { return ((o->init ^ 0x123) & ~255) == 0; }       // the first packet of a link: its number is not known
static void packet(uint8_t *p) {
    for (int k = 0; k < L_nb; k++) p[k] = (uint8_t)rand();
    if (L_nb == 13) { const unsigned c = full_crc(p, 11, 0x123); p[11] = (uint8_t)c; p[12] = (uint8_t)(c >> 8); } else { p[0] &= 3; const unsigned c = elrs_crc14(p, 7, 0x123); p[0] |= (c >> 8) << 2; p[7] = (uint8_t)c; }
}
static void clear(void) { memset(re, 0, sizeof re); memset(im, 0, sizeof im); }
static int rate(int hz) {
    static uint16_t part[256]; L_buf = rec; L_keep = NULL; L_part = part; int fail = 0; enum { ALL = 2000 }; L_pack = false;
    lora7_format(5, hz == 333 ? 13 : 8); const int N = hz == 333 ? 1716 : 1125, SHORT = 796, nb = L_nb; const double noise = 70;
    for (int m = 0; m < 2; m++) for (int k = 0; k < 6; k++) {    // the edge of the range, with the timing measured at 250 Hz. Last: the short recording before a reply, 500 Hz only
        const int db[6] = {0, -3, -5, -6, 20, 0}, want[6] = {999, 985, hz == 333 ? 830 : 900, hz == 333 ? 480 : 680, 1000, 995}; int ok[3] = {0}, wrong = 0, sure = 0, done = 0; L_mirror = m; if (k == 5 && hz == 333) break; L_n = k == 5 ? SHORT : N;
        for (int i = 0; i < ALL; i++) {
            uint8_t p[13]; packet(p); clear(); const int c16 = i % 67 - 40; air7(re, im, L_n, p, LEAD * .65 - 16.25 * 32 + .25 * gauss() + (rand() % 5 ? 0 : 3.1), c16 + (rand() % 5 - 2) * .5, noise * pow(10, db[k] / 20.) * sqrt(2)); air_keep(rec, re, im, L_n, noise);
            lora_pkt_t o; int e, drift; if (!lora5_track(LEAD * 13, c16, &o, &e, &drift)) continue;
            const int way = fits(&o) ? 1 : lora_repair(&o, always, fits) ? 2 : 0; if (!way) continue;
            const bool good = !memcmp(o.p, p, L_nb), s = way == 1 ? lora_check(always) : o.sure; ok[way] += good; wrong += !good; sure += !good && s; done += good && s;
        }
        const int r = 1000 * (ok[1] + ok[2]) / ALL, no = r < want[k] || wrong > 4 || sure; fail += no;
        printf("%s fast8266: %d Hz, mirror %d, signal %d dB to the noise%s: %d.%d %% (at once %d, repaired %d of %d, sure %d), wrong %d, wrong and sure %d\n", no ? "FAIL   " : "ok     ", hz, m, db[k], k == 5 ? ", short" : "", r / 10, r % 10, ok[1], ok[2], ALL, done, wrong, sure);
    }
    {   // A crystal that is off: the drift brings the offset back, from up to half a bin
        int bad = 0, worst = 0;
        for (int m = 0; m < 2; m++) for (int off = -7; off < 8; off++) for (int late = 0; late < 4; late++) {
            L_mirror = m; L_n = N; uint8_t p[13]; packet(p); clear(); air7(re, im, N, p, LEAD * .65 - 16.25 * 32 + late, 10 + off, 200); air_keep(rec, re, im, N, 5); int e, drift; lora_pkt_t o;
            if (!lora5_track(LEAD * 13, 10, &o, &e, &drift)) { bad++; continue; } const int d = abs(drift - 16 * off); if (d > worst) worst = d; bad += d > 24;
        }
        fail += bad != 0; printf("%s fast8266: %d Hz, crystal up to %d Hz off: measured to 1/256 bin within %d, %d failed\n", bad ? "FAIL   " : "ok     ", hz, 7 * 812500 / 32 / 16, worst, bad);
    }
    {   // Wrong packets with a right checksum, and symbols broken by interference
        enum { M = 200000 }; int passed = 0, bad = 0, sure = 0, wrong = 0; const int data = lora_symbols(8 * L_nb), all = lora_symbols(12 * L_nb), cr = nb == 8 ? 6 : 8;
        for (int i = 0; i < M; i++) {
            uint8_t p[13], q[13]; uint16_t s[48], w[48]; packet(p); packet(q); encode_li(p, L_nb, s, 5, cr); encode_li(q, L_nb, w, 5, cr); R16.have = R16.max = all; lora_pkt_t o;
            for (int j = 0; j < all; j++) { s[j] = (s[j] - 1) & 31; w[j] = (w[j] - 1) & 31; R16.g[j] = (uint8_t)s[j]; R16.q[j] = 12; }      // below 16: not strong enough to do without the redundancy
            lora7_plain(&o); bad += !fits(&o) || memcmp(o.p, p, L_nb) || !lora_check(never);
            for (int j = 0; j < data; j++) R16.g[j] = (uint8_t)w[j]; lora7_plain(&o); bad += !fits(&o); passed += lora_check(never);
            for (int j = 0; j < data; j++) R16.g[j] = (uint8_t)s[j]; const int k = 1 + i % 4;
            for (int x = 0; x < k; x++) { int j; do j = rand() % all; while (R16.q[j] < 12); R16.g[j] ^= (uint8_t)(1 + rand() % 31); R16.q[j] = (uint8_t)x; }
            if (lora_repair(&o, always, fits) && o.sure) { sure++; wrong += memcmp(o.p, p, L_nb) != 0; }
        }
        const bool no = bad || passed > M / 1000 || wrong || sure < M / 5; fail += no;
        printf("%s fast8266: %d Hz, of %d wrong packets with a right checksum %d passed; repaired and sure %d, %d of them wrong; %d decisions wrong\n", no ? "FAIL   " : "ok     ", hz, M, passed, sure, wrong, bad);
    }
    {   // No time for the redundancy: strong symbols do without it, but not when a part of it was seen and is wrong
        const int data = lora_symbols(8 * L_nb), all = lora_symbols(12 * L_nb); int bad = 0; uint8_t p[13]; uint16_t s[48]; packet(p); encode_li(p, L_nb, s, 5, nb == 8 ? 6 : 8); R16.max = all;
        for (int j = 0; j < all; j++) { R16.g[j] = (uint8_t)((s[j] - 1) & 31); R16.q[j] = 40; }
        R16.have = data; bad += !lora_check(never); R16.have = data + 1; bad += !lora_check(never); R16.g[data] ^= 1; bad += lora_check(never); R16.have = data; bad += !lora_check(never); R16.max = R16.have = data + 1; bad += lora_check(never); R16.g[data] ^= 1; bad += !lora_check(never); R16.max = all; R16.have = data; R16.q[3] = 10; bad += lora_check(never);
        fail += bad != 0; printf("%s fast8266: %d Hz, strong symbols without time for the redundancy: %d decisions wrong\n", bad ? "FAIL   " : "ok     ", hz, bad);
    }
    {   // One or two wrong symbols that look strong, as another transmitter makes them: one never passes the checksum. lora7_check() counts on that
        const int data = lora_symbols(8 * L_nb), M = 2000000; int one = 0, two = 0; uint8_t p[13]; uint16_t s[48]; lora_pkt_t o; packet(p); encode_li(p, L_nb, s, 5, nb == 8 ? 6 : 8);
        for (int j = 0; j < data; j++) for (int x = 1; x < 32; x++) { for (int i = 0; i < data; i++) R16.g[i] = (uint8_t)((s[i] - 1) & 31); R16.g[j] ^= (uint8_t)x; lora7_plain(&o); one += fits(&o) && memcmp(o.p, p, L_nb); }
        for (int i = 0; i < M; i++) { for (int j = 0; j < data; j++) R16.g[j] = (uint8_t)((s[j] - 1) & 31); const int a = rand() % data, b = (a + 1 + rand() % (data - 1)) % data; R16.g[a] ^= (uint8_t)(1 + rand() % 31); R16.g[b] ^= (uint8_t)(1 + rand() % 31); lora7_plain(&o); two += fits(&o) && memcmp(o.p, p, L_nb); }
        fail += one != 0 || two > M / 5000; printf("%s fast8266: %d Hz, one wrong symbol passes the checksum in %d of %d cases, two in %d of %d\n", one || two > M / 5000 ? "FAIL   " : "ok     ", hz, one, data * 31, two, M);
    }
    for (int m = 0; m < 2; m++) for (int k = 0; k < 5; k++) {    // the search: the packet lies anywhere in the recording, and its size is not known
        const int db[5] = {0, -2, -4, -5, -99}, want[2][5] = {{98, 97, 90, 75, 0}, {98, 97, 92, 80, 0}}; enum { TRY = 400 }; int hit[2] = {0}, wrong = 0, beside = 0; L_mirror = m; L_n = LOOK; bool no = false;
        for (int i = 0; i < TRY; i++) {
            uint8_t p[13]; L_nb = nb; packet(p); clear(); const double first = 60 + rand() % 1700; const int c16 = i % 67 - 40; if (db[k] > -50) air7(re, im, LOOK, p, first, c16, 70 * pow(10, db[k] / 20.) * sqrt(2)); air_keep(rec, re, im, LOOK, 70);
            for (int way = 0; way < 2; way++) {
                L_nb = i & 1 ? 8 : 13; int32_t pos = 40; lora_pkt_t o; if (!lora5_find(&pos, way ? c16 + i % 3 - 1 : 0, way, true, &o, always, looks)) continue;
                if (db[k] > -50 && L_nb == nb && !memcmp(o.p, p, nb) && fabs(o.sfd / 20. - first - 14 * 32) < 3) { hit[way]++; beside += abs(o.cfo16 - c16) > 5; } else { wrong++; if (getenv("SHOW")) printf("  wrong: size %d %d, right %d, sfd %.2f, c %d %d way %d\n", L_nb, nb, !memcmp(o.p, p, nb), o.sfd / 20. - first - 14 * 32, o.cfo16, c16, way); }
            }
        }
        L_nb = nb; for (int way = 0; way < 2; way++) no |= hit[way] < TRY * want[way][k] / 100;
        no |= wrong > (db[k] < -3 ? TRY / 20 : TRY / 50) || beside > (k < 2 ? 0 : TRY / 100); fail += no;       // only 6 bits of the checksum count here, so a wrong repair passes now and then; the receiver then finds no second packet
        printf("%s fast8266: %d Hz, mirror %d, signal %d dB to the noise: found %d %% with an unknown frequency, %d %% with a known one, wrong %d of %d, frequency not right %d\n", no ? "FAIL   " : "ok     ", hz, m, db[k], hit[0] * 100 / TRY, hit[1] * 100 / TRY, wrong, 2 * TRY, beside);
    }
    for (int k = 0; k < 4; k++) {                               // the short recordings of the search: which preamble is it?
        const int sfs[4] = {5, 6, 7, 0}; int got[4] = {0}; enum { TRY = 2000 };
        for (int i = 0; i < TRY; i++) {
            uint8_t p[13]; clear(); if (sfs[k]) { lora7_format(sfs[k], 8); packet(p); air7(re, im, 264, p, -(rand() % (12 * (1 << sfs[k]) - 175)), i % 67 - 40, 70 * pow(10, -4 / 20.) * sqrt(2)); } air_keep(rec, re, im, 264, 70); L_n = 262;
            const int r = lora_probe(false); got[r ? r - 4 : 0]++;
        }
        const int right = got[sfs[k] ? sfs[k] - 4 : 0]; const bool no = right < TRY * 9 / 10; fail += no; printf("%s fast8266: preamble of SF%d at -4 dB: %d nothing, %d SF5, %d SF6, %d SF7 of %d\n", no ? "FAIL   " : "ok     ", sfs[k], got[0], got[1], got[2], got[3], TRY);
    }
    return fail;
}
int main(int argc, char **argv) {
    const int only = argc > 1 ? atoi(argv[1]) : 0; int fail = 0; if (only != 333) fail += rate(500); if (only != 500) fail += rate(333); return fail != 0;
}
