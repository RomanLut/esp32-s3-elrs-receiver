// SPDX-License-Identifier: GPL-3.0-or-later
// The ESP8266 at 150 Hz, 100 Hz Full and 50 Hz (firmware-esp8266/lora7.h): packets at the edge of the range, a crystal that is off, wrong packets with a right checksum, the search
// for a link, and the Full packets. Signal levels are per sample at 1.25 MS/s, as in weak8266_test.c. Compared to 250 Hz, the same share of packets needs 3 dB less at 150 Hz and
// 6 dB less at 50 Hz. An argument (150, 100 or 50) runs only that rate.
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
enum { LONG = 7600, LEAD = 30 };                                // as in the firmware
static uint32_t rec[LONG]; static double re[LONG], im[LONG]; static int hz;
static bool always(void) { return true; }
static bool never(void) { return false; }
static bool fits(const lora_pkt_t *o) { return o->init == 0x123; }
static void packet(uint8_t *p) {
    for (int k = 0; k < L_nb; k++) p[k] = (uint8_t)rand();
    if (L_nb == 13) { const unsigned c = full_crc(p, 11, 0x123); p[11] = (uint8_t)c; p[12] = (uint8_t)(c >> 8); } else { p[0] &= 3; const unsigned c = elrs_crc14(p, 7, 0x123); p[0] |= (c >> 8) << 2; p[7] = (uint8_t)c; }
}
static void clear(void) { memset(re, 0, sizeof re); memset(im, 0, sizeof im); }
static int rate(int which, bool first) {                          // first: only the test of the first packet
    static uint32_t keep[1300], work[1300]; static uint16_t part[1280]; L_buf = rec; L_keep = keep; L7_work = (int32_t *)work; L_part = part; hz = which; int fail = 0; enum { ALL = 1000 };
    lora7_format(hz == 50 ? 8 : 7, hz == 100 ? 13 : 8); const int N = hz == 150 ? 4050 : hz == 100 ? 5825 : 7250, C = 1 << L_sf, look = hz == 50 ? 7600 : 5200, deeper = hz == 50 ? 3 : 0;
    const bool packed = hz != 150; const double noise = packed ? 7 : 70;
    if (first) for (int k = 0; k < 3; k++) {    // the first packet: the search can be more than half a bin off, and lora7_track() then settles a whole bin beside the offset. lora7_settle() has to find that
        const int db[3] = {0, -8 - deeper, -10 - deeper}; int bad = 0, lost = 0, before = 0, all = 0; L_pack = true; L_n = N;
        for (int i = 0; i < 1160; i++) {
            L_mirror = i & 1; const int off = i / 2 % 29 - 14, c16 = i % 97 - 60; uint8_t p[13]; packet(p); clear(); air7(re, im, N, p, LEAD * .65 - 12 * C + 2 + rand() % 3, c16 + off, 7 * pow(10, db[k] / 20.) * sqrt(2)); air_keep(rec, re, im, N, 7);
            int e, drift; lora_pkt_t o; if (!lora7_track(LEAD * 13, c16, &o, &e, &drift, 448) || !drift) { lost++; continue; }
            o.sfd = LEAD * 13 + 2 * L_SYM - e * CHIP / 16; o.cfo16 = c16 + ((drift + 8) >> 4); all++; before += abs(o.cfo16 - c16 - off) > 5; lora7_settle(&o); bad += abs(o.cfo16 - c16 - off) > 5;
        }
        const bool no = bad > (k ? all / 50 : 0) || lost > all; fail += no; printf("%s slow8266: %d Hz, signal %d dB to the noise, first packet up to %d Hz off: beside the frequency %d of %d, without another look %d (not measured %d)\n", no ? "FAIL   " : "ok     ", hz, db[k], 14 * 812500 / C / 16, bad, all, before, lost);
    }
    if (first) return fail;
    for (int m = 0; m < 2; m++) for (int k = 0; k < 5; k++) {    // the edge of the range, with the timing measured at 250 Hz: a third of a chip, one in five 3 chips late. Last: strong, clipped
        const int db[5] = {0, -9 - deeper, -11 - deeper, -12 - deeper, 20}, want[5] = {1000, 990, hz == 100 ? 920 : 935, hz == 100 ? 640 : hz == 50 ? 700 : 810, 1000}; int ok[4] = {0}, wrong = 0, sure = 0; L_mirror = m; L_n = N; L_pack = packed;
        for (int i = 0; i < ALL; i++) {
            uint8_t p[13]; packet(p); clear(); const int c16 = i % 97 - 60; air7(re, im, N, p, LEAD * .65 - 12 * C + .25 * gauss() + (rand() % 5 ? 0 : 3.1), c16 + (rand() % 5 - 2) * .5, noise * pow(10, db[k] / 20.) * sqrt(2)); air_keep(rec, re, im, N, noise);
            lora_pkt_t o; int e, drift; if (!lora7_track(LEAD * 13, c16, &o, &e, &drift, 448)) continue;
            const int way = fits(&o) ? 1 : lora_repair(&o, always, fits) ? 2 : lora_soft(&o, fits) ? 3 : 0; if (!way) continue;
            const bool good = !memcmp(o.p, p, L_nb); ok[way] += good; wrong += !good; sure += !good && way > 1 && o.sure; fail += way == 3 && o.sure;
        }
        const int r = 1000 * (ok[1] + ok[2] + ok[3]) / ALL, no = r < want[k] || wrong > 2 || sure; fail += no;
        printf("%s slow8266: %d Hz, mirror %d, signal %d dB to the noise: %d.%d %% (at once %d, repaired %d, second try %d of %d), wrong %d, wrong and sure %d\n", no ? "FAIL   " : "ok     ", hz, m, db[k], r / 10, r % 10, ok[1], ok[2], ok[3], ALL, wrong, sure);
    }
    {   // A crystal that is off: the drift that lora7_track() measures brings the offset back, from up to half a bin
        int bad = 0, worst = 0; L_pack = packed;
        for (int m = 0; m < 2; m++) for (int off = -7; off < 8; off++) for (int late = 0; late < 4; late++) {
            L_mirror = m; L_n = N; uint8_t p[13]; packet(p); clear(); air7(re, im, N, p, LEAD * .65 - 12 * C + late, 20 + off, packed ? 90 : 200); air_keep(rec, re, im, N, packed ? 2 : 5); int e, drift; lora_pkt_t o;
            if (!lora7_track(LEAD * 13, 20, &o, &e, &drift, 448)) { bad++; continue; } const int d = abs(drift - 16 * off); if (d > worst) worst = d; bad += d > 24;
        }
        fail += bad != 0; printf("%s slow8266: %d Hz, crystal up to %d Hz off: measured to 1/256 bin within %d, %d failed\n", bad ? "FAIL   " : "ok     ", hz, 7 * 812500 / C / 16, worst, bad);
    }
    {   // Wrong packets with a right checksum, and symbols broken by interference
        enum { M = 200000 }; int passed = 0, bad = 0, sure = 0, wrong = 0; const int data = lora_symbols(8 * L_nb), all = lora_symbols(12 * L_nb), mask = C - 1;
        for (int i = 0; i < M; i++) {
            uint8_t p[13], q[13]; uint16_t s[34], w[34]; packet(p); packet(q); encode_li(p, L_nb, s, L_sf, 8); encode_li(q, L_nb, w, L_sf, 8); R16.have = all; lora_pkt_t o;
            for (int j = 0; j < all; j++) { s[j] = (uint16_t)((s[j] - 1) & mask) >> (j < 8 ? 2 : 0); w[j] = (uint16_t)((w[j] - 1) & mask) >> (j < 8 ? 2 : 0); }
            for (int j = 0; j < all; j++) { R16.g[j] = (uint8_t)s[j]; R16.q[j] = 100; }
            lora7_plain(&o); bad += !fits(&o) || memcmp(o.p, p, L_nb) || !lora_check(never);
            for (int j = 0; j < data; j++) R16.g[j] = (uint8_t)w[j]; lora7_plain(&o); bad += !fits(&o); passed += lora_check(never);
            for (int j = 0; j < data; j++) R16.g[j] = (uint8_t)s[j]; const int k = 1 + i % 4;
            for (int x = 0; x < k; x++) { int j; do j = rand() % all; while (R16.q[j] < 100); R16.g[j] ^= (uint8_t)(1 + rand() % (j < 8 ? C / 4 - 1 : C - 1)); R16.q[j] = (uint8_t)x; }
            if (lora_repair(&o, always, fits) && o.sure) { sure++; wrong += memcmp(o.p, p, L_nb) != 0; }
        }
        const bool no = bad || passed > M / 5000 || wrong || sure < M / 4; fail += no;
        printf("%s slow8266: %d Hz, of %d wrong packets with a right checksum %d passed; repaired and sure %d, %d of them wrong; %d decisions wrong\n", no ? "FAIL   " : "ok     ", hz, M, passed, sure, wrong, bad);
    }
    L_pack = true; if (hz != 100) for (int m = 0; m < 2; m++) for (int k = 0; k < 5; k++) {    // the search: the preamble starts somewhere early in the recording. 100 Hz Full has the same preamble as 150 Hz
        const int db[5] = {0, -8 - deeper, -10 - deeper, -11 - deeper, -99}, want[3][5] = {{99, 97, 85, 75, 0}, {99, 97, 85, 75, 0}, {99, 93, 80, 0, 0}}; enum { TRY = 200 }; int hit[3] = {0}, wrong = 0; L_mirror = m; L_n = look; bool no = false;
        for (int i = 0; i < TRY; i++) {
            uint8_t p[13]; packet(p); clear(); const double first = 300 + rand() % 500; const int c16 = i % 97 - 60; if (db[k] > -50) air7(re, im, look, p, first, c16, 7 * pow(10, db[k] / 20.) * sqrt(2)); air_keep(rec, re, im, look, 7);
            for (int way = 0; way < 3; way++) {
                int32_t pos = 40; int c = way ? c16 + i % 3 - 1 : 0; if (way < 2 ? !lora7_seek(&pos, &c, way, false) : !lora7_quick(&pos, c)) continue;
                double x = pos / 20. - first - 14 * C; if (way == 2 && fabs(x) > C / 2) x += x < 0 ? C : -C;      // the receiver takes up to 6 chips, and after lora7_quick() a symbol more or less
                const bool right = db[k] > -50 && fabs(x) < 6; if (right && abs(c - c16) < 12) hit[way]++; else wrong++;
            }
        }
        for (int way = 0; way < 3; way++) no |= hit[way] < TRY * want[way][k] / 100;
        no |= wrong > TRY * 9 / 100; fail += no;
        printf("%s slow8266: %d Hz, mirror %d, signal %d dB to the noise: found %d %% with an unknown frequency, %d %% with a known one, %d %% in a hurry, wrong %d of %d\n", no ? "FAIL   " : "ok     ", hz, m, db[k], hit[0] * 100 / TRY, hit[1] * 100 / TRY, hit[2] * 100 / TRY, wrong, 3 * TRY);
    }
    return fail;
}
static int full(void) {      // 13-byte packets: channels, the short form of each kind of packet, replies
    int bad = 0; enum { M = 20000 };
    for (int i = 0; i < M; i++) {
        const int32_t slot = rand() % 5000; const unsigned seed = 0x1a2b, s16 = 0x5c3d; uint16_t v[8]; for (int k = 0; k < 8; k++) v[k] = (uint16_t)(rand() & 1023);
        const int aux = rand() & 1, arm = rand() & 1, power = rand() % 8, ack = rand() & 1; uint8_t p[13] = {(uint8_t)(ack << 2 | power << 3 | aux << 6 | arm << 7)};
        for (int k = 0; k < 8; k++) for (int b = 0; b < 10; b++) if (v[k] >> b & 1) p[1 + (k * 10 + b) / 8] |= (uint8_t)(1 << (k * 10 + b) % 8);
        uint8_t q[13]; memcpy(q, p, 13); full_to_short(q, slot, seed);
        const unsigned c = elrs_crc14((uint8_t[7]){(uint8_t)(q[0] & 3), q[1], q[2], q[3], q[4], q[5], q[6]}, 7, seed ^ (slot & 255));
        bad += (q[0] & 3) != 0 || (q[0] >> 2 | 0) != c >> 8 || q[7] != (c & 255) || memcmp(q + 1, p + 1, 5) || (q[6] >> 6 & 1) != ack || q[6] >> 7 != arm;
        for (int sixteen = 0; sixteen < 2; sixteen++) {
            uint16_t ch[CHANNELS] = {0}; bad += channels_full(full_packet, sixteen, ch) != power + 1;
            const int low = sixteen && aux ? 8 : 0, high = sixteen ? low + 4 : aux ? 8 : 4; for (int k = 0; k < 4; k++) bad += ch[low + k] != v[k] << 1 || ch[high + k] != v[4 + k] << 1;
            if (!sixteen) bad += ch[13] != (arm ? 1792 : 191);
        }
        uint8_t piece[10]; for (int k = 0; k < 10; k++) piece[k] = (uint8_t)rand();
        const int part = rand() % 32; const uint8_t r[8] = {1, (uint8_t)(part | ack << 7), 1, 2, 3, 4, 5, 0}; uint8_t f[13]; const bool data = i & 1; full_from_short(r, data ? piece : NULL, slot, s16, f);
        bad += (f[0] & 3) != 1 || (f[0] >> 2 & 1) != ack || f[0] >> 3 != part || memcmp(f + 1, data ? piece : r + 2, data ? 10 : 4) || full_crc(f, 11, s16 ^ (slot & 255)) != (unsigned)(f[11] | f[12] << 8);
        uint8_t t[13] = {(uint8_t)(1 | ack << 2 | part << 3)}; full_to_short(t, slot, seed); bad += (t[0] & 3) != 1 || (t[1] & 31) != part || t[1] >> 7 != ack;
    }
    printf("%s slow8266: %d Full packets to channels and to the short form, replies: %d wrong\n", bad ? "FAIL   " : "ok     ", M, bad); return bad != 0;
}
int main(int argc, char **argv) {
    const int only = argc > 1 ? atoi(argv[1]) : 0; int fail = full(); for (int k = 0; k < 6; k++) { const int r[3] = {150, 100, 50}; if (!only || only == r[k % 3]) fail += rate(r[k % 3], k > 2); }
    return fail != 0;
}
