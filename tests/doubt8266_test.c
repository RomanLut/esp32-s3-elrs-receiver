// SPDX-License-Identifier: GPL-3.0-or-later
// The ESP8266 decoder: does the redundancy tell a wrong packet with a right checksum from a good one? Such packets come at the edge of the range (measured: 1 in 25000).
#include <stdio.h>
#include <stdlib.h>
#include "../firmware-esp8266/lora8266.h"
unsigned elrs_crc14(const uint8_t *d, int n, unsigned crc) {
    for (int i = 0; i < n; i++) { crc ^= (unsigned)d[i] << 6; for (int b = 0; b < 8; b++) crc = crc & 0x2000 ? (crc << 1) ^ 0x2E57 : crc << 1; crc &= 0x3fff; }
    return crc;
}
#include "../firmware-esp8266/telemetry.h"
static void packet(uint8_t *p) { for (int k = 0; k < 8; k++) p[k] = (uint8_t)rand(); p[0] &= 3; const unsigned c = elrs_crc14(p, 7, 0x1200); p[0] |= (c >> 8) << 2; p[7] = (uint8_t)c; }
static bool never(void) { return false; }
static bool exact(const lora_pkt_t *o) { return o->init == 0x1200; }
int main(void) {
    enum { N = 200000 }; int bad = 0, passed = 0, sure = 0, wrong_sure = 0, unsure = 0;
    for (int i = 0; i < N; i++) {
        uint8_t p[8], other[8], s[22], w[22]; packet(p); packet(other); encode_li_any(p, s, 6, 8); encode_li_any(other, w, 6, 8); for (int j = 0; j < 22; j++) { s[j] = (s[j] - 1) & 63; w[j] = (w[j] - 1) & 63; } R16.have = 16;      // the fixed chirps carry 1, the decoder measures from there
        lora_pkt_t o;
        for (int j = 0; j < 16; j++) { R16.g[j] = s[j]; R16.q[j] = 200; }
        lora_bits(R16.g, 11, &o); bad += !exact(&o) || memcmp(o.p, p, 8) || !lora_check(never);              // a good one
        for (int k = 0; k < 2; k++) R16.g[11 + (i + 3 * k) % 5] ^= (uint8_t)(1 + rand() % 63);
        bad += !lora_check(never);   // with two broken symbols in the redundancy
        for (int j = 0; j < 11; j++) R16.g[j] = w[j];
        for (int j = 11; j < 16; j++) R16.g[j] = s[j];              // a right checksum, but the redundancy of another packet
        lora_bits(R16.g, 11, &o); bad += !exact(&o); passed += lora_check(never);
        R16.have = 13; for (int j = 0; j < 11; j++) R16.g[j] = s[j]; bad += lora_check(never); R16.have = 16;     // no time for more than two symbols: never sure
        for (int j = 0; j < 16; j++) { R16.g[j] = s[j]; R16.q[j] = 200; } const int k = 1 + i % 5;                // repaired: k symbols broken, the weakest ones
        for (int x = 0; x < k; x++) { int j; do j = rand() % 16; while (R16.q[j] < 200); R16.g[j] ^= (uint8_t)(1 + rand() % 63); R16.q[j] = (uint8_t)(20 + x); }
        if (lora_repair(&o, never, exact)) { if (o.sure) { sure++; wrong_sure += memcmp(o.p, p, 8) != 0; } else unsure++; bad += k > 3 && o.sure && !memcmp(o.p, p, 8) && o.fixed > 3; }
    }
    if (bad) printf("        %d decisions wrong\n", bad);
    bad += (passed > N / 8000) + wrong_sure + (sure < N / 3) + !unsure;               // expected by chance: N / 26000
    printf("%s doubt8266: of %d wrong packets with a right checksum %d passed; repaired and sure %d, %d of them wrong; repaired and doubtful %d\n", bad ? "FAIL   " : "ok     ", N, passed, sure, wrong_sure, unsure);
    return bad != 0;
}
