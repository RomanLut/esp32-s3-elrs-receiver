// SPDX-License-Identifier: GPL-3.0-or-later
// Telemetry of the ESP8266 (firmware-esp8266/downlink.h) on a PC: frames from a flight controller through the pieces to a made-up transmitter, with losses
// in both directions. The transmitter's side does what StubbornReceiver of ExpressLRS 4.0.0 does. The radio path (reply.h) is not in this test.
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define COMBO_RF_LINK
#include "downlink.h"
unsigned elrs_crc14(const uint8_t *d, int n, unsigned crc) {
    for (int i = 0; i < n; i++) { crc ^= (unsigned)d[i] << 6; for (int b = 0; b < 8; b++) crc = crc & 0x2000 ? (crc << 1) ^ 0x2E57 : crc << 1; crc &= 0x3fff; }
    return crc;
}
static int bad; static history_t H; static const unsigned seed = 0x1635;
#define CHECK(x) do { if (!(x)) { bad++; printf("FAILED  line %d: %s\n", __LINE__, #x); } } while (0)
static struct { bool confirm, done; int package, at; uint8_t data[64]; unsigned stats, messages, broken; int last[4]; } R;      // the radio
static void radio_reset(void) { const unsigned m = R.messages, b = R.broken, t = R.stats; memset(&R, 0, sizeof R); R.package = 1; R.stats = t; R.messages = m; R.broken = b; for (int i = 0; i < 4; i++) R.last[i] = -1; }
// Test frames: type 0x40 + kind, then a number that only grows, then bytes that follow from it.
static int make(uint8_t *f, int kind, int number, int size) { uint8_t c[60]; c[0] = 0xC8; c[1] = 0xC8; c[2] = (uint8_t)(number >> 8); c[3] = (uint8_t)number; for (int i = 4; i < size; i++) c[i] = (uint8_t)(number * 7 + i * 13 + kind); return frame_crsf((uint8_t)(0x80 + kind), c, size, f); }
static void radio_message(void) {
    const int n = R.data[1] + 2; uint8_t want[64]; const int kind = R.data[2] - 0x80, number = R.data[5] << 8 | R.data[6];
    if (n < 8 || n > 64 || kind < 0 || kind > 3 || make(want, kind, number, n - 4) != n || memcmp(want, R.data, (size_t)n) || number <= R.last[kind]) { R.broken++; return; }
    R.last[kind] = number; R.messages++;
}
static void radio_takes(int piece, const uint8_t *from, int room);
static void radio_hears(const uint8_t *p, int slot) {
    const unsigned c = elrs_crc14((uint8_t[]){p[0] & 3, p[1], p[2], p[3], p[4], p[5], p[6]}, 7, seed ^ (slot & 255)); CHECK((unsigned)((p[0] >> 2) << 8 | p[7]) == c);
    // A link report carries a piece too, with one byte (OTA_Packet4_s in OTA.h)
    const bool report = (p[0] & 3) == 0; const int piece = p[1] & 127, room = report ? 1 : 5; const uint8_t *from = report ? p + 6 : p + 2;
    if (report) { R.stats++; CHECK(p[2] == 60); } else CHECK((p[0] & 3) == 1);
    radio_takes(piece, from, room);
}
// The same in the Full modes (OTA_Packet8_s): 10 bytes, or the link report and 6 bytes
static void radio_hears_full(const uint8_t *p, int slot) {
    CHECK(full_crc(p, 11, 0x5c3d ^ (slot & 255)) == (unsigned)(p[11] | p[12] << 8)); const bool report = (p[0] & 3) == 0; if (report) { R.stats++; CHECK(p[1] == 60); } else CHECK((p[0] & 3) == 1);
    radio_takes(p[0] >> 3, report ? p + 5 : p + 1, report ? 6 : 10);
}
static void radio_takes(int piece, const uint8_t *from, int room) {
    if (R.done) return;
    bool take = false;
    if (piece == 0 && R.package > 1) take = R.done = true;
    else if (piece == R.package) take = true;
    else if (piece == 1 && R.package > 1) { R.package = 1; R.at = 0; take = true; }
    if (!take) return;
    const int n = 64 - R.at < room ? 64 - R.at : room; memcpy(R.data + R.at, from, (size_t)n); R.at += n; R.package++; R.confirm = !R.confirm;
    if (R.done) { radio_message(); R.package = 1; R.at = 0; R.done = false; memset(R.data, 0, sizeof R.data); }
}
static void hear(int n, int type, int ratio) {
    uint8_t p[8] = {(uint8_t)type}; if (type == 2) { p[1] = 7; p[2] = (uint8_t)n; p[3] = (uint8_t)rp->code; int code = 0; while ((256 >> code) != ratio) code++; p[4] = (uint8_t)(code << 1); p[5] = 0x12; p[6] = 0x35; } else p[6] = R.confirm ? 64 : 0;
    const unsigned c = elrs_crc14(p, 7, seed ^ (type == 2 ? 0 : n & 255)); p[0] |= (uint8_t)((c >> 8) << 2); p[7] = (uint8_t)c; record_frame(&H, p, n, n * 4000ll, seed, 0x12, 0x35, 7, -60, 20, 0);
}
static void relock(int n) { H.valid = 0; H.last_slot = H.rc_slot = H.sync_slot = -1; H.rc_count = 0; H.matched = false; dl_link(); (void)n; }      // as follow()
static bool lose(int percent) { return rand() % 100 < percent; }
static int number[4];
static void controller(int kind, int size) { uint8_t f[64]; const int n = make(f, kind, ++number[kind], size); for (int i = 0; i < n; i++) dl_byte(f[i]); }
// As follow() does it: the reply of a slot is planned before the packet of the slot before it is known.
static void link_run(int from, int slots, int ratio, int lose_up, int lose_down, bool feed) {
    static uint8_t pkt[8], pkt13[13];
    for (int n = from; n < from + slots; n++) {
        if (feed && n % 25 == 0) controller(n / 25 % 4, (int[]){8, 15, 6, 58}[n / 25 % 4]);
        if (H.denom && !(n & (H.denom - 1))) continue;                         // our slot: already sent
        bool reply = false; const int s = n + 1;
        if (H.denom && !(s & (H.denom - 1)) && prepare_stats(&H, s, n * 4000ll + 6000, seed, pkt)) { const int piece = dl_plan(&H, s, n * 4000ll); if (piece >= 0) dl_packet(pkt, piece, s, seed); reply = true; if (rp->nb == 13) full_from_short(pkt, piece >= 0 ? D.piece : NULL, s, 0x5c3d, pkt13); }
        if (reply && !lose(lose_down)) { const bool c = R.confirm; if (rp->nb == 13) radio_hears_full(pkt13, s); else radio_hears(pkt, s); const bool after = R.confirm; R.confirm = c; if (!lose(lose_up)) hear(n, n % 250 == 1 ? 2 : 0, ratio); R.confirm = after; }
        else { if (!lose(lose_up)) hear(n, n % 250 == 1 ? 2 : 0, ratio); }
    }
}
static void start(void) { memset(&D, 0, sizeof D); memset(&H, 0, sizeof H); memset(&R, 0, sizeof R); H.model = 255; memset(number, 0, sizeof number); radio_reset(); relock(0); }
int main(void) {
    // finding frames in the stream: rubbish, a wrong checksum, a frame inside rubbish that looks like a start, all lengths
    uint8_t f[64]; int n;
    start(); for (int i = 0; i < 20000; i++) dl_byte((uint8_t)rand()); D.in_n = 0; memset(D.q, 0, sizeof D.q); D.heard = 0;
    for (int size = 4; size <= 60; size++) { n = make(f, 1, size, size); for (int i = 0; i < n; i++) dl_byte(f[i]); CHECK(D.heard == (unsigned)size - 3 && D.q[0].len == n && !memcmp(D.q[0].f, f, (size_t)n)); }
    D.heard = 0; n = make(f, 2, 5, 20); f[9] ^= 1; for (int i = 0; i < n; i++) dl_byte(f[i]); CHECK(!D.heard); n = make(f, 2, 6, 20); for (int i = 0; i < n; i++) dl_byte(f[i]); for (int i = 0; i < 64; i++) dl_byte(0x55); CHECK(D.heard == 1);
    D.in_n = 0; D.heard = 0; dl_byte(0xC8); dl_byte(12); n = make(f, 2, 7, 20); for (int i = 0; i < n; i++) dl_byte(f[i]); CHECK(D.heard == 1);
    // what does not go to the radio
    start(); { static const uint8_t z[22]; dl_put(f, frame_crsf(0x14, z, 10, f)); dl_put(f, frame_crsf(0x16, z, 22, f)); dl_put(f, frame_crsf(0x28, (const uint8_t[]){0xEC, 0xC8}, 2, f)); dl_put(f, frame_crsf(0x2D, (const uint8_t[]){0xC8, 0xEA, 1}, 3, f)); dl_put(f, frame_crsf(0x2D, (const uint8_t[]){0xEC, 0xC8, 1}, 3, f)); } CHECK(!D.heard);
    // the newest value of a type counts; temperatures have one place per source; more types than places
    start(); { const uint8_t a[3] = {1, 0, 1}, b[3] = {1, 0, 2}, c[3] = {2, 0, 3}; dl_put(f, frame_crsf(0x0D, a, 3, f)); dl_put(f, frame_crsf(0x0D, b, 3, f)); dl_put(f, frame_crsf(0x0D, c, 3, f)); } CHECK(D.replaced == 1 && D.q[0].f[5] == 2 && D.q[1].f[5] == 3 && !D.q[2].len);
    start(); for (int t = 1; t < 40; t++) { const uint8_t a[2] = {0}; if (t != 0x14 && t != 0x16) dl_put(f, frame_crsf((uint8_t)t, a, 2, f)); } for (int k = 0; k < DL_TYPES; k++) CHECK(D.q[k].len && D.q[k].fresh);
    // nothing to say: only link reports
    start(); link_run(1, 3000, 4, 0, 0, false); CHECK(R.stats > 700 && !D.pieces && !R.messages);
    // the shortest frames still take two pieces, the second one empty
    start(); { const uint8_t a[1] = {9}; dl_put(f, frame_crsf(0x21, a, 1, f)); dl_load(0); CHECK(D.len == 5 && dl_parts() == 2); dl_put(f, frame_crsf(0x21, f, 0, f)); D.len = 0; dl_load(0); CHECK(D.len == 4 && dl_parts() == 2); }
    // always something to say: still two link reports per second
    start(); for (int i = 0; i < 80; i++) { if (i == 40) R.stats = 0; link_run(1 + 62 * i, 62, 4, 0, 0, false); for (int k = 0; k < 4; k++) controller(k, 58); }      // 40 times 0.25 s
    CHECK(R.stats >= 18 && R.stats <= 22);
    // the radio is restarted in the middle of a message and the link holds: messages arrive again within 3 s
    start(); link_run(1, 1000, 4, 0, 0, false); controller(3, 58); link_run(1001, 30, 4, 0, 0, false); CHECK(D.state > 2 && !R.messages); radio_reset(); link_run(1031, 750, 4, 0, 0, false); CHECK(R.messages == 1 && !R.broken && D.restarts == 1);
    // a new lock in the middle of a message: it starts again at once with piece 1
    start(); link_run(1, 1000, 4, 0, 0, false); controller(3, 58); link_run(1001, 30, 4, 0, 0, false); CHECK(D.state > 2); relock(0); CHECK(!D.wait && !D.state && D.len); H.rc_slot = 1; H.dl_ack_valid = true; dl_plan(&H, 4, 0); CHECK(dl_plan(&H, 8, 4000) == 1);
    static const int way[][5] = {{4, 0, 0, 1000, 0}, {4, 10, 10, 800, 0}, {4, 40, 40, 100, 0}, {2, 0, 0, 1000, 0}, {2, 30, 30, 500, 0}, {8, 10, 10, 400, 0}, {16, 0, 0, 250, 0}, {16, 20, 20, 100, 0}, {4, 0, 0, 900, 1}, {2, 20, 20, 400, 1}};
    for (int rate = 0; rate < 3; rate += 2) for (unsigned w = 0; w < sizeof way / sizeof *way; w++) {      // 100 Hz Full too, with the packets of 250 Hz in time
        rp = &elrs_rates[rate];
        const int ratio = way[w][0]; start(); srand(w + 1); int at = 1;
        for (int part = 0; part < 10; part++) { link_run(at, 6000, ratio, way[w][1], way[w][2], true); at += 6000; if (way[w][4]) { if (part & 1) relock(at); radio_reset(); } }      // 10 times 24 s; last column: the radio restarts, with and without a new lock
        const bool ok = !R.broken && (int)R.messages >= way[w][3] && R.stats; bad += !ok;
        printf("%s  telemetry%s 1:%d, lost %d %% up, %d %% down%s: %u messages in 240 s, %u wrong, %u of %u pieces confirmed, %u restarts\n", ok ? "ok    " : "FAILED", rate ? ", Full," : "", ratio, way[w][1], way[w][2], way[w][4] ? ", radio restarts" : "", R.messages, R.broken, D.acks, D.pieces, D.restarts);
    }
    if (!bad) printf("ok      ESP8266 telemetry: frames from the flight controller, pieces, confirmation\n");
    return bad != 0;
}
