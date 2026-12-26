// CRSF output of the ESP8266 (firmware-esp8266/crsf.h, rcout.h, telemetry.h) on a PC, with made-up packets. The receiver loop itself (follow()) and the
// commands are not in this test.
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define COMBO_RF_LINK
#include "telemetry.h"
unsigned elrs_crc14(const uint8_t *d, int n, unsigned crc) {
    for (int i = 0; i < n; i++) { crc ^= (unsigned)d[i] << 6; for (int b = 0; b < 8; b++) crc = crc & 0x2000 ? (crc << 1) ^ 0x2E57 : crc << 1; crc &= 0x3fff; }
    return crc;
}
static uint8_t out[64], in_q[256], uid4 = 0x12, uid5 = 0x35; static int out_n, tx_used, in_at, in_n, bad; static history_t H; static const unsigned seed = 0x1635;
// The UART registers: writing puts a byte into `out`, reading takes one from `in_q`.
#define USTXC 16
#define USS(u) ((uint32_t)tx_used << USTXC | (uint32_t)(in_n - in_at))
#define USF(u) (*(in_at < in_n ? &in_q[in_at++] : &out[out_n < 64 ? out_n++ : 63]))
enum { RING = 512 }; static uint8_t ring[RING]; static uint32_t ring_in, ring_out;        // what a long recording took from the serial input
#include "crsf.h"
#define CHECK(x) do { if (!(x)) { bad++; printf("FAILED  line %d: %s\n", __LINE__, #x); } } while (0)
static bool frame(int type) { return out_n >= 4 && out[0] == 0xC8 && out[1] == out_n - 2 && out[2] == type && crsf_crc8(out + 2, out_n - 3) == out[out_n - 1]; }
static int chan(int k) { const int bit = 11 * k; uint32_t v = 0; for (int i = 0; i < 3; i++) v |= (uint32_t)out[3 + bit / 8 + i] << 8 * i; return (int)(v >> bit % 8) & 2047; }
static int hop = 7; static bool right, fixed;                                // fixed: the packet needed error correction
// As note() and follow() do with a good packet. True: a channel frame came out.
static bool send(uint8_t *p, int n) {
    const unsigned c = elrs_crc14((uint8_t[]){p[0] & 3, p[1], p[2], p[3], p[4], p[5], p[6]}, 7, seed ^ ((p[0] & 3) == 2 ? 0 : n & 255)); p[0] = (uint8_t)((p[0] & 3) | (c >> 8) << 2); p[7] = (uint8_t)c;
    C.now = n * 4000ll; out_n = 0; if (fixed) record_doubtful(&H, n); else record_frame(&H, p, n, C.now, seed, uid4, uid5, hop, -60, 20, 0); right = crsf_packet(p, n, hop, fixed); return frame(0x16);
}
static bool rc(int n, int a, int b, int c, int d, int sw) {
    uint8_t p[8] = {0}; const uint64_t v = (uint64_t)a | (uint64_t)b << 10 | (uint64_t)c << 20 | (uint64_t)d << 30; for (int i = 0; i < 5; i++) p[1 + i] = (uint8_t)(v >> 8 * i);
    p[6] = (uint8_t)sw; return send(p, n);
}
// A 13-byte packet of a Full mode in 16-channel mode: eight channels at the value v (0 to 1023), 1 to 8 or with upper 9 to 16, and channel 5 (arm) apart.
static bool doubtful; static int full_arm = -1;                                                    // the arm bit; -1: as channel 5
static bool full(int n, bool upper, int v, int arm) {
    uint8_t p[13] = {(uint8_t)(1 << 3 | upper << 6 | (full_arm < 0 ? arm > 512 : full_arm) << 7)}; for (int k = 0; k < 8; k++) { const int x = k == 4 && !upper ? arm : v; for (int b = 0; b < 10; b++) if (x >> b & 1) p[1 + (k * 10 + b) / 8] |= (uint8_t)(1 << (k * 10 + b) % 8); }
    full_to_short(p, n, seed); C.now = n * 10000ll; out_n = 0; record_frame(&H, p, n, C.now, seed, uid4, uid5, hop, -60, 20, 0); (void)crsf_packet(p, n, hop, doubtful); return frame(0x16);
}
static bool centre(int n) { return rc(n, 512, 512, 0, 512, 0); }
static bool sync(int n, int place, int rate, int mode, int model) { uint8_t p[8] = {2, (uint8_t)place, (uint8_t)n, (uint8_t)rate, (uint8_t)mode, uid4, (uint8_t)(uid5 ^ (~model & 63)), 0}; return send(p, n); }
static void relock(int n) { H.valid = 0; H.last_slot = H.rc_slot = H.sync_slot = -1; H.rc_count = 0; H.matched = false; crsf_lock(n); }       // as follow()
enum { RATIO4 = 6 << 1, OFF = 255 };
static void start(int n) { memset(&C, 0, sizeof C); memset(&H, 0, sizeof H); H.model = 255; C.on = true; for (int k = 0; k < CHANNELS; k++) C.chan[k] = 992; relock(n); }
static void running(int n) { start(n - 20); for (int i = n - 19; i < n; i++) if (i & 3) { if (i == n - 10 || (i == n - 9 && !C.known)) (void)sync(i, hop, 27, RATIO4, OFF); else (void)centre(i); } CHECK(C.known && C.sure); }
static void hear(const void *d, int n) { memcpy(in_q, d, (size_t)n); in_at = 0; in_n = n; crsf_tick(C.now); }
int main(void) {
    int n = 100; start(n);
    for (n = 101; n < 113; n++) if (n & 3) CHECK(!centre(n) && right);                                      // nothing before the SYNC packet
    crsf_tick(10000000); CHECK(!out_n);
    sync(113, hop + 1, 27, RATIO4, OFF); CHECK(!right && !C.known);                                         // the wrong place in the hop sequence
    { uint8_t p[8] = {2, (uint8_t)hop, 115, 27, RATIO4, 0x99, uid5, 0}; send(p, 115); CHECK(right && !C.known); }      // a SYNC packet of another UID
    sync(117, hop, 29, RATIO4, OFF); CHECK(!C.known); sync(118, hop, 27, RATIO4 | 16, OFF); CHECK(!C.known);     // another rate, another protocol
    sync(119, hop, 27, RATIO4, OFF); CHECK(C.known && C.sure && !C.hybrid && H.denom == 4);
    CHECK(centre(121)); CHECK(chan(0) == 992 && chan(2) == 172 && chan(4) == 191);
    // 0 -> 172 (988 us), 1023 -> 1811 (2012 us); a stick alone and the arm switch alone wait for a second packet
    CHECK(!rc(122, 512, 1023, 0, 512, 0)); CHECK(rc(123, 512, 1023, 0, 512, 0) && chan(1) == 1811 && chan(4) == 191);
    CHECK(!rc(125, 512, 1023, 0, 512, 128)); CHECK(rc(126, 512, 1023, 0, 512, 128) && chan(4) == 1792);
    // an arm switch seen once, then no control packets for half a second, then SYNC: one packet is not enough
    running(200); CHECK(centre(201)); CHECK(!rc(202, 512, 512, 0, 512, 128)); sync(330, hop, 27, RATIO4, OFF); CHECK(!rc(331, 512, 512, 0, 512, 128)); CHECK(rc(333, 512, 512, 0, 512, 128) && chan(4) == 1792);
    // a wrong or foreign SYNC packet in a running link: the output goes on
    running(350); CHECK(centre(351)); { uint8_t p[8] = {2, 99, 17, 4, 0, 0x99, 0x77, 0}; send(p, 353); CHECK(right && H.matched && C.known && H.rejected_sync); } CHECK(centre(354));
    // a new lock: silent until its own SYNC packet, then the new way of packing switches
    running(400); CHECK(centre(401)); relock(20); for (n = 21; n < 40; n++) if (n & 3) CHECK(!centre(n)); sync(41, hop, 27, RATIO4 | 1, OFF); CHECK(C.known && C.hybrid); CHECK(centre(42));
    // Model Match
    running(500); CHECK(centre(501)); sync(502, hop, 27, RATIO4, 5); CHECK(H.model == 5 && !centre(503)); elrs_model = 6; CHECK(!centre(505)); elrs_model = 5; CHECK(centre(506));
    sync(507, hop, 27, RATIO4, OFF); CHECK(!centre(509)); elrs_model = 255; CHECK(centre(510));
    // link quality: all, half, none; none also when only SYNC packets arrive
    running(600); for (n = 601; n < 700; n++) if (n & 3) (void)centre(n);
    CHECK(C.link.lq == 100); for (; n < 900; n++) if ((n & 3) && (n >> 2 & 1)) (void)centre(n);
    CHECK(C.link.lq >= 45 && C.link.lq <= 55);
    out_n = 0; crsf_tick(C.now + 10000); CHECK(frame(0x14) && out[3] == 60 && out[5] == C.link.lq); out_n = 0; crsf_tick(C.now + 50000); CHECK(!out_n);
    for (n = 901; n < 1100; n += 8) { sync(n, hop, 27, RATIO4, OFF); CHECK(!frame(0x16)); } out_n = 0; crsf_tick(C.now + 200000); CHECK(frame(0x14) && out[5] == 0);
    // after a gap the first packet does not count
    CHECK(!centre(1300)); CHECK(centre(1301));
    // repaired packets: small stick movements only; no switches, no arm switch, no jump, not as the first after a gap, not as agreement for a jump; SYNC without effect
    running(1400); CHECK(centre(1401)); fixed = true; CHECK(rc(1402, 540, 512, 0, 512, 0) && chan(0) > 992); CHECK(!rc(1403, 900, 512, 0, 512, 0) && !rc(1404, 900, 512, 0, 512, 0));
    fixed = false; CHECK(centre(1405)); fixed = true; { const uint16_t a = C.chan[5], b = C.chan[7]; CHECK(rc(1407, 512, 512, 0, 512, 63) && C.chan[5] == a && C.chan[7] == b); } CHECK(!rc(1409, 512, 512, 0, 512, 128) && C.chan[4] == 191 && !H.armed);
    { const unsigned d = H.denom; sync(1410, hop + 1, 27, 0, 5); CHECK(right && H.denom == d && H.model == 255 && H.matched && C.known); } CHECK(!centre(1430));
    fixed = false; (void)centre(1431); CHECK(centre(1433)); fixed = true; CHECK(centre(1434) && C.link.lq > 0); fixed = false;
    // the arm switch from before a loss must not come back: disarmed packets before SYNC, then a repaired one as the first after it
    running(1500); for (n = 1501; n < 1512; n++) if (n & 3) (void)rc(n, 512, 512, 0, 512, 128); CHECK(C.chan[4] == 1792);
    relock(20); CHECK(!centre(21) && !centre(22)); sync(23, hop, 27, RATIO4, OFF); fixed = true; CHECK(!centre(25)); fixed = false; CHECK(centre(26) && chan(4) == 191); fixed = true; CHECK(centre(27) && chan(4) == 191); fixed = false;
    // repaired packets of other kinds are no sticks, and SYNC or data packets alone do not keep the way open for repaired ones
    running(1600); CHECK(centre(1601)); for (int k = 1; k < 4; k++) { uint8_t p[8] = {0}; const uint64_t v = 512ull | 512ull << 10 | 512ull << 30; for (int i = 0; i < 5; i++) p[1 + i] = (uint8_t)(v >> 8 * i); p[0] = (uint8_t)k; fixed = true; CHECK(!send(p, 1601 + k)); fixed = false; }
    running(1700); CHECK(centre(1701)); sync(1703, hop, 27, RATIO4, OFF); sync(1706, hop, 27, RATIO4, OFF); fixed = true; CHECK(!centre(1707)); fixed = false; CHECK(centre(1709));
    // STOP does nothing while armed
    running(1800); for (n = 1801; n < 1812; n++) if (n & 3) (void)rc(n, 512, 512, 0, 512, 128); hear("STOP\nSTOP\nSTOP\n", 15); CHECK(!C.stop); for (; n < 1824; n++) if (n & 3) (void)centre(n); hear("STOP\nSTOP\nSTOP\n", 15); CHECK(C.stop); running(1300); CHECK(centre(1301));
    // 16 channels in a Full mode: every second packet has channels 9 to 16. After a loss none of those may send the sticks and the arm switch from before it
    rp = &elrs_rates[2]; start(20); for (n = 21; n < 30; n++) CHECK(!full(n, n & 1, 700, 1000)); sync(30, hop, 23, RATIO4 | 1, OFF); CHECK(C.known && C.hybrid);
    for (n = 31; n < 40; n++) (void)full(n, n & 1, n & 1 ? 300 : 700, 1000);
    CHECK(full(40, false, 700, 1000) && chan(0) == 1400 && chan(4) == 2000 && chan(8) == 600); CHECK(full(41, true, 301, 0) && chan(0) == 1400 && chan(8) == 602); CHECK(!full(61, true, 302, 0));      // alone they do not keep the output going
    relock(100); sync(101, hop, 23, RATIO4 | 1, OFF); CHECK(!full(102, false, 200, 0)); CHECK(!full(103, true, 303, 0)); CHECK(full(104, false, 200, 0)); CHECK(full(106, false, 200, 0) && chan(0) == 400 && chan(4) == 0); CHECK(full(107, true, 304, 0) && chan(4) == 0 && chan(8) == 608);
    full_arm = 0; CHECK(!full(108, false, 200, 1000)); CHECK(full(110, false, 200, 0) && chan(4) == 0); CHECK(!full(112, false, 200, 1000)); CHECK(full(114, false, 200, 1000) && chan(4) == 2000);       // channel 5 alone, without the arm bit, waits for a second packet too
    CHECK(!full(116, false, 200, 490) && !full(118, false, 200, 500)); CHECK(full(120, false, 200, 505) && chan(4) == 1010); CHECK(!full(122, false, 200, 490)); CHECK(full(124, false, 200, 490) && chan(4) == 980);      // a small step over the middle too
    CHECK(!full(126, false, 200, 1000)); for (n = 128; n < 146; n += 2) CHECK(full(n, false, 200, 490)); CHECK(!full(146, false, 200, 1000)); CHECK(full(148, false, 200, 490) && chan(4) == 980);      // an old wish does not count
    CHECK(!full(150, false, 210, 1000)); doubtful = true; CHECK(full(151, false, 205, 1000) && chan(0) == 410 && chan(4) == 980); doubtful = false; CHECK(full(152, false, 200, 1000) && chan(4) == 2000); full_arm = -1;
    // 12 channels: every packet has the sticks, every second one channels 9 to 12 instead of 5 to 8. After a loss none of those may send the arm switch from before it
    start(200); sync(201, hop, 23, RATIO4, OFF); CHECK(C.known && !C.hybrid); full_arm = 1; for (n = 202; n < 212; n++) (void)full(n, false, 300, 1000); CHECK(full(212, true, 300, 0) && chan(4) == 2000);
    relock(300); sync(301, hop, 23, RATIO4, OFF); full_arm = 0; for (n = 302; n < 320; n++) CHECK(!full(n, true, 300, 0)); CHECK(!full(320, false, 300, 0)); CHECK(full(321, false, 300, 0) && chan(4) == 0); CHECK(full(322, true, 300, 0) && chan(4) == 0);
    for (n = 323; n < 354; n++) CHECK(full(n, true, 300, 0));
    CHECK(!full(354, true, 300, 0)); CHECK(!full(355, false, 300, 0)); CHECK(!full(356, true, 300, 0)); CHECK(full(357, false, 300, 0) && full(358, true, 300, 0));      // and not for long without a packet that has it; then two of those are needed again
    for (n = 359; n < 366; n++) sync(n, hop, 23, RATIO4, OFF);
    CHECK(!full(366, false, 300, 1000)); doubtful = true; CHECK(!full(367, false, 300, 1000)); doubtful = false; full_arm = -1;      // a packet that was not taken does not open the way for a doubtful one
    rp = &elrs_rates[0]; start(1200); running(1300);
    // full buffer: whole frame dropped and not counted
    { const unsigned f = C.frames; const int64_t t = C.rc_us; tx_used = 110; CHECK(!centre(1302) && !out_n && C.full == 1 && C.frames == f && C.rc_us == t); tx_used = 0; }
    // STOP three times without anything between; not once inside a good CRSF frame (GPS)
    static const uint8_t gps[] = {0xC8, 0x11, 0x02, 0x0A, 0x53, 0x54, 0x4F, 0x50, 0x0A, 0, 0, 0, 0, 0, 0, 0x03, 0xE8, 0x0A, 0xA4};
    CHECK(crsf_crc8(gps + 2, 16) == gps[18]); for (int i = 0; i < 9; i++) hear(gps, sizeof gps);
    CHECK(!C.stop); hear("STOP\nSTOP\nxSTOP\n", 16); CHECK(!C.stop); hear("\nSTOP\r\n", 7); CHECK(!C.stop); hear("x\nST", 4); hear("OP\n\nSTOP\nSTOP\n", 14); CHECK(C.stop);
    if (!bad) printf("ok      ESP8266 CRSF output: SYNC, failsafe, link quality, filter, Model Match, STOP\n");
    return bad != 0;
}
