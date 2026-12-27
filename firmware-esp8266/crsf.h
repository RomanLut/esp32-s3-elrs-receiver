// SPDX-License-Identifier: GPL-3.0-or-later
// CRSF output for a flight controller, 420000 baud on the TX pin (GPIO1; D1 mini: D8, GPIO15), from the power-on when bound.
// The link is followed with interrupts off, so frames go straight into the UART's 128-byte buffer: 26 bytes per control packet, 14 for the link statistics.
// Channels go out with every control packet that counts (rcout.h) and stop when packets stop: that is the failsafe. The link statistics go on with 0 %.
// Telemetry comes in on the RX pin (GPIO3; D1 mini: D7, GPIO13), same speed, and goes to the radio in its telemetry slots (downlink.h, reply.h), unless telemetry is off.
#pragma once
#include "downlink.h"
#define CRSF_BAUD 420000
enum { CRSF_QUIET = 500000, CRSF_SEARCH = 20000000 };      // us until 0 %; us
static struct {
    bool on, stop, sure, known, hybrid, fresh; uint8_t power; int lock_n, sticks_n, five, five_n, five_wait, five_wait_n; uint16_t chan[CHANNELS]; gate_t gate; link_info_t link;
    int64_t base, now, link_us, lost_us, rc_us, first_us; int stop_at, stops; unsigned frames, links, full, locks, gaps, in_full; uint32_t gap_max;
    int64_t wifi_us; bool wifi_ask;      // when to open the web page (web.h); the radio asked for it
} C;
static uint32_t lock_ms, sure_ms;                        // when the link was found, and confirmed
#ifndef CRSF_PORT                                        // ../firmware-classic brings its own crsf_put() and crsf_listen()
static bool HOT crsf_put(const uint8_t *f, int n) {
    if ((int)((USS(0) >> USTXC) & 0xff) + n > 126) { C.full++; return false; }
    while (n--) USF(0) = *f++;
    return true;
}
#endif
#if (defined(ARDUINO) || defined(CRSF_PORT)) && !defined(BENCH)
static inline void crsf_hear(uint8_t) {}                 // no commands
#else
// BENCH: three lines "STOP" in a row and nothing between them, at 420000 baud, lead back to the commands. Once could also be part of a CRSF frame.
static void crsf_hear(uint8_t b) {
    if (C.chan[4] > 992) { C.stop_at = C.stops = 0; return; }       // never while armed
    if (!C.stop_at && (b == '\n' || b == '\r')) return;
    if (b == "STOP\n"[C.stop_at]) { if (++C.stop_at == 5) { C.stop_at = 0; if (++C.stops == 3) C.stop = true; } }
    else { C.stops = 0; C.stop_at = b == 'S'; }
}
#endif
static void HOT crsf_in(uint8_t b) { crsf_hear(b); dl_byte(b); }
#ifndef CRSF_PORT
// The buffer holds 128 bytes, 3 ms at full speed, and one slot is 4 to 20 ms: call this several times per slot. Long recordings and the replies empty it into `ring` meanwhile.
static void HOT_CALL crsf_listen(void) {
    if (ring_in - ring_out > RING) { ring_out = ring_in - RING; C.in_full++; D.in_n = 0; C.stop_at = C.stops = 0; }       // the oldest bytes are gone, and what was begun before them
    while (ring_out != ring_in) crsf_in(ring[ring_out++ & (RING - 1)]);
#ifdef UIOF
    if (USIR(0) & (1u << UIOF)) { USIC(0) = 1u << UIOF; C.in_full++; D.in_n = 0; C.stop_at = C.stops = 0; }
#endif
    for (int n = USS(0) & 0xff; n > 0; n--) crsf_in((uint8_t)USF(0));
}
#endif
// Every slot, and between two attempts to find the link.
static void HOT_CALL crsf_tick(int64_t us) {
    C.now = C.base + us; crsf_listen();
    if (!C.frames || C.now - C.link_us < 100000) return;
    C.link_us = C.now; link_info_t l = C.link; if (C.now - C.rc_us > CRSF_QUIET) l.lq = 0;       // no channels: no link, whatever else still arrives
    uint8_t f[32]; C.links += crsf_put(f, frame_link(&l, f));
}
// A new lock may be the wrong place in the hop sequence or a transmitter with other settings: nothing goes out before a SYNC packet confirms it.
// fresh: a good packet has set the arm switch since then. Before that a doubtful one, which only moves sticks, would send the arm switch from before the loss.
static void crsf_lock(int n) { C.sure = C.known = C.fresh = false; C.lock_n = n; C.sticks_n = C.five_n = C.five_wait_n = n - 1000; C.five = C.five_wait = -1000; memset(&C.gate, 0, sizeof C.gate); C.gate.last = n; C.gate.asked = n - 1000; C.locks++; }
// Channel 5 of a Full mode, 0 to 1023: the arm switch of the flight controller, whose limit is in the middle for most: 496, twice that (992) in a CRSF frame. The same position?
static bool five_same(int a, int b) { return abs(a - b) <= GATE_JUMP && (a > 496) == (b > 496); }
// A good packet of slot n, already counted by note(). False: a SYNC packet says that this is the wrong place in the hop sequence.
// doubt: the redundancy did not confirm the packet (lora_check, lora_repair), so it may be a wrong one that passes the checksum. It counts only close to the last
// sticks and right after good packets (rcout.h), and never changes switches, the arm switch, the power or the settings of the link.
static bool HOT_CALL crsf_packet(const uint8_t *p, int n, int idx, bool doubt) {
    if ((p[0] & 3) == 2 && doubt) return true;
    if ((p[0] & 3) == 2) {
        if (p[5] != uid4 || ((p[6] ^ uid5) & 0xc0)) return true;
        if (p[1] != idx || p[2] != (n & 255)) return false;
        if (H.matched && H.sync_slot == n) { if (C.hybrid != (p[4] & 1)) C.five = C.five_wait = -1000; C.hybrid = p[4] & 1; if (!C.sure) sure_ms = (uint32_t)(C.now / 1000); C.sure = C.known = true; }          // record_frame() has also checked the rate and the protocol
    }
    const int win = n - C.lock_n >= 63 ? 64 : n - C.lock_n + 1, want = win - (H.denom > 1 ? win / H.denom : 0);
    const uint64_t got = H.valid & (win == 64 ? ~0ull : (1ull << win) - 1); const int lq = want > 0 ? 100 * __builtin_popcountll(got) / want : 0;
    C.link = (link_info_t){H.rssi < 0 ? H.rssi : -1, lq > 100 ? 100 : lq, 0, rp->code, C.power};      // the signal-to-noise ratio is not measured: 0
    // With 16 channels in a Full mode every second packet carries channels 9 to 16. The gate compares sticks, so it sees only the others. A CRSF frame has all 16, so those packets may
    // send one only when the sticks and the arm switch in it are new as well: after a lost link they would be the ones from before.
    const bool full = rp->nb == 13, sixteen = full && C.hybrid, upper = sixteen && (p[0] & 3) == 0 && (full_packet[0] & 64);
    // In a Full mode channel 5, the arm switch, is a channel of its own beside the arm bit that the gate looks at. So a new position waits for a second packet too, one of the next 16 slots.
    const bool has_five = full && (p[0] & 3) == 0 && !(full_packet[0] & 64) && !doubt;      // bit 6: other channels instead
    const int five = full_packet[6] | (full_packet[7] & 3) << 8; bool five_ok = true;
    if (has_five) { five_ok = (n - C.five_n <= 32 && five_same(five, C.five)) || (n - C.five_wait_n <= 16 && five_same(five, C.five_wait)); C.five_wait = five; C.five_wait_n = n; }
    bool pass; if (upper) pass = !doubt && n - C.sticks_n <= 8;
    else {
        gate_t g = C.gate; pass = gate_packet(&g, n, doubt, p);
        if (pass && !five_ok) { memcpy(g.p, C.gate.p, 8); g.have = C.gate.have; g.asked = C.gate.asked; g.jumps++; pass = false; }      // not taken: a doubtful packet is still compared with the last one that was, and has to come soon after that one
        C.gate = g;
    }
    // Packets without channel 5 send the last one: only while that is fresh. After a lost link it would be the arm switch from before.
    if (full && !has_five && n - C.five_n > 32) pass = false;
    if (!pass || !C.known || !H.matched || ((H.model ^ elrs_model) & 63)) return true;      // the SYNC packet tells how switches are packed, and the model (MODEL)
    if (doubt && !C.fresh) return true;
    if (has_five) { C.five = five; C.five_n = n; }
    if (!upper) C.sticks_n = n;
    C.fresh = true; uint16_t c[CHANNELS]; memcpy(c, C.chan, sizeof c); const int power = full ? channels_full(full_packet, C.hybrid, c) : channels_unpack(p, (uint8_t)n, C.hybrid, c); memcpy(C.chan, c, (doubt ? 4 : CHANNELS) * sizeof *c);
    if (power >= 0 && !doubt) C.power = C.link.power = (uint8_t)power;
    uint8_t f[32]; if (!crsf_put(f, frame_channels(C.chan, &C.link, sixteen, f))) return true;
    if (!C.frames++) C.first_us = C.now; else { const uint32_t d = (uint32_t)((C.now - C.rc_us) / 1000); if (d > C.gap_max) C.gap_max = d; C.gaps += d > 100; }
    C.rc_us = C.now; return true;
}
