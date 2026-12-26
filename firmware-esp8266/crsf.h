// SPDX-License-Identifier: GPL-3.0-or-later
// CRSF output for a flight controller, 420000 baud on the TX pin (GPIO1), from the power-on when bound.
// The link is followed with interrupts off, so frames go straight into the UART's 128-byte buffer: 26 bytes per control packet, 14 for the link statistics.
// Channels go out with every control packet that counts (rcout.h) and stop when packets stop: that is the failsafe. The link statistics go on with 0 %.
// Telemetry comes in on the RX pin (GPIO3), same speed, and goes to the radio in its telemetry slots (downlink.h, reply.h), unless TLM OFF.
#pragma once
#include "downlink.h"
#define CRSF_BAUD 420000
enum { CRSF_LOST = 500, CRSF_QUIET = 500000, CRSF_SEARCH = 20000000 };      // slots without a packet until the link is searched again; us until 0 %; us
static struct {
    bool on, stop, sure, known, hybrid, fresh; uint8_t power; int lock_n; uint16_t chan[CHANNELS]; gate_t gate; link_info_t link;
    int64_t base, now, link_us, lost_us, rc_us, first_us; int stop_at, stops; unsigned frames, links, full, locks, gaps, in_full; uint32_t gap_max;
} C;
static bool crsf_put(const uint8_t *f, int n) {
    if ((int)((USS(0) >> USTXC) & 0xff) + n > 126) { C.full++; return false; }
    while (n--) USF(0) = *f++;
    return true;
}
// Three lines "STOP" in a row and nothing between them, at 420000 baud, lead back to the commands. Once could also be part of a CRSF frame.
static void crsf_hear(uint8_t b) {
    if (C.chan[4] > 992) { C.stop_at = C.stops = 0; return; }       // never while armed
    if (!C.stop_at && (b == '\n' || b == '\r')) return;
    if (b == "STOP\n"[C.stop_at]) { if (++C.stop_at == 5) { C.stop_at = 0; if (++C.stops == 3) C.stop = true; } }
    else { C.stops = 0; C.stop_at = b == 'S'; }
}
static void crsf_in(uint8_t b) { crsf_hear(b); dl_byte(b); }
// The buffer holds 128 bytes, 3 ms at full speed, and one slot is 4 ms: call this several times per slot.
static void crsf_listen(void) {
#ifdef UIOF
    if (USIR(0) & (1u << UIOF)) { USIC(0) = 1u << UIOF; C.in_full++; }
#endif
    for (int n = USS(0) & 0xff; n > 0; n--) crsf_in((uint8_t)USF(0));
}
// Every slot, and between two attempts to find the link.
static void crsf_tick(int64_t us) {
    C.now = C.base + us; crsf_listen();
    if (!C.frames || C.now - C.link_us < 100000) return;
    C.link_us = C.now; link_info_t l = C.link; if (C.now - C.rc_us > CRSF_QUIET) l.lq = 0;       // no channels: no link, whatever else still arrives
    uint8_t f[32]; C.links += crsf_put(f, frame_link(&l, f));
}
// A new lock may be the wrong place in the hop sequence or a transmitter with other settings: nothing goes out before a SYNC packet confirms it.
// fresh: a good packet has set the arm switch since then. Before that a doubtful one, which only moves sticks, would send the arm switch from before the loss.
static void crsf_lock(int n) { C.sure = C.known = C.fresh = false; C.lock_n = n; memset(&C.gate, 0, sizeof C.gate); C.gate.last = n; C.gate.asked = n - 1000; C.locks++; }
// A good packet of slot n, already counted by note(). False: a SYNC packet says that this is the wrong place in the hop sequence.
// doubt: the redundancy did not confirm the packet (lora_check, lora_repair), so it may be a wrong one that passes the checksum. It counts only close to the last
// sticks and right after good packets (rcout.h), and never changes switches, the arm switch, the power or the settings of the link.
static bool crsf_packet(const uint8_t *p, int n, int idx, bool doubt) {
    if ((p[0] & 3) == 2 && doubt) return true;
    if ((p[0] & 3) == 2) {
        if (p[5] != uid4 || ((p[6] ^ uid5) & 0xc0)) return true;
        if (p[1] != idx || p[2] != (n & 255)) return false;
        if (H.matched && H.sync_slot == n) { C.hybrid = p[4] & 1; C.sure = C.known = true; }          // record_frame() has also checked the rate and the protocol
    }
    const int win = n - C.lock_n >= 63 ? 64 : n - C.lock_n + 1, want = win - (H.denom > 1 ? win / H.denom : 0);
    const uint64_t got = H.valid & (win == 64 ? ~0ull : (1ull << win) - 1); const int lq = want > 0 ? 100 * __builtin_popcountll(got) / want : 0;
    C.link = (link_info_t){H.rssi < 0 ? H.rssi : -1, lq > 100 ? 100 : lq, 0, rp->code, C.power};      // the signal-to-noise ratio is not measured: 0
    if (!gate_packet(&C.gate, n, doubt, p) || !C.known || !H.matched || ((H.model ^ elrs_model) & 63)) return true;      // the SYNC packet tells how switches are packed, and the model (MODEL)
    if (doubt && !C.fresh) return true;
    C.fresh = true; uint16_t c[CHANNELS]; memcpy(c, C.chan, sizeof c); const int power = channels_unpack(p, (uint8_t)n, C.hybrid, c); memcpy(C.chan, c, (doubt ? 4 : CHANNELS) * sizeof *c);
    if (power >= 0 && !doubt) C.power = C.link.power = (uint8_t)power;
    uint8_t f[32]; if (!crsf_put(f, frame_channels(C.chan, &C.link, f))) return true;
    if (!C.frames++) C.first_us = C.now; else { const uint32_t d = (uint32_t)((C.now - C.rc_us) / 1000); if (d > C.gap_max) C.gap_max = d; C.gaps += d > 100; }
    C.rc_us = C.now; return true;
}
