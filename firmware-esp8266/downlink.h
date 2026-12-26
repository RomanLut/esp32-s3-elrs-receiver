// SPDX-License-Identifier: GPL-3.0-or-later
// Telemetry to the radio: takes CRSF frames from the flight controller and cuts them into pieces of 5 bytes (10 in the Full modes), one per reply (reply.h sends them).
// The transmitter confirms a piece by flipping a bit in its control packets. No hardware here; also builds on a PC (tests/).
#pragma once
#include "telemetry.h"
#include "rcout.h"
enum { DL_TYPES = 12, DL_RESTART = 40, DL_STATS_US = 500000 };      // frames waiting; unconfirmed pieces until the message starts again; us between two link reports
typedef struct { uint8_t len, fresh, f[64]; } dl_frame_t;
static struct {
    dl_frame_t q[DL_TYPES]; uint8_t next, in[64], frame[64], prev; uint8_t piece[10]; int in_n, len, state, missed; int32_t sent_slot; bool wait, demo; int64_t stats_us, demo_us;
    unsigned heard, replaced, pieces, acks, messages, restarts;
} D;
// The newest frame of every type waits here. Speeds, temperatures and cells (0x0C to 0x0E) have one place per source.
static void dl_put(const uint8_t *f, int n) {
    const uint8_t t = f[2]; if (t == 0x14 || t == 0x16) return;                    // our own kind of frames: an echo
    if (t >= 0x28 && t <= 0x96 && (n < 6 || f[3] == 0xEC || f[4] >= 0xEA)) return;     // for the receiver itself, or claims to come from the radio
    int at = -1; D.heard++;
    for (int k = 0; k < DL_TYPES && at < 0; k++) if (D.q[k].len && D.q[k].f[2] == t && (t < 0x0C || t > 0x0E || D.q[k].f[3] == f[3])) at = k;
    for (int k = 0; k < DL_TYPES && at < 0; k++) if (!D.q[k].len) at = k;
    for (int k = 0; k < DL_TYPES && at < 0; k++) if (!D.q[k].fresh) at = k;
    if (at < 0) at = D.next;                                                      // more types than places, all waiting: the one whose turn it is
    D.replaced += D.q[at].fresh; memcpy(D.q[at].f, f, (size_t)n); D.q[at].len = (uint8_t)n; D.q[at].fresh = 1;
}
// One byte from the flight controller. Frame borders come from the length byte and the checksum only; after a bad one the search goes on at the next byte.
static void HOT dl_byte(uint8_t b) {
    D.in[D.in_n++] = b;
    while (D.in_n) {
        const uint8_t a = D.in[0]; const bool start = a == 0xC8 || a == 0xEA || a == 0xEC || a == 0xEE || a == 0x00;
        if (start && D.in_n < 2) return;
        if (start && D.in[1] >= 2 && D.in[1] <= 62) {
            const int n = D.in[1] + 2; if (D.in_n < n) return;
            if (crsf_crc8(D.in + 2, n - 3) == D.in[n - 1]) { dl_put(D.in, n); D.in_n = 0; return; }
        }
        D.in_n--; memmove(D.in, D.in + 1, (size_t)D.in_n);
    }
}
// Made-up values for RUN, without a flight controller. Even messages: battery, moving 7.0 ... 8.4 V. Odd ones: flight mode text.
static void dl_demo(int64_t now) {
    static unsigned count; static const char *const text[] = {"villimikko", "bare ESP32", "no LoRa IC", "bare chip"};
    if (now - D.demo_us < 300000) return;
    const unsigned step = count / 2 % 28; const uint8_t battery[8] = {0, (uint8_t)(70 + (step < 14 ? step : 28 - step)), 0, 0, 0, 0, 0, 77}; const char *s = text[count / 2 % 4]; D.demo_us = now;
    D.len = count++ & 1 ? frame_crsf(0x21, (const uint8_t *)s, (int)strlen(s) + 1, D.frame) : frame_crsf(0x08, battery, 8, D.frame);
}
static void dl_load(int64_t now) {                 // the next message, each type in turn
    if (D.demo) { dl_demo(now); return; }
    for (int k = 0; k < DL_TYPES; k++) {
        const int i = (D.next + k) % DL_TYPES; if (!D.q[i].fresh) continue;
        memcpy(D.frame, D.q[i].f, D.q[i].len); D.len = D.q[i].len; D.q[i].fresh = 0; D.next = (uint8_t)((i + 1) % DL_TYPES); return;
    }
}
// New link: the transmitter may have been restarted, so the message starts again. Slot numbers and times start again too.
static void dl_link(void) { D.wait = false; D.state = D.missed = 0; D.sent_slot = -1; D.stats_us = D.demo_us = -1000000000; }
// Pieces are numbered 1, 2, ... and 0 for the last. The transmitter never takes piece 0 first, so there are always at least two.
static int dl_size(void) { return rp->nb == 13 ? 10 : 5; }
static int dl_parts(void) { const int n = (D.len + dl_size() - 1) / dl_size(); return n < 2 ? 2 : n; }
// What the reply in `slot` carries: the number of a piece, or -1 for the link report.
static int dl_plan(const history_t *h, int32_t slot, int64_t now) {
    // Only a control packet from after our reply tells whether it arrived. Without one (often at telemetry ratio 1:2, where the packet just before a reply is
    // decoded after it) nothing is repeated: the transmitter takes piece 1 twice and flips its bit twice, and we would get out of step.
    if (D.wait && h->rc_slot > D.sent_slot && h->dl_ack_valid) {
        D.wait = false;
        if (h->dl_ack != D.prev) { D.acks++; D.missed = 0; if (++D.state >= dl_parts()) { D.state = D.len = 0; D.messages++; } }
        else if (++D.missed >= DL_RESTART) { D.missed = D.state = 0; D.restarts++; }       // it has forgotten the first pieces: piece 1 is always taken
    }
    if (!D.len) dl_load(now);
    if (D.wait || !D.len || now - D.stats_us >= DL_STATS_US) { D.stats_us = now; return -1; }
    D.prev = h->dl_ack; D.wait = true; D.sent_slot = slot; D.pieces++; return D.state < dl_parts() - 1 ? D.state + 1 : 0;
}
// Turns the link report from prepare_stats() into a data packet with this piece.
static void dl_packet(uint8_t pkt[8], int piece, int32_t slot, unsigned base) {
    const uint8_t confirm = pkt[1] & 128; const int size = dl_size(), at = size * (piece ? piece - 1 : dl_parts() - 1), left = D.len - at;
    memset(D.piece, 0, sizeof D.piece); if (left > 0) memcpy(D.piece, D.frame + at, (size_t)(left < size ? left : size));
    memset(pkt, 0, 8); pkt[0] = 1; pkt[1] = (uint8_t)(piece | confirm); memcpy(pkt + 2, D.piece, 5);        // a Full reply takes all of D.piece
    const unsigned crc = elrs_crc14(pkt, 7, base ^ (slot & 255)); pkt[0] = (uint8_t)(1u | (crc >> 8) << 2); pkt[7] = (uint8_t)crc;
}
