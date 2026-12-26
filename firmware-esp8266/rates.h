// SPDX-License-Identifier: GPL-3.0-or-later
// Packet rates (ExpressLRS 4.0, 2.4 GHz LoRa, 812.5 kHz, long interleaver): all that use LoRa. The receiver finds out by itself which one the radio uses.
// Missing: the F and D rates (FLRC: wider than the 1.25 MHz that are sampled).
#pragma once
typedef struct {
    int us, hz, code;            // packet interval, rate, rate number in SYNC packets
    int sf, nb, preamble;        // spreading factor, bytes in a packet (13: Full), preamble symbols
    int cr;                      // coding 4/cr
    int hop;                     // slots on one channel
    int launch;                  // a reply starts this long before the slot's uplink SFD would: max(200, interval - 2 * packet time) us after the end of the previous slot's packet
} elrs_rate_t;
enum { RATES = 6 };
static const elrs_rate_t elrs_rates[RATES] = {
    { 4000, 250, 27, 6,  8, 14, 8, 4,  1732},
    { 6666, 150, 24, 7,  8, 12, 8, 4,  2801},
    {10000, 100, 23, 7, 13, 12, 8, 4,  4400},      // 100 Hz Full
    {20000,  50, 21, 8,  8, 12, 8, 2, 13413},
    { 2000, 500, 29, 5,  8, 12, 6, 4,   844},
    { 3003, 333, 28, 5, 13, 12, 8, 4,   980},      // 333 Hz Full
};
// The rate with the same preamble and the other packet size, or k itself.
static inline int rate_twin(int k) { return k == 1 || k == 2 ? 3 - k : k > 3 ? 9 - k : k; }
static const elrs_rate_t *volatile rp = &elrs_rates[0];
