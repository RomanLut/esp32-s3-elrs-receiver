// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#ifndef HOT
#define HOT                                             // on the chip: in the fast memory
#define HOT_CALL HOT                                    // and never merged into the caller, which is in the flash
#endif
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
unsigned elrs_crc14(const uint8_t *d, int n, unsigned init);
#include "rates.h"
static uint8_t elrs_model = 255;        // our model number for Model Match, 255 = off
// A link report carries a piece of telemetry too. Number 0 would be the last piece: the radio would end a half-sent message there and pass it on cut short.
// This number is never the expected one (at most 13 pieces), so the radio ignores it. 127 would mean resync.
#define STATS_INDEX 126u
#define UL_RESYNC 14u   /* ELRS_MSP_MAX_PACKAGES: 65-byte buffer / 5 bytes + 1 */

// The symbols of a packet with 8 or 13 bytes and the long interleaver: values from 0 on. From SF7 on the first 8 symbols carry two bits less.
// Bit planes and the wrap at the end follow ext/LoRa-Long-Interleaver/src/lora_li.
static int encode_li(const uint8_t *bytes, int nb, uint16_t *bins, int sf, int cr) {
    uint32_t plane[8] = {0}; uint8_t w = 255; const int nib = 2 * nb, total = nib * cr, n = sf < 7 ? (total + sf - 1) / sf : (total + 16 + sf - 1) / sf;
    for (int j = 0; j < nb; j++) {
        const unsigned b = bytes[j] ^ w;
        w = (uint8_t)(w << 1 | (((w >> 7) ^ (w >> 5) ^ (w >> 4) ^ (w >> 3)) & 1));
        for (int k = 0; k < 4; k++) plane[k] |= (uint32_t)(((b >> k) & 1) | ((b >> (k + 3)) & 2)) << (2 * j);
    }
    plane[4] = plane[0] ^ plane[1] ^ plane[2]; plane[5] = plane[1] ^ plane[2] ^ plane[3];
    plane[6] = plane[0] ^ plane[1] ^ plane[3]; plane[7] = plane[0] ^ plane[2] ^ plane[3];
    int row = 0, col = 0;                                        // no divisions: they are slow on the ESP8266, and the reply has to be ready between two packets
    for (int j = 0; j < n; j++) {
        unsigned g = 0; const int v = sf >= 7 && j < 8 ? sf - 2 : sf;
        for (int k = 0; k < v; k++) { g |= ((plane[row] >> col) & 1) << k; if (++col == nib) { col = 0; if (++row == cr) { row = 0; col = 1; } } }
        if (v < sf) g = g << 2 | (unsigned)(__builtin_popcount(g) & 1) << 1;
        g ^= g >> 1; g ^= g >> 2; g ^= g >> 4; bins[j] = (uint16_t)((g + 1) & ((1u << sf) - 1));
    }
    return n;
}
static int encode_li_any(const uint8_t bytes[8], uint8_t *bins, int sf, int cr) {       // 8 bytes, up to SF7
    uint16_t v[32]; const int n = encode_li(bytes, 8, v, sf, cr); for (int j = 0; j < n; j++) bins[j] = (uint8_t)v[j]; return n;
}

// 13-byte packets of the Full modes. Received ones are rewritten as the 8-byte packet with the same meaning, so the rest of the receiver needs one format only; the channels are
// taken from full_packet. seed: of the 14-bit checksum.
static uint8_t full_packet[13];
static void HOT full_to_short(uint8_t p[13], int32_t slot, unsigned seed) {
    memcpy(full_packet, p, 13); const unsigned type = p[0] & 3; uint8_t q[8] = {(uint8_t)type};
    if (type == 2) memcpy(q + 1, p + 1, 6);
    else if (type == 1) q[1] = (uint8_t)(p[0] >> 3 | (p[0] >> 2 & 1) << 7);
    else { memcpy(q + 1, p + 1, 5); q[6] = (uint8_t)((p[0] & 128) | (p[0] >> 2 & 1) << 6); }
    const unsigned c = elrs_crc14(q, 7, type == 2 ? seed : seed ^ (slot & 255)); q[0] |= (uint8_t)((c >> 8) << 2); q[7] = (uint8_t)c; memcpy(p, q, 8);
}
static unsigned HOT full_crc(const uint8_t *d, int n, unsigned c) { while (n--) { c ^= (unsigned)*d++ << 8; for (int b = 0; b < 8; b++) c = (c << 1 ^ (c & 0x8000 ? 0x3D65 : 0)) & 0xffff; } return c; }
// A reply of 13 bytes from the 8-byte one: the link report, or a piece of 10 bytes. seed: of the 16-bit checksum.
static void full_from_short(const uint8_t q[8], const uint8_t *piece, int32_t slot, unsigned seed, uint8_t p[13]) {
    memset(p, 0, 13); p[0] = (uint8_t)((q[0] & 3) | (q[1] >> 7) << 2 | (q[1] & 31) << 3); memcpy(p + 1, piece ? piece : q + 2, piece ? 10 : 4);
    const unsigned c = full_crc(p, 11, seed ^ (slot & 255)); p[11] = (uint8_t)c; p[12] = (uint8_t)(c >> 8);
}
static int rate_next = -1;              // the radio's last SYNC packets before a change name the new rate: its row in elrs_rates, -1 = no change

typedef struct {
    int32_t rc_slot, sync_slot, last_slot;
    unsigned match_count, rejected_sync, rc_count, armed_count;
    uint64_t valid;
    int64_t rc_time, sync_time;
    int rssi, snr_q4, latency;
    bool matched, armed;
    uint8_t model;            // model number the transmitter asks for, 255 = Model Match off
    bool ul_confirm; uint8_t ul_next; unsigned ul_count;
    uint8_t denom;            // telemetry ratio: every denom-th slot is ours, 0 = no telemetry
    uint8_t dl_ack;
    bool dl_ack_valid;
} history_t;

static bool frame_crc(const uint8_t p[8], unsigned seed) {
    uint8_t b[7];
    memcpy(b,p,7);
    b[0] &= 3;
    return elrs_crc14(b,7,seed) == (((p[0] >> 2) << 8) | p[7]);
}

// Uplink data (the radio's Lua script asks the receiver questions): confirm each piece as an ELRS receiver does, by flipping a
// bit in our replies. The contents are not used. Without this the transmitter keeps asking and stays at telemetry ratio 1:2.
static void uplink_data(history_t *h, unsigned index) {
    if (index == UL_RESYNC) h->ul_next = 1;
    else if (index == 0 && h->ul_next > 1) h->ul_next = 1;                       // last piece
    else if (index == h->ul_next) h->ul_next++;
    else if (index == 1 && h->ul_next > 2) h->ul_next = 2;                       // the sender started over
    else return;                                                                // repeat of a piece we already have
    h->ul_confirm = !h->ul_confirm; h->ul_count++;
}
// "Enable Rx WiFi" in the radio's Lua script: a message of the single byte 0x0E (MSP_ELRS_SET_RX_WIFI_MODE). The radio sends it as piece 1 until that is confirmed, then piece 0.
// So after such a piece the next one has to be that again (without telemetry nothing is confirmed) or the end; in a longer message piece 2 follows. For good data packets only.
static bool wifi_message(unsigned index, uint8_t first) { static bool begun; const bool was = begun; begun = index == 1 && first == 0x0E; return was && (begun || index == 0); }
static uint32_t slot_pos[16];           // packets received per position in the telemetry cycle (ratios up to 1:16)
static void HOT record_frame(history_t *h, const uint8_t p[8], int32_t slot, int64_t stamp,
                         unsigned base, uint8_t uid4, uint8_t uid5, int expected_index,
                         int rssi, int snr_q4, int latency) {
    unsigned type = p[0] & 3;
    if (slot < 0 || (h->valid && slot <= h->last_slot) ||
        !frame_crc(p,base ^ (type == 2 ? 0 : (slot&255)))) return;
    if (type == 2) {
        // Not from our transmitter: a wrong or foreign packet. Without this one of them stopped the output until the next SYNC packet, 5 s or more.
        if (p[5] != uid4 || ((p[6] ^ uid5) & 0xc0)) { h->rejected_sync++; return; }
        h->matched = p[1] == expected_index && p[2] == (slot & 255) && p[3] == rp->code &&
                     (p[4] & 0x70) == 0;   // no Gemini, normal protocol
        rate_next = -1; if (p[1] == expected_index && p[2] == (slot & 255) && p[3] != rp->code) for (int k = 0; k < RATES; k++) if (elrs_rates[k].code == p[3]) rate_next = k;
        if (!h->matched) { h->rejected_sync++; return; }
        const unsigned code = (p[4] >> 1) & 7;
        h->denom = code ? 256u >> code : 0;
        const unsigned mm = (p[6] ^ uid5) & 63;              // Model Match: the transmitter hides ~model number in the last UID byte
        h->model = mm ? ~mm & 63 : 255;
        h->sync_slot = slot; h->sync_time = stamp; h->match_count++;
    }
    if (h->denom && h->denom <= 16) slot_pos[slot & (h->denom - 1)]++;
    if (type == 3) return;
    if (type == 1) { if (!h->ul_next) h->ul_next = 1; uplink_data(h, p[1] & 127); }
    int advance = slot - h->last_slot;
    h->valid = (advance >= 64 ? 0 : h->valid << advance) | 1;
    h->last_slot = slot;
    if (type != 0) return;
    h->armed = (p[6] & 128) != 0;
    if (h->armed) h->armed_count++;
    h->rc_slot = slot; h->rc_time = stamp; h->rc_count++;
    h->rssi = rssi; h->snr_q4 = snr_q4; h->latency = latency;
    h->dl_ack = (p[6] >> 6) & 1;   // TX stubborn ack bit for downlink data
    h->dl_ack_valid = true;
}

// A packet that the redundancy did not confirm: only counted for the link quality. Its acknowledge bit, arm switch and SYNC settings are not trusted.
static void record_doubtful(history_t *h, int32_t slot) {
    if (slot < 0 || (h->valid && slot <= h->last_slot)) return;
    const int advance = slot - h->last_slot; h->valid = (advance >= 64 ? 0 : h->valid << advance) | 1; h->last_slot = slot;
}
// Normal mode, 250 Hz, 1:64, one radio. No payload, no transport ACK.
// Count received uplinks in the previous 63 slots, including missed captures.
static bool prepare_stats(const history_t *h, int32_t slot, int64_t launch,
                          unsigned base, uint8_t pkt[8]) {
#ifdef COMBO_RF_LINK
    if (!h->matched || !h->rc_count || !h->valid ||
#else
    if (!h->matched || h->armed || !h->rc_count || !h->valid ||
#endif
        slot <= h->last_slot || h->last_slot < h->rc_slot ||
        h->sync_slot > h->last_slot || h->rc_slot < 0 ||
        !h->denom || (slot & (h->denom - 1)) || launch <= h->rc_time || launch - h->rc_time > 8 * rp->us ||
        launch < h->sync_time || launch - h->sync_time > 60000000 ||
        slot - h->rc_slot > 8 || h->rssi < -127 || h->rssi > -1 ||                // beside the radio it is -14: agc.h
        h->snr_q4 < -127 || h->snr_q4 > 127) return false;
    int count = 64 - (slot - h->last_slot);
    unsigned good = __builtin_popcountll(h->valid & ((UINT64_C(1) << count)-1));
    if (good < 12) return false;
    memset(pkt,0,8);
    pkt[1] = (h->ul_confirm ? 128 : 0) | STATS_INDEX;
    pkt[2] = -h->rssi;
    pkt[3] = h->model == elrs_model ? 128 : 0;        // the radio warns on a mismatch, as with a real receiver
    const unsigned expected = 63 - 64/h->denom;       // uplink packets among the last 64 slots; the one before this reply is not decoded yet
    pkt[4] = good >= expected ? 100 : (100*good + expected/2)/expected;
    pkt[5] = (uint8_t)h->snr_q4;
    uint16_t crc = elrs_crc14(pkt,7,base ^ (slot & 255));
    pkt[0] = (crc >> 8) << 2;
    pkt[7] = crc;
    return true;
}
