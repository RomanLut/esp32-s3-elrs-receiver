// SPDX-License-Identifier: GPL-3.0-or-later
// The link of the CRSF receiver: finds a transmitter at any of the six LoRa packet rates, follows its hops, answers with telemetry, and finds it again after a loss.
// The rules are those of ../../../../../firmware-esp8266 (follow() in firmware-esp8266.ino), and what does not depend on the chip is taken from there directly: packet rates, telemetry, CRSF.
// New here: whole packets are recorded (../stream.h) and decoded with all of their redundancy (../../../elrs/long_lora.h), core 1 decodes while core 0 answers or tunes.
// No hardware in this file: what it needs from the chip are the hw_ functions of receiver.h beside it. tests/classic_crsf_test.c brings others and a made-up transmitter.
#pragma once
#define COMBO_RF_LINK                             // replies also while the arm switch is on
#ifndef HOT
#define HOT
#define HOT_CALL
#endif
#include "../../../elrs/long_lora.h"
#include "../../../../../firmware-esp8266/downlink.h"
#include "../../../../../firmware-esp8266/trim.h"
// ---- what the chip has to offer ----
static int64_t hw_now(void);                      // us
static int trim_now, trim_set, trim_was;          // of the synthesizer, of the last link (trim.h), and of the one before. The first two differ only during the search
static void hw_tune(int ch);                      // 2400.4 + ch MHz with trim_now, takes effect a little later
static bool hw_record(int64_t start, int want);   // `want` samples at 1.625 MS/s from `start` on (0: now), J.t0 is their time. Then the other core runs job(), while this returns
static void hw_wait(void);                        // until job() is done
static void hw_reply(int64_t launch, int ch);     // sends plan[]; the first chirp begins at `launch`
static void hw_sleep(int64_t until);              // nothing to do; returns early rather than late
static int hw_rssi(float level);                  // dBm, from the mean power of a recording (dB) and the receive gain
static void hw_heard(float level, float peak);    // of a good packet: for the receive gain
static void hw_missed(void);
static void hw_seek(unsigned turn, int echo);     // before each look at the waiting channel: for the receive gain. echo: see echo_rssi, 0: none
static void hw_loud(float level);                 // of the start of a packet that is about to be recorded: too loud for the receive gain?
static void hw_keep(int k, int trim);              // stores the rate and the trim, if they are not the stored ones
static bool hw_put(const uint8_t *f, int n);      // to the flight controller. False: no room, nothing sent
static void hw_listen(void);                      // passes what came from there to crsf_in()

static history_t H; static uint8_t uid4, uid5, seq[240]; static int seed = -1, seed16; static bool tlm_on = true;
#ifndef ELRS_CRC14
#define ELRS_CRC14
unsigned elrs_crc14(const uint8_t *d, int n, unsigned crc) {
    for (int i = 0; i < n; i++) { crc ^= (unsigned)d[i] << 6; for (int b = 0; b < 8; b++) crc = crc & 0x2000 ? (crc << 1) ^ 0x2E57 : crc << 1; crc &= 0x3fff; }
    return crc;
}
#endif
#define CRSF_PORT                                 // crsf_put() and crsf_listen() are not those of the ESP8266
static bool crsf_put(const uint8_t *f, int n); static void crsf_listen(void);
#include "../../../../../firmware-esp8266/crsf.h"
static bool crsf_put(const uint8_t *f, int n) { if (hw_put(f, n)) return true; C.full++; return false; }
static void crsf_listen(void) { hw_listen(); }

// UID -> hop sequence and checksum seeds, as ExpressLRS 4.0 does
static void link_from_uid(const uint8_t *u) {
    uint32_t r = (uint32_t)u[2] << 24 | (uint32_t)u[3] << 16 | (uint32_t)u[4] << 8 | (uint8_t)(u[5] ^ 4);
    for (int i = 0; i < 240; i++) seq[i] = i % 80 == 0 ? 40 : i % 80 == 40 ? 0 : i % 80;
    for (int i = 0; i < 240; i++) if (i % 80) {
        r = (214013u * r + 2531011u) & 0x7fffffffu; const int j = i / 80 * 80 + (int)((r >> 16) % 79) + 1;
        const uint8_t t = seq[i]; seq[i] = seq[j]; seq[j] = t;
    }
    seed16 = ((int)u[4] << 8 | u[5]) ^ 0x0400; seed = seed16 & 0x3fff; uid4 = u[4]; uid5 = u[5]; long_mirrored = !(u[5] & 1);
}
// The checksum's start value that makes the packet valid: the seed, and the slot number in the lower 8 bits (not in SYNC packets). The steps are invertible, so they run backwards.
static int HOT init_of(const uint8_t *p, int nb) {
    if (nb == 13) {
        uint32_t c = p[11] | (uint32_t)p[12] << 8; for (int i = 10; i >= 0; i--) { for (int b = 0; b < 8; b++) c = c & 1 ? (c ^ 0x3D65) >> 1 | 0x8000 : c >> 1; c ^= (uint32_t)p[i] << 8; }
        return (int)c ^ seed16;
    }
    uint32_t c = ((uint32_t)(p[0] >> 2) << 8 | p[7]) & 0x3fff;
    for (int i = 6; i >= 0; i--) { for (int b = 0; b < 8; b++) c = c & 1 ? ((c ^ 0x2E57) & 0x3fff) >> 1 | 0x2000 : c >> 1; c ^= (uint32_t)(i ? p[i] : p[0] & 3) << 6; c &= 0x3fff; }
    return (int)c ^ seed;
}
// ---- the work of core 1 ----
enum { HOME = 40, LEAD = 40, LINK_TUNE = 420 };   // the channel to wait on: the SYNC channel, where a packet may name the place in the hop list; samples before the expected start of a packet; us for a new channel
enum { JOB_PROBE, JOB_SEEK, JOB_NEAR, JOB_TRACK, JOB_HELD };
static struct {
    int kind, row, slot; int64_t when; float win, cfo; bool known; int64_t until;       // in: row in elrs_rates; slot and when: number and time (us) of the first sync chirp expected; until: when to be done
    int64_t t0; bool failed;                      // time of the first sample; the recording did not work
    int64_t near;                                 // JOB_SEEK: a start without a packet, 0: none; then cfo is its frequency offset
    bool ok, sure; int sf, x; float level, peak; long_out_t o; int64_t done;       // out: x: slot number, -1 for a SYNC packet; level: dB; peak: highest value of a sample
} J;
#ifndef LINK_LOG
#define LINK_LOG(what, a, b, c, d) ((void)0)       // bench build: notes what happened
#endif
static int16_t *link_q;                           // the recording
static struct { unsigned probes, seen, seeks, found, near, first, tested, locks, back, lost, slots, valid, late, missed, doubt, replies, refused, wrong; int err_max, spare_min, dec_max, lock_ms, sure_ms; int64_t dec_sum; unsigned decs; } F;
static long_fmt_t fmt_of(int k) { return (long_fmt_t){elrs_rates[k].sf, elrs_rates[k].cr, elrs_rates[k].nb}; }
static bool HOT job_fits(const uint8_t *p) { const int x = init_of(p, elrs_rates[J.row].nb); return x == ((p[0] & 3) == 2 ? 0 : J.slot & 255); }
static bool job_new(const uint8_t *p) { const int x = init_of(p, elrs_rates[J.row].nb); return (p[0] & 3) == 2 ? x == 0 && p[5] == uid4 && p[3] == elrs_rates[J.row].code : (x & ~255) == 0; }
static bool HOT job_late(void) { return hw_now() > J.until; }
static void HOT job_level(int from, int n) {
    float s = 1; int m = 1; for (int i = from < 0 ? 0 : from; i < from + n; i += 5) { const float a = link_q[2 * i], b = link_q[2 * i + 1], p = a * a + b * b; s += p; m++; if (p > J.peak) J.peak = p; }
    J.level = 10 * log10f(s / (float)m); J.peak = sqrtf(J.peak);
}
// A first packet that begins at sample `at`. One symbol too early, half of the start fits too: then the time and the frequency are off by the amounts here. 150 Hz and 100 Hz Full have the
// same preamble, 500 Hz and 333 Hz Full too: `both` tries both.
static bool job_start(int ny, float at, float c, bool both) {
    static const int8_t off[3] = {0, 1, -1}; const int row = J.row, sf = elrs_rates[row].sf, twin = rate_twin(row);
    for (int k = 0; k < 6; k++) {
        if (k & 1 && (twin == row || !both)) continue;
        const int a = off[k >> 1]; J.row = k & 1 ? twin : row; const long_fmt_t f = fmt_of(J.row); if (at + (float)(long_data(sf) + long_message(&f) * (2 << sf)) > (float)ny) continue;      // the end is missing
        if (long_decode(link_q, ny, &f, at + (float)(a * ((2 << sf) - 8)), both ? 12 : 1 << sf, c + (float)(4 * a) * long_unit(sf), true, job_new, &J.o) && job_new(J.o.p) && long_sure(&J.o)) return true;
    }
    J.row = row; return false;
}
static void HOT_CALL job(int ny) {                         // ny: samples in link_q, 0: none
    const int64_t begin = hw_now(); J.ok = J.sure = false; J.sf = 0; J.near = 0; J.peak = 0; J.failed = !ny; if (!ny) return;
    const float t = (float)(J.when - J.t0) * 1.625f; long_late = NULL;
    if (J.kind == JOB_PROBE) { for (int sf = 8; sf >= 5 && !J.sf; sf--) if (long_probe(link_q, ny, sf)) J.sf = sf; if (J.sf) { job_level(0, ny); LINK_LOG('p', J.sf, J.level, 0, 0); } }
    else if (J.kind == JOB_SEEK) {
        const int sf = elrs_rates[J.row].sf; int from = 0; float at, c;
        while (!J.ok && long_find(link_q, ny, sf, &from, &at, &c)) { F.found++; J.ok = job_start(ny, at, c, true); LINK_LOG(J.ok ? 'S' : 's', at, c, sf, ny); if (!J.ok) { J.near = J.t0 + (int64_t)(at / 1.625f); J.cfo = c; } }
        if (J.ok) job_level((int)J.o.t, 1000);
    } else if (J.kind == JOB_NEAR) {
        J.ok = job_start(ny, t, J.cfo, false); LINK_LOG(J.ok ? 'N' : 'n', t, J.o.cfo, J.o.t, J.o.score);
        if (J.ok) job_level((int)J.o.t, 1000);
    } else {
        const long_fmt_t f = fmt_of(J.row); const float M = (float)(1 << f.sf); long_late = job_late;
        const int more = J.kind == JOB_HELD ? 3 : 1;           // the place of a lost link is known less well: the time can be a symbol off to either side
        for (int k = 0; k < more && !J.ok; k++) { const float at = t + (k == 1 ? -1.5f : k ? 1.5f : 0) * M; J.ok = long_decode(link_q, ny, &f, at, more > 1 ? M : J.win, J.cfo, J.known, job_fits, &J.o) && job_fits(J.o.p); }
        J.sure = J.ok && long_sure(&J.o); job_level((int)t, long_data(f.sf));
        const int us = (int)(hw_now() - begin); LINK_LOG(J.ok ? 'T' : 't', J.ok ? J.o.t - t : 0, J.o.cfo, J.level, us); F.dec_sum += us; F.decs++; if (us > F.dec_max) F.dec_max = us;
    }
    if (J.ok) J.x = (J.o.p[0] & 3) == 2 ? -1 : init_of(J.o.p, elrs_rates[J.row].nb) & 255;
    J.done = hw_now();
}
// ---- the replies ----
enum { DOWN = 1000, QUARTER };                    // in plan: values of up-chirps, or these; 34 to 61 symbols
static uint16_t plan[64]; static int plan_n;
static bool ours(int n) { return tlm_on && H.denom >= 2 && !(n & (H.denom - 1)); }
static int plan_us(void) { return (int)((int64_t)((4 * plan_n - 3) << rp->sf) * 4 / 13); }
static void reply_codes(const uint8_t *pkt) {     // 8 or 13 bytes
    static const uint16_t mid[7] = {8, 16, DOWN, DOWN, QUARTER, 1, 1}; const int pre = rp->preamble, m = rp->sf < 7 ? 7 : 5;       // the two fixed chirps only at SF5 and SF6
    memset(plan, 0, (size_t)pre * 2); memcpy(plan + pre, mid, (size_t)m * 2); plan_n = pre + m + encode_li(pkt, rp->nb, plan + pre + m, rp->sf, rp->cr);
}
// Choose and encode the reply for `slot`: link statistics or a piece of telemetry (downlink.h).
static bool HOT_CALL reply_plan(int slot, int64_t now) {
    uint8_t pkt[8]; if (!prepare_stats(&H, slot, now + 6000, (unsigned)seed, pkt)) { F.refused++; return false; }
    const int piece = dl_plan(&H, slot, now); if (piece >= 0) dl_packet(pkt, piece, slot, (unsigned)seed);
    if (rp->nb == 13) { uint8_t p[13]; full_from_short(pkt, piece >= 0 ? D.piece : NULL, slot, (unsigned)seed16, p); reply_codes(p); } else reply_codes(pkt);
    return true;
}
// ---- the link ----
// limit: data symbols that are recorded and decoded; 99: all. At the fast rates the time ends before the packet does, at 50 Hz the memory.
static const uint8_t rate_limit[RATES] = {99, 99, 99, 14, 16, 32};
static bool link_solo;                             // the recording is followed by a reply: core 1 filters its end alone, so that core 0 can prepare
enum { RECORD_SETUP = 90 };                        // us that a recording needs before its first sample: later than that, it loses the start of the packet
enum { REPLY_SETUP = 650, REPLY_QUICK = 470 };     // us from the end of a recording to the first chirp of a reply. QUICK, at 500 Hz: just enough
static int link_clean; enum { CLEAN = 8 };         // packets in a row that needed no redundancy; after so many the next ones are expected to need none
static const int16_t decode_rest[4] = {300, 380, 480, 600};         // us before the next recording at which the decoder may begin no further symbol, SF5 to SF8: one symbol, the end of the decoding, the output
static struct { double t, per; int n, idx, row; float cfo; } L;       // time of the first sync chirp of slot n (us), slot length, place in the hop list
static struct { bool on; double t, per; int n, idx, row; float cfo; int64_t since; } held;      // where the lost link would be now
// The converter takes 16 MS/s, so a channel 16 MHz away lands on the same frequency. It is some 30 dB weaker, which does not help when the transmitter is near: such an echo gives a good packet
// but no link. After that the search looks for something stronger, for a few seconds.
static int echo_rssi; static int64_t echo_until;
static int first_channel = HOME;                  // where the first packet was sent: see link_run()
static int rate_last = -1, tuned = -1; static bool wifi_auto;
static void rate_set(int k) { L.row = k; rp = &elrs_rates[k]; }
static void trim_to(int trim) { trim_now = trim; long_trim = (float)trim_hz(trim) / 2440e6f; tuned = -1; }
static void tune(int ch) { if (ch != tuned) { hw_tune(ch); tuned = ch; } }
static double slot_for(int k, float cfo) { return elrs_rates[k].us * (1 - ((double)(long_mirrored ? -cfo : cfo) + trim_hz(trim_now)) / 2440e6); }      // slot length from the frequency offset, with the trim: one crystal makes both
static void link_next(void) { L.t += L.per; if (!(++L.n & (rp->hop - 1))) L.idx = (L.idx + 1) % 240; }
static int link_channel(int ahead) { int i = L.idx; for (int k = 1; k <= ahead; k++) i += !((L.n + k) & (rp->hop - 1)); return seq[i % 240]; }       // of slot n + ahead
static int64_t link_start(double t) { return (int64_t)(t - LEAD / 1.625); }
static void link_rest(int64_t start) { hw_sleep(start - 2 * RECORD_SETUP); }       // until a recording is to begin
static int link_sfd(void) { return (4 << rp->sf) * 8 / 13; }                          // us from the first sync chirp to the first down-chirp
static bool HOT link_tick(void) {                     // false: open the web page
    crsf_tick(hw_now()); return !C.stop && C.now < C.wifi_us;
}
// The radio asks for the web page. Half a second later, so that it still gets its confirmation. Never while armed.
static void wifi_wish(const uint8_t *p) {
    if (!wifi_message(p[1] & 127, rp->nb == 13 ? full_packet[1] : p[2]) || C.wifi_ask || !C.sure || H.armed || C.chan[4] > 992) return;
    C.wifi_ask = true; C.wifi_us = C.now + 500000;
}
// Records and decodes the packet of slot L.n, on the channel that is tuned. A planned reply for the next slot goes out while core 1 decodes; else the next channel is tuned meanwhile.
static bool HOT_CALL link_slot(int kind, float win, bool reply, int next_channel) {
    const long_fmt_t f = fmt_of(L.row); int symbols = long_symbols(&f); if (symbols > rate_limit[L.row]) symbols = rate_limit[L.row]; const bool fast = rp->hz == 500; if (fast && link_clean >= CLEAN) symbols = long_message(&f) + 1;
    int want = LEAD + long_data(f.sf) + symbols * (2 << f.sf) + 6; const int64_t start = link_start(L.t), launch = (int64_t)(L.t + L.per) + link_sfd() - rp->launch;
    if (reply) { const int most = (int)((double)(launch - (fast ? REPLY_QUICK : REPLY_SETUP) - start) * 1.625); if (want > most) want = most; }
    J.kind = kind; J.slot = L.n; J.when = (int64_t)(L.t + .5); J.win = win; J.cfo = L.cfo; J.known = true; J.row = L.row; link_solo = reply;
    J.until = link_start(L.t + L.per * (ours(L.n + 1) ? 2 : 1)) - decode_rest[f.sf - 5];
    const int left = (int)(start - hw_now()); if (left < F.spare_min) F.spare_min = left;
    const bool ok = hw_record(start, want); LINK_LOG('r', L.n & 7, left, want, reply);
    if (reply) { hw_reply(launch, next_channel); tuned = -1; LINK_LOG('w', launch - start, hw_now() - start, 0, 0); F.replies++; } else if (next_channel >= 0) tune(next_channel);
    hw_wait(); LINK_LOG('e', hw_now() - start, (L.t + L.per) - L.t, 0, 0); return ok && !J.failed && J.ok;
}
static void HOT link_correct(int gain) {              // from the time of a good packet. Some transmitters send single packets up to 40 us late, never early: those are not followed
    static int far; double e = (double)J.t0 + J.o.t / 1.625 - L.t; if (e > 200 || e < -200) return;
    if (gain > 2 && (e > 8 || e < -8)) { if (++far < 3) return; } else if (gain > 2 && abs((int)e) > F.err_max) F.err_max = abs((int)e);
    far = 0; L.t += e / gain; if (gain > 2) L.per += e / (gain * 64); L.cfo += (J.o.cfo - L.cfo) / (float)(gain * 2);
}
// The next slot that can still be reached. Returns how many were passed over.
static int HOT_CALL link_reach(void) {
    int skipped = -1; do { link_next(); skipped++; } while (link_start(L.t) - hw_now() < (link_channel(0) == tuned ? RECORD_SETUP : LINK_TUNE)); return skipped;
}
// A first packet gave the slot number and the time. The waiting channel comes three times in the hop list: try these places in turn, another one in each slot, until one has had the
// right packets on several channels. A SYNC packet names the place, and the place of a lost link is known: then there is only that one.
static bool link_places(int first) {
    int place[3], places = 0, hits[3] = {0}, hops[3] = {0}, seen[3] = {-1, -1, -1};
    if (first >= 0) place[places++] = first; else for (int k = 0; k < 240 && places < 3; k++) if (seq[k] == first_channel) place[places++] = k;
    int moved = 0; const int most = places > 1 ? 90 : 48; F.tested++;
    for (int k = 0; k < most; k++) {
        const int was = L.idx; const int skipped = link_reach(); (void)skipped; moved += (L.idx - was + 240) % 240; const int p = k % places, at = L.idx; if (!link_tick()) return false;
        const int ch = seq[(place[p] + moved) % 240]; tune(ch); if (ours(L.n)) continue;
        link_rest(link_start(L.t)); if (!link_slot(JOB_TRACK, 40, false, -1)) { if (places == 1 ? k >= most / 2 && !hits[0] : k >= 17 && hits[0] + hits[1] + hits[2] <= (k >= 36)) return false; continue; }
        L.idx = at; link_correct(2); hw_heard(J.level, J.peak); if ((J.o.p[0] & 3) == 2 && J.x == -1) { if (J.o.p[2] != (L.n & 255)) return false; for (int i = 0; i < places; i++) if ((place[i] + moved) % 240 == J.o.p[1]) hits[i]++; }
        bool unclear = false; for (int i = 0; i < places; i++) unclear |= i != p && seq[(place[i] + moved) % 240] == ch;
        if (unclear) continue;
        hits[p]++; if (seen[p] != moved) { seen[p] = moved; hops[p]++; }
        if (hits[p] >= 4 && hops[p] >= 2) { L.idx = (place[p] + moved) % 240; return true; }
    }
    return false;
}
// Follows the link until it is lost (true) or the web page is wanted (false).
static bool HOT_CALL link_follow(bool back) {
    int miss = 0, seconds = 0, good = 0; const bool was_sure = C.sure; (void)was_sure; C.sure = false; link_clean = 0; F.locks++; F.back += back; if (!F.lock_ms) F.lock_ms = (int)(hw_now() / 1000);
    H.valid = 0; H.last_slot = H.rc_slot = H.sync_slot = -1; H.rc_count = 0; H.matched = false; dl_link(); crsf_lock(L.n); tuned = -1; LINK_LOG('Z', L.idx, L.n, L.t - (double)hw_now(), L.row);
    for (;;) {
        for (int k = link_reach(), all = k; k > 0; k--) if (!ours(L.n - k)) { F.late++; miss++; LINK_LOG('L', all, k, (L.n - k) & 7, link_start(L.t) - hw_now()); }
        if (ours(L.n)) continue;                                                   // the transmitter listens: nothing to record. A reply to it went out after the slot before
        if (!link_tick()) return false;
        tune(link_channel(0));
        // At 500 Hz there is time for a packet and a reply in the next slot only without the packet's redundancy. With a weak signal the reply costs the packet, at a ratio of 1:2 every second one.
        const bool before = ours(L.n + 1), fast = rp->hz == 500, whole = fast && link_clean < CLEAN, reply = before && !(whole && H.denom == 2 && (L.n >> 1 & 1)) && reply_plan(L.n + 1, C.now);
        const bool skip = fast && reply && (whole || link_start(L.t) - hw_now() < RECORD_SETUP);
        F.slots += C.sure;
        if (skip) { LINK_LOG('K', whole, link_start(L.t) - hw_now(), 0, 0); hw_reply((int64_t)(L.t + L.per) + link_sfd() - rp->launch, link_channel(1)); tuned = -1; F.replies++; miss++; continue; }
        link_rest(link_start(L.t)); const bool ok = link_slot(JOB_TRACK, 40, reply, link_channel(reply ? 1 : before ? 2 : 1));
        const bool fresh = ok && (J.x < 0 ? J.o.p[2] == (L.n & 255) : true);
        if (fresh) {
            uint8_t *const p = J.o.p; const bool doubt = !J.sure; miss = 0; link_clean = J.o.spare < 0 ? link_clean + 1 : 0; good++; F.valid += C.sure; F.doubt += doubt; link_correct(4); hw_heard(J.level, J.peak);
            if (rp->nb == 13) full_to_short(p, L.n, (unsigned)seed);
            const int rssi = hw_rssi(J.level); int snr = (int)(4 * 10 * log10f(J.o.score > 1.01f ? (J.o.score - 1) / ((float)(1 << rp->sf) - J.o.score + 1) : .001f)); snr = snr > 80 ? 80 : snr < -80 ? -80 : snr;
            if (doubt) record_doubtful(&H, L.n); else record_frame(&H, p, L.n, C.now, (unsigned)seed, uid4, uid5, L.idx, rssi, snr, 0);
            if (!crsf_packet(p, L.n, L.idx, doubt)) { F.wrong++; miss = 9999; }
            const float sign = long_mirrored ? -1 : 1; const int trim = C.sure ? trim_new(trim_set, (int)(sign * L.cfo)) : trim_set; if (trim != trim_set) { L.cfo -= sign * (float)trim_hz(trim - trim_set); trim_set = trim; trim_to(trim); }
            if (C.sure) { rate_last = L.row; hw_keep(L.row, trim_set); if (!C.wifi_ask) C.wifi_us = INT64_MAX; if (!F.sure_ms) F.sure_ms = (int)(C.now / 1000); }
            if ((p[0] & 3) == 1 && !doubt) wifi_wish(p);
        } else { miss++; link_clean = 0; F.missed++; hw_missed(); }
        if (++seconds >= rp->hz) { if (!C.sure && good < rp->hz / (back ? 50 : 5)) miss = 9999; seconds = good = 0; }      // drop a lock that hears too little
        if (miss <= (rate_next >= 0 ? 12 : C.sure ? 2 * rp->hz : 150)) continue;
        // an unconfirmed lock that is lost again was perhaps a wrong one: then the place from before stays
        if (C.sure || back) { held.on = miss < 9999 && rate_next < 0; held.t = L.t; held.per = L.per; held.n = L.n; held.idx = L.idx; held.row = L.row; held.cfo = L.cfo; held.since = hw_now(); } else trim_to(trim_set = trim_was);      // held.cfo counts from that trim
        if (rate_next >= 0) { rate_last = rate_next; rate_next = -1; }
        C.lost_us = C.now; C.sure = false; F.lost++; tuned = -1; LINK_LOG('X', miss, 0, 0, 0); return true;
    }
}
// One look at the place where the lost link would be now.
static bool seek_held(void) {
    if (hw_now() - held.since > 300000000) { held.on = false; return false; }
    rate_set(held.row); L.t = held.t; L.per = held.per; L.n = held.n; L.idx = held.idx; L.cfo = held.cfo; tuned = -1;
    link_reach(); while (ours(L.n)) link_reach();
    held.t = L.t; held.n = L.n; held.idx = L.idx; tune(link_channel(0)); link_rest(link_start(L.t));
    if (!link_slot(JOB_HELD, 0, false, -1)) return false;
    link_correct(1); held.t = L.t; return true;
}
// A transmitter that is near is heard on the waiting channel also while it sends on the next one, 1 MHz away. A recording cannot tell frequencies 812.5 kHz apart, so the offset of such a packet
// is wrong by 187.5 kHz. trim_ways() gives both explanations.
enum { FOLD = 187500 };
// Which slot after the one that was heard is the best to wait for: with telemetry in every second slot the next one is always empty. Up to SF6 one recording holds both.
static int slots_ahead(int row, int dice) {
    if (elrs_rates[row].sf == 7) return H.denom == 2 ? 2 : H.denom ? 1 : 1 + (dice & 1);
    return 1;
}
// One look at the waiting channel. Short recordings first, tested for the preambles of all rates; a long one follows when there is one. That finds nearly every packet that is strong
// enough. Every eighth turn takes a long recording without that, mostly for the last rate: the search in it hears weaker packets.
static bool seek_home(int *place) {
    static unsigned turn, longs, luck = 1; static uint8_t other; static const uint8_t first[4] = {1, 0, 3, 4}; int row = -1; hw_seek(turn, hw_now() < echo_until ? echo_rssi : 0);
    trim_to(trim_without(trim_set, turn, C.now - C.lost_us > TRIM_LATE) ? 0 : trim_set); hw_tune(HOME); tuned = HOME; hw_sleep(hw_now() + LINK_TUNE);
    if ((++turn & 7) == 0) row = rate_last >= 0 && (++longs & 3) ? rate_last : first[other++ & 3];
    else for (const int64_t end = hw_now() + 25000; row < 0;) {
        J.kind = JOB_PROBE; F.probes++; hw_record(0, 700); hw_wait(); if (!link_tick()) return false;
        if (J.sf) { F.seen++; row = J.sf == 6 ? 0 : J.sf == 8 ? 3 : J.sf == 5 ? (rate_last == 5 ? 5 : 4) : rate_last == 2 ? 2 : 1; } else if (hw_now() > end) return false;
    }
    // After a short look the packet whose preamble was seen is lost: the look and the search in it take nearly as long as the preamble. The recording is for the next packet, one or two slots
    // later (in every second to 128th slot the transmitter listens), and just long enough for it. The time of the slot tells the rates with the same preamble apart, the packet itself too.
    // Not at 50 Hz: there a visit has only two slots, and on the waiting channel the first one is that for telemetry, at ratios up to 1:32. So there is no next packet, but this one's preamble is
    // long enough: the recording begins at once and holds the rest of it and most of the packet.
    int want = 11600; int64_t from = 0; F.seeks++;
    if (J.kind == JOB_PROBE && J.sf != 8) {
        luck = luck * 1103515245u + 12345; const int dice = luck >> 16 & 15;      // not taking turns: that could go in step with the transmitter
        if (rate_twin(row) != row && (dice & (rate_last == row ? 3 : 1)) == 1) row = rate_twin(row);
        const int ahead = slots_ahead(row, dice >> 2);
        const long_fmt_t f = fmt_of(row); const int N = 2 << f.sf, slot = elrs_rates[row].us;
        want = (elrs_rates[row].preamble + 3) * N + 700 + long_data(f.sf) + long_message(&f) * N + (f.sf < 7 ? slot * 13 / 8 : 0); if (want > 11600) want = 11600;      // up to SF6 there is room for both slots
        from = J.t0 + slot * ahead - 9 * N * 4 / 13;          // the packet's first sync chirp comes at least 4.5 symbols later
    }
    if (J.kind == JOB_PROBE) hw_loud(J.level);
    J.row = row; J.kind = JOB_SEEK; if (from) link_rest(from); hw_record(from, want); hw_wait(); if (J.failed) return false;
    if (!J.ok && J.near) {                       // the start of a packet, but not all that is needed of it. The transmitter stays for up to four: record the next ones on time
        const int64_t near = J.near; const int k = J.row = (turn >> 1 & (rate_last == row || rate_last == rate_twin(row) ? 3 : 1)) == 1 && row != 0 && row != 3 ? rate_twin(row) : row; const long_fmt_t f = fmt_of(k); const int ahead = (2 << f.sf) + LEAD, want = ahead + long_whole(&f) + (2 << f.sf);
        for (int m = 1; m < elrs_rates[k].hop && !J.ok; m++) {
            J.when = near + m * elrs_rates[k].us; const int64_t start = J.when - ahead * 8 / 13; if (start < hw_now() + RECORD_SETUP) continue;
            J.kind = JOB_NEAR; F.near++; link_rest(start); hw_record(start, want); hw_wait(); if (J.failed) return false;
        }
    }
    if (!J.ok) return false;
    F.first++; rate_set(J.row); L.t = (double)J.t0 + J.o.t / 1.625; L.cfo = J.o.cfo; first_channel = HOME; L.per = slot_for(L.row, L.cfo); const uint8_t *p = J.o.p; const bool sync = (p[0] & 3) == 2;
    L.n = sync ? p[2] : J.x; L.idx = *place = sync && p[1] < 240 && abs(seq[p[1]] - HOME) < 2 ? p[1] : -1; LINK_LOG('F', hw_rssi(J.level), first_channel, L.row, L.cfo); if (!sync) L.idx = 0; else if (*place < 0) return false;
    return true;
}
static void link_begin(void) {
    memset(&C, 0, sizeof C); memset(&F, 0, sizeof F); memset(&D, 0, sizeof D); memset(&H, 0, sizeof H); F.spare_min = 1 << 30; C.on = true; held.on = false; echo_until = 0; rate_next = -1; tuned = -1;
    for (int k = 0; k < CHANNELS; k++) C.chan[k] = k == 4 || k == 13 ? 191 : 992;      // not received yet: middle, arm switch off
    H.model = 255; H.sync_slot = H.rc_slot = H.last_slot = -1; dl_link(); C.wifi_us = INT64_MAX;
}
static void link_run(void) {                      // until the web page is wanted
    for (unsigned turn = 0; link_tick(); turn++) {
        int place = -1; const bool look = held.on && (turn & 1); if (look && trim_now != trim_set) trim_to(trim_set);
        const bool hit = look ? seek_held() : seek_home(&place); if (!hit) continue;
        const int rssi = hw_rssi(J.level); if (!look && hw_now() < echo_until && rssi < echo_rssi + 7) continue;
        const uint8_t denom = H.denom; if (!look) H.denom = 0;      // which slots are ours is not known yet
        // Both explanations of the frequency offset, with the synthesizer trimmed for it. The place in a SYNC packet tells the channel.
        trim_way_t way[2] = {{0, 0}}; const float sign = long_mirrored ? -1 : 1; const double t = L.t; const int base = trim_now, n = L.n, idx = L.idx, ways = look ? 1 : trim_ways((int)(sign * L.cfo), FOLD, base, way); bool found = false;
        for (int k = 0; k < ways && !found && !C.stop; k++) {
            if (look) { found = link_places(L.idx); break; }
            first_channel = HOME + way[k].channel; if (place >= 0 && seq[place] != first_channel) continue;
            trim_to(trim_new(base, way[k].hz)); L.t = t; L.n = n; L.idx = idx; L.cfo = sign * (float)(way[k].hz - trim_hz(trim_now - base)); L.per = slot_for(L.row, L.cfo); found = link_places(place);
        }
        if (found) { trim_was = trim_set; trim_set = trim_now; } else if (trim_now != trim_set) trim_to(trim_set);
        H.denom = denom; if (!found && !look && rssi > -95) { echo_rssi = rssi; echo_until = hw_now() + 4000000; }
        if (found) { echo_until = 0; link_follow(look); }
    }
}
