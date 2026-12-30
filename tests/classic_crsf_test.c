// SPDX-License-Identifier: GPL-3.0-or-later
// The CRSF receiver of the classic ESP32 (firmware-classic/main/targets/esp32/crsf/link.h) on a PC, against a made-up ExpressLRS transmitter: its signal is generated at 1.625 MS/s with
// noise, frequency offset and all hops, the receiver's loop runs unchanged, and time passes as measured on the chip. The replies are decoded again and put together as the radio does.
// classic_crsf_test [row of elrs_rates, default all] [seconds]
#include <stdio.h>
#include <stdlib.h>
static double cost(void); static double core1;
#define LONG_COUNT (core1 += cost())           // time of one transform with what belongs to it, as measured on the chip
#include "link.h"
#define CHECK(x) do { if (!(x)) { bad++; printf("FAILED  %s, line %d: %s\n", what, __LINE__, #x); } } while (0)
static int bad; static const char *what = "";
static double now = 1e6; static bool in_job; static int channel; static int16_t buffer[2 * 11700];
static struct { int row, denom, hybrid, model; bool on, wifi; double t0, amp, ppm, off_at; long n0; int i0; uint8_t uid[6], tx_seq[240]; double sync_at, heard_at; int sync_slot; uint16_t stick[4]; bool arm;
    int next, got_n; bool ack; uint8_t got[128]; unsigned replies, wrong_hz, wrong_time, wrong_channel, wrong_code, frames, messages; int lq, rssi, wifi_left; char last[64]; } X;
static struct { unsigned channels, links; double last, gap; uint16_t ch[16]; int lq; } O; static unsigned stored;
static double cost(void) { return (double[]){17, 31, 61, 126}[long_sf < 5 ? 0 : long_sf - 5]; }
static int64_t hw_now(void) { if (in_job) { core1 += .5; return (int64_t)core1; } now += .5; return (int64_t)now; }
static double tuned_hz; static void hw_tune(int ch) { channel = ch; tuned_hz = trim_at(trim_now, 2396 + ch) * 976.5625; now += 340; }
static void hw_sleep(int64_t t) { if (now < (double)t - 30) now = (double)t - 30; }
static int hw_rssi(float level) { return (int)level - 100; }
static void hw_heard(float level, float peak) { (void)level; (void)peak; }
static void hw_missed(void) {}
static void hw_seek(unsigned turn, int echo) { (void)turn; (void)echo; }
static void hw_loud(float level) { (void)level; }
static int stored_trim; static void hw_keep(int k, int trim) { stored = (unsigned)k; if (abs(trim - stored_trim) >= TRIM_KEEP) stored_trim = trim; }
static bool hw_put(const uint8_t *f, int n) {
    if (f[0] != 0xC8 || f[1] != n - 2 || crsf_crc8(f + 2, n - 3) != f[n - 1]) { bad++; printf("FAILED  %s: a bad CRSF frame\n", what); return true; }
    if (f[2] == 0x14) { O.links++; O.lq = f[5]; }
    if (f[2] == 0x16) { for (int c = 0; c < 16; c++) { uint32_t v = 0; for (int b = 0; b < 3; b++) v |= (uint32_t)f[3 + 11 * c / 8 + b] << 8 * b; O.ch[c] = v >> (11 * c % 8) & 2047; } if (O.channels++ && now - O.last > O.gap) O.gap = now - O.last; O.last = now; }
    return true;
}
static uint8_t fc[4096]; static int fc_n, fc_at; static double fc_next; static unsigned fc_count;
static void script_run(void);
static void hw_listen(void) {                      // the flight controller sends a text every 0.2 s
    script_run();
    if (now > fc_next) { char t[32]; const int n = snprintf(t, sizeof t, "MODE %u", fc_count++); fc_next = now + 200000; fc_n = frame_crsf(0x21, (const uint8_t *)t, n + 1, fc); fc_at = 0; }
    while (fc_at < fc_n) crsf_in(fc[fc_at++]);
}
// ---- the transmitter ----
static const elrs_rate_t *xr(void) { return &elrs_rates[X.row]; }
static double x_per(void) { return xr()->us * (1 - X.ppm * 1e-6); }
static double x_sym(void) { return (double)(1 << xr()->sf) / .8125; }
static int x_index(long k) { return (int)((X.i0 + (X.n0 + k) / xr()->hop - X.n0 / xr()->hop) % 240); }
static void x_crc(uint8_t *p, int slot) {
    const int s = ((X.uid[4] << 8 | X.uid[5]) ^ 0x400) ^ ((p[0] & 3) == 2 ? 0 : slot & 255);
    if (xr()->nb == 13) { const unsigned c = full_crc(p, 11, (unsigned)s); p[11] = (uint8_t)c; p[12] = (uint8_t)(c >> 8); }
    else { p[0] &= 3; const unsigned c = elrs_crc14(p, 7, (unsigned)s & 0x3fff); p[0] |= (uint8_t)(c >> 8 << 2); p[7] = (uint8_t)c; }
}
static long made = -1; static uint8_t made_p[13];
static bool x_packet(long k, uint8_t *p) {         // false: listens in this slot. The same packet when asked again
    const long n = X.n0 + k; if (X.denom > 1 && !(n & (X.denom - 1))) return false;
    if (k == made) { memcpy(p, made_p, 13); return true; }
    memset(p, 0, 13); const double t = X.t0 + (double)k * x_per(); const int idx = x_index(k);
    if (X.tx_seq[idx] == 40 && t - X.sync_at > (t - X.heard_at < 1e6 ? 5e6 : 1e6) && X.sync_slot / 2 <= n % xr()->hop) {
        X.sync_at = t; X.sync_slot = (X.sync_slot + 1) % (2 * xr()->hop); int code = 0; while (X.denom > 1 && 256 >> code != X.denom) code++;
        p[0] = 2; p[1] = (uint8_t)idx; p[2] = (uint8_t)n; p[3] = (uint8_t)xr()->code; p[4] = (uint8_t)(X.hybrid | code << 1); p[5] = X.uid[4]; p[6] = X.uid[5] ^ (uint8_t)(X.model == 255 ? 0 : ~X.model & 63);
    } else if (X.wifi_left && t - X.heard_at < 1e6 && (k & 1)) {
        const int piece = X.wifi_left > 1 ? 1 : 0; p[0] = 1; if (xr()->nb == 13) { p[0] |= (uint8_t)(piece << 3 | X.ack << 2); p[1] = piece ? 0x0E : 0; } else { p[1] = (uint8_t)(piece | X.ack << 7); p[2] = piece ? 0x0E : 0; }
    } else if (xr()->nb == 13) {
        static bool turn; turn = !turn; const bool up = X.hybrid && turn; p[0] = (uint8_t)(X.ack << 2 | 2 << 3 | up << 6 | X.arm << 7); uint64_t a = 0, b = 0;
        for (int c = 0; c < 4; c++) { a |= (uint64_t)(up ? 300 + c : X.stick[c]) << 10 * c; b |= (uint64_t)(up ? 400 + c : c ? 600 + c : X.arm ? 1000 : 20) << 10 * c; } for (int i = 0; i < 5; i++) { p[1 + i] = (uint8_t)(a >> 8 * i); p[6 + i] = (uint8_t)(b >> 8 * i); }
    } else { uint64_t a = 0; for (int c = 0; c < 4; c++) a |= (uint64_t)X.stick[c] << 10 * c; for (int i = 0; i < 5; i++) p[1 + i] = (uint8_t)(a >> 8 * i); p[6] = (uint8_t)(X.arm << 7 | X.ack << 6 | 5); }
    x_crc(p, (int)(n & 255)); made = k; memcpy(made_p, p, 13); return true;
}
static float wave[4096], noise[65536];
static void chirps(const uint16_t *v, int n, int sf, double t, double cfo, double a, double ppm) {      // t: start in samples; ppm: one crystal makes the carrier and the chips
    const double M = 1 << sf, S = 2 * M * (1 - ppm * 1e-6); double ph = 0;
    for (int s = 0; s < n; s++) {
        const double len = v[s] == QUARTER ? S / 4 : S, at = v[s] >= DOWN ? 0 : v[s];
        for (long i = t < 0 ? 0 : (long)ceil(t); i < 11600 && (double)i < t + len; i++) {
            const double x = ((double)i - t) / S + at / M, f = (v[s] >= DOWN ? -.5 : .5) * (x - floor(x) - .5) + cfo / 1.625e6; ph += f; ph -= floor(ph);
            const int k = (int)(ph * 4096) & 4095; buffer[2 * i] += (int16_t)(a * wave[(k + 1024) & 4095]); buffer[2 * i + 1] += (int16_t)(a * wave[k]);
        }
        t += len;
    }
}
static bool hw_record(int64_t start, int want) {
    if (now + 90 <= (double)start) now = (double)start; else now += 90;      // the chip needs that long to begin: woken later, it loses the start of the packet
    J.t0 = (int64_t)now; if (want > 11600) want = 11600; for (int i = 0; i < 2 * want; i++) buffer[i] = (int16_t)(100 * noise[(rand() ^ rand() << 7) & 65535]);
    const double end = now + want / 1.625;
    if (X.on) for (long k = (long)floor((now - X.t0) / x_per()) - 1; X.t0 + (double)k * x_per() < end; k++) {
        const double t = X.t0 + (double)k * x_per(); uint8_t p[13]; if (k < 0 || t > X.off_at || (abs(X.tx_seq[x_index(k)] - channel) > 1 && abs(X.tx_seq[x_index(k)] - channel) != 16) || t + 60 * x_sym() < now || !x_packet(k, p)) continue;
        uint16_t v[90]; int m = 0; while (m < xr()->preamble) v[m++] = 0; v[m++] = 8; v[m++] = 16; v[m++] = DOWN; v[m++] = DOWN; v[m++] = QUARTER; if (xr()->sf < 7) { v[m++] = 1; v[m++] = 1; } m += encode_li(p, xr()->nb, v + m, xr()->sf, xr()->cr);
        const int off = X.tx_seq[x_index(k)] - channel; chirps(v, m, xr()->sf, (t - now) * 1.625, (long_mirrored ? -1 : 1) * (X.ppm * (2400.4 + channel) - tuned_hz + (abs(off) == 1 ? off * 1e6 : 0)), off ? X.amp * (abs(off) == 1 ? .4 : .03) : X.amp, X.ppm);      // the next channel is heard too, weaker, and those 16 MHz away
    }
    now = end + (link_solo ? 20 : 390); core1 = end + (link_solo ? 1500 : 450); in_job = true; link_q = buffer; job(want); in_job = false; return true;
}
static void hw_wait(void) { if (now < core1) now = core1; now += 10; }
// The radio's side of telemetry: takes the pieces, flips its bit for each.
static void hw_reply(int64_t launch, int ch) {
    const double sfd0 = X.t0 + (xr()->preamble + 2) * x_sym(); const long k = lround(((double)launch + xr()->launch - sfd0) / x_per()); const long n = X.n0 + k; const double off = (double)launch + xr()->launch - (sfd0 + (double)k * x_per());
    if (now > (double)launch - 445) { printf("FAILED  %s: reply prepared %.0f us late\n", what, now - (double)launch + 445); bad++; }
    now = (double)launch + plan_us() + 60; if (!X.on || (double)launch > X.off_at) return;
    X.replies++; X.wrong_time += fabs(off) > 25; X.wrong_channel += ch != X.tx_seq[x_index(k)]; if (C.sure && fabs(X.ppm * (2400.4 + ch) - trim_at(trim_now, 2398 + ch) * 976.5625) > 8000) X.wrong_hz++; if (X.denom < 2 || n & (X.denom - 1)) { X.wrong_time++; return; }
    memset(buffer, 0, sizeof buffer); const int pre = rp->preamble; static uint16_t v[90]; memcpy(v, plan, (size_t)plan_n * 2); chirps(v + pre, plan_n - pre, rp->sf, 100, 0, 1000, 0); long_out_t o; const long_fmt_t f = fmt_of(L.row);
    const float was = long_trim; long_trim = 0; const bool good = long_decode(buffer, 11600, &f, 100, 8, 0, true, NULL, &o); long_trim = was;
    if (!good) { X.wrong_code++; return; }
    uint8_t *p = o.p; const int nb = rp->nb, x = init_of(p, nb); if (x != (n & 255)) { X.wrong_code++; return; }
    X.heard_at = now; int piece; const uint8_t *d; int size;
    if (nb == 13) { piece = p[0] >> 3; d = p + 1; size = 10; } else { piece = p[1] & 127; d = p + 2; size = 5; }
    if ((p[0] & 3) == 0) { X.rssi = -(int)d[0]; X.lq = d[2]; if (X.wifi_left) X.wifi_left--; return; }
    if (X.wifi_left && X.wifi_left < 3) X.wifi_left--;
    if (piece == 1 && X.next != 1) { X.next = 1; X.got_n = 0; }
    if (piece == X.next || (piece == 0 && X.next > 1)) {
        memcpy(X.got + X.got_n, d, (size_t)size); X.got_n += size; X.ack = !X.ack; X.next = piece ? X.next + 1 : 1;
        if (!piece) { const int len = X.got[1] + 2; if (X.got[0] == 0xC8 && len <= X.got_n && crsf_crc8(X.got + 2, len - 3) == X.got[len - 1]) { X.messages++; memcpy(X.last, X.got + 3, sizeof X.last - 1); } else X.wrong_code++; X.got_n = 0; }
    }
}
static double off_ppm = 17;                        // the crystal of the transmitter against that of the receiver
static void transmitter(int row, int denom, double snr) {
    static const uint8_t uid[6] = {9, 8, 0x21, 0x43, 0x65, 0x86}; memset(&X, 0, sizeof X); X.model = 255; memcpy(X.uid, uid, 6); if (row & 1) X.uid[5]++; X.row = row; X.denom = denom; X.on = true; X.hybrid = row == 1 || row == 5;
    X.t0 = now + 5000; X.amp = 100 * pow(10, snr / 20); X.ppm = off_ppm; X.off_at = 1e18; X.n0 = 960 + rand() % 256; X.i0 = rand() % 240; X.heard_at = -1e9; X.sync_at = X.t0 - 1e6; X.next = 1; for (int c = 0; c < 4; c++) X.stick[c] = (uint16_t)(200 + 150 * c); made = -1;
    link_from_uid(X.uid); memcpy(X.tx_seq, seq, 240); if (long_mirrored != !(X.uid[5] & 1)) bad++;
}
// What happens in a run, and when.
static struct { double at; void (*f)(void); } script[12]; static int scripts; static double begun;
static void script_run(void) { for (int k = 0; k < scripts; k++) if (script[k].f && now - begun >= script[k].at * 1e6) { void (*const f)(void) = script[k].f; script[k].f = NULL; f(); } }
static void add(double at, void (*f)(void)) { script[scripts].at = at; script[scripts++].f = f; }
static void stop(void) { C.stop = true; }
static void off(void) { X.off_at = now; }
static double back_at; static unsigned frames_off;
static void check_off(void) { frames_off = O.channels; CHECK(now - O.last > 900000); }
static void on_again(void) { CHECK(O.channels == frames_off); CHECK(O.lq == 0); X.off_at = 1e18; back_at = now; O.gap = 0; }
static void move(void) { X.stick[0] = 900; X.arm = true; }
static void wish(void) { X.wifi_left = 6; X.arm = false; }
static void other_rate(void) { X.row = X.row == 0 ? 3 : 0; X.t0 = now + 3000; X.n0 = 960 + rand() % 256; X.i0 = rand() % 240; X.sync_slot = 0; made = -1; }
static void run(int row, int denom, double snr, double seconds) {
    static char w[80]; snprintf(w, sizeof w, "%d Hz 1:%d %g dB", elrs_rates[row].hz, denom, snr); what = w; rate_last = -1; elrs_model = 255; memset(&O, 0, sizeof O); fc_n = fc_at = 0; begun = now; scripts = 0;
    transmitter(row, denom, snr); link_begin(); C.lost_us = C.now = hw_now(); add(seconds, stop);
}
static void go(void) { link_run(); }        // until stop(), or until the radio asked for the web page
static void report(void) {
    const double valid = F.slots ? 100. * F.valid / F.slots : 0;
    printf("ok      %-18s link after %5d ms, confirmed %5d ms | packets %5.1f %% late %u doubtful %u | locks %u back %u lost %u wrong %u | frames %u gap %.0f ms | replies %u refused %u, texts %u, lq %d | probes %u seen %u seeks %u found %u first %u tested %u | decode %d us (most %d), left %d us, off %d us\n",
        what, F.lock_ms - (int)(begun / 1000), F.sure_ms ? F.sure_ms - (int)(begun / 1000) : -1, valid, F.late, F.doubt, F.locks, F.back, F.lost, F.wrong, O.channels, O.gap / 1000, X.replies, F.refused, X.messages, X.lq, F.probes, F.seen, F.seeks, F.found, F.first, F.tested, F.decs ? (int)(F.dec_sum / F.decs) : 0, F.dec_max, F.spare_min, F.err_max);
}
static int crsf_of(int v) { return elrs_rates[X.row].nb == 13 ? 2 * v : (int)scale_to(v, 0, 1023, 172, 1811); }
static void sticks(void) { for (int c = 0; c < 4; c++) CHECK(O.ch[c] == crsf_of(X.stick[c])); CHECK((O.ch[4] > 992) == X.arm); }
static int tests(int only) {
    for (int row = 0; row < RATES; row++) if (only < 0 || only == row) {
        for (int k = 0; k < 4; k++) {              // a usual link, a weak one, telemetry in every second slot, and a transmitter that is near
            srand(100 * row + k); const double least = (double[]){-1, -4, -2, -7, 4, 3}[row]; run(row, k == 2 ? 2 : (int[]){64, 32, 32, 16, 128, 128}[row], k == 1 ? least : k == 3 ? 43 : 15, k == 1 ? 45 : k == 2 ? 60 : 25); go(); report();
            CHECK(F.sure_ms); CHECK(F.valid > F.slots * (k == 1 ? .8 : k == 2 && row == 4 ? .45 : k == 2 && row == 5 ? .92 : .95)); CHECK(F.lost == 0); CHECK(F.wrong == 0); sticks(); CHECK(O.gap < 150000);
            CHECK(X.replies > 0); CHECK(!X.wrong_time); CHECK(!X.wrong_channel); CHECK(!X.wrong_hz); CHECK(!X.wrong_code); if (k != 1) CHECK(X.messages > 1); CHECK(stored == (unsigned)row);
        }
        srand(row); run(row, 32, 12, 40); add(12, off); add(13, check_off); add(17, on_again); add(25, move); add(30, wish); go(); report(); printf("        back after a loss of 5 s, largest gap from then on %.0f ms\n", O.gap / 1000);
        CHECK(F.back == 1 || (F.locks == 2 && F.lost == 1)); sticks();      // now and then the search on the waiting channel is faster than the look at the old place
        CHECK(C.wifi_ask);
        // Crystals that differ much, first as delivered, then from the power-on with the stored trim, then another transmitter
        static const double far[6] = {57, 57, -57, 37, 37, -37}; trim_set = stored_trim = 0; trim_to(0);
        for (int k = 0; k < 6; k++) {
            srand(20 * row + k); off_ppm = far[k]; if (k == 3) stored_trim = 0; trim_set = stored_trim; trim_to(trim_set); run(row, 8, k % 3 ? 43 : 12, k % 3 == 2 ? 60 : 30); go(); report(); printf("        crystal %g ppm off: trim %d, stored %d, offset left %.0f Hz\n", off_ppm, trim_set, stored_trim, L.cfo);
            CHECK(F.sure_ms); CHECK(F.lost <= 1);      // the other transmitter takes up to 45 s: only some turns look without the stored trim. A wrong explanation of the first packet can give a lock that is dropped again
            CHECK(F.valid > F.slots * (row == 4 ? .8 : row == 5 ? .9 : .95)); sticks(); CHECK(!X.wrong_hz); CHECK(!X.wrong_channel); CHECK(!X.wrong_code); CHECK(X.messages > 1); CHECK(fabs(trim_hz(trim_set) - off_ppm * 2440) < 7000); CHECK(fabs(trim_hz(trim_set) + (long_mirrored ? -L.cfo : L.cfo) - off_ppm * 2440) < (row > 3 ? 2500 : 1000));      // noise. A tone step is 25.4 kHz at 500 and 333 Hz, 3.2 to 12.7 kHz at the others
        }
        {   // A lock that no SYNC packet confirms, and that is lost again, must not change the trim: the place of the lost link counts from that
            X.on = false; C.stop = C.sure = false; scripts = 0; link_begin(); add(20, stop); begun = now; trim_was = 50; trim_to(trim_set = -90); link_follow(false); CHECK(F.lost == 1); CHECK(trim_set == 50); CHECK(trim_now == 50);
        }
        off_ppm = 17; trim_set = stored_trim = 0; trim_to(0);
        srand(row + 50); run(row, 32, 12, 60); add(15, other_rate); go(); report(); CHECK(O.lq > 50); CHECK(now - O.last < 1e5);
    }
    printf(bad ? "%d errors\n" : "ok      no errors\n", bad); return bad != 0;
}
int main(int argc, char **argv) {
    for (int i = 0; i < 4096; i++) wave[i] = (float)sin(2 * M_PI * i / 4096);
    for (int i = 0; i < 65536; i++) noise[i] = (float)(sqrt(-2 * log((rand() + 1.) / (RAND_MAX + 2.))) * cos(2 * M_PI * rand() / RAND_MAX));
    return tests(argc > 1 ? atoi(argv[1]) : -1);
}
