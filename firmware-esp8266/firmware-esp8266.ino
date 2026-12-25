// SPDX-License-Identifier: GPL-3.0-or-later
// A bare ESP8266EX as a two-way ExpressLRS 2.4 GHz link (250 Hz): raw samples in, chirps from the tone generator out (reply.h).
// While it follows the link, interrupts are off. CRSF output for a flight controller: crsf.h. An experiment, not for flying.
// The IQ estimator registers (0x6000057C, 0x600005DC, 0x600005E0), tuning and gain calls come from ESP-AnalogRadio
// (kaboom748, GPL-3.0) and ESP8266_2.4GHz_SSB_TRX (SP8ESA, MIT). The hop sequence and CRC seed follow ExpressLRS 4.0 (GPL-3.0).
// Commands, 921600 baud: BIND <binding phrase> | UID <12 hex digits> | BIND - (forget) | RUN [seconds] [threshold] | G rf vga (gain) | ?
// DIAG [seconds] [threshold] [channel] (list every packet heard) | OFS lo hi (accepted frequency offset) | VER 3 or 4 (ExpressLRS version; 3: only RUN and DIAG, only with Wide switches, untested) | BOOT (flash mode, power cycle afterwards)
// TLM ON or TLM OFF (in CRSF: telemetry from the flight controller to the radio, stored; ON as delivered. OFF: nothing is transmitted)
// CRSF [seconds] (output now; without seconds until three lines STOP at 420000 baud) | CRSF ON or CRSF OFF (start at power-on, stored)
// MODEL 0 to 63 or MODEL OFF (Model Match: the receiver number set in the radio, for CRSF, stored)
#include <Arduino.h>
#include <EEPROM.h>
#include <ESP8266WiFi.h>
#include <MD5Builder.h>
extern "C" {
#include "user_interface.h"
void set_rf_freq_offset(int xtal, int mhz, int off);
extern uint8_t chip6_phy_init_ctrl[];
}
#define HOT IRAM_ATTR
#include "lora8266.h"
#define CTRL 0x6000057Cu
#define SUMI 0x600005DCu
#define SUMQ 0x600005E0u
#define DONE 0x80000000u
static const int MAXN = 5200;
static uint32_t *buf; static uint32_t est;
#define RD(a) (*(volatile uint32_t *)(a))
#define WR(a, v) (*(volatile uint32_t *)(a) = (v))
static inline __attribute__((always_inline)) uint32_t cyc() { uint32_t r; asm volatile("rsr %0, ccount" : "=a"(r)); return r; }
static void prep(int len) { WR(CTRL, RD(CTRL) | 1u); est = (RD(CTRL) & 0x7FFA0001u) | ((uint32_t)(len - 1) << 2) | 1u; WR(CTRL, est); }

// One window per `period` cycles. The sums of a window are read when it is done; period 0 = as fast as it goes.
static uint32_t late, worst, tmo, rec0, rec_at;      // rec_at: start at this cycle count, 0 = now
// noipa: the loop's own length sets the sample rate, 128 cycles. A copy the compiler specialises for constant arguments is faster and wrong.
static __attribute__((noipa)) uint32_t IRAM_ATTR record(int n, uint32_t period, int shift) {
    uint32_t *p = buf, *e = buf + n; late = worst = tmo = 0;
    uint32_t t0 = rec_at ? rec_at : cyc() + 200, next = t0; rec0 = t0; rec_at = 0;
    while ((int32_t)(cyc() - t0) < 0) {}
    while (p < e) {
        if (period) {
            uint32_t d; while ((int32_t)(d = cyc() - next) < 0) {}
            if (d > worst) worst = d;
            if (d > 16) late++;
            next += period;
        }
        WR(CTRL, est | 2u);
        int g = 40; while (!(RD(CTRL) & DONE) && --g) {}
        if (!g) tmo++;
        int32_t i = (int32_t)RD(SUMI), q = (int32_t)RD(SUMQ);
        WR(CTRL, est);
        *p++ = ((uint32_t)(i >> shift) << 16) | ((uint32_t)(q >> shift) & 0xffffu);
    }
    return cyc() - t0;
}
// Wait until |I|+|Q| (mean over 8 windows, after a slow DC estimate) passes the threshold.
static bool IRAM_ATTR trigger(int thr, int shift, uint32_t limit, int *peak) {
    int32_t di = 0, dq = 0; *peak = 0; uint32_t t0 = cyc(); int k = 0;
    while (cyc() - t0 < limit) {
        int32_t s = 0;
        for (int j = 0; j < 8; j++) {
            WR(CTRL, est | 2u); int g = 40; while (!(RD(CTRL) & DONE) && --g) {}
            int32_t i = (int32_t)RD(SUMI) >> shift, q = (int32_t)RD(SUMQ) >> shift; WR(CTRL, est);
            di += ((i << 8) - di) >> 9; dq += ((q << 8) - dq) >> 9;
            i -= di >> 8; q -= dq >> 8; s += (i < 0 ? -i : i) + (q < 0 ? -q : q);
        }
        if (++k < 400) continue;
        s >>= 3; if (s > *peak) *peak = s;
        if (s > thr) return true;
    }
    return false;
}
static uint8_t seq[240]; static int seed = -1;           // this link's hop sequence and CRC seed, made from the UID
static int otaver = 4;                                  // VER: ExpressLRS 3.x or 4.x
// OFS: accepted frequency offset, 1/16 bin (0.8 kHz). Crystals differ: one ESP-01S hears its transmitter at -32, which the first limits (-16, 64) refused.
// Packets of the two neighbouring channels fold in 196 away from the real offset, so the window must stay narrower than that.
static int ofs_lo = -112, ofs_hi = 80;
// 3.x puts the place within the hop (1 to 4) into the checksum of control packets, 4.x the packet counter into that of all but SYNC.
static bool good(const lora_pkt_t *o) { const int x = o->init ^ seed; if (otaver == 3) return seed >= 0 && ((o->p[0] & 3) ? x == 0 : !(x & 0xff) && x >> 8 >= 1 && x >> 8 <= 4); return seed >= 0 && ((o->p[0] & 3) == 2 ? x == 0 : (x & 0x3f00) == 0); }
static bool fits(const lora_pkt_t *o, int n) { const int x = o->init ^ seed, t = o->p[0] & 3; return otaver == 3 ? x == (t ? 0 : ((n & 3) + 1) << 8) : x == (t == 2 ? 0 : n & 255); }
static uint32_t record_at(uint32_t t0, int n) { rec_at = t0; record(n, 0, 5); return cyc(); }     // same loop, so the same 128 cycles per sample
static void hop(int ch) { set_rf_freq_offset(chip6_phy_init_ctrl[1], 2400 + ch, 410); }      // ELRS: 2400.4 + ch MHz
#include "reply.h"
#include "diag.h"
#include "crsf.h"
static uint8_t last_rc[8]; static int64_t now_us;
static struct { uint32_t tests, slots, tried, valid, sync, badcrc, nofix, other, late, locks, lost, shifted, recentred, hop_max, dec_max, dec_sum, acq, err_sum; int cfo, per, err_mean; } F;
#define HOME 50
#define SLOT 640000                                     // 4 ms in CPU cycles
// Packet history for the replies. Signal numbers are rough and not calibrated; measured for one packet in 16 to save time.
static void note(const uint8_t *p, int n, int idx) {
    static int rssi = -60, snr = 20; static unsigned heard;
    if (!H.rc_count) heard = 0;                          // new link: measure at once
    if ((T.mode || C.on) && (heard++ & 15) == 0) {       // counts packets, not slots: at telemetry ratio 1:2 every even slot is ours
        uint32_t s = 0; for (int i = 0; i < 128; i++) { const int32_t w = (int32_t)buf[100 + 8 * i], a = w >> 16, b = (int16_t)w; s += (uint32_t)(a * a + b * b) >> 7; }
        int l = 31 - __builtin_clz(s | 1); rssi = -120 + 3 * l + (l && (s >> (l - 1) & 1)); if (rssi > -26) rssi = -26;
    }
    record_frame(&H, p, n, now_us, (unsigned)seed, uid4, uid5, idx, rssi, snr, 0);
}
static void follow(int seconds, int thr) {
    const int NREC = 1350, LEAD = 30; memset(&F, 0, sizeof F); bool locked = false; prep(8);
    const uint32_t ps = xt_rsil(15); uint64_t used = 0; uint32_t mark = cyc();     // 32-bit cycle counter: add it up in pieces, in units of 1024 cycles
    uint64_t total = seconds ? (uint64_t)seconds * 156250u : ~0ull;       // 0: without end
#define TICK() do { const uint32_t c_ = cyc(); used += (c_ - mark) >> 10; mark += (c_ - mark) & ~1023u; if (C.on) { crsf_tick((int64_t)used * 32 / 5); if (C.stop) total = 0; } } while (0)
    while (used < total) {
        if (C.on && C.now - C.lost_us > CRSF_SEARCH) break;               // crsf_run() sets the radio up again
        // 1. wait on one channel for a packet (not 40, the sync channel: hardly any normal packets were seen there)
        hop(HOME); int pk; TICK(); ESP.wdtFeed(); F.acq++;
        prep(32); if (C.on) thr = C.thr; const bool heard = trigger(thr, 7, 16000000, &pk); prep(8); if (!heard) { C.thr = max(C.thr * 7 / 10, 300); continue; }      // 32-sample windows hear mostly the tuned channel
        record(5200, 0, 5); L_buf = buf; L_n = 5200; const uint32_t r0 = rec0; int32_t pos = 40; lora_pkt_t o; bool hit = false;
        while (!hit && lora_find(&pos, &o)) hit = good(&o) && (otaver == 3 ? (o.p[0] & 3) == 0 : (o.p[0] & 3) != 2) && (L_mirror ? -o.cfo16 : o.cfo16) > ofs_lo && (L_mirror ? -o.cfo16 : o.cfo16) < ofs_hi;
        if (!hit) { C.thr = min(C.thr * 5 / 4, 20000); continue; }           // CRSF: a level that other signals pass only now and then
        // SFD time in cycles: 128 cycles per sample, 13 units per sample
        uint32_t tref = r0 + (uint32_t)((int64_t)o.sfd * 128 / 13); int nref = otaver == 3 ? ((o.init ^ seed) >> 8) - 1 : (o.init ^ seed) & 255, per = SLOT - (L_mirror ? -o.cfo16 : o.cfo16) / 4; F.cfo = o.cfo16; const int c16 = o.cfo16;
        // 2. that channel comes three times per cycle: try each place
        for (int cand = 0; cand < 240 && !locked && used < total; cand++) {
            if (seq[cand] != HOME) continue;
            int idx = cand, n = nref, miss = 0, got = 0, cur = -1; uint32_t t = tref; int lim = 30, ws = 0, wv = 0, far = 0; int perf = per << 6;
            for (;;) {
                // next slot that can still be reached
                const uint32_t start_off = (uint32_t)(9 * SYM / 4 * 128 / 13) - LEAD * 128;
                do { t += perf >> 6; n++; if ((n & 3) == 0) idx = (idx + 1) % 240; F.slots += locked; if (locked && !ours(n) && (int32_t)(t + start_off - cyc()) < 6000) { F.late++; miss++; } } while ((int32_t)(t + start_off - cyc()) < 6000);
                TICK(); if (used >= total) break;
                if (seq[idx] != cur) { cur = seq[idx]; const uint32_t c = cyc(); hop(cur); const uint32_t d = cyc() - c; if (d > F.hop_max) F.hop_max = d; }
                const int32_t room = (int32_t)(t + start_off - cyc()); if (room < 0) { F.late += locked; miss += locked; continue; }
                now_us = (int64_t)used * 32 / 5; bool re = false;
                if (locked && ours(n + 1)) { const uint32_t c = cyc(); re = reply_plan(n + 1, now_us); if (re && T.mark && !C.on && seq[(idx + 1) % 240] >= 33 && seq[(idx + 1) % 240] <= 46) USF(0) = '!'; const uint32_t d = cyc() - c; if (d > T.plan_max) T.plan_max = d; if ((int32_t)(t + start_off - cyc()) < 0) { F.late++; continue; } }
                uint32_t c = record_at(t + start_off, NREC); if (C.on) crsf_listen();
                if (re) { cur = seq[(idx + 1) % 240]; turnaround(t + (perf >> 6) - (1732 - T.shift) * 160, cur); if (C.on) crsf_listen(); }
                c = cyc();       // reply first, decode this packet afterwards
                L_buf = buf; L_n = NREC; int fr = 0; F.tried += locked;
                const bool ok = lora_track(LEAD * 13, c16, &o, &fr); const uint32_t d = cyc() - c; if (d > F.dec_max) F.dec_max = d; F.dec_sum += d / 160;
                const int x = o.init ^ seed; bool v = false;
                if (!ok) F.nofix += locked;
                else if (fits(&o, n)) v = true;
                else { F.badcrc += locked; if ((x & 0x3f00) == 0) F.other += locked; }
                if (v) {
                    got++; miss = 0; wv++; if (locked) { F.valid++; F.sync += (o.p[0] & 3) == 2; if ((o.p[0] & 3) == 0) memcpy(last_rc, o.p, 8); note(o.p, n, idx); if (C.on && !crsf_packet(o.p, n, idx)) miss = 9999; }
                    int e = abs(fr) > 160 ? 0 : fr * 12; if (e > 300) e = 300; if (e < -300) e = -300;   // cycles: tone high = we are late
                    // Some transmitters send single packets 17 us late (fr about 222): not followed. But when the search caught just such a packet, all the
                    // others are off and nothing would ever correct it: the link then drifts away and is lost. So three in a row mean that we are off.
                    if (abs(fr) > 160) { F.shifted++; if (++far == 3) { t -= fr * 12; far = 0; F.recentred++; } } else far = 0;
                    t -= e / 4; perf -= e / 4; F.err_sum += abs(e); F.err_mean += e;
                } else miss++;
                // A wrong place in the hop sequence still gets a few packets (neighbouring channels, about 1 in 15), so ask for many
                if (!locked && got >= 12) {
                    locked = true; F.locks++; ws = wv = 0;
                    H.valid = 0; H.last_slot = H.rc_slot = H.sync_slot = -1; H.rc_count = 0; H.matched = false; dl_link();       // slot numbers start again
                    if (C.on) crsf_lock(n);
                }
                if (locked && ++ws == 250) { if (wv < 50 && !C.sure) miss = 9999; ws = wv = 0; }      // and drop a lock that hears too little
                if (!locked) { F.tests += ok; if (--lim <= 0) break; }
                if (locked && miss > (C.sure ? CRSF_LOST : 150)) { C.lost_us = C.now; C.sure = false; locked = false; F.lost++; cand = 240; break; }
                ESP.wdtFeed();
            }
            F.per = perf >> 6;
        }
        locked = false;
    }
    xt_wsr_ps(ps); WR(CTRL, RD(CTRL) & 0x7FFA0000u); C.base += (int64_t)used * 32 / 5; if (C.on) return;
    const uint32_t sent = F.slots;
    Serial.printf("OK RUN %d s: slots=%u valid=%u (%u/s) sync=%u badcrc=%u nothing=%u late=%u locks=%u lost=%u acq=%u shifted=%u recentred=%u | us: retune<=%u decode avg=%u max=%u\n", seconds, sent, F.valid, sent ? (uint32_t)((uint64_t)F.valid * 250 / sent) : 0, F.sync,
        F.badcrc, F.nofix, F.late, F.locks, F.lost, F.acq, F.shifted, F.recentred, F.hop_max / 160, F.tried ? F.dec_sum / F.tried : 0, F.dec_max / 160);
    if (F.valid > F.sync) {                              // four 10-bit channels of the last control packet
        uint32_t c[4]; for (int k = 0; k < 4; k++) c[k] = ((last_rc[1 + k] | (uint32_t)last_rc[2 + k] << 8) >> (2 * k)) & 1023;
        Serial.printf("last sticks: %u %u %u %u (0-1023)\n", c[0], c[1], c[2], c[3]);
    }
}
static void gain(int rf, int vga) {
    if (rf < 0) { if (RD(0x60000594u) & 1u) ((void (*)())0x40007648u)(); return; }
    static const uint8_t t[] = {0, 0x40, 0x60, 0x70, 0x78, 0x7c, 0x7f};
    ((void (*)())0x4000737cu)();
    auto rd = (uint32_t (*)(uint32_t, uint32_t))0x400074d8u; auto f = (void (*)(uint32_t, uint32_t, uint32_t))0x4000747cu;
    f(3, 1, t[rf]); f(3, 2, (rd(3, 2) & 0x1c7u) | ((uint32_t)vga << 3));
}
// ---- binding: UID -> hop sequence and CRC seed, as ExpressLRS 4.0 does ----
static void link_from_uid(const uint8_t *u) {
    uint32_t r = (uint32_t)u[2] << 24 | (uint32_t)u[3] << 16 | (uint32_t)u[4] << 8 | (uint8_t)(u[5] ^ otaver);
    for (int i = 0; i < 240; i++) seq[i] = i % 80 == 0 ? 40 : i % 80 == 40 ? 0 : i % 80;
    for (int i = 0; i < 240; i++) if (i % 80) {
        r = (214013u * r + 2531011u) & 0x7fffffffu; const int j = i / 80 * 80 + (int)((r >> 16) % 79) + 1;
        const uint8_t t = seq[i]; seq[i] = seq[j]; seq[j] = t;
    }
    seed = (((int)u[4] << 8 | u[5]) ^ (otaver == 3 ? 3 : 0x0400)) & 0x3fff; uid4 = u[4]; uid5 = u[5]; L_mirror = !(u[5] & 1);
}
static int g_rf = 4, g_vga = 4;
static void radio() { wifi_set_channel(7); delay(40); set_rf_freq_offset(chip6_phy_init_ctrl[1], 2442, -1638); gain(g_rf, g_vga); }     // right before listening: the Wi-Fi code changes the gain
static bool sampling() {                                 // the recording loop must take 128 cycles per sample
    if (!buf) { Serial.printf("ERR no memory\n"); return false; }
    prep(8); const uint32_t ps = xt_rsil(15), t = record(4000, 0, 5); xt_wsr_ps(ps); const uint32_t c100 = t / 40;      // cycles per sample * 100
    if (c100 >= 12790 && c100 <= 12810) return true;
    Serial.printf("ERR %u.%02u cycles per sample, 128 needed: compiled differently?\n", c100 / 100, c100 % 100); return false;
}
static bool tlm_on = true;                               // TLM
static void crsf_run(int seconds) {                      // 0: until STOP
    radio(); if (!sampling()) return;
    Serial.printf("OK CRSF, %d baud from now on\n", CRSF_BAUD); Serial.flush(); delay(2); Serial.updateBaudRate(CRSF_BAUD);
    memset(&C, 0, sizeof C); C.on = true; C.thr = 2500; for (int k = 0; k < CHANNELS; k++) C.chan[k] = k == 4 || k == 13 ? 191 : 992;      // not received yet: middle, arm switch off
    T.mode = tlm_on ? 2 : 0; reply_begin();
    while (!C.stop) {
        const int left = seconds - (int)(C.base / 1000000); if (seconds && left <= 0) break;
        radio(); C.lost_us = C.now = C.base; follow(seconds ? left : 0, 0);
        while (Serial.available()) crsf_in(Serial.read());
    }
    C.on = C.sure = false; Serial.flush(); delay(2); Serial.updateBaudRate(921600); while (Serial.available()) Serial.read();
    Serial.printf("\nOK CRSF %d s: channel frames=%u link frames=%u buffer full=%u | first after %d ms, longest gap %u ms, gaps over 100 ms: %u | locks=%u filtered=%u level=%d | last part: slots=%u valid=%u late=%u lost=%u shifted=%u recentred=%u lq=%d rssi=%d ratio=1:%u %s model=%d\n",
        (int)(C.base / 1000000), C.frames, C.links, C.full, C.frames ? (int)(C.first_us / 1000) : -1, C.gap_max, C.gaps, C.locks, C.gate.jumps, C.thr, F.slots, F.valid, F.late, F.lost, F.shifted, F.recentred, C.link.lq, C.link.rssi, H.denom, C.hybrid ? "hybrid" : "wide", H.model == 255 ? -1 : H.model);
    if (T.mode) { Serial.printf("Telemetry: frames from the flight controller=%u, replaced by newer=%u, input buffer full=%u\n", D.heard, D.replaced, C.in_full); reply_report(); T.mode = 0; }
    if (H.matched && ((H.model ^ elrs_model) & 63)) {
        if (H.model == 255) Serial.printf("No channels: Model Match is off in the radio, but the receiver has number %d. Type MODEL OFF\n", elrs_model);
        else Serial.printf("No channels: the radio's Model Match does not fit. Switch it off there, or type MODEL %d\n", H.model);
    }
}
// Settings at 7 (CRSF at power-on: 0 = off), 8 (Model Match number) and 11 (telemetry: 0 = off), each with a check byte 2 further on. The sector can hold remains of an earlier
// firmware (on an ESP-01S the original AT firmware had left text there), so a value counts only with its check byte.
static int setting(int at) { const int v = EEPROM.read(at); return EEPROM.read(at + 2) == (v ^ 0xA5) ? v : -1; }
static void setting_store(int at, uint8_t v) { EEPROM.write(at, v); EEPROM.write(at + 2, v ^ 0xA5); Serial.printf(EEPROM.commit() ? "OK stored\n" : "ERR flash\n"); }
static uint32_t auto_at;                                 // when CRSF starts by itself, 0 = not
static void store(const uint8_t *u) {                    // u = nullptr: forget
    for (int i = 0; i < 6; i++) EEPROM.write(1 + i, u ? u[i] : 255);
    EEPROM.write(0, u ? 0xE1 : 255); const bool ok = EEPROM.commit(); seed = -1; if (u) link_from_uid(u);
    Serial.printf(ok ? "OK stored\n" : "ERR flash\n");
}
void setup() {
    Serial.begin(921600); WiFi.persistent(false); wifi_station_set_auto_connect(0); WiFi.setAutoReconnect(false);
    WiFi.mode(WIFI_STA); wifi_station_set_auto_connect(0); wifi_station_set_reconnect_policy(false); wifi_station_disconnect();
    wifi_set_sleep_type(NONE_SLEEP_T); delay(100);          // no scan, no connection: the station has nothing to send
    buf = (uint32_t *)malloc(4 * MAXN); EEPROM.begin(16);
    if (EEPROM.read(0) == 0xE1) { uint8_t u[6]; for (int i = 0; i < 6; i++) u[i] = EEPROM.read(1 + i); link_from_uid(u); }
    if (setting(8) >= 0 && setting(8) < 64) elrs_model = setting(8);
    tlm_on = setting(11) != 0;
    Serial.printf("\nREADY %s, %s\n", buf ? tlm_on ? "ELRS 250 Hz, telemetry on" : "ELRS 250 Hz, telemetry off" : "ERR no memory", seed >= 0 ? "bound" : "not bound: type BIND <binding phrase>");
    if (buf && seed >= 0 && setting(7) != 0) { auto_at = (millis() + 1500) | 1; Serial.printf("CRSF starts in 1.5 s. A line with only ? prevents it\n"); }
}
void loop() {
    static char l[160]; static unsigned n = 0;
    if (auto_at && (int32_t)(millis() - auto_at) >= 0) { auto_at = 0; crsf_run(0); }
    if (!Serial.available()) return;
    const char c = Serial.read(); if (c == '\r') return; if (c != '\n') { if (n < sizeof l - 1) l[n++] = c; return; }
    l[n] = 0; n = 0; int a = 10, b = 1000; if (!l[0]) return;
    if (auto_at) { if (strcmp(l, "?")) return; auto_at = 0; }       // before the start nothing else counts: it could be noise from a flight controller at another speed
    if (!strcmp(l, "BIND -")) store(nullptr);
    else if (!strncmp(l, "BIND ", 5) && l[5]) {
        MD5Builder m; uint8_t h[16]; m.begin(); m.add(String("-DMY_BINDING_PHRASE=\"") + (l + 5) + "\""); m.calculate(); m.getBytes(h); store(h);
        Serial.printf("UID %u,%u,%u,%u,%u,%u (compare with your radio's; keep it private)\n", h[0], h[1], h[2], h[3], h[4], h[5]);
    } else if (!strncmp(l, "UID ", 4) && strlen(l) == 16) {
        uint8_t u[6]; for (int i = 0; i < 6; i++) { const char h[3] = {l[4 + 2 * i], l[5 + 2 * i], 0}; u[i] = strtol(h, 0, 16); } store(u);
    } else if (sscanf(l, "VER %d", &a) == 1 && (a == 3 || a == 4)) {
        otaver = a; if (EEPROM.read(0) == 0xE1) { uint8_t u[6]; for (int i = 0; i < 6; i++) u[i] = EEPROM.read(1 + i); link_from_uid(u); } Serial.printf("OK version %d.x until reset\n", a);
    } else if (sscanf(l, "OFS %d %d", &a, &b) == 2 && a < b) { ofs_lo = a; ofs_hi = b; Serial.printf("OK offset\n");
    } else if (!strcmp(l, "CRSF ON") || !strcmp(l, "CRSF OFF")) { setting_store(7, l[6] == 'N');
    } else if (!strcmp(l, "TLM ON") || !strcmp(l, "TLM OFF")) { tlm_on = l[5] == 'N'; setting_store(11, tlm_on);
    } else if (!strcmp(l, "MODEL OFF") || (sscanf(l, "MODEL %d", &a) == 1 && a >= 0 && a < 64)) { elrs_model = l[6] == 'O' ? 255 : a; setting_store(8, elrs_model);
    } else if (!strncmp(l, "CRSF", 4)) { a = 0; sscanf(l + 4, "%d", &a); if (seed < 0) Serial.printf("ERR not bound\n"); else if (otaver == 3) Serial.printf("ERR only with VER 4\n"); else crsf_run(constrain(a, 0, 3600));
    } else if (!strcmp(l, "BOOT")) { Serial.printf("OK flash mode\n"); Serial.flush(); delay(50); ESP.rebootIntoUartDownloadMode();
    } else if (!strncmp(l, "DIAG", 4)) {
        int ch = HOME; b = 2500; sscanf(l + 4, "%d %d %d", &a, &b, &ch); a = constrain(a, 1, 60); ch = constrain(ch, 0, 79);
        if (seed < 0 || !buf) Serial.printf(buf ? "ERR not bound\n" : "ERR no memory\n"); else { Serial.printf("listening for %d s\n", a); Serial.flush(); radio(); diag(a, b, ch); }
    } else if (reply_command(l)) {
    } else if (!strncmp(l, "RUN", 3)) {
        sscanf(l + 3, "%d %d", &a, &b); if (seed < 0) Serial.printf("ERR not bound\n"); else { Serial.printf("listening for %d s\n", a = constrain(a, 1, 300)); Serial.flush(); radio();
            if (sampling()) { if (otaver == 3) T.mode = 0; if (T.mode == 2) a = min(a, 60); radio(); reply_begin(); D.demo = true; radio(); follow(a, b); if (T.mode) reply_report(); if (T.mode == 2) T.mode = 0; } }
    } else if (sscanf(l, "G %d %d", &a, &b) == 2 && a >= 0 && a <= 6 && b >= 0 && b <= 7) { g_rf = a; g_vga = b; Serial.printf("OK gain\n"); }
    else Serial.printf("%s | BIND <binding phrase>, UID <12 hex>, BIND -, RUN [seconds] [threshold], DIAG [seconds] [threshold] [channel], VER 3|4, OFS lo hi, BOOT, CRSF [seconds], CRSF ON|OFF, TLM ON|OFF, MODEL n|OFF, G rf vga\n", seed >= 0 ? "bound" : "not bound");
}
