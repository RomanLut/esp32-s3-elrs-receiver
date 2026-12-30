// SPDX-License-Identifier: GPL-3.0-or-later
// ESP8266 telemetry replies: LoRa chirps from the PHY's tone generator. The packet before a reply is recorded, the reply goes out at
// once, and that packet is decoded afterwards (as in ../firmware-c3). Radio path from ESP-AnalogRadio (kaboom748, GPL-3.0) and
// ESP8266_2.4GHz_SSB_TRX (SP8ESA, MIT). See "Safety and law" in ../README.md.
// In RUN: off at boot and again after every run, made-up values. In CRSF: telemetry of the flight controller, TLM OFF turns it off. TXON | TXDRY (everything but the radio) | TXOFF | TXSHIFT us | TXWDT (timer test, sends nothing)
#pragma once
#define COMBO_RF_LINK                             // replies also while the ARM switch is on
#include "downlink.h"
extern "C" { void NmiTimSetFunc(void (*)(void)); void set_txdc_pbus(int gain, int8_t *dc, int apply); }
#define TONE1 0x600005B8u
#define TONE2 0x600005BCu
#define TONE3 0x600005C4u
#define PBUS_CMD 0x60000594u
#define PBUS_STAT 0x600005A0u
#define RX_CTRL 0x60009B08u
#define KMASK 0x3FFu
#define SCALE 0x3FC00u
#define GATE 0x40000u
// Power, set on the web page. apwr is what the ROM call takes: 0.25 dB less for each step above about 100, flatter below; 64 and less give the most, about 22 dBm = 160 mW.
// Calibrated on one D1 mini against its own Wi-Fi frames (12 Mbit/s at 10.5 to 16.5 dBm), density at the same frequency, with an RTL8812BU as receiver: 10.5, 13.7, 18.1, 20.2 and 22.1 dBm.
// Single comparisons spread by 2 dB, and the Wi-Fi level itself is only the chip's own setting: no power meter. What leaks of the carrier stays the same at every power, 26 dB below 100 mW.
struct tlm_power_t { uint8_t mw, apwr; };
static const tlm_power_t tlm_powers[] = {{10, 128}, {25, 111}, {50, 99}, {100, 78}, {160, 64}};      // the last: all that the chip gives
enum { TLM_POWERS = 5, TLM_POWER_USUAL = 3 };
static uint8_t tlm_power = TLM_POWER_USUAL, apwr = 78, apwr_reads = 0xf1;      // and what the register reads then
static bool tlm_power_set(int mw) { for (int i = 0; i < TLM_POWERS; i++) if (tlm_powers[i].mw == mw) { tlm_power = (uint8_t)i; apwr = tlm_powers[i].apwr; apwr_reads = (uint8_t)(319 - apwr); return true; } return false; }
static void tx_scale_back() { ((uint8_t (*)(uint8_t))0x4000678Cu)(0); }        // as after the power-on: the register counts for Wi-Fi frames too
static int upd;                                   // steps per symbol, 1280/13 cycles each; twice as many are not cleaner
static const int PATH_CYC = 32 * 160;             // the path is switched on this long before the first chirp
#define WM(a, v) do { WR(a, v); __asm__ volatile("memw" ::: "memory"); } while (0)
static int8_t kup[512], kdn[512]; static uint16_t plan[64]; static int plan_n, plan_us; enum { DOWN = 1000, QUARTER };      // plan: values of up-chirps, or these; 34 to 61 symbols
static history_t H; static int8_t dc[2]; static uint8_t uid4, uid5;
static struct { int mode, shift; bool rf_next; unsigned planned, refused, res[8]; int late; unsigned slow; uint32_t on, on_max, tune_max, plan_max; int spare; unsigned wd, was14, scale_moved; uint32_t scale_max; bool mark; } T;
unsigned HOT elrs_crc14(const uint8_t *d, int n, unsigned crc) {
    for (int i = 0; i < n; i++) { crc ^= (unsigned)d[i] << 6; for (int b = 0; b < 8; b++) crc = crc & 0x2000 ? (crc << 1) ^ 0x2E57 : crc << 1; crc &= 0x3fff; }
    return crc;
}
// ---- carrier off: normal end, error paths, and a non-maskable timer that works with interrupts disabled ----
static volatile uint32_t wd_fired, tone_word;     // tone_word carries the gate bit only in a real reply
static inline __attribute__((always_inline)) void gate_off() { WM(TONE1, RD(TONE1) & ~GATE); }
static void IRAM_ATTR txclk(int on) { ((void (*)(int))0x4000650Cu)(on); }
static void IRAM_ATTR wd_isr() { tone_word &= ~GATE; gate_off(); wd_fired++; T1I = 0; }
static void IRAM_ATTR wd_start(uint32_t us) { wd_fired = 0; T1C = 0; T1I = 0; TEIE |= TEIE1; ETS_FRC1_INTR_ENABLE(); T1L = us * 5; T1C = (1 << TCTE) | (TIM_DIV16 << TCPD) | (TIM_EDGE << TCIT) | (1 << TCAR); }
static void wd_stop() { T1C = 0; TEIE &= ~TEIE1; T1I = 0; }
static inline __attribute__((always_inline)) uint16_t pb_rd(uint8_t sel, uint8_t bank) { return ((uint32_t (*)(uint32_t, uint32_t))0x400074D8u)(sel, bank) & 0x1ff; }
static bool IRAM_ATTR pb(uint8_t sel, uint8_t bank, uint16_t v) {
    WM(PBUS_CMD, (RD(PBUS_CMD) & 0xFFFF0001u) | (bank & 3u) << 14 | (v & 0x1ffu) << 5 | (sel & 7u) << 2 | 2u);
    const uint32_t t = cyc(); bool ok = true; while (RD(PBUS_STAT) & 0x80000000u) if (cyc() - t > 8000) { ok = false; break; }
    WM(PBUS_CMD, RD(PBUS_CMD) & ~2u); return ok;
}
static struct { uint32_t t1, t2, t3, pbc, rx; uint16_t p0, p2, p7, p1, p6, d0, d1; } sv;
static void path_save() { sv.t1 = RD(TONE1) & ~GATE; sv.t2 = RD(TONE2) & ~GATE; sv.t3 = RD(TONE3) & ~GATE; sv.pbc = RD(PBUS_CMD); sv.rx = RD(RX_CTRL); sv.p0 = pb_rd(0, 1); sv.p2 = pb_rd(2, 1); sv.p7 = pb_rd(7, 1); sv.p1 = pb_rd(1, 1); sv.p6 = pb_rd(6, 1); sv.d0 = pb_rd(0, 2); sv.d1 = pb_rd(1, 2); }
static bool IRAM_ATTR __attribute__((noinline)) path_on() {      // in the fast memory: from the flash it took longer than PATH_CYC once in 15 times
    WM(RX_CTRL, RD(RX_CTRL) | 0x08000000u); WM(PBUS_CMD, RD(PBUS_CMD) | 1u); gate_off(); WM(TONE2, RD(TONE2) & ~GATE); WM(TONE3, RD(TONE3) & ~GATE);
    if (!pb(0, 1, 0) || pb_rd(0, 1) != 0) return false;                         // transmit gain 0, or nothing is sent
    if (!pb(0, 2, (uint16_t)dc[0]) || !pb(1, 2, (uint16_t)dc[1])) return false;
    if (!(pb(2, 1, 1) && pb(7, 1, 95) && pb(1, 1, 127) && pb(6, 1, 127)) || pb_rd(0, 1) != 0) return false;
    txclk(1); return true;
}
static void path_off() {
    gate_off(); txclk(0); WM(PBUS_CMD, RD(PBUS_CMD) | 1u);
    pb(6, 1, sv.p6); pb(1, 1, sv.p1); pb(7, 1, sv.p7); pb(2, 1, sv.p2); pb(0, 1, sv.p0); pb(0, 2, sv.d0); pb(1, 2, sv.d1);
    WM(TONE1, sv.t1); WM(TONE2, sv.t2); WM(TONE3, sv.t3); WM(RX_CTRL, sv.rx); WM(PBUS_CMD, sv.pbc & ~2u);
}
static int IRAM_ATTR ana_rd(int reg) { return ((int (*)(int, int, int))0x40007268u)(98, 1, reg) & 0xff; }       // synthesizer registers
static int IRAM_ATTR scale_rd() { return ((int (*)(int, int, int))0x40007268u)(0x77, 0, 9) & 0xff; }         // where the ROM call puts apwr
static bool IRAM_ATTR scale_set() {               // written and read back before every reply
    const uint32_t c = cyc(); T.scale_moved += scale_rd() != apwr_reads; ((uint8_t (*)(uint8_t))0x4000678Cu)(apwr); const bool ok = scale_rd() == apwr_reads;
    const uint32_t d = cyc() - c; if (d > T.scale_max) T.scale_max = d; return ok;
}
static bool IRAM_ATTR pll_ok() { return (ana_rd(7) & 0xD8) == 0xC0; }
// Bit 7 is the one libphy's wait_rfpll_cal_end() waits for. Bits 3 and 4 were set at 2100-2300 MHz, below the range (TXPLL); they were not set at 2700-2900.
// The synthesizer stays in the middle of the channel, as for receiving. So what leaks of its carrier and the mirrored signal fall into the channel too, and no tuning is needed after
// a reply: the first packet after it would come while the frequency still settles. The channel table holds the trim (trim.h), so a reply goes out on the transmitter's own frequency.
static inline bool ours(int slot) { return T.mode && H.denom >= 2 && !(slot & (H.denom - 1)); }
static void HOT reply_codes(const uint8_t *pkt) {     // 8 or 13 bytes
    static const uint16_t mid[7] = {8, 16, DOWN, DOWN, QUARTER, 1, 1}; const int pre = rp->preamble, m = rp->sf < 7 ? 7 : 5;       // the two fixed chirps only at SF5 and SF6
    memset(plan, 0, 2 * pre); memcpy(plan + pre, mid, 2 * m); plan_n = pre + m + encode_li(pkt, rp->nb, plan + pre + m, rp->sf, rp->cr); plan_us = ((4 * plan_n - 3) << rp->sf) * 4 / 13;
}
// Choose and encode the reply for `slot`: link statistics or a piece of telemetry (downlink.h).
static bool HOT __attribute__((noinline)) reply_plan(int slot, int64_t now) {
    uint8_t pkt[8]; if (!prepare_stats(&H, slot, now + 6000, (unsigned)seed, pkt)) { T.refused++; return false; }
    const int piece = dl_plan(&H, slot, now); if (piece >= 0) dl_packet(pkt, piece, slot, (unsigned)seed);
    if (rp->nb == 13) { uint8_t p[13]; full_from_short(pkt, piece >= 0 ? D.piece : nullptr, slot, (unsigned)seed16, p); reply_codes(p); } else reply_codes(pkt);
    T.planned++; return true;
}
static void IRAM_ATTR play(uint32_t dl, uint32_t off) {
    uint32_t rem = 0; int w = 0; const unsigned all = upd;
    for (int n = 0; n < plan_n; n++) {
        const unsigned c = plan[n], len = c == QUARTER ? all / 4 : all, at = c >= DOWN ? 0 : 2 * c; const int8_t *k = c >= DOWN ? kdn : kup;
        for (unsigned j = 0; j < len; j++) {
            const uint32_t v = k[(j + at) & (all - 1)] & KMASK; int l; while ((l = (int32_t)(cyc() - dl)) < 0) {}
            WM(TONE1, tone_word | v); if (l > w) w = l;
            if (!(j & 7) && l < 20) ring_take();
            dl += 98; rem += 6; if (rem >= 13) { rem -= 13; dl++; }
        }
    }
    while ((int32_t)(cyc() - dl) < 0) {}
    WM(TONE1, off); if (w > T.late) T.late = w; T.slow += w > 160;
}
static const void *tab_for;                       // the rate these tables are for
static void reply_tables() {
    tab_for = rp; upd = 2 << rp->sf;
    float eu = 0, ed = 0;                         // rounding error carried on, so the phase stays right
    for (int j = 0; j < upd; j++) {
        const float f = (L_mirror ? -10.4f : 10.4f) * ((j + .5f) / upd - .5f), xu = f + eu, xd = ed - f; const int ku = (int)floorf(xu + .5f), kd = (int)floorf(xd + .5f);
        eu = xu - ku; ed = xd - kd; kup[j] = (int8_t)ku; kdn[j] = (int8_t)kd;
    }
}
static void reply_warm() {                        // silent pass: loads the code
    memset(plan, 0, sizeof plan); plan_n = 43; tone_word = RD(TONE1) & ~(KMASK | SCALE | GATE); const uint32_t ps = xt_rsil(15); play(cyc() + 3000, tone_word); xt_wsr_ps(ps); tone_word = 0; T.late = 0; T.slow = 0;
}
static void reply_begin() {                       // once per run, interrupts still on
    const int m = T.mode, s = T.shift; const bool k = T.mark; memset(&T, 0, sizeof T); memset(&D, 0, sizeof D); dl_link(); T.mode = m; T.shift = s; T.mark = k; T.spare = 1 << 30; memset(&H, 0, sizeof H); H.model = 255; H.sync_slot = H.rc_slot = H.last_slot = -1;
    reply_tables(); NmiTimSetFunc(wd_isr); set_txdc_pbus(0, dc, 0);       // the library's own balance for gain 0, made at every start. Best as it is: 9 and 11 beside it the carrier was as strong as the signal
    reply_warm();
}
// res: 0 sent (or would have been), 1 too late, 2 PLL not ready, 3 path or gain not right, 4 carrier-off timer fired
static void HOT __attribute__((noinline)) turnaround(uint32_t launch, int ch) {
    const uint32_t t0 = cyc(); hop(ch); const uint32_t d = cyc() - t0; if (d > T.tune_max) T.tune_max = d;
    const bool rf = T.mode == 2, set = scale_set(); int r = 0; const int32_t left = (int32_t)(launch - PATH_CYC - cyc()); if (left < T.spare) T.spare = left;
    if (!set) r = 3; else if (!pll_ok()) r = 2; else if (left < 160 || left > 320000) r = 1;
    else {
        path_save(); if (sv.p0) T.was14++;
        const uint32_t base = RD(TONE1) & ~(KMASK | SCALE | GATE);
        while ((int32_t)(cyc() - (launch - PATH_CYC)) < 0) {}
        tone_word = base | (rf ? GATE : 0); wd_start(plan_us + 220); const uint32_t on = cyc();
        if (rf && !path_on()) r = 3;
        if ((int32_t)(launch - cyc()) < 0) r = 1;
        if (!r) play(launch, base);
        tone_word = 0; gate_off(); if (rf) path_off();
        T.on = (cyc() - on) / 160; if (T.on > T.on_max) T.on_max = T.on;
        wd_stop(); if (wd_fired) { T.wd += wd_fired; r = 4; }
    }
    T.res[r]++;
}
static void reply_report() {
    Serial.printf("TX mode=%d ratio=1:%u planned=%u refused=%u | done=%u late=%u pll=%u path=%u timer=%u | pieces=%u confirmed=%u messages=%u restarts=%u uplink=%u | us on<=%u tune<=%u plan<=%u spare>=%d, steps late<=%d cycles (over 1 us: %u), was14=%u, power setting moved=%u (%u us), dc=%d,%d sync=%u reject=%u rssi=%d snr=%d/4\n",
        T.mode, H.denom, T.planned, T.refused, T.res[0], T.res[1], T.res[2], T.res[3], T.res[4], D.pieces, D.acks, D.messages, D.restarts, H.ul_count, T.on_max, T.tune_max / 160, T.plan_max / 160, T.spare == 1 << 30 ? 0 : T.spare / 160, T.late, T.slow, T.was14, T.scale_moved, T.scale_max / 160, dc[0], dc[1], H.match_count, H.rejected_sync, H.rssi, H.snr_q4);
}
static bool reply_command(const char *l) {
    int v;
    if (!strcmp(l, "TXOFF")) { T.mode = 0; Serial.printf("OK off\n"); return true; }
    if (!strcmp(l, "TXDRY")) { T.mode = 1; Serial.printf("OK dry\n"); return true; }
    if (!strcmp(l, "TXON")) { T.mode = 2; Serial.printf("OK on for the next run\n"); return true; }
    if (sscanf(l, "TXSHIFT %d", &v) == 1 && v >= -400 && v <= 400) { T.shift = v; Serial.printf("OK shift\n"); return true; }
    if (sscanf(l, "MARK %d", &v) == 1) { T.mark = v; Serial.printf("OK mark\n"); return true; }       // '!' over serial before a reply on channels 33-46, for a listener
    if (!strcmp(l, "TXWDT")) {                    // hang with interrupts off, keep writing the carrier bit; the transmit path stays off
        const uint32_t old = RD(TONE1) & ~GATE; NmiTimSetFunc(wd_isr); const uint32_t ps = xt_rsil(15); tone_word = old | GATE; wd_start(3600); const uint32_t t = cyc(); uint32_t d = 0;
        while (cyc() - t < 160 * 20000) { WM(TONE1, tone_word); if (RD(TONE1) & GATE) d = cyc() - t; }
        tone_word = 0; WM(TONE1, old); wd_stop(); xt_wsr_ps(ps); Serial.printf("OK carrier bit last on at %u us of 20000, timer ran %u times\n", d / 160, wd_fired); return true;
    }
    if (!strcmp(l, "TXPLL")) {                    // synthesizer registers at possible and impossible frequencies; receives only
        static const int f[] = {2400, 2440, 2479, 2100, 2200, 2300, 2700, 2800, 2900, 2440};
        for (int m : f) { set_rf_freq_offset(chip6_phy_init_ctrl[1], m, 410); Serial.printf("%d:", m); for (int r = 0; r < 16; r++) Serial.printf(" %02x", ana_rd(r)); Serial.printf("\n"); }
        Serial.printf("OK\n"); return true;
    }
    return false;
}
