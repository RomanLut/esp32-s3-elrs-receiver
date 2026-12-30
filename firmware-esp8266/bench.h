// SPDX-License-Identifier: GPL-3.0-or-later
// Bench only (build flag BENCH): replies on one fixed channel for a spectrum analyser, and ordinary Wi-Fi frames as a reference for the power.
// TXTEST channel kind apwr ask centre offset dc0 dc1 steps seconds
//   kind: 0 reply packets, 1 one steady tone, 2 transmit path on without a tone. ask: 0.24 dB per step down. centre: tone generator codes of 78.125 kHz.
//   offset: added to the synthesizer, 1/1024 MHz. dc0, dc1: added to the library's balance. steps: per symbol, 128 or 256.
// WIFITEST channel seconds power(0.25 dBm) pause(ms) rate (10: 12 Mbit/s OFDM, 0 to 3: 802.11b)
#pragma once
#include <algorithm>
extern "C" { int wifi_send_pkt_freedom(uint8_t *buf, int len, bool sys_seq); void system_phy_set_max_tpw(uint8_t max_tpw); }
static int16_t bk_up[256], bk_dn[256];
static void bench_play(uint32_t dl, uint32_t off, int upd, int inc, int frac) {
    uint32_t rem = 0; int w = 0; const int mask = upd - 1;
    for (int n = 0; n < 43; n++) {
        const unsigned c = plan[n], len = c == QUARTER ? upd / 4 : upd, at = c >= DOWN ? 0 : c * (upd / 64); const int16_t *k = c >= DOWN ? bk_dn : bk_up;
        for (unsigned j = 0; j < len; j++) {
            const uint32_t v = (uint32_t)k[(j + at) & mask]; int l; while ((l = (int32_t)(cyc() - dl)) < 0) {}
            WM(TONE1, tone_word | v); if (l > w) w = l;
            dl += inc; rem += frac; if (rem >= 13) { rem -= 13; dl++; }
        }
    }
    while ((int32_t)(cyc() - dl) < 0) {}
    WM(TONE1, off); if (w > T.late) T.late = w;
}
static void bench_tx(int ch, int kind, int apwr, int ask, int kc, int off, int d0, int d1, int upd, int secs) {
    radio(); memset(&T, 0, sizeof T); NmiTimSetFunc(wd_isr); int8_t lib[2]; set_txdc_pbus(0, lib, 0); dc[0] = lib[0] + d0; dc[1] = lib[1] + d1;
    float eu = 0, ed = 0;
    for (int j = 0; j < upd; j++) {
        const float f = kind ? 0 : (L_mirror ? -10.4f : 10.4f) * ((j + .5f) / upd - .5f), xu = kc + f + eu, xd = kc - f + ed; const int ku = (int)floorf(xu + .5f), kd = (int)floorf(xd + .5f);
        eu = xu - ku; ed = xd - kd; bk_up[j] = ku & KMASK; bk_dn[j] = kd & KMASK;
    }
    unsigned n = 0, bad = 0, fired = 0; const uint32_t end = millis() + secs * 1000u; int sc = 0;
    set_rf_freq_offset(chip6_phy_init_ctrl[1], 2400 + ch, 410 - kc * 80 + off); delay(1); const int before = scale_rd(); ((uint8_t (*)(uint8_t))0x4000678Cu)((uint8_t)apwr); sc = scale_rd();
    while ((int32_t)(millis() - end) < 0) {
        memset(plan, 0, 28); static const uint16_t mid[7] = {8, 16, DOWN, DOWN, QUARTER, 1, 1}; memcpy(plan + 14, mid, 14); for (int i = 21; i < 43; i++) plan[i] = RANDOM_REG32 & 63;
        const uint32_t ps = xt_rsil(15); path_save(); const uint32_t base = RD(TONE1) & ~(KMASK | SCALE | GATE), idle = base | (kc & KMASK);
        tone_word = base | (((256 - ask) & 255) << 10) | (kind == 2 ? 0 : GATE); wd_start(3600); const uint32_t launch = cyc() + PATH_CYC;
        const bool ok = path_on(); if (ok) bench_play(launch, idle, upd, upd == 256 ? 49 : 98, upd == 256 ? 3 : 6);
        tone_word = 0; gate_off(); path_off(); wd_stop(); fired += wd_fired; bad += !ok; n++; xt_wsr_ps(ps); ESP.wdtFeed(); delayMicroseconds(2400);
        if (Serial.available()) break;
    }
    Serial.printf("OK TXTEST packets=%u bad=%u timer=%u late<=%d cycles, scale register %02x -> %02x, dc library %d,%d used %d,%d\n", n, bad, fired, T.late, before, sc, lib[0], lib[1], dc[0], dc[1]); T.late = 0;
}
static void bench_wifi(int wch, int secs, int tpw, int pause, int rate) {
    tx_scale_back();
    wifi_set_channel(wch); delay(20); system_phy_set_max_tpw(tpw); wifi_set_user_fixed_rate(FIXED_RATE_MASK_ALL, (uint8)rate);
    free(buf); buf = nullptr; uint8_t *const f = (uint8_t *)malloc(1200); if (!f) return;      // the Wi-Fi library needs memory for the frames, and buf takes nearly all
    memset(f, 0xA5, 1200); static const uint8_t head[24] = {0x08, 0, 0, 0, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 2, 0, 0, 0, 0, 1, 2, 0, 0, 0, 0, 1, 0, 0}; memcpy(f, head, 24);
    unsigned n = 0, bad = 0; const uint32_t end = millis() + secs * 1000u;
    while ((int32_t)(millis() - end) < 0) { if (wifi_send_pkt_freedom(f, 1200, false)) bad++; else n++; delay(pause); if (Serial.available()) break; }
    delay(5); free(f); buf = (uint32_t *)malloc(4 * MAXN);
    Serial.printf("OK WIFITEST frames=%u refused=%u%s\n", n, bad, buf ? "" : ", restart the board");
}
// NOISE mhz lna rf vga: levels of 100 us windows on one frequency at one gain, as percentiles; NOISE alone after a scan of the Wi-Fi stations: SCAN
static void bench_noise(int mhz, int lna, int rf, int vga) {
    radio(); set_rf_freq_offset(chip6_phy_init_ctrl[1], mhz, 0); auto rd = (uint32_t (*)(uint32_t, uint32_t))0x400074d8u; auto f = (void (*)(uint32_t, uint32_t, uint32_t))0x4000747cu; static const uint8_t t[] = {0, 0x40, 0x60, 0x70, 0x78, 0x7c, 0x7f};
    f(2, 1, lna > 1 ? (uint32_t)lna : lna ? 0x1fc : 0x184); f(3, 1, rf > 6 ? (uint32_t)rf : t[rf]); f(3, 2, (rd(3, 2) & 0x1c7u) | ((uint32_t)vga << 3)); prep(8); static uint16_t v[2000];
    for (int k = 0; k < 2000; k++) {
        const uint32_t ps = xt_rsil(15); record(130, 0, 2); xt_wsr_ps(ps); int32_t a = 0, b = 0; float s = 0; for (int i = 2; i < 130; i++) { a += (int32_t)buf[i] >> 16; b += (int16_t)buf[i]; } a >>= 7; b >>= 7;
        for (int i = 2; i < 130; i++) { const float x = ((int32_t)buf[i] >> 16) - a, y = (int16_t)buf[i] - b; s += x * x + y * y; } v[k] = (uint16_t)min(65535.f, sqrtf(s / 128) * 1.25f); if (!(k & 63)) ESP.wdtFeed(); delayMicroseconds(150);
    }
    std::sort(v, v + 2000); Serial.printf("OK NOISE %d MHz lna %d rf %d vga %d: level*10 at 2%%=%u 10%%=%u 50%%=%u 90%%=%u 98%%=%u 99.5%%=%u\n", mhz, lna, rf, vga, v[40], v[200], v[1000], v[1800], v[1960], v[1990]);
}
// BEACON mhz lna rf vga (decimal; rf above 6: the register value itself): levels folded at 102.4 ms, the interval of Wi-Fi beacons; of 64 values for each 0.1 ms the seventh lowest, so that a transmitter with pauses drops out.
static void bench_beacon(int mhz, int lna, int rf, int vga) {
    radio(); set_rf_freq_offset(chip6_phy_init_ctrl[1], mhz, 0); auto rd = (uint32_t (*)(uint32_t, uint32_t))0x400074d8u; auto f = (void (*)(uint32_t, uint32_t, uint32_t))0x4000747cu; static const uint8_t t[] = {0, 0x40, 0x60, 0x70, 0x78, 0x7c, 0x7f};
    f(2, 1, lna > 1 ? (uint32_t)lna : lna ? 0x1fc : 0x184); f(3, 1, rf > 6 ? (uint32_t)rf : t[rf]); f(3, 2, (rd(3, 2) & 0x1c7u) | ((uint32_t)vga << 3)); prep(8);
    uint16_t *low = (uint16_t *)(buf + 200); memset(low, 0xff, 1000 * 7 * 2); unsigned skipped = 0; const uint32_t ps = xt_rsil(15); uint32_t at = cyc() + 20000;
    for (int k = 0; k < 64; k++) for (int b = 0; b < 1000; b++, at += 16384) {
        if ((b ^ k) & 1) continue;
        if (b % 100 < 2) ESP.wdtFeed();
        if ((int32_t)(at - cyc()) < 300) { skipped++; continue; }
        rec_at = at; record(100, 0, 2); int32_t x = 0, y = 0; uint32_t s = 0; for (int i = 4; i < 100; i += 2) { x += (int32_t)buf[i] >> 16; y += (int16_t)buf[i]; } x /= 48; y /= 48;
        for (int i = 4; i < 100; i += 2) { const int32_t c = ((int32_t)buf[i] >> 16) - x, d = (int16_t)buf[i] - y; s += (uint32_t)(c * c + d * d) / 48; }
        const uint16_t v = (uint16_t)(sqrtf((float)s) * 1.25f); uint16_t *q = low + 7 * b; int i = 6; if (v >= q[6]) continue; while (i > 0 && q[i - 1] > v) { q[i] = q[i - 1]; i--; } q[i] = v;
    }
    xt_wsr_ps(ps); uint16_t *const v = (uint16_t *)(buf + 4200); for (int b = 0; b < 1000; b++) v[b] = low[7 * b + 6]; int top = 0; v[0] = v[1]; for (int b = 1; b < 1000; b++) if (v[b] > v[top]) top = b;
    Serial.printf("around the top bin %d:", top); for (int b = -8; b < 24; b++) Serial.printf(" %u", v[(top + b + 1000) % 1000]);
    std::sort(v, v + 1000); Serial.printf("\nOK BEACON %d MHz lna %d rf %d vga %d skipped %u: level*10 median %u 90%%=%u 98%%=%u 99.5%%=%u top=%u.\n", mhz, lna, rf, vga, skipped, v[500], v[900], v[980], v[995], v[999]);
}
static void time7(int k) {                              // the same for the other rates
    const int was = rate_n; rate_set(k); const uint32_t ps = xt_rsil(15); L_buf = buf; L_n = R.n; L_keep = buf + R.work; uint32_t s[9]; lora_pkt_t o; int e, dr;
    for (int k = 0; k < 2; k++) { s[0] = cyc(); (void)lora7_fetch(400); s[1] = cyc(); lora7_half(0, false, true); s[2] = cyc(); (void)lora7_power(0); s[3] = cyc(); }
    L7_at->rot = -1; s[4] = cyc(); lora7_tables(2); s[5] = cyc(); const bool ok = L_sf == 5 ? lora5_track(390, 20, &o, &e, &dr) : lora7_track(390, 20, &o, &e, &dr, 1 << 20); s[6] = cyc(); (void)lora_repair(&o, lora_always, fix_fits); s[7] = cyc(); (void)lora_soft(&o, fix_fits); s[8] = cyc();
    L_n = R.look; L_pack = L_sf > 6; int32_t pos = 40; int c = 0; if (L_sf == 5) (void)lora5_find(&pos, 0, false, true, &o, lora_always, fix_fits); else (void)lora7_seek(&pos, &c, false, true); const uint32_t y = cyc(); pos = 40; if (L_sf == 5) (void)lora5_find(&pos, 0, true, true, &o, lora_always, fix_fits); else (void)lora7_quick(&pos, 0); const uint32_t z = cyc();
    xt_wsr_ps(ps); Serial.printf("%d Hz: fetch %u half %u power %u tables %u track %d %u repair %u soft %u search in noise %u, quick %u.\n", rp->hz, s[1] - s[0], s[2] - s[1], s[3] - s[2], s[5] - s[4], ok, s[6] - s[5], s[7] - s[6], s[8] - s[7], y - s[8], z - y); rate_set(was);
}
static bool bench_command(const char *l) {
    int y[4] = {2462, 1, 1, 0}; if (!strncmp(l, "BEACON", 6)) { sscanf(l + 6, "%d %d %d %d", y, y + 1, y + 2, y + 3); bench_beacon(constrain(y[0], 2395, 2490), y[1], constrain(y[2], 0, 511), constrain(y[3], 0, 7)); return true; }
    int z[4] = {2450, 1, 1, 0}; if (!strncmp(l, "NOISE", 5)) { sscanf(l + 5, "%d %d %d %d", z, z + 1, z + 2, z + 3); bench_noise(constrain(z[0], 2395, 2490), z[1], constrain(z[2], 0, 511), constrain(z[3], 0, 7)); return true; }
    if (!strncmp(l, "FLOOR ", 6)) {      // FLOOR lna channel: level without a signal for every gain behind the amplifier, 1/10: lowest and middle of 15
        int lna = 0x1f4, ch = 76; sscanf(l, "FLOOR %d %d", &lna, &ch); ch = constrain(ch, 0, HOPS - 1); radio(); L_pack = false; const int was[4] = {gain_fix, gain_lna, gain_rf, gain_vga}; gain_fix = 3; gain_lna = lna;
        for (gain_rf = 0; gain_rf < 7; gain_rf++) for (gain_vga = 0; gain_vga < 8; gain_vga++) {
            int v[15]; for (int k = 0; k < 15; k++) {
                prep(8); const uint32_t ps = xt_rsil(15); hop(ch); agc_set(); delayMicroseconds(200); record_all(2000, 0); xt_wsr_ps(ps);
                int32_t a = 0, b = 0; for (int i = 100; i < 1900; i++) { a += (int32_t)buf[i] >> 16; b += (int16_t)buf[i]; } a /= 1800; b /= 1800; uint64_t e = 0; for (int i = 100; i < 1900; i++) { const int32_t x = ((int32_t)buf[i] >> 16) - a, y = (int16_t)buf[i] - b; e += (uint32_t)(x * x + y * y); }
                v[k] = (int)(10 * sqrtf((float)e / 1800)); delay(1);
            }
            std::sort(v, v + 15); Serial.printf("rf %d vga %d: %d %d\n", gain_rf, gain_vga, v[0], v[7]);
        }
        gain_fix = was[0]; gain_lna = was[1]; gain_rf = was[2]; gain_vga = was[3]; Serial.printf("OK FLOOR\n"); return true; }
    if (!strncmp(l, "GAIN ", 5)) { gain_fix = gain_lna = -1; gain_rf = gain_vga = 0; sscanf(l, "GAIN %d %d %d %d", &gain_fix, &gain_lna, &gain_rf, &gain_vga); if (gain_fix > 3) gain_fix = -1; gain_rf = constrain(gain_rf, 0, 6); gain_vga &= 7; Serial.printf("OK gain %d\n", gain_fix); return true; }
    if (!strcmp(l, "CAP ON") || !strcmp(l, "CAP OFF")) { cap_on = l[5] == 'N'; Serial.printf("OK cap\n"); return true; }
    if (!strcmp(l, "CAL ON") || !strcmp(l, "CAL OFF")) { cal_on = l[5] == 'N'; Serial.printf("OK cal\n"); return true; }
#define OPS(name, code) { uint32_t t0 = cyc(); int x = 1234, y = 5678, z = 0; for (int i = 0; i < 100; i++) asm volatile(code code code code code code code code code code : "+r"(z), "+r"(x) : "r"(y), "r"(buf)); Serial.printf(name " %u ", (cyc() - t0) / 100); }
    if (!strcmp(l, "HURT ON") || !strcmp(l, "HURT OFF") || !strcmp(l, "HURT 2")) { hurt_on = l[5] == '2' ? 2 : l[6] == 'N'; Serial.printf("OK hurt\n"); return true; }
    if (!strncmp(l, "TRIM", 4)) {                                 // TRIM: what is stored. TRIM n: stores it, 1/1024 MHz; 0: as delivered
        int v; (void)rate_free(); if (sscanf(l + 4, "%d", &v) == 1 && abs(v) <= TRIM_MAX) { trim_set = trim_kept = v; again = false; again_keep(); const int i = rate_free(); uint32_t w = trim_word(v); if (i >= 0) ESP.flashWrite(rate_place() + 4 * i, &w, 4); (void)rate_free(); }
        const uint32_t c = cyc(); hop_table(trim_set); Serial.printf("OK trim %d, stored %d, offset %d, table %u us\n", trim_set, trim_kept, L_mirror ? -again_c : again_c, (cyc() - c) / 160); return true; }
    if (!strcmp(l, "FORGET")) { again = held.on = false; again_c = again_perf = 0; guess.on = ghost.on = false; again_keep(); Serial.printf("OK forgotten\n"); return true; }      // as after a power-on
    if (!strncmp(l, "HOPS", 4)) {                                  // hop() against the library's change of the channel: the registers of the synthesizer afterwards, and the time. HOPS 2: the library twice. Registers 6 and 9 are results of the calibration and differ then too
        radio(); hop_table(0); uint32_t a[2] = {0}, m[2] = {0}; int bad = 0, moved = 0; for (int i = 0; i < 3 * HOPS; i++) {
            int r[2][16]; const int ch = i * 37 % HOPS; for (int own = 0; own < 2; own++) { const uint32_t ps = xt_rsil(15); hop((ch + 40) % HOPS); const uint32_t c = cyc(); if (own && !l[4]) hop(ch); else set_rf_freq_offset(chip6_phy_init_ctrl[1], 2400 + ch, 410); const uint32_t d = cyc() - c; xt_wsr_ps(ps); a[own] += d; if (d > m[own]) m[own] = d; for (int k = 0; k < 16; k++) r[own][k] = ana_rd(k); }
            for (int k = 0; k < 16; k++) if (r[0][k] != r[1][k]) { if (k == 6 || k == 9) moved++; else if (bad++ < 12) Serial.printf("channel %d register %d: %02x %02x\n", ch, k, r[0][k], r[1][k]); }
        }
        Serial.printf("OK HOPS: %d registers differ, %d results of the calibration | library %u us, at most %u, hop() %u us, at most %u\n", bad, moved, a[0] / 480 / HOPS, m[0] / 160, a[1] / 480 / HOPS, m[1] / 160); return true; }
    if (!strncmp(l, "DEAF ", 5)) { deaf_s = atoi(l + 5); Serial.printf("OK deaf\n"); return true; }
    int w[2]; if (sscanf(l, "MEM %x %d", (unsigned *)&w[0], &w[1]) == 2) { for (int i = 0; i < w[1]; i++) Serial.printf("%08x%c", RD((uint32_t)w[0] + 4 * i), (i & 7) == 7 ? '\n' : ' '); Serial.printf("\nOK MEM.\n"); return true; }
    if (!strcmp(l, "PBUS")) { gain(-1, 0); wifi_set_channel(11); wifi_station_disconnect(); delay(300); auto rd = (uint32_t (*)(uint32_t, uint32_t))0x400074d8u; for (int b = 0; b < 8; b++) for (int r = 0; r < 4; r++) Serial.printf("%d,%d=%x ", b, r, rd(b, r)); Serial.printf("\nOK PBUS.\n"); return true; }
    if (!strcmp(l, "OPS")) { for (int k = 0; k < 2; k++) { const uint32_t ps = xt_rsil(15);
        OPS("nop", "nop\n") OPS("add", "add %0, %1, %2\n") OPS("mull", "mull %0, %1, %2\n") OPS("mul16s", "mul16s %0, %1, %2\n") OPS("mull+add", "mull %0, %1, %2\n add %1, %0, %2\n") OPS("mul16s+add", "mul16s %0, %1, %2\n add %1, %0, %2\n") OPS("l32i", "l32i %0, %3, 0\n") OPS("l32i+add", "l32i %0, %3, 0\n add %1, %0, %2\n") OPS("l16si", "l16si %0, %3, 0\n") OPS("s32i", "s32i %0, %3, 0\n") OPS("srai", "srai %0, %1, 12\n")
        xt_wsr_ps(ps); } Serial.printf("OK OPS cycles for ten.\n"); return true; }
    if (!strcmp(l, "WIN")) {          // how long the hardware takes for windows of different lengths, and what a register access costs
        radio(); for (int len : {4, 8, 12, 16, 20, 24, 28, 32}) {
            prep(len); const uint32_t ps = xt_rsil(15); uint32_t d[6] = {0}; int32_t x = 0;
            for (int k = 0; k < 64; k++) {
                const uint32_t a = cyc(); WR(CTRL, est | 2u); const uint32_t b = cyc(); while (!(RD(CTRL) & DONE)) {} const uint32_t c = cyc(); x += RD(SUMI); x += RD(SUMQ); const uint32_t e = cyc(); WR(CTRL, est); const uint32_t f = cyc(); while (RD(CTRL) & DONE) {} const uint32_t g = cyc();
                d[0] += b - a; d[1] += c - a; d[2] += e - c; d[3] += f - e; d[4] += g - e;
            }
            const uint32_t t = record(2000, 0, 5); xt_wsr_ps(ps); Serial.printf("len %d: start %.1f until done %.1f two reads %.1f clear %.1f until cleared %.1f | recording %.2f cycles per sample\n", len, d[0] / 64.f, d[1] / 64.f, d[2] / 64.f, d[3] / 64.f, d[4] / 64.f, t / 2000.f);
        }
        prep(8); Serial.printf("OK WIN\n"); return true; }
    if (!strcmp(l, "LATCH")) {
        radio(); static int32_t v[8][10]; for (int len : {8, 16, 24}) {
            prep(len); const uint32_t ps = xt_rsil(15); int same[5] = {0}, stuck = 0, settle[24] = {0};
            for (int k = 0; k < 200; k++) {
                int32_t *r = v[k & 7]; WR(CTRL, est | 2u); { int g = 60; while (!(RD(CTRL) & DONE) && --g) {} stuck += !g; } r[0] = RD(SUMI); r[1] = RD(SUMQ); r[2] = RD(SUMI); r[3] = RD(SUMQ); WR(CTRL, est); r[4] = RD(SUMI); r[5] = RD(SUMQ);
                WR(CTRL, est | 2u); r[6] = RD(SUMI); r[7] = RD(SUMQ); { int g = 60; while (!(RD(CTRL) & DONE) && --g) {} stuck += !g; } r[8] = RD(SUMI); r[9] = RD(SUMQ); WR(CTRL, est); for (int w = 0; w < 70; w++) asm volatile("nop");
                same[0] += r[0] == r[2] && r[1] == r[3]; same[1] += r[0] == r[4] && r[1] == r[5]; same[2] += r[0] == r[6]; same[3] += r[1] == r[7]; same[4] += r[0] == r[8];
            }
            for (int d = 0; d < 24; d++) for (int k = 0; k < 100; k++) {        // read a fixed time after the start: from when on is it the final value?
                const uint32_t a = cyc(); WR(CTRL, est | 2u); while ((int32_t)(cyc() - a) < 4 * len - 40 + 4 * d) {} const int32_t x = RD(SUMI); { int g = 60; while (!(RD(CTRL) & DONE) && --g) {} stuck += !g; } settle[d] += x == (int32_t)RD(SUMI); WR(CTRL, est); for (int w = 0; w < 70; w++) asm volatile("nop");
            }
            xt_wsr_ps(ps); Serial.printf("len %d, of 200 the same: read again %d, after clear %d, after start I %d Q %d, next window %d, stuck %d\n   final when read from cycle %d on in steps of 4:", len, same[0], same[1], same[2], same[3], same[4], stuck, 4 * len - 40);
            for (int d = 0; d < 24; d++) Serial.printf(" %d", settle[d]); Serial.printf("\n");
            for (int k = 0; k < 3; k++) { for (int j = 0; j < 10; j++) Serial.printf(" %d", v[k][j]); Serial.printf("\n"); }
        }
        prep(8); Serial.printf("OK LATCH\n"); return true; }
    if (!strcmp(l, "TIME")) {
        Serial.printf("free memory %u, largest piece %u\n", ESP.getFreeHeap(), ESP.getMaxFreeBlockSize()); const int was = rate_n; rate_set(0);
        const uint32_t ps = xt_rsil(15); L_buf = buf; L_n = 1850; int q; uint32_t s[4]; for (int k = 0; k < 3; k++) { s[0] = cyc(); lora_fetch(400, true); s[1] = cyc(); lora_fft(); s[2] = cyc(); (void)lora_peak(400, true, &q); s[3] = cyc(); }
        lora_pkt_t o; int e, dr; fix_n = -1; L_keep = buf + 1850; const uint32_t c0 = cyc(); const bool ok = lora_track(390, 20, &o, &e, &dr); const uint32_t c1 = cyc(); (void)lora_repair(&o, lora_always, fix_fits); const uint32_t c2 = cyc(); (void)lora_soft(&o, fix_fits); const uint32_t c3 = cyc();
        xt_wsr_ps(ps); Serial.printf("250 Hz cycles: fetch %u fft %u peak %u all %u, track %d %u repair %u soft %u.\n", s[1] - s[0], s[2] - s[1], s[3] - s[2] - (s[2] - s[0]), s[3] - s[2], ok, c1 - c0, c2 - c1, c3 - c2); rate_set(was); for (int k = 1; k < RATES; k++) time7(k); Serial.printf("OK TIME.\n"); return true; }
    if (!strcmp(l, "SCAN")) { gain(-1, 0); wifi_set_channel(1); const int n = WiFi.scanNetworks(false, true); for (int i = 0; i < n; i++) Serial.printf("AP %d channel %d rssi %d\n", i, WiFi.channel(i), WiFi.RSSI(i)); WiFi.scanDelete(); Serial.printf("OK SCAN %d mode %d\n", n, (int)WiFi.getMode()); return true; }
    int a[10] = {40, 0, 64, 0, 0, 0, 0, 0, 128, 5};
    if (!strncmp(l, "TXTEST", 6)) { sscanf(l + 6, "%d %d %d %d %d %d %d %d %d %d", a, a + 1, a + 2, a + 3, a + 4, a + 5, a + 6, a + 7, a + 8, a + 9); bench_tx(constrain(a[0], 2, 79), a[1], a[2] & 255, a[3] & 255, a[4], a[5], a[6], a[7], a[8] == 256 ? 256 : 128, constrain(a[9], 1, 60)); return true; }
    int c = 6, s = 5, p = 82, g = 14, r = 10; if (!strncmp(l, "WIFITEST", 8)) { sscanf(l + 8, "%d %d %d %d %d", &c, &s, &p, &g, &r); bench_wifi(constrain(c, 1, 13), constrain(s, 1, 60), constrain(p, 0, 82), constrain(g, 1, 100), constrain(r, 0, 15)); return true; }
    return false;
}
