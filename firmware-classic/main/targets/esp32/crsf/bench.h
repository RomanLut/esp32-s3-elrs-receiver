// SPDX-License-Identifier: GPL-3.0-or-later
// Bench build (platformio.ini, env esp32_bench): text commands on UART0. BIND phrase | BIND - | RUN seconds | CRSF seconds (with CRSF on UART0 too) | MODEL n (-1 off) | TLM 0/1 | POWER mW | TRIM (what is in use) | TRIM n (for the next search; nothing is stored from then on) | GAIN code (-1: by itself) | GAINS (levels at several gains) |
// LOG (events of the last run) | SPEED (of the decoder's inner parts) | TXTEST, TXSTEP and WIFITEST (below, for the calibration of the power) | WIFI (the web page) | ? Measurements only; the receiver itself is the same.
#pragma once
#include "esp_ipc.h"
static int bench_poll(char *l, int room) {        // a line, or 0
    static char b[200]; static int n; uint8_t c; while (uart_read_bytes(UART_NUM_0, &c, 1, 0) == 1) { if (c == '\r') continue; if (c != '\n') { if (n < (int)sizeof b - 1) b[n++] = (char)c; continue; } b[n] = 0; const int k = n; n = 0; if (k) { snprintf(l, (size_t)room, "%s", b); return k; } }
    return 0;
}
static bool crsf_say(const void *d, size_t n) { uart_write_bytes(UART_NUM_0, d, n); return true; }
static void bench_open(void *arg) { (void)arg; uart_driver_install(UART_NUM_0, 1024, 2048, 0, NULL, 0); }
static void bench_begin(void) {
    const uart_config_t c = {.baud_rate = ELRS_BENCH, .data_bits = UART_DATA_8_BITS, .parity = UART_PARITY_DISABLE, .stop_bits = UART_STOP_BITS_1, .source_clk = UART_SCLK_DEFAULT};
    esp_ipc_call_blocking(1, bench_open, NULL); uart_param_config(UART_NUM_0, &c); uart_set_pin(UART_NUM_0, 1, 3, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE); reply("\nREADY %s, reset %d, heap %u\n", S.bound ? "bound" : "not bound", (int)esp_reset_reason(), (unsigned)esp_get_free_heap_size());
}
static void bench_report(int seconds) {
    reply("RUN %d s: %d Hz ratio 1:%d %s model %d | link after %d ms, confirmed %d ms (0: never) | slots %u valid %u (%d.%d%%) doubtful %u late %u missed %u | locks %u back %u lost %u wrong %u\n", seconds, rp->hz, H.denom, C.hybrid ? "hybrid" : "wide", H.model == 255 ? -1 : H.model, F.lock_ms, F.sure_ms,
        F.slots, F.valid, F.slots ? (int)(100ll * F.valid / F.slots) : 0, F.slots ? (int)(1000ll * F.valid / F.slots % 10) : 0, F.doubt, F.late, F.missed, F.locks, F.back, F.lost, F.wrong);
    reply("  search: probes %u seen %u seeks %u found %u near %u first %u tested %u | decode %d us, most %d | left %d us | time off <= %d us | offset %d Hz\n", F.probes, F.seen, F.seeks, F.found, F.near, F.first, F.tested, F.decs ? (int)(F.dec_sum / F.decs) : 0, F.dec_max, F.spare_min, F.err_max, (int)L.cfo);
    reply("  replies %u sent %u late %u slow %u refused %u | setup <= %d us, back <= %d us, step off <= %d cycles, att %d | pieces %u confirmed %u messages %u restarts %u uplink %u\n", F.replies, T.sent, T.late, T.slow, F.refused, T.setup, T.back, T.off, T.att, D.pieces, D.acks, D.messages, D.restarts, H.ul_count);
    reply("  CRSF: channels %u, link %u, no room %u, longest gap %u ms, over 100 ms: %u, filtered %u | from the flight controller: %u frames | lq %d rssi %d\n", C.frames, C.links, C.full, (unsigned)C.gap_max, C.gaps, C.gate.jumps, D.heard, C.link.lq, C.link.rssi);
    reply("  level %d.%d dB peak %d gain %u (%u changes) | tune <= %u us | recordings ok %u late %u dead %u, filter %d,%d us | heap %u\n", (int)J.level, (int)(J.level * 10) % 10, (int)J.peak, gain_code, gain_changes, tune_most / 240, sr_count.ok, sr_count.late, sr_count.dead, sr_count.most[0] / 240, sr_count.most[1] / 240, (unsigned)esp_get_free_heap_size());
    reply("  sticks"); for (int k = 0; k < CHANNELS; k++) reply(" %d", C.chan[k]); reply("\nEND\n");
}
// The web server through UART0, for tests/classic_web_board.py: "HTTP n", then n bytes of a request in parts of up to 120 (what fits into the port while the flash is written), each after a '.'. The answer comes as "=n" and n bytes, "=0" ends it.
static void bench_tunnel(void *arg) {
    (void)arg; static uint8_t b[1024]; char l[200]; int n;
    for (;;) {
        if (!bench_poll(l, sizeof l)) { vTaskDelay(1); continue; }
        if (sscanf(l, "HTTP %d", &n) != 1) { reply("web page is open\n"); continue; }
        const int s = socket(AF_INET, SOCK_STREAM, 0); const struct sockaddr_in to = {.sin_family = AF_INET, .sin_port = htons(80), .sin_addr.s_addr = htonl(INADDR_LOOPBACK)}; const struct timeval wait = {.tv_sec = 12};
        bool ok = s >= 0 && !connect(s, (const struct sockaddr *)&to, sizeof to); if (s >= 0) setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &wait, sizeof wait);
        for (int k; n > 0; n -= k) { reply("."); const int part = n < 120 ? n : 120; k = uart_read_bytes(UART_NUM_0, b, (uint32_t)part, pdMS_TO_TICKS(2000)); if (k != part) { ok = false; break; } if (ok) ok = send(s, b, (size_t)k, 0) == k; }
        const struct timeval soon = {.tv_usec = 400000}; for (int k; ok && (k = recv(s, b, sizeof b, 0)) > 0;) { reply("=%d\n", k); uart_write_bytes(UART_NUM_0, b, (size_t)k); setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &soon, sizeof soon); }
        if (s >= 0) close(s); reply("=0\n");
    }
}
static int bench_float(const void *a, const void *b) { const float x = *(const float *)a, y = *(const float *)b; return x < y ? -1 : x > y; }
static void bench_gains(void) {                   // noise and the strongest signal on the waiting channel, in blocks of 0.1 ms: a transmitter comes there every 1 to 3 s
    hw_tune(HOME); static float v[1200];
    for (int g = 20; g <= (int)gain_max && g <= 90; g += 6) {
        gain_code = (unsigned)g; apply_gain(); int n = 0; float top = 0; const int64_t end = hw_now() + 3300000;
        while (hw_now() < end) { J.kind = JOB_PROBE; hw_record(0, 4000); hw_wait(); esp_task_wdt_reset(); for (int k = 0; k < 24; k++) { float s = 0; for (int i = 163 * k; i < 163 * k + 163; i++) s += (float)stream_q[2 * i] * stream_q[2 * i] + (float)stream_q[2 * i + 1] * stream_q[2 * i + 1]; s /= 163; if (n < 1200) v[n++] = s; if (s > top) top = s; } }
        qsort(v, (size_t)n, sizeof *v, bench_float); reply("G gain %d: noise %.1f dB (median %.1f) strongest %.1f dB, rms %d\n", g, 10 * log10f(v[n / 10] + 1), 10 * log10f(v[n / 2] + 1), 10 * log10f(top + 1), (int)sqrtf(top));
    }
    gain_code = GAIN_HIGH; apply_gain(); reply("END\n");
}
static void bench_dump(int count) {               // DUMP n: the recordings after a preamble was seen on the waiting channel, and those that showed it. DUMP -n: any recordings
    static int16_t first[1400]; const bool any = count < 0; count = abs(count); hw_tune(HOME); hw_sleep(hw_now() + 1000);
    for (int k = 0; k < count;) {
        J.kind = JOB_PROBE; hw_record(0, 700); hw_wait(); esp_task_wdt_reset(); if (J.sf != 7 && !any) continue;
        const int64_t t0 = J.t0; memcpy(first, link_q, sizeof first); J.kind = JOB_SEEK; J.row = 1; hw_record(0, 9600); hw_wait();
        reply("DUMP %d %d %d %d\n", (int)(J.t0 - t0), J.ok, (int)J.near ? (int)(J.near - J.t0) : 0, gain_code); uart_write_bytes(UART_NUM_0, first, sizeof first); uart_write_bytes(UART_NUM_0, link_q, 9600 * 4); k++;
    }
    int64_t part[5] = {0}; enum { N = 300 };                 // where the time of a short look goes, us
    for (int k = 0; k < N; k++) {
        const int64_t a = hw_now(); prepare_rx(); const int64_t b = hw_now(); J.kind = JOB_PROBE; hw_record(0, 700); const int64_t c = hw_now(); hw_wait(); const int64_t d = hw_now();
        part[0] += b - a; part[1] += J.t0 - b; part[2] += c - J.t0; part[3] += J.done - c; part[4] += d - J.done; esp_task_wdt_reset();
    }
    reply("prepare %d, record call to first sample %d, to the end of core 0's filter %d, search %d, back %d\nEND\n", (int)(part[0] / N), (int)(part[1] / N), (int)(part[2] / N), (int)(part[3] / N), (int)(part[4] / N));
}
// NOISE gain: the quietest tenth of 0.1 ms blocks on every channel, dB, 0.15 s each. A line for ten channels
static void bench_noise(int g) {
    static float v[1200]; gain_code = (unsigned)g; apply_gain();
    for (int ch = 0; ch < 80; ch++) {
        hw_tune(ch); hw_sleep(hw_now() + 1000); int n = 0; const int64_t end = hw_now() + 150000;
        while (hw_now() < end) { J.kind = JOB_PROBE; hw_record(0, 4000); hw_wait(); esp_task_wdt_reset(); for (int k = 0; k < 24 && n < 1200; k++) { float s = 0; for (int i = 163 * k; i < 163 * k + 163; i++) s += (float)stream_q[2 * i] * stream_q[2 * i] + (float)stream_q[2 * i + 1] * stream_q[2 * i + 1]; v[n++] = s / 163; } }
        qsort(v, (size_t)n, sizeof *v, bench_float); if (ch % 10 == 0) reply("N %d:", ch); reply(" %d", (int)lrintf(10 * log10f(v[n / 10] + 1))); if (ch % 10 == 9) reply("\n");
    }
    gain_code = GAIN_HIGH; apply_gain(); reply("END\n");
}
// CPU cycles of the transform, the best of 50: that of esp-dsp, the C version, the one in use; then of a whole symbol. Differences between the results in 1/1000 of the average value
#include "dsps_fft2r.h"
static void bench_speed(void) {
    static lcf_t a[256], b[256], c[256]; dsps_fft2r_init_fc32(NULL, 256); long_init(5);
    for (int sf = 5; sf <= 8; sf++) {
        const int n = 1 << sf; unsigned t[5] = {~0u, ~0u, ~0u, ~0u, ~0u}; float worst = 0, sum = 0;
        for (int k = 0; k < 50; k++) {
            for (int i = 0; i < n; i++) a[i] = b[i] = c[i] = (lcf_t){(float)((int)(esp_random() % 2000) - 1000), (float)((int)(esp_random() % 2000) - 1000)};
            uint32_t s[4]; portDISABLE_INTERRUPTS(); s[0] = esp_cpu_get_cycle_count(); dsps_fft2r_fc32((float *)a, n); s[1] = esp_cpu_get_cycle_count(); lfft_run(b, n, true); s[2] = esp_cpu_get_cycle_count(); long_fft(c, n); s[3] = esp_cpu_get_cycle_count(); portENABLE_INTERRUPTS();
            for (int i = 0; i < 3; i++) if (s[i + 1] - s[i] < t[i]) t[i] = s[i + 1] - s[i];
            for (int i = 0; i < n; i++) { const float d = fabsf(a[i].r - c[i].r) + fabsf(a[i].i - c[i].i) + fabsf(a[i].r - b[i].r) + fabsf(a[i].i - b[i].i); if (d > worst) worst = d; sum += fabsf(a[i].r); }
            long_init(sf); const uint32_t u = esp_cpu_get_cycle_count(); long_symbol(stream_q, STREAM_MAX, .5f * (float)(k & 1) + 10, true, false); const uint32_t v = esp_cpu_get_cycle_count() - u; if (v < t[3 + (k & 1)]) t[3 + (k & 1)] = v;
        }
        reply("%d values: esp-dsp %u, C %u, in use %u, a whole symbol %u, between two samples %u cycles, off by %d\n", n, t[0], t[1], t[2], t[3], t[4], (int)(1000 * worst / (sum / (50.f * (float)n))));
    }
    reply("END\n");
}
// TXTEST channel back-off(0.25 dB) seconds: telemetry packets one after another on one channel
static void bench_tx(int ch, int back, int seconds) {
    const elrs_rate_t *const was = rp; const int back_was = tx_back; for (int k = 0; k < RATES; k++) if (elrs_rates[k].hz == 250) rp = &elrs_rates[k];
    tx_back = back; memset(&T, 0, sizeof T); static const uint16_t mid[7] = {8, 16, DOWN, DOWN, QUARTER, 1, 1}; const int64_t end = hw_now() + seconds * 1000000ll; char l[8];
    while (hw_now() < end && !bench_poll(l, sizeof l)) { memset(plan, 0, 28); memcpy(plan + 14, mid, 14); for (int i = 21; i < 43; i++) plan[i] = (uint16_t)(esp_random() & ((1u << rp->sf) - 1)); plan_n = 43; hw_reply(hw_now() + 900, ch); esp_task_wdt_reset(); }
    reply("OK TXTEST packets=%u late=%u slow=%u attenuation %d, level register %d\n", T.sent, T.late, T.slow, T.att, (int)(int8_t)DPORT_REG_READ(TPWR)); rp = was; tx_back = back_was; tone_for = NULL;
}
// TXSTEP channel seconds and eight attenuations of 0 to 63 (0.25 dB): the same packets, but each eighth of a chirp's frequencies has its own level. So one short recording shows the curve of the power.
static void bench_step(const char *l) {
    int c, s, a[8]; if (sscanf(l, "%d %d %d %d %d %d %d %d %d %d", &c, &s, a, a + 1, a + 2, a + 3, a + 4, a + 5, a + 6, a + 7) != 10) { reply("ERR numbers\n"); return; }
    for (int k = 0; k < RATES; k++) if (elrs_rates[k].hz == 250) rp = &elrs_rates[k];
    tone_for = NULL; tone_table(); const int all = 2 << rp->sf; for (int j = 0; j < all; j++) { tone_up[j] |= (uint16_t)((-a[j * 8 / all] & 63) << 10); tone_down[j] |= (uint16_t)((-a[7 - j * 8 / all] & 63) << 10); }
    bench_tx(c, 21 + (int8_t)DPORT_REG_READ(TPWR), s);       // attenuation 64: these six bits are 0 in it, and those of the table count
}
// WIFITEST channel power(0.25 dBm) seconds rate(10: 12 Mbit/s): Wi-Fi frames as a reference for the power. In a start of its own, because the receiver has no Wi-Fi interface.
static RTC_NOINIT_ATTR struct { uint32_t mark; int ch, power, seconds, rate; } bench_w;
static bool bench_wifi_asked(void) { const bool y = bench_w.mark == 0x57494649; bench_w.mark = 0; return y; }
static void bench_wifi(void) {
    const wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT(); ESP_ERROR_CHECK(esp_wifi_init(&cfg)); ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM)); ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    const esp_err_t e = esp_wifi_config_80211_tx_rate(WIFI_IF_STA, (wifi_phy_rate_t)bench_w.rate); ESP_ERROR_CHECK(esp_wifi_start()); esp_wifi_set_ps(WIFI_PS_NONE); esp_wifi_set_channel((uint8_t)bench_w.ch, WIFI_SECOND_CHAN_NONE); esp_wifi_set_max_tx_power((int8_t)bench_w.power);
    int8_t got = 0; esp_wifi_get_max_tx_power(&got); static uint8_t f[1200]; memset(f, 0xA5, sizeof f); static const uint8_t head[24] = {0x08, 0, 0, 0, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 2, 0, 0, 0, 0, 1, 2, 0, 0, 0, 0, 1, 0, 0}; memcpy(f, head, 24);
    unsigned n = 0, bad = 0; const int64_t end = esp_timer_get_time() + bench_w.seconds * 1000000ll; char l[8]; reply("OK sending\n");
    while (esp_timer_get_time() < end && !bench_poll(l, sizeof l)) { if (esp_wifi_80211_tx(WIFI_IF_STA, f, sizeof f, false) == ESP_OK) n++; else { bad++; vTaskDelay(1); } }
    reply("OK WIFITEST frames=%u waits=%u power %d of 4 per dBm, rate setting %d\n", n, bad, got, (int)e); vTaskDelay(20); esp_restart();
}
static void bench(void) {
    reply("gain_max %u\n", gain_max);
    for (char l[200];;) {
        int v; esp_task_wdt_reset(); if (!bench_poll(l, sizeof l)) { vTaskDelay(1); continue; }
        if (!strcmp(l, "BIND -")) { S.bound = false; reply(settings_store() ? "OK\n" : "ERR flash\n"); }
        else if (!strncmp(l, "BIND ", 5)) { uid_from_text(l + 5, S.uid); S.bound = true; bind_now(); reply(settings_store() ? "OK bound\n" : "ERR flash\n"); }
        else if (sscanf(l, "RUN %d", &v) == 1) {
            if (!S.bound) { reply("ERR not bound\n"); continue; }
            bench_logged = 0; memset(&T, 0, sizeof T); memset(&sr_count, 0, sizeof sr_count); tune_most = gain_changes = 0; const int keep = rate_last; link_begin(); rate_last = keep; const int64_t t = C.lost_us = C.now = hw_now(); bench_end = t + v * 1000000ll; while (!C.stop) link_run(); bench_end = 0;
            F.lock_ms -= F.lock_ms ? (int)(t / 1000) : 0; if (F.spare_min == 1 << 30) F.spare_min = 0; F.sure_ms -= F.sure_ms ? (int)(t / 1000) : 0; bench_report(v);
        } else if (sscanf(l, "MODEL %d", &v) == 1) { elrs_model = v < 0 ? 255 : (uint8_t)v; reply(settings_store() ? "OK\n" : "ERR flash\n"); }
        else if (!strncmp(l, "TRIM", 4)) { if (sscanf(l + 4, "%d", &v) == 1 && abs(v) <= TRIM_MAX) { trim_to(trim_set = v); keep_off = true; } reply("OK trim %d, stored %d\n", trim_set, S.trim); }
        else if (sscanf(l, "TLM %d", &v) == 1) { tlm_on = v; reply(settings_store() ? "OK\n" : "ERR flash\n"); }
        else if (sscanf(l, "POWER %d", &v) == 1) reply(!tlm_power_set(v) ? "ERR 10, 25, 50, 100 or 130\n" : settings_store() ? "OK\n" : "ERR flash\n");
        else if (sscanf(l, "GAIN %d", &v) == 1) { gain_fixed = false; if (v >= 0) { gain_code = (unsigned)v; apply_gain(); gain_fixed = true; } else gain_set(GAIN_HIGH); reply("OK gain %u\n", gain_code); }
        else if (!strncmp(l, "LOGS ", 5)) { snprintf(bench_only, sizeof bench_only, "%s", l[5] == '-' ? "" : l + 5); reply("OK\n"); }
        else if (!strcmp(l, "LOG")) { for (unsigned n = bench_logged > 700 ? bench_logged - 700 : 0, k; k = n % 700, n < bench_logged; n++) reply("%d %c %d.%d %d %d.%d %d\n", bench_log[k].t, bench_log[k].what, (int)bench_log[k].a, abs((int)(bench_log[k].a * 10)) % 10, (int)bench_log[k].b, (int)bench_log[k].c, abs((int)(bench_log[k].c * 10)) % 10, (int)bench_log[k].d); reply("END\n"); }
        else if (sscanf(l, "DUMP %d", &v) == 1) bench_dump(v);
        else if (sscanf(l, "CRSF %d", &v) == 1) {      // as RUN, but UART0 is a port for the flight controller meanwhile. Two lines of text come before and after it
            reply("OK\n"); uart_wait_tx_done(UART_NUM_0, 100); port_first = 0; memset(&T, 0, sizeof T); const int keep = rate_last; link_begin(); rate_last = keep; C.lost_us = C.now = hw_now(); bench_end = C.now + v * 1000000ll; while (!C.stop) link_run(); bench_end = 0; port_first = 1; bench_report(v);
        } else if (sscanf(l, "NOISE %d", &v) == 1) bench_noise(v < 14 ? 14 : v > (int)gain_max ? (int)gain_max : v); else if (!strcmp(l, "GAINS")) bench_gains(); else if (!strcmp(l, "SPEED")) bench_speed();
        else if (!strncmp(l, "TXTEST ", 7)) { int c = 29, b = 80, s = 5; sscanf(l + 7, "%d %d %d", &c, &b, &s); bench_tx(c < 2 ? 2 : c > 79 ? 79 : c, b < -40 ? -40 : b > 127 ? 127 : b, s); }
        else if (!strncmp(l, "TXSTEP ", 7)) bench_step(l + 7);
        else if (!strncmp(l, "WIFITEST ", 9)) { int c = 5, b = 52, s = 5, r = 10; sscanf(l + 9, "%d %d %d %d", &c, &b, &s, &r); bench_w.ch = c; bench_w.power = b; bench_w.seconds = s; bench_w.rate = r; bench_w.mark = 0x57494649; vTaskDelay(20); esp_restart(); }
        else if (!strcmp(l, "WIFI")) { reply("OK restarting into the web page\n"); vTaskDelay(20); web_restart(); }
        else reply("%s, rate %d, telemetry %d, model %d, gain %u of %u\nEND\n", S.bound ? "bound" : "not bound", S.rate < 0 ? 0 : elrs_rates[S.rate].hz, tlm_on, elrs_model == 255 ? -1 : elrs_model, gain_code, gain_max);
    }
}
