// SPDX-License-Identifier: GPL-3.0-or-later
// The classic ESP32 as a receiver for a flight controller, like the ESP-01S in ../../../../../firmware-esp8266: CRSF at 420000 baud from the power-on, telemetry of the flight controller to
// the radio, settings and firmware updates on a web page (web.h). link.h is the receiver itself; this file has the chip's side of it. Included by ../receiver.c instead of its own command loop.
// Serial ports: UART0 (GPIO1 out, GPIO3 in, the USB plug of most boards) and UART1 (GPIO17 out, GPIO16 in), both with the same output, telemetry from either.
// Core 0 plans, records, filters and transmits. Core 1 filters the other half, decodes, and has the interrupts of the serial ports: a reply blocks those of core 0 for up to 11 ms.
// With ELRS_BENCH UART0 takes text commands at that speed instead (bench()).
#pragma once
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "esp_rom_md5.h"
#include "esp_attr.h"
#include "esp_mac.h"
#include "nvs.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "hal/uart_ll.h"
#include "soc/dport_access.h"
#define HOT IRAM_ATTR                             // what has to be done between two packets runs from RAM: from the flash it took twice as long at times
#define HOT_CALL IRAM_ATTR __attribute__((noinline))
static bool elrs_mirror;                          // stream.h turns the recording around: half of all transmitters send their chirps the other way
#include "stream.h"
#ifdef ELRS_BENCH
static struct { int t; char what; float a, b, c, d; } bench_log[700]; static volatile unsigned bench_logged; static char bench_only[24];      // the last events of a run: command LOG. LOGS pFZ: only these events, LOGS -: all
static void bench_note(char what, float a, float b, float c, float d) { if (bench_only[0] && !strchr(bench_only, what)) return; const unsigned k = bench_logged % 700; bench_log[k].t = (int)esp_timer_get_time(); bench_log[k].what = what; bench_log[k].a = a; bench_log[k].b = b; bench_log[k].c = c; bench_log[k].d = d; bench_logged++; }
#define LINK_LOG(what, a, b, c, d) bench_note((char)(what), (float)(a), (float)(b), (float)(c), (float)(d))
#endif
#include "link.h"
enum { PORTS = 2, PORT_BAUD = CRSF_BAUD, PIN_LED = 2, PIN_BUTTON = 0 };
#ifdef ELRS_BENCH
static int port_first = 1;                        // 0 after the command CRSF
#else
enum { port_first = 0 };
#endif
static const struct { uart_port_t uart; int8_t tx, rx; } port[PORTS] = {{UART_NUM_0, 1, 3}, {UART_NUM_1, 17, 16}};
static TaskHandle_t work_task, main_task;

// ---- serial ports ----
static bool ports_open(void) {                    // on core 1: that is where the interrupts then are
    for (int k = port_first; k < PORTS; k++) {
        const uart_config_t c = {.baud_rate = PORT_BAUD, .data_bits = UART_DATA_8_BITS, .parity = UART_PARITY_DISABLE, .stop_bits = UART_STOP_BITS_1, .source_clk = UART_SCLK_DEFAULT};
        if (uart_driver_install(port[k].uart, 1024, 0, 0, NULL, 0) != ESP_OK || uart_param_config(port[k].uart, &c) != ESP_OK || uart_set_pin(port[k].uart, port[k].tx, port[k].rx, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) return false;
        gpio_set_pull_mode((gpio_num_t)port[k].rx, GPIO_PULLUP_ONLY);
    }
    return true;
}
static bool HOT port_send(uart_port_t u, const uint8_t *f, int n) {
#ifdef ELRS_BENCH
    if (u == UART_NUM_0) return uart_write_bytes(u, f, (size_t)n) == n;      // this one has a buffer, which goes first
#endif
    return uart_tx_chars(u, (const char *)f, (uint32_t)n) == n;
}
static int64_t bench_end;                         // bench: when the command RUN ends
static bool HOT hw_put(const uint8_t *f, int n) {
    bool any = false;
    for (int k = port_first; k < PORTS; k++) if ((int)uart_ll_get_txfifo_len(UART_LL_GET_HW(port[k].uart)) >= n) any |= port_send(port[k].uart, f, n);
    return any;
}
static int64_t button_at;
static void HOT hw_listen(void) {
    static struct { uint8_t in[64]; int n; } part[PORTS]; uint8_t b[128];
    for (int k = port_first; k < PORTS; k++) {
        size_t left = 0; uart_get_buffered_data_len(port[k].uart, &left); if (!left) continue;
        memcpy(D.in, part[k].in, sizeof D.in); D.in_n = part[k].n;      // each port has its own unfinished frame
        while (left) { const int n = uart_read_bytes(port[k].uart, b, left < sizeof b ? left : sizeof b, 0); if (n <= 0) break; for (int i = 0; i < n; i++) crsf_in(b[i]); left -= (size_t)n; }
        memcpy(part[k].in, D.in, sizeof D.in); part[k].n = D.in_n;
    }
    esp_task_wdt_reset(); const int64_t now = esp_timer_get_time(); if (bench_end && now > bench_end) C.stop = true;
    gpio_set_level((gpio_num_t)PIN_LED, C.sure || (now >> 19 & 1));         // steady with a link, slow blinking without
    if (gpio_get_level((gpio_num_t)PIN_BUTTON) || C.sure) button_at = now; else if (now - button_at > 1000000) C.wifi_us = now;      // BOOT held for a second, without a link: the web page
}
// ---- receiving ----
static int64_t hw_now(void) { return esp_timer_get_time(); }
static unsigned tune_most;
static void hw_tune(int ch) { const uint32_t c = esp_cpu_get_cycle_count(); ELRS_TUNE(2396 + ch, 410 + trim_at(trim_now, 2396 + ch)); const unsigned d = esp_cpu_get_cycle_count() - c; if (d > tune_most) tune_most = d; }
static bool HOT hw_record(int64_t start, int want) {
    stream_plan(want, link_solo); xTaskNotifyGive(work_task); return stream_record(start);
}
static void hw_wait(void) { ulTaskNotifyTake(pdTRUE, portMAX_DELAY); }
static void hw_sleep(int64_t until) { core_nap(until); }
static void HOT work(void *arg) {
    (void)arg; const bool ok = ports_open(); xTaskNotifyGive(main_task); if (!ok) vTaskDelete(NULL);
    for (;;) { ulTaskNotifyTake(pdTRUE, portMAX_DELAY); const int ny = stream_help(); J.t0 = combo_adc_time; link_q = stream_q; job(ny); xTaskNotifyGive(main_task); }
}
// Receive gain, 1 dB per step. Measured (bench command GAINS): the noise of the antenna shows from a gain of about 65 on, below that a floor of about 21 dB of the chip hides weak signals; a recording
// is full at a level of 80 dB. With a link the level of the packets is kept in the middle. The search changes between two gains: a transmitter next to the receiver is far too loud for the high one.
// Signal strength in dBm = level - gain - DBM_ZERO, from the noise of the antenna in 1.6 MHz with an assumed 8 dB of the receiver's own: a few dB may be wrong.
enum { DBM_ZERO = 60, GAIN_HIGH = 68, GAIN_NEAR = 38, GAIN_LOW = 14, LEVEL_AIM = 62, LEVEL_PLAY = 6 };
static int gain_missed; static unsigned gain_changes; static bool gain_fixed;
static int hw_rssi(float level) { const int v = (int)lrintf(level) - (int)gain_code - DBM_ZERO; return v < -120 ? -120 : v > -5 ? -5 : v; }
static void gain_set(int g) { g = g < GAIN_LOW ? GAIN_LOW : g > GAIN_HIGH ? GAIN_HIGH : g; if (gain_fixed || g == (int)gain_code) return; gain_code = (unsigned)g; apply_gain(); gain_changes++; }
static void hw_heard(float level, float peak) { (void)peak; gain_missed = 0; const int d = (int)lrintf(level) - LEVEL_AIM; if (d > LEVEL_PLAY || d < -LEVEL_PLAY) gain_set((int)gain_code - d); }
static void hw_missed(void) { if (++gain_missed % 6 == 0) gain_set((int)gain_code + 6); }      // it became weaker, or it is gone
static void hw_seek(unsigned turn, int echo) { gain_missed = 0; gain_set(echo ? 48 - DBM_ZERO - echo : turn & 3 ? GAIN_HIGH : GAIN_NEAR); }      // an echo at 48 dB leaves room for the packet itself
// In a full recording the packet is lost. A first look that is full (74 dB and more) does not tell how much too loud the packet is: then 50 less, which leaves -54 to -5 dBm readable.
static void hw_loud(float level) { if (level > LEVEL_AIM + LEVEL_PLAY) gain_set((int)gain_code - (level > 74 ? 50 : (int)level - LEVEL_AIM)); }
// ---- replies: chirps from the PHY's tone generator, as in ../turnaround.h, for all spreading factors ----
#define TONE1 0x3ff460b8u      // bit 29 12-bit mode, bit 18 enable, 17:10 minus attenuation, 9:0 frequency / 156.25 kHz
#define TFRAC 0x3ff450a8u      // 1:0 fraction of the tone 1 frequency
#define TPWR  0x3ff46004u      // calibrated level the RF test library subtracts from the back-off
#define TCONV 0x3ff460a0u      // converter force bits
extern void txcal_debuge_mode(unsigned), ram_txcal_work_mode(void);
// Telemetry power. The back-off, in 0.25 dB, counts from the highest level the PHY library sets for a tone (0), and the library's own calibration of each chip is in it. Measured with an SDR receiver on
// one module, relative to its own Wi-Fi frames (12 Mbit/s, set to 11 to 16.5 dBm): 0 is 19.3 dBm, below that it goes down 0.25 dB per step. Above it the output stage saturates: 1.7 dB more at -10,
// 2.0 dB at -14, 2.4 dB at -18, where the range ends. The steps are good to 0.3 dB, the level as a whole to about 1 dB against the Wi-Fi level, which is only the chip's own setting: no power meter.
// Beside the channel and at the synthesizer's frequency nothing was found above -35 dB, at any of these powers.
static const struct { uint8_t mw; int8_t back; } tlm_powers[] = {{10, 38}, {25, 22}, {50, 10}, {100, -4}, {130, -14}};
enum { TLM_POWERS = 5, TLM_POWER_USUAL = 3 };
static int tlm_power = TLM_POWER_USUAL, tx_back = -4;
static bool tlm_power_set(int mw) { for (int i = 0; i < TLM_POWERS; i++) if (tlm_powers[i].mw == mw) { tlm_power = i; tx_back = tlm_powers[i].back; return true; } return false; }
enum { TONES = 512 };               // frequency steps per symbol at SF8: 2 per chip, so always 1920/13 CPU cycles each
static uint16_t tone_up[TONES], tone_down[TONES]; static const void *tone_for;
static struct { unsigned sent, late, slow; int setup, back, off, att; } T;      // us: the longest preparation, the way back; worst lateness of a step in cycles
// The receiver's synthesizer stays 2.4 MHz below the channel, so what leaks of it falls outside; the tone is 2.4 MHz above it.
static void tone_table(void) {
    if (tone_for == rp) return;
    tone_for = rp; const int all = 2 << rp->sf; float eu = 0, ed = 0;       // the rounding error is carried on
    for (int j = 0; j < all; j++) {
        const float f = (elrs_mirror ? -812.5f : 812.5f) * (((float)j + .5f) / (float)all - .5f), xu = (2400.f + f) / 156.25f + eu, xd = (2400.f - f) / 156.25f + ed;
        const int ku = (int)floorf(xu + .5f), kd = (int)floorf(xd + .5f); eu = xu - (float)ku; ed = xd - (float)kd; tone_up[j] = ku & 1023; tone_down[j] = kd & 1023;
    }
}
static int IRAM_ATTR __attribute__((noinline)) tone_play(uint32_t at, uint32_t on, uint32_t off, unsigned all) {      // returns the worst lateness
    unsigned rem = 0; int worst = 0; const int n = plan_n;
    for (int s = 0; s < n; s++) {
        const unsigned code = plan[s], len = code == QUARTER ? all / 4 : all, from = code >= DOWN ? 0 : 2 * code; const uint16_t *const t = code >= DOWN ? tone_down : tone_up;
        for (unsigned j = 0; j < len; j++) {
            const uint32_t v = on | t[(j + from) & (all - 1)]; int late; while ((late = (int32_t)(esp_cpu_get_cycle_count() - at)) < 0) {}
            *(volatile uint32_t *)TONE1 = v; if (late > worst) worst = late;
            at += 147; rem += 9; if (rem >= 13) { rem -= 13; at++; }
        }
    }
    while ((int32_t)(esp_cpu_get_cycle_count() - at) < 0) {}
    *(volatile uint32_t *)TONE1 = off; __asm__ volatile("memw" ::: "memory"); return worst;
}
static void HOT hw_reply(int64_t launch, int ch) {
    tone_table(); const int64_t t0 = esp_timer_get_time();
    ELRS_TUNE(2398 + ch, trim_at(trim_now, 2398 + ch)); const uint32_t tone0 = DPORT_REG_READ(TONE1) & ~BIT(18), frac0 = REG_READ(TFRAC), conv0 = DPORT_REG_READ(TCONV); txcal_debuge_mode(0);
    int att = 43 + tx_back - (int8_t)DPORT_REG_READ(TPWR); att = att < 0 ? 0 : att > 127 ? 127 : att; T.att = att;      // the level of esp_phy_wifi_tx_tone(1, ch, tx_back)
    REG_WRITE(TFRAC, frac0 & ~3u); const uint32_t on = (tone0 & 0xf0000000u) | BIT(18) | ((unsigned)-att & 255) << 10; const int64_t ready = esp_timer_get_time(); const int took = (int)(ready - t0); if (took > T.setup) T.setup = took;
    if (launch - ready > 500) core_nap(launch - 300);
    portDISABLE_INTERRUPTS(); const int64_t left = launch - esp_timer_get_time();
    if (left >= 10 && left < 20000) { const int off = tone_play(esp_cpu_get_cycle_count() + (uint32_t)left * 240, on, tone0, 2u << rp->sf); if (off > T.off) T.off = off; T.slow += off > 240; T.sent++; } else T.late++;
    portENABLE_INTERRUPTS(); const int64_t end = esp_timer_get_time();
    REG_WRITE(TONE1, tone0); REG_WRITE(TFRAC, frac0); ram_txcal_work_mode(); DPORT_REG_WRITE(TCONV, conv0); prepare_rx(); const int back = (int)(esp_timer_get_time() - end); if (back > T.back) T.back = back;
}
// ---- settings, in the flash ----
enum { AFTER_USUAL = 60, AFTER_LEAST = 20 };
static struct { bool bound; uint8_t uid[6]; uint16_t after; char ssid[33], pass[65]; int rate, trim; } S;      // after: the web page opens by itself so many seconds after the power-on without a link, 0: never
static void settings_load(void) {
    nvs_handle_t h; uint8_t v; size_t n = 6; S.after = AFTER_USUAL; S.rate = -1; if (nvs_open("elrs", NVS_READONLY, &h) != ESP_OK) return;
    S.bound = nvs_get_blob(h, "uid", S.uid, &n) == ESP_OK && n == 6; if (nvs_get_u8(h, "model", &v) == ESP_OK && v < 64) elrs_model = v; if (nvs_get_u8(h, "tlm", &v) == ESP_OK) tlm_on = v != 0;
    if (nvs_get_u8(h, "power", &v) == ESP_OK) tlm_power_set(v);
    nvs_get_u16(h, "after", &S.after); n = sizeof S.ssid; if (nvs_get_str(h, "ssid", S.ssid, &n) != ESP_OK) S.ssid[0] = 0; n = sizeof S.pass; if (nvs_get_str(h, "pass", S.pass, &n) != ESP_OK) S.pass[0] = 0;
    if (nvs_get_u8(h, "rate", &v) == ESP_OK) for (int k = 0; k < RATES; k++) if (elrs_rates[k].code == v) S.rate = k;
    int16_t t; if (nvs_get_i16(h, "trim", &t) == ESP_OK && abs(t) <= TRIM_MAX) S.trim = t;
    nvs_close(h);
}
static bool settings_store(void) {
    nvs_handle_t h; if (nvs_open("elrs", NVS_READWRITE, &h) != ESP_OK) return false;
    bool ok = S.bound ? nvs_set_blob(h, "uid", S.uid, 6) == ESP_OK : (nvs_erase_key(h, "uid"), true);
    ok &= nvs_set_u8(h, "model", elrs_model) == ESP_OK && nvs_set_u8(h, "tlm", tlm_on) == ESP_OK && nvs_set_u8(h, "power", tlm_powers[tlm_power].mw) == ESP_OK && nvs_set_u16(h, "after", S.after) == ESP_OK && nvs_set_str(h, "ssid", S.ssid) == ESP_OK && nvs_set_str(h, "pass", S.pass) == ESP_OK;
    ok &= nvs_commit(h) == ESP_OK; nvs_close(h); return ok;
}
static bool keep_off;                             // bench: a trim given by hand is not to be stored
static void hw_keep(int k, int trim) {            // once per link at a new rate or trim: the link stands still for a few ms. So not before the arm switch is known, and not while armed
    if (keep_off || !C.fresh || H.armed || C.chan[4] > 992) return;
    static bool done; if (done || abs(trim - S.trim) < TRIM_KEEP) trim = S.trim;
    done = true;
    if (S.rate == k && S.trim == trim) return;
    S.rate = k; S.trim = trim; nvs_handle_t h; if (nvs_open("elrs", NVS_READWRITE, &h) != ESP_OK) return; nvs_set_u8(h, "rate", (uint8_t)elrs_rates[k].code); nvs_set_i16(h, "trim", (int16_t)trim); nvs_commit(h); nvs_close(h);
}
// Six numbers with commas between them: the UID itself, as on the page of ExpressLRS. Anything else is a phrase.
static void uid_from_text(const char *t, uint8_t u[6]) {
    int v[6], end = 0; if (sscanf(t, "%d ,%d ,%d ,%d ,%d ,%d %n", v, v + 1, v + 2, v + 3, v + 4, v + 5, &end) == 6 && !t[end]) {
        bool ok = true; for (int i = 0; i < 6; i++) ok &= v[i] >= 0 && v[i] < 256;
        if (ok) { for (int i = 0; i < 6; i++) u[i] = (uint8_t)v[i]; return; }
    }
    md5_context_t c; uint8_t d[16]; esp_rom_md5_init(&c); esp_rom_md5_update(&c, "-DMY_BINDING_PHRASE=\"", 21); esp_rom_md5_update(&c, t, strlen(t)); esp_rom_md5_update(&c, "\"", 1); esp_rom_md5_final(d, &c); memcpy(u, d, 6);
}
static void bind_now(void) { link_from_uid(S.uid); elrs_mirror = long_mirrored; tone_for = NULL; }
#include "web.h"
#ifdef ELRS_BENCH
#include "bench.h"
#else
static bool crsf_say(const void *d, size_t n) { (void)d; (void)n; return true; }
#endif
// ---- start ----
static void radio_start(void) {                   // as app_main() of ../receiver.c: the Wi-Fi library sets the radio up, and then nobody uses it
    const wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT(); ESP_ERROR_CHECK(esp_wifi_init(&cfg)); ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM)); ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_NULL));
    ESP_ERROR_CHECK(esp_wifi_start()); ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE)); ESP_ERROR_CHECK(esp_wifi_set_promiscuous(true)); ESP_ERROR_CHECK(esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE)); ESP_ERROR_CHECK(esp_wifi_set_promiscuous(false));
    frequency_mhz = 2440; hardware_agc = false; gain_code = GAIN_HIGH; prepare_rx(); gain_max = (REG_READ(RX_GAIN) >> 8) & 127; apply_gain();
}
void app_main(void) {
    esp_log_level_set("*", ESP_LOG_NONE);
    esp_err_t e = nvs_flash_init(); if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) { ESP_ERROR_CHECK(nvs_flash_erase()); e = nvs_flash_init(); }
    ESP_ERROR_CHECK(e); ESP_ERROR_CHECK(esp_event_loop_create_default()); settings_load();
    gpio_config(&(gpio_config_t){.pin_bit_mask = 1ull << PIN_BUTTON, .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_ENABLE}); gpio_reset_pin((gpio_num_t)PIN_LED); gpio_set_direction((gpio_num_t)PIN_LED, GPIO_MODE_OUTPUT);
#ifdef ELRS_BENCH
    bench_begin(); if (bench_wifi_asked()) bench_wifi();
    if (web_asked()) { xTaskCreate(bench_tunnel, "tunnel", 4096, NULL, 3, NULL); web_run(); }
#else
    if (web_asked() || !S.bound) web_run();       // does not return
#endif
    // A restart after a crash could be in flight, and a receiver with the page open has no link: then only the radio can open it
    const esp_reset_reason_t why = esp_reset_reason(); const bool usual = why != ESP_RST_PANIC && why != ESP_RST_INT_WDT && why != ESP_RST_TASK_WDT && why != ESP_RST_WDT;
    main_task = xTaskGetCurrentTaskHandle(); if (!stream_memory()) web_restart();
    radio_start(); if (!stream_setup()) web_restart();
    xTaskCreatePinnedToCore(work, "work", 8192, NULL, 5, &work_task, 1); hw_wait();
    esp_task_wdt_reconfigure(&(esp_task_wdt_config_t){.timeout_ms = 3000, .idle_core_mask = 0, .trigger_panic = true}); esp_task_wdt_add(NULL);      // this task never sleeps for long, so the idle task of its core cannot be the measure
    link_begin(); rate_last = S.rate; trim_set = S.trim; trim_to(trim_set); C.lost_us = C.now = hw_now(); button_at = hw_now(); if (S.bound) bind_now();
#ifdef ELRS_BENCH
    bench(); (void)usual;
#else
    if (usual && S.after) C.wifi_us = S.after * 1000000ll;
    link_run(); web_restart();                    // it ends only for that
#endif
}
