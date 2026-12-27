// SPDX-License-Identifier: GPL-3.0-or-later
// Records packets of any length, for the rates whose packets do not fit in the 1 ms the capture memory holds. The recorder fills one 32 KB half of that memory while
// both cores filter the other half to 1.625 MS/s, each a part of it. A timer interrupt on core 0 comes a little before a half is full, waits for its end and
// starts the other one: 10 to 16 samples of 16 MS/s are missing in between. The filter cannot run over such a gap, so 5 of 832 results per half are set to zero.
// All halves lie on one time scale: the interrupt notes the CPU cycle of every start, and there are exactly 15 cycles per sample.
#pragma once
#include "esp_intr_alloc.h"
#include "xtensa/hal.h"
#include "xtensa/core-macros.h"
#include "stream_fir.h"
enum { STREAM_HALF = 8188, STREAM_PARTS = 24, STREAM_MAX = 11600, STREAM_EARLY = 1500 };     // samples per half; halves; results; cycles the interrupt comes early
static int16_t *stream_q;                                        // I/Q pairs, STREAM_MAX of them
static struct {
    int want, parts, tail, alone;                                // results, halves, samples in the last one; from half `alone` on core 1 filters without core 0
    uint32_t owner, ctrl, ctrl_tail; volatile bool on; volatile int done; uint32_t at[STREAM_PARTS];
    volatile int prep[1], fin[2]; volatile int late;             // late: halves that were not filtered before the recorder came back
    int spin_min, spin_max;                             // bench: how long the interrupt waited for the end of a half
} sr;
static struct { unsigned ok, late, dead; int most[2]; } sr_count;     // most: cycles of a part
static const int16_t (*stream_table[2])[SFIR_L] = {sfir_c, sfir_c};      // each core has its own
static uint32_t stream_seam[SFIR_L + 2];                        // values of 8 MS/s that both cores need

static inline void __attribute__((always_inline)) stream_owner(uint32_t half) { *(volatile uint32_t *)DPORT_IRAM_DRAM_AHB_SEL_REG = sr.owner | (half << DPORT_MAC_DUMP_MODE_S); __asm__ volatile("memw" ::: "memory"); }
// Starts half k and notes when its first sample came.
static inline void __attribute__((always_inline)) stream_go(int k, uint32_t ctrl) {
    REG_WRITE(DUMP_CTRL, ctrl); __asm__ volatile("memw" ::: "memory");
    const uint32_t c = XTHAL_GET_CCOUNT();     REG_WRITE(DUMP_CTRL, ctrl | BIT(19)); REG_WRITE(DUMP_CTRL, ctrl); sr.at[k] = c;
    // The converter begins 40 to 60 cycles later, not always after the same time. When the write position moves gives the time of the samples, to 3 cycles.
    int hi = 1000000; for (int i = 0; i < 24; i++) { const int v = REG_READ(DUMP_STATUS) & 0x7fff, t = (int)(XTHAL_GET_CCOUNT() - c) - 15 * v; if (v < 1 || v > 1000) continue; if (t < hi) hi = t; }       // a pause between the two readings only makes t larger
    if (hi < 1000000) sr.at[k] += (uint32_t)(hi - 1);
}
static void IRAM_ATTR __attribute__((noinline)) stream_isr(void *arg) {
    (void)arg;
    if (!sr.on) { XTHAL_SET_CCOMPARE(1, XTHAL_GET_CCOUNT() - 1); return; }
    const uint32_t c0 = XTHAL_GET_CCOUNT(); const int k = sr.done + 1;
    const uint32_t n = k == sr.parts ? sr.tail : STREAM_HALF; while ((REG_READ(DUMP_STATUS) & 0x7fff) < n && XTHAL_GET_CCOUNT() - c0 < 24000) {}
    const int spin = (int)(XTHAL_GET_CCOUNT() - c0); if (spin < sr.spin_min) sr.spin_min = spin; if (spin > sr.spin_max) sr.spin_max = spin;
    REG_WRITE(DUMP_CTRL, 0);
    if (k < sr.parts) { const bool last = k == sr.parts - 1; stream_owner(k & 1 ? 1 : 2); stream_go(k, last ? sr.ctrl_tail : sr.ctrl); XTHAL_SET_CCOMPARE(1, sr.at[k] + 15 * (last ? sr.tail : STREAM_HALF) - STREAM_EARLY); }
    else { stream_owner(0); sr.on = false; XTHAL_SET_CCOMPARE(1, c0 - 1); }
    __asm__ volatile("memw" ::: "memory"); sr.done = k;
}
static inline int stream_shift(int k) { return (int)((sr.at[k] - sr.at[0]) * 13 / 15 + 1) & ~1; }        // start of half k in 1/13 sample
static inline int stream_quarter(int k) { return (int)((sr.at[k] - sr.at[0] + 7) / 15 & 3); }            // the filter's mixer, -90 degrees per sample, goes on from the first half
static inline int stream_len(int k) { return k == sr.parts - 1 ? sr.tail : STREAM_HALF; }
// Results that lie completely in half k: from *a up to and without *b.
static void IRAM_ATTR stream_span(int k, int *a, int *b) {
    const int g = stream_shift(k), y = stream_len(k) / 2 - 1, f = g - 18, l = 26 * (y - SFIR_L) + 6 + g;
    *a = f <= 0 ? 0 : (f + 127) / 128; *b = l < 0 ? 0 : l / 128 + 1; if (*b > sr.want) *b = sr.want; if (*a > *b) *a = *b;
}
// One core's part of half k: core 0 the first results, core 1 the others, or all of them if it is alone.
static void IRAM_ATTR __attribute__((noinline)) stream_part(int k, int me, bool alone) {
    uint32_t *const w = samples + (k & 1 ? 8192 : 0); const int y = stream_len(k) / 2 - 1, g = stream_shift(k), turn = stream_quarter(k); int a, b; stream_span(k, &a, &b); const uint32_t t0 = XTHAL_GET_CCOUNT();
    if (me == 0 || alone) { int c, d = 0; if (k) stream_span(k - 1, &c, &d); if (d < a) memset(stream_q + 2 * d, 0, (size_t)(a - d) * 4); }
    if (alone) { sfir_half(w, 0, y, w); sfir_run(w, 0, 128 * a - g, b - a, turn, elrs_mirror, stream_table[me], stream_q + 2 * a); }
    else {
        const int mid = (a + b) / 2, m = sfir_place(128 * mid - g, NULL);
        if (me == 0) {
            sfir_half(w, m, m + SFIR_L + 2, stream_seam); __asm__ volatile("memw" ::: "memory"); sr.prep[0] = k + 1;       // before core 1 writes there
            sfir_half(w, 0, m, w); memcpy(w + m, stream_seam, sizeof stream_seam);
            sfir_run(w, 0, 128 * a - g, mid - a, turn, elrs_mirror, stream_table[me], stream_q + 2 * a);
        } else { while (sr.prep[0] <= k) {} sfir_half(w, m, y, w + 2 * m); sfir_run(w + 2 * m, m, 128 * mid - g, b - mid, turn, elrs_mirror, stream_table[me], stream_q + 2 * mid); }
    }
    { const int c = (int)(XTHAL_GET_CCOUNT() - t0); if (!alone && c > sr_count.most[me]) sr_count.most[me] = c; }
    if (sr.done >= k + 2 && sr.parts > k + 2) sr.late++;
    __asm__ volatile("memw" ::: "memory"); sr.fin[me] = k + 1;
}
// Core 1, from the start of a recording to its end. Returns the number of results, 0 if the recording failed.
static int stream_help(void) {
    for (int k = 0; k < sr.parts; k++) {
        const uint32_t c = XTHAL_GET_CCOUNT(); while (sr.done <= k) if (XTHAL_GET_CCOUNT() - c > 240 * 20000) return 0;
        stream_part(k, 1, k >= sr.alone);
    }
    while (sr.fin[0] < sr.alone) {}
    if (sr.late) { sr_count.late++; return 0; }
    sr_count.ok++; return sr.want;
}
// Core 0, before core 1 is told: how much to record. With `solo` core 0 has other work when the recording ends. Its share of a half takes nearly as long as the half, so if the last one is
// shorter, core 1 filters the one before alone too.
static void stream_plan(int want, bool solo) {
    if (want > STREAM_MAX) want = STREAM_MAX;
    int left = 128 * want / 13 + 2 * SFIR_L + 12, k = 0;       // samples; every gap brings about 10 for free
    while (left > STREAM_HALF) { left -= STREAM_HALF + 9; k++; }
    if (left < 400) left = 400;
    sr.want = want; sr.parts = k + 1; sr.tail = (left + 3) & ~3; if (sr.tail > STREAM_HALF) sr.tail = STREAM_HALF;
    sr.alone = !solo ? sr.parts : sr.parts > 1 && sr.tail < STREAM_HALF - 200 ? sr.parts - 2 : sr.parts - 1; sr.done = 0; sr.late = 0; sr.prep[0] = sr.fin[0] = sr.fin[1] = 0;
    __asm__ volatile("memw" ::: "memory");
}
static bool stream_memory(void) {      // before Wi-Fi starts: afterwards there is no piece of this size left
    if (!stream_q) stream_q = heap_caps_malloc(STREAM_MAX * 4 + sizeof sfir_c, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (stream_q) stream_table[1] = memcpy(stream_q + 2 * STREAM_MAX, sfir_c, sizeof sfir_c);
    return stream_q != NULL;
}
static bool stream_setup(void) {
    static intr_handle_t h; if (h) return true;
    return stream_memory() && esp_intr_alloc(ETS_INTERNAL_TIMER1_INTR_SOURCE, ESP_INTR_FLAG_LEVEL3 | ESP_INTR_FLAG_IRAM, stream_isr, NULL, &h) == ESP_OK;
}
// Core 0: records what stream_plan() has set, from now on, or from time `start` on (us, 0: now). With `solo` it returns as soon as the last half is recorded.
static bool stream_record(int64_t start) {
    prepare_rx(); REG_WRITE(DUMP_CTRL, 0); if (rx_filter >= 0) filter_apply();
    const uint32_t adc_on = DPORT_REG_READ(ADC_CTRL) & ADC_ON_FORCE; DPORT_REG_WRITE(ADC_CTRL, DPORT_REG_READ(ADC_CTRL) | ADC_ON_FORCE); esp_rom_delay_us(2);
    const uint32_t byte_select = REG_READ(DUMP_BYTES); sr.owner = DPORT_REG_READ(DPORT_IRAM_DRAM_AHB_SEL_REG) & ~DPORT_MAC_DUMP_MODE_M; stream_owner(2); REG_WRITE(DUMP_BYTES, 0x03020100);
    sr.ctrl = STREAM_HALF | BIT(16) | BIT(31); sr.ctrl_tail = sr.tail | BIT(16) | BIT(31); sr.spin_min = 1 << 30; sr.spin_max = 0;
    const uint32_t ctrl = sr.parts == 1 ? sr.ctrl_tail : sr.ctrl;
    if (start) while (esp_timer_get_time() < start) {}
    static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED; portENTER_CRITICAL(&mux); combo_adc_time = esp_timer_get_time();
    stream_go(0, ctrl); sr.on = true; XTHAL_SET_CCOMPARE(1, sr.at[0] + 15 * stream_len(0) - STREAM_EARLY); portEXIT_CRITICAL(&mux);
    bool ok = true;
    for (int k = 0; k < sr.parts && ok; k++) {
        const uint32_t c = XTHAL_GET_CCOUNT(); while (sr.done <= k) if (XTHAL_GET_CCOUNT() - c > 240 * 3000) { ok = false; break; }
        if (ok && k < sr.alone) stream_part(k, 0, false);
    }
    if (!ok) { sr.on = false; REG_WRITE(DUMP_CTRL, 0); stream_owner(0); sr_count.dead++; }
    REG_WRITE(DUMP_BYTES, byte_select); DPORT_REG_WRITE(ADC_CTRL, (DPORT_REG_READ(ADC_CTRL) & ~ADC_ON_FORCE) | adc_on); if (rx_filter >= 0) filter_restore();
    return ok;
}
