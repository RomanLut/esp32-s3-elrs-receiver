// SPDX-License-Identifier: GPL-3.0-or-later
// A bare ESP8266EX as a two-way ExpressLRS 2.4 GHz link (500, 333 Full, 250, 150, 100 Full and 50 Hz): raw samples in, chirps from the tone generator out (reply.h).
// While it follows the link, interrupts are off. CRSF output for a flight controller: crsf.h. An experiment, not for flying.
// The IQ estimator registers (0x6000057C, 0x600005DC, 0x600005E0), tuning and gain calls come from ESP-AnalogRadio
// (kaboom748, GPL-3.0) and ESP8266_2.4GHz_SSB_TRX (SP8ESA, MIT). The hop sequence and CRC seed follow ExpressLRS 4.0 (GPL-3.0).
// Settings and firmware update: a web page (web.h). The commands below are only in the BENCH build.
// Commands, 921600 baud: BIND <binding phrase> | UID <12 hex digits> | BIND - (forget) | RUN [seconds] [threshold] | G rf vga (gain) | ?
// DIAG [seconds] [threshold] [channel] (250 Hz only: list every packet heard) | OFS lo hi (accepted frequency offset) | VER 3 or 4 (ExpressLRS version; 3: only RUN and DIAG, only with Wide switches, untested) | BOOT (flash mode, power cycle afterwards)
// TLM ON or TLM OFF (in CRSF: telemetry from the flight controller to the radio, stored; ON as delivered. OFF: nothing is transmitted) | POWER 10, 25, 50, 100 or 160 (mW, of the telemetry, stored)
// CRSF [seconds] (output now; without seconds until three lines STOP at 420000 baud) | CRSF ON or CRSF OFF (start at power-on, stored)
// MODEL 0 to 63 or MODEL OFF (Model Match: the receiver number set in the radio, for CRSF, stored)
#include <Arduino.h>
#include <EEPROM.h>
#include <ESP8266WiFi.h>
#include <MD5Builder.h>
extern "C" {
#include "user_interface.h"
void set_rf_freq_offset(int xtal, int mhz, int off); void ram_rfpll_set_freq(int mhz, int xtal, int off, uint8_t *div); extern void *const *g_phyFuns; 
extern uint8_t chip6_phy_init_ctrl[];
}
#ifdef BENCH
#define SAY(...) Serial.printf(__VA_ARGS__)
#else
#define SAY(...) do {} while (0)                          // the serial line belongs to the flight controller
#endif
#define HOT IRAM_ATTR
#define HOT_CALL IRAM_ATTR __attribute__((noinline))     // called from follow(), which is in the flash: merged into it, a function would be there too
#define HOTTEST IRAM_ATTR __attribute__((noinline, optimize("O3")))     // the decoder has to finish between two packets
#include "lora7.h"
#include "trim.h"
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
// It runs from the flash, so sampling() calls it twice: the first time loads it into the cache.
static __attribute__((noipa)) uint32_t record(int n, uint32_t period, int shift) {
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
// The same without gaps. The two sums can be read while a window runs, so one long window runs all the time and a sample is the difference of two readings: all 32 values of
// the converter in it instead of 8. That halves the noise (6 dB) and what other channels fold in. A window ends after 32768 values: a new one every 1000 samples, one
// sample is then repeated. Between two windows the hardware needs about 35 cycles, else it never starts. n samples into buf, the first at cycle count `at`, 0 = now.
static __attribute__((noipa)) uint32_t IRAM_ATTR record_all(int n, uint32_t at) {
    const uint32_t run = (est & 0x7FFA0001u) | (32767u << 2) | 1u; uint32_t *p = buf, *e = buf + n, w = 0, t0 = at ? at - 48 : cyc() + 400, next = t0; rec0 = t0 + 48;      // 48: the middle of a sample as in record()
    int32_t pi = 0, pq = 0; int left = 1000; bool gap = true;
    WR(CTRL, run); while ((int32_t)(cyc() - (t0 - 60)) < 0) {} WR(CTRL, run | 2u);
    while ((int32_t)(cyc() - next) < 0) {} pi = (int32_t)RD(SUMI); pq = (int32_t)RD(SUMQ); next += 128; gap = false;
    while (p < e) {
        while ((int32_t)(cyc() - next) < 0) {}
        const int32_t i = (int32_t)RD(SUMI), q = (int32_t)RD(SUMQ);
        if (!gap) w = ((uint32_t)((i - pi) >> 7) << 16) | ((uint32_t)((q - pq) >> 7) & 0xffffu);
        gap = false; pi = i; pq = q; *p++ = w; next += 128;
        if (!--left) { left = 1000; gap = true; WR(CTRL, run); const uint32_t c = cyc(); while (cyc() - c < 36) {} WR(CTRL, run | 2u); }
    }
    WR(CTRL, est); return cyc() - t0;
}
// As record_all(), with a sample in two signed bytes, half the memory. For level() 64 samples are kept as they are. The serial input is emptied meanwhile.
enum { RING = 512 }; static uint8_t ring[RING]; static volatile uint32_t ring_in, ring_out; static uint32_t lev[64];
static inline __attribute__((always_inline)) void ring_take() { if (USS(0) & 0xff) ring[ring_in++ & (RING - 1)] = (uint8_t)USF(0); }
static __attribute__((noipa)) uint32_t IRAM_ATTR record_pack(int n, uint32_t at) {
    const uint32_t run = (est & 0x7FFA0001u) | (32767u << 2) | 1u, t0 = at ? at - 48 : cyc() + 400; uint32_t next = t0; int16_t *p = (int16_t *)buf; rec0 = t0 + 48;
    int32_t pi = 0, pq = 0, a = 0, b = 0; int left = 1000; bool gap = false;
    WR(CTRL, run); while ((int32_t)(cyc() - (t0 - 60)) < 0) {} WR(CTRL, run | 2u);
    while ((int32_t)(cyc() - next) < 0) {} pi = (int32_t)RD(SUMI); pq = (int32_t)RD(SUMQ); next += 128;
    for (int k = 0; k < n; k++) {
        while ((int32_t)(cyc() - next) < 0) {}
        const int32_t i = (int32_t)RD(SUMI), q = (int32_t)RD(SUMQ); next += 128;
        if (!gap) { a = (i - pi) >> 7; b = (q - pq) >> 7; if (!(k & 15) && k >= 96 && k < 1120) lev[(k - 96) >> 4] = ((uint32_t)a << 16) | ((uint32_t)b & 0xffffu); if ((uint32_t)(a + 127) > 254) a = a < 0 ? -127 : 127; if ((uint32_t)(b + 127) > 254) b = b < 0 ? -127 : 127; }
        gap = false; pi = i; pq = q; *p++ = (int16_t)((uint32_t)a << 8 | ((uint32_t)b & 0xffu));
        if (!--left) { left = 1000; gap = true; WR(CTRL, run); const uint32_t c = cyc(); while (cyc() - c < 36) {} WR(CTRL, run | 2u); } else if ((k & 7) == 5) ring_take();
    }
    WR(CTRL, est); return cyc() - t0;
}
// Wait until |I|+|Q| (mean over 8 windows, after a slow DC estimate) passes the threshold.
static bool trigger(int thr, int shift, uint32_t limit, int *peak) {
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
static uint8_t seq[240]; static int seed = -1, seed16;   // this link's hop sequence and CRC seeds (14 bits, and 16 for the Full modes), made from the UID
static int seed_now() { return L_nb == 13 ? seed16 : seed; }
static int otaver = 4;                                  // VER: ExpressLRS 3.x or 4.x
// OFS: accepted offset from the present trim, 1/16 bin (0.8 kHz). Packets of the two neighbouring channels fold in FOLD away from the real offset: trim_ways() gives both explanations.
static int ofs_lo = -240, ofs_hi = 240; enum { FOLD = 156250 };      // Hz
// 3.x puts the place within the hop (1 to 4) into the checksum of control packets, 4.x the packet counter into that of all but SYNC.
static bool good(const lora_pkt_t *o) { const int x = o->init ^ seed_now(); if (otaver == 3) return seed >= 0 && ((o->p[0] & 3) ? x == 0 : !(x & 0xff) && x >> 8 >= 1 && x >> 8 <= 4); return seed >= 0 && ((o->p[0] & 3) == 2 ? x == 0 : (x & ~255) == 0); }
static bool fits(const lora_pkt_t *o, int n) { const int x = o->init ^ seed_now(), t = o->p[0] & 3; return otaver == 3 ? x == (t ? 0 : ((n & 3) + 1) << 8) : x == (t == 2 ? 0 : n & 255); }
static void take(int n, uint32_t at) { if (L_pack) record_pack(n, at); else record_all(n, at); L_buf = buf; L_n = n; }      // 0: now
// A new channel: 2400.4 + ch MHz. The same calls as in the library's set_rf_freq_offset(), whose code is in the flash: when it was not in the cache, a change took up to 0.05 ms longer, and at 500 Hz replies
// came too late. The divider is worked out once for all channels here (hop_table). HOPS (bench.h) compares both.
enum { HOPS = 81, RFPLL_CAL = 0x600005C8 };
static uint8_t hop_div[HOPS][3];
static int trim_now, trim_set;                          // of hop_div, and of the last link (trim.h). They differ only during the search
static void hop_table(int trim) { trim_now = trim; for (int ch = 0; ch < HOPS; ch++) ram_rfpll_set_freq(2400 + ch, chip6_phy_init_ctrl[1], 410 + trim_at(trim, 2400 + ch), hop_div[ch]); }
static void HOT hop(int ch) {
    void *const *const f = g_phyFuns; WR(RFPLL_CAL, RD(RFPLL_CAL) | 0xF00000u);
    ((void (*)())f[55])(); ((void (*)(const uint8_t *))f[56])(hop_div[ch]); ((void (*)())f[54])();
    ets_delay_us(20); for (int k = 0; k < 500; k++) { if (((int (*)(int, int, int, int, int))f[37])(98, 1, 7, 7, 7)) break; ets_delay_us(1); }      // until it is calibrated; the library looks every 20 us only
    WR(RFPLL_CAL, RD(RFPLL_CAL) & ~0xF00000u);
}
#include "agc.h"
#include "reply.h"
#include "diag.h"
#include "crsf.h"
static uint8_t last_rc[8]; static int64_t now_us;
static struct { uint32_t tests, slots, tried, valid, sync, badcrc, nofix, other, late, locks, lost, shifted, recentred, hop_max, dec_max, dec_sum, acq, err_sum, repaired, short_of_time, doubt, soft, soft_no; int cfo, per, err_mean; } F;
#define HOME 50
#define RSSI_ZERO 63                                     // level 1 at the lowest gain, -dBm
// What depends on the packet rate, times in CPU cycles. slot: from packet to packet. from: start of the recording, counted from the first down-chirp on (LEAD samples before the first
// chirp the decoder needs). n: samples. one, cheap, soft: time for one more symbol, for lora7_expected() and for lora_soft(). before: a lost link is looked for from here on, with look samples. work: where
// L7_work and L_keep are in buf, behind the recording. brief: samples before a reply, at 500 Hz without the redundancy: the new channel takes up to 0.34 ms. lev: every lev-th sample goes to level(). pack: that recording is packed. The ones for the search from SF7 on always are.
enum { LEAD = 30 };
static struct { int slot, from, n, brief, one, cheap, soft, look, work, lev; uint32_t before; bool pack; } R;
static int rate_n;                                       // row in elrs_rates
static void rate_set(int k) {
    static const struct { int16_t n; int32_t one, cheap, soft; } T_[RATES] = {{1850, 12500, 0, 68000}, {4050, 40000, 22000, 90000}, {5825, 43000, 25000, 150000}, {7250, 90000, 34000, 150000}, {1125, 15000, 0, 70000}, {1716, 15000, 0, 110000}};
    rate_n = k; rp = &elrs_rates[k]; const int sf = rp->sf; lora7_format(sf, rp->nb);
    R.slot = rp->us * 160; R.n = T_[k].n; R.one = T_[k].one; R.cheap = T_[k].cheap; R.soft = T_[k].soft; R.pack = L_pack = R.n > 5200;
    R.brief = k == 4 ? 796 : R.n; R.lev = sf == 5 ? 10 : 16;
    if (sf < 7) { R.from = 9 * (SYM >> (6 - sf)) / 4 * 128 / 13 - LEAD * 128; R.look = 5200; R.work = R.n; }       // from the two fixed chirps to data symbol 16, or to the end at SF5
    else { R.from = -(2 * L_SYM * 128 / 13) - LEAD * 128; R.look = sf == 7 ? 8800 : 7700; R.work = R.pack ? 3900 : 4432; }      // from the sync chirps to the end of the first redundancy
    R.before = 14 * ((SYM << sf) >> 6) / 13 * 128 + (sf < 7 ? 700 : 1000) * 128; L7_work = (int32_t *)buf + R.work;
    static uint16_t part[5 * 64]; L_part = sf < 7 ? part : (uint16_t *)(buf + 4560);
}
// Level of the samples without their mean. 64 of them: the signal has a constant envelope.
static int HOT level(bool pack = L_pack, int step = R.lev) {
    int32_t a = 0, b = 0; uint32_t s = 0; for (int i = 0; i < 64; i++) { const int32_t w = (int32_t)(pack ? lev[i] : buf[100 + step * i]); a += w >> 16; b += (int16_t)w; } a >>= 6; b >>= 6;
    for (int i = 0; i < 64; i++) { const int32_t w = (int32_t)(pack ? lev[i] : buf[100 + step * i]), x = (w >> 16) - a, y = (int16_t)w - b; s += (uint32_t)(x * x + y * y) >> 6; }
    uint32_t r = 0; for (uint32_t bit = 1u << 12; bit; bit >>= 1) if ((r + bit) * (r + bit) <= s) r += bit;
    return (int)r;
}
static int HOT db20(int v) { if (v < 1) v = 1; const int l = 31 - __builtin_clz(v); return 6 * l + ((v << 3 >> l) - 8) * 3 / 4; }       // 20 log10, within 1 dB
#ifdef BENCH
static bool deaf();
static bool cal_on; static int hurt_on; static int deaf_s;                           // CAL: another gain step for every hop. HURT: spoils one symbol of every packet. DEAF n: hears 10 seconds, then nothing for n seconds, and so on
#endif
#ifdef BENCH
static int gain_fix = -1, gain_lna = -1, gain_rf, gain_vga;         // GAIN n: always this gain step. GAIN 2 lna rf vga: with these register values, less sensitive on purpose: the edge of the range without the distance
#endif
static void HOT agc_set() {                                  // the gain of the step, about 10 us
#ifdef BENCH
    if (gain_fix >= 0) A.at = gain_fix;
    const int lna_ = gain_fix >= 0 && gain_lna >= 0 ? gain_lna : agc_step[A.at].lna, rf_ = gain_fix >= 0 && gain_lna >= 0 ? gain_rf : agc_step[A.at].rf;
#else
    const int lna_ = agc_step[A.at].lna, rf_ = agc_step[A.at].rf;
#endif
    auto rd = (uint32_t (*)(uint32_t, uint32_t))0x400074d8u; auto f = (void (*)(uint32_t, uint32_t, uint32_t))0x4000747cu; static const uint8_t t[] = {0, 0x40, 0x60, 0x70, 0x78, 0x7c, 0x7f};
#ifdef BENCH
    const uint32_t vga = (uint32_t)gain_vga;
#else
    const uint32_t vga = 0;
#endif
    f(2, 1, lna_); f(3, 1, t[rf_]); f(3, 2, (rd(3, 2) & 0x1c7u) | vga << 3);
}
// Packet history for the replies, and the receive gain. The signal strength is rough: from the level and the gain step, compared once with the transmitter's own reading.
// At SF5 the work of a slot takes nearly all of its time, and what is not done for every packet made the next slot late. So that is done after the packet before a reply, where no recording follows.
static bool extra_time(int n) { const int m = H.denom >= 16 ? 15 : H.denom == 8 ? 7 : 3; return (n & m) == m; }
static void HOT_CALL note(const uint8_t *p, int n, int idx, bool doubt) {
    static int rssi = -60, snr = 20; static unsigned heard;
    if (++heard > 3 && (L_sf > 5 || heard > 40 || extra_time(n))) { heard = 0;      // counts packets, not slots: at telemetry ratio 1:2 every even slot is ours
        const int v = level(), l = db20(v); rssi = constrain(l - agc_step[A.at].db - RSSI_ZERO, -120, -5); snr = constrain((l - db20(agc_step[A.at].noise)) * 4, -40, 48);
        if (agc_level(v)) agc_set();
    }
    if (doubt) record_doubtful(&H, n); else record_frame(&H, p, n, now_us, (unsigned)seed, uid4, uid5, idx, rssi, snr, 0);
}
#ifdef BENCH
#include "history.h"
#endif
// For lora_repair(): the packet number, and the time at which the next packet has to be prepared.
static int fix_n; static uint32_t fix_until;
static bool fix_early() { return (int32_t)(fix_until - cyc()) > (L7_cheap ? R.cheap : R.one); }     // one symbol and the bits, or a part of a symbol (lora7_check)
static bool fix_soft() { return (int32_t)(fix_until - cyc()) > R.soft; }              // for lora_soft()
static bool fix_fits(const lora_pkt_t *o) { return fits(o, fix_n); }
static bool fix_new(const lora_pkt_t *o) { return good(o) && (otaver == 3 ? (o->p[0] & 3) == 0 : (o->p[0] & 3) != 2); }     // the first packet: its number is not known yet
// The rate, the frequency offset and the slot length of the last link: they find it again from far away. again_c: 1/16 bin of SF8, 198 Hz; again_perf: 1/64 cycle.
static bool again; static int again_c, again_perf, again_dev, again_rate;
static struct { int trim, c, perf, dev, rate; bool again; } last_good;      // these and the trim before the present lock
static int near_c16() { return again_c >> (8 - L_sf); }                         // in the unit of the present rate
static int near_perf() { return again_rate == rate_n ? again_perf : (int)((int64_t)again_perf * rp->us / elrs_rates[again_rate].us); }
static int slot_for(int c16) { return R.slot - (c16 * (1 << (8 - L_sf)) + trim_now * 64 / 13) * rp->us / 77000; }        // slot length from the frequency offset, with the trim: one crystal makes both
// The same through a reset: without them only lora_find() is left, which needs a signal 6 to 9 dB stronger. The RTC memory keeps its content until the power goes off.
// Its first 128 bytes belong to the start program (UPDATE).
static void again_keep() { uint32_t r[7] = {0x454c5254u, (uint32_t)seed, (uint32_t)again_c, (uint32_t)again_perf, (uint32_t)again_dev, (uint32_t)again_rate, (uint32_t)trim_set}; for (int i = 1; i < 7; i++) r[0] = r[0] * 31 + r[i]; ESP.rtcUserMemoryWrite(40, r, sizeof r); }
static void again_load() {
    uint32_t r[7], c = 0x454c5254u; if (again || !ESP.rtcUserMemoryRead(40, r, sizeof r)) return;
    for (int i = 1; i < 7; i++) c = c * 31 + r[i];
    if (c != r[0] || (int)r[1] != seed || r[5] >= RATES || abs((int)r[6]) > TRIM_MAX) return;
    const int slot = elrs_rates[r[5]].us * 160; if (abs((int)r[2]) < 2048 && abs((int)r[3] - (slot << 6)) < slot) { again = true; again_rate = (int)r[5]; again_c = (int)r[2]; again_perf = (int)r[3]; again_dev = (int)r[4]; trim_set = (int)r[6]; }
}
// Where the lost link would be now: SFD time, packet number, place in the hop sequence, slot length. Measured: 108 us off after 55 s, and the recording
// leaves 0.5 ms on both sides, so the place stays good for minutes. Waiting on one channel instead gives a packet only every 1.3 s, and at the edge most of those fail.
static struct { bool on; uint32_t t; int n, idx, slots, rest, rate; } held;
#define HELD_MAX 300                                     // s
static struct { uint32_t tries, hits; int err, age; } held_stat;
#ifdef BENCH
static bool deaf() { return deaf_s && (uint32_t)(C.now / 1000) % (uint32_t)((deaf_s + 10) * 1000) > 10000; }
#endif
static void held_next() { held.rest += again_dev; held.t += R.slot + (held.rest >> 12); held.rest &= 4095;     // again_dev: the mean slot length less R.slot, 1/4096 cycles
    held.n++; held.slots++; if (held.n % rp->hop == 0) held.idx = (held.idx + 1) % 240; }
// From SF7 on. A recording for the search is longer than a slot at 150 Hz, and more than half of them have all of a packet that is needed. Else it gives the start of one, and the next
// ones are recorded on time, from one symbol before the sync chirps on: the start found may be one off. at_held: the lost link at its old place, held steps along. Else on HOME: the transmitter stays there for up to four packets. o->sfd counts from the last recording on, as
// elsewhere. guess: a frequency offset measured without a decoded packet, good for the next 10 s: the search with a known one is quicker, and quick enough for the next packet.
// It ends at once when it leads to a find without a packet: the offset of a strong find can be half a bin wrong too, and then nothing was received for these 10 s.
// Only from a strong find: noise makes a weak one every second (200 to 265 of 3072, a transmitter at -60 dBm 2000), and a wrong offset would spoil these 10 s.
// With a known link its trim is right, and a strong find far off is a copy of another channel: after a change from 150 to 50 Hz 32 of 57 guesses were such ones.
static struct { bool on; int c, sf; int64_t until; } guess; enum { GUESS_OFS = 96 };      // 1/16 bin of SF6: 76 kHz
// Right beside a transmitter weak copies of its other channels are heard on HOME too: 8, 10, 16, 26 (the crystal) and 40 MHz away were seen, 9 to 33 dB above the noise, the real ones 50 dB.
// At 50 Hz 20 of 29 first packets were such ghosts, and the link often took 20 to 40 s: none of the places tried is right then, that took 3 s each time, and HOME comes only every 3.2 s.
// But after a first packet far above the noise the right place gives more at once. If not, it was a ghost, and for some seconds only what is clearly stronger counts.
static struct { bool on; int snr; int64_t until; } ghost;
static int above(bool pack, int step) { return db20(level(pack, step)) - db20(agc_step[A.at].noise); }      // dB
#ifdef BENCH
static struct { uint32_t late[3][8], probe[4], seeks, seen, direct, tries, starts, hits, t[12]; int logn; struct { int16_t a[9]; } log[24]; } W7;      // the search step by step
#define NOTE(x) (x)
static void log7(int a, int b, int c, int d, int e, int f, int g, int h) { if (W7.logn < 24) { const int16_t v[9] = {(int16_t)(C.now / 1000), (int16_t)a, (int16_t)b, (int16_t)c, (int16_t)d, (int16_t)e, (int16_t)f, (int16_t)g, (int16_t)h}; memcpy(W7.log[W7.logn++].a, v, sizeof v); } }
#else
#define NOTE(x) ((void)0)
#endif
static uint32_t finds;                                  // how often find7() found a preamble; not each leads to a packet
static bool find7(bool at_held, int c, bool known, bool fast, bool (*fits_)(const lora_pkt_t *), lora_pkt_t *o) {
    int32_t pos = 40; NOTE(W7.seeks++); if (known && !at_held && lora7_quick(&pos, c)) ; else { pos = 40; if (known && !at_held) known = false; if (!lora7_seek(&pos, &c, known, fast)) return false; }
    const int off = L_mirror ? -c : c, up = L_sf - 6; if (!known) { if (off <= ofs_lo << up || off >= ofs_hi << up) return false; if (L7_good > (L_sf == 7 ? 330 : 250) && trim_now == trim_set && (!again || abs(off) < GUESS_OFS << up)) { guess.on = true; guess.sf = L_sf; guess.c = c << (8 - L_sf); guess.until = C.now + 10000000; NOTE(log7(-3, guess.c, near_c16() << (8 - L_sf), L7_good, L_sf, fast, 0, 0)); } }
    finds++; NOTE(W7.seen++);
    L7_work = (int32_t *)buf + (L_sf == 7 ? 4560 : 3900);      // behind the long recording
    for (int k = 0; k < (L_sf == 7 && !at_held ? 2 : 1); k++) {      // 150 Hz and 100 Hz Full have the same preamble: try both
        if (lora7_direct(&pos, c, o, lora_always, fits_)) { NOTE(W7.direct++); const int left = L_n; rate_set(rate_n); L_n = left; return true; }
        if (L_sf == 7 && !at_held) { L_nb ^= 8 ^ 13; rate_n = rate_twin(rate_n); }
    }
    rate_set(rate_n); L_pack = true;
    const uint32_t t0 = rec0 + (uint32_t)((int64_t)pos * 128 / 13); uint32_t t = t0; const int spare = L_SYM / 13 + 1; const uint32_t before = 2 * L_SYM * 128 / 13 + (LEAD + spare) * 128;
    for (int k = 0; k < 5; k++) {
        if (at_held) { t += slot_for(off); held_next(); if (ours(held.n) || (int32_t)(t - before - cyc()) < 70000) continue; hop(seq[held.idx]); }
        else {                                                  // the next slot in time; the transmitter leaves after four
            const int slot = slot_for(off); int m = 1; while ((int32_t)(t0 + m * slot - before - cyc()) < 6000) m++;
            if (m > 3) return false;
            t = t0 + m * slot;
        }
        const int n = R.n + 2 * spare; take(n > 2 * R.work ? 2 * R.work : n, t - before); fix_n = held.n; NOTE(W7.tries++);
        static const int8_t alt[3] = {0, -1, 1};
        for (int a = 0; a < 3; a++) {
            const int32_t s = (LEAD + spare) * 13 + alt[a] * L_SYM; int err, drift;
            const bool st = lora7_track(s, c, o, &err, &drift, 100); NOTE(W7.starts += st);
            if (st && lora7_first(o, lora_always, fits_)) { NOTE(W7.hits < 12 ? W7.t[W7.hits] = (uint32_t)(C.now / 1000) : 0); NOTE(W7.hits++); o->sfd = s + 2 * L_SYM - err * CHIP / 16; o->cfo16 = c + ((drift + 8) >> 4); lora7_settle(o); return true; }
            if (st) break;                                      // the right start, a broken packet
        }
        if (!at_held && L_sf == 7) { rate_set(rate_twin(rate_n)); L_pack = true; }
    }
    return false;
}
// The rate and the trim survive switching off: the last sector before the settings gets one word for each new one, 1000 of them before it has to be erased. The settings stay untouched, so losing
// the power meanwhile cannot unbind the receiver. UPDATE uses the sector too, then both are forgotten.
extern "C" uint32_t _EEPROM_start;
static int rate_kept = -1, trim_kept;
static uint32_t rate_place() { return (uint32_t)&_EEPROM_start - 0x40200000u - 4096; }
static uint32_t rate_word(int k) { return 0x52A70000u | (uint32_t)(k ^ 255) << 8 | (uint32_t)k; }
static uint32_t trim_word(int t) { const uint32_t v = (uint32_t)(t + 512); return 0x54000000u | (v ^ 0xfffu) << 12 | v; }
static int rate_free() {                                        // the first free word; also reads rate_kept and trim_kept. -1: other content, or full. -2: cannot be read
    rate_kept = -1; trim_kept = 0; const uint32_t at = rate_place(); uint32_t b[16];
    for (int i = 0; i < 1024; i += 16) {
        if (!ESP.flashRead(at + 4 * i, b, sizeof b)) return -2;
        for (int j = 0; j < 16; j++) { if (b[j] == 0xffffffffu) return i + j; const int t = (int)(b[j] & 0xfff) - 512; if (abs(t) <= TRIM_MAX && b[j] == trim_word(t)) { trim_kept = t; continue; } if ((b[j] & 255) >= RATES || b[j] != rate_word((int)(b[j] & 255))) { rate_kept = -1; trim_kept = 0; return -1; } rate_kept = (int)(b[j] & 255); }
    }
    return -1;
}
static void rate_keep() {                                       // after the sticks of a packet went out, once after a new rate or trim, not again if it fails: the link stands still for it, up to 0.4 s when the sector has to be erased
    if (!C.fresh || H.armed || C.chan[4] > 992) return;         // so not before the arm switch is known, and not while armed: the receiver could have restarted in flight
    static bool done; const bool other = !done && abs(trim_set - trim_kept) >= TRIM_KEEP; done = true; if (rate_kept == rate_n && !other) return;
    int i = rate_free(); rate_kept = rate_n; trim_kept = other ? trim_set : trim_kept; if (i == -2) return; if (i < 0 || i > 1022) { if (!ESP.flashEraseSector(rate_place() / 4096)) return; i = 0; }
    uint32_t w[2] = {rate_word(rate_n), trim_word(trim_kept)}; ESP.flashWrite(rate_place() + 4 * i, w, 8);
}
// The rate for the next turn on HOME: the last one two times of three, else the four preambles in turn. A radio does not change its rate by itself, so only the last one for the first 5 s of
// a loss. If the radio has named a new one, that counts as the last one (follow). A preamble that was seen (guess) gets three turns of four.
// longs: the number of a turn with a long recording, 0 = another turn. Those have an order of their own: with the common one each of them would get the same preamble when no rate is known.
static int rate_pick(unsigned longs) {
    static uint8_t turn, other, both; const int last = again ? again_rate : rate_kept;
    if (again && C.now - C.lost_us < 5000000) return last;
    if (longs) { static const uint8_t all[6] = {0, 1, 3, 4, 2, 3}; return last >= 0 && longs % 4 ? last : all[long_other(longs, last >= 0)]; }      // every fourth is the one without the old frequency (follow)
    turn++;
    if (guess.on && (turn & 3)) return guess.sf == 8 ? 3 : last == 1 || last == 2 ? last : 1 + (both++ & 1);
    if (last >= 0 && turn % 3) return last;
    static const uint8_t first[4] = {0, 1, 3, 4}; do other = (other + 1) & 3; while (last >= 0 && (first[other] == last || first[other] == rate_twin(last))); return first[other] == 1 ? 1 + (both++ & 1) : first[other];      // at SF5 lora5_find() tries both sizes
}
// The radio asks for the web page. Half a second later, so that the radio still gets its confirmation. Never while armed.
static void wifi_wish(const uint8_t *p) {
#ifndef BENCH
    if (!wifi_message(p[1] & 127, L_nb == 13 ? full_packet[1] : p[2]) || C.wifi_ask || !C.on || !C.sure || H.armed || C.chan[4] > 992) return;
    C.wifi_ask = true; C.wifi_us = C.now + 500000;
#endif
}
static void follow(int seconds) {
    memset(&F, 0, sizeof F); bool locked = false; prep(8);
    const uint32_t ps = xt_rsil(15); uint64_t used = 0; uint32_t mark = cyc();     // 32-bit cycle counter: add it up in pieces, in units of 1024 cycles
    uint64_t total = seconds ? (uint64_t)seconds * 156250u : ~0ull;       // 0: without end
#define TICK() do { const uint32_t c_ = cyc(); used += (c_ - mark) >> 10; mark += (c_ - mark) & ~1023u; if (C.on) { crsf_tick((int64_t)used * 32 / 5); if (C.now >= C.wifi_us) C.stop = true; if (C.stop) total = 0; } } while (0)
    while (used < total) {
        if (C.on && C.now - C.lost_us > CRSF_SEARCH) break;               // crsf_run() sets the radio up again
        // 1. wait on one channel for a packet (not 40, the sync channel: hardly any normal packets were seen there)
        TICK(); ESP.wdtFeed(); F.acq++; L_keep = nullptr; if (held.on) rate_set(held.rate); L_pack = L_sf >= 7; if (C.now > ghost.until) ghost.on = false;
#ifdef BENCH
        X.left = 0;
#endif
        int32_t pos = 40; lora_pkt_t o; bool hit = false, back = false;
        const uint32_t before = R.before;                                         // the preamble, and 0.56 or 0.8 ms
        if ((int32_t)(held.t - cyc()) > 2 * R.slot) held.on = false;                // not looked at for over 13 s: the counter has gone past it, and waiting for it would take seconds
        while (held.on && (int32_t)(held.t - before - cyc()) < 0) held_next();      // also in the other turns: the cycle counter must not run away
        if (held.slots > HELD_MAX * rp->hz) held.on = false;
        if (held.on && (F.acq & 1)) {                    // every other turn: a transmitter that was switched off and on is at another place
            while (ours(held.n) || (int32_t)(held.t - before - cyc()) < 80000) held_next();
            if (trim_now != trim_set) hop_table(trim_set);
            hop(seq[held.idx]); agc_reset(); agc_set(); take(R.look, held.t - before); fix_n = held.n; held_stat.tries++;
            hit = back = L_sf >= 7 ? find7(true, near_c16(), true, false, fix_fits, &o) : L_sf == 5 ? lora5_find(&pos, near_c16(), true, false, &o, lora_always, fix_fits) : lora_seek(&pos, near_c16(), &o, fix_fits);
        } else {
        static unsigned home_n, longs; home_n++; const bool longer = (home_n & 7) == 3; if (longer && !++longs) longs = 1; rate_set(rate_pick(longer ? longs : 0)); L_pack = L_sf >= 7; const bool blind = !again || (longer ? (longs & 3) == 0 : (home_n & 7) == 0);      // blind: another transmitter, or the crystal much colder: now and then without the old values
        const int base = blind && (longer ? long_turn(longs, again) & LONG_PLAIN : again ? home_n & 8 : trim_without(trim_set, home_n, C.now - C.lost_us > TRIM_LATE)) ? 0 : trim_set; if (trim_now != base) hop_table(base);
        const bool known = again && base == trim_set; hop(HOME); agc_reset(); agc_set(); int sf = 0;
        // Short recordings first, tested for the preambles of all rates; a long one follows at the right time when there is one. That finds nearly every packet that is strong enough. Every
        // eighth turn takes a long recording for the last rate without that: the search in it hears weaker packets. Counted in turns on HOME: with F.acq it never came while a lost link was held.
        if (!longer) {
            const uint32_t begin = cyc(); L_pack = false; for (int k = 0; !sf && cyc() - begin < 25 * 160000; k++) { take(k & 1 ? 412 : 262, 0); const bool faint = ghost.on && above(false, 2) <= ghost.snr; sf = faint ? 0 : lora_probe(k & 1); if (C.on) crsf_listen(); }
            if (!sf) continue;
            const int last = again ? again_rate : rate_kept; rate_set(sf == 6 ? 0 : sf == 8 ? 3 : sf == 5 ? last == 5 ? 5 : 4 : last == 2 ? 2 : 1); L_pack = sf > 6; NOTE(W7.probe[sf - 5]++);
        }
        // Not only when a level is passed: near Wi-Fi networks a level that adapted itself went above a transmitter in the next room, and half the searches took over 8 s
        // At SF5 and SF6 the preamble that was found is over, or nearly, before the long recording begins, so that one is for the next packet. It is 4.2 ms long: begun 0.6 (SF5) or 0.8 slots
        // (SF6) after the short one, it has all of a packet that comes one slot later. At telemetry ratio 1:2 the next one comes two slots later; begun at once, the recording nearly never had
        // a whole one then (333 Hz Full: up to 45 s to find the link). Without a ratio from the last 5 s, both in turn.
        const bool two = again && C.now - C.lost_us < 5000000 && H.denom ? H.denom == 2 : (home_n & 7 ? home_n : home_n >> 4) & 1;      // every eighth turn is a special one (blind)
        take(R.look, sf == 8 ? rec0 + 336000 : sf && sf < 7 ? rec0 + R.slot / 10 * ((two ? 10 : 0) + (sf == 6 ? 8 : 6)) : 0); if (C.now > guess.until) guess.on = false;      // SF8: 2.1 ms later, or the end of the packet would be missing
        const bool slow = longer && (long_turn(longs, again) & LONG_SLOW);
        if (L_sf >= 7 && guess.on && base == trim_set) { const uint32_t was = finds; hit = find7(false, guess.c >> (8 - L_sf), true, !slow, fix_new, &o); if (!hit && finds != was) guess.on = false; }
        else if (L_sf >= 7) hit = find7(false, near_c16(), !blind && known, longer ? !slow : !again || (home_n & 15), fix_new, &o);
        else if (L_sf == 5) {
            if (known) hit = lora5_find(&pos, near_c16(), true, true, &o, lora_always, fix_new);
            if (!hit && blind) { pos = 40; const int c = L_mirror ? -1 : 1; while (!hit && lora5_find(&pos, 0, false, true, &o, lora_always, fix_new)) hit = c * o.cfo16 > ofs_lo / 2 && c * o.cfo16 < ofs_hi / 2; }
            if (hit) rate_set(L_nb == 13 ? 5 : 4);
        } else {
        if (known) hit = lora_seek(&pos, near_c16(), &o, fix_new);
        pos = blind && !hit ? 40 : 5200 * 13;
        while (!hit && lora_find(&pos, &o)) hit = fix_new(&o) && (L_mirror ? -o.cfo16 : o.cfo16) > ofs_lo && (L_mirror ? -o.cfo16 : o.cfo16) < ofs_hi;
        }
        }
        const uint32_t r0 = rec0;
#ifdef BENCH
        if (deaf()) hit = false;
#endif
        if (!hit) continue;
        // SFD time in cycles: 128 cycles per sample, 13 units per sample
        uint32_t tref = r0 + (uint32_t)((int64_t)o.sfd * 128 / 13); int nref = otaver == 3 ? ((o.init ^ seed) >> 8) - 1 : (o.init ^ seed_now()) & 255, per, c16, heard = o.cfo16 * (1 << (8 - L_sf)); int32_t fine; if (back) { nref = held.n; held_stat.err = (int32_t)(tref - held.t) / 160; held_stat.age = held.slots / rp->hz; }
             // the frequency offset follows the crystal, which moves as the chip warms up (lora_track)
        NOTE(log7(-2 - 10 * back, o.cfo16, nref, (o.p[0] & 3) + 10 * (o.init == seed_now()) + 100 * R16.have, o.sure, ([]{ int q = 0; for (int j = 0; j < 10; j++) q += R16.q[j]; return q / 10; })(), above(true, 0), (int)((cyc() - tref) / 160000)));
        const int snr = L_sf >= 7 ? above(true, 0) : 0; if (!back && L_sf >= 7 && ghost.on && snr <= ghost.snr) continue;
        const bool clear = C.on && !back && snr >= 8;
        // 2. that channel comes three times per cycle: try these places in turn, another one in each slot, until a packet has the right number. While the places tried have the same channel (the rest of the time on HOME), it says nothing about the place. Not one after the other: the slot length is
        // known within 60 ppm only, and at 50 Hz the packets of the third place were off by 70 us when its turn came.
        // A strong transmitter 10 channels away is heard here too, weakly: 10 MHz are eight times the sampling rate, so it folds to the same frequency. In the room of the transmitter one first
        // packet in five was from channel 40 or 60 (measured; none from 45 or 55), and the start then took 3 to 15 s longer. So those places are tried as well, after the first ones.
        // 3. the same for each explanation of the frequency offset, with the synthesizer trimmed for it. A lock ends this.
        trim_way_t way[2] = {{0, 0}}; bool found = false; const int base = trim_now, dir = L_mirror ? -1 : 1, ways = back ? 1 : trim_ways(dir * heard * 1587 / 8, FOLD, base, way);      // heard: 198.4 Hz
        for (int w = 0; w < ways && !found && used < total; w++) {
            if (!back) { const int trim = trim_new(base, way[w].hz); if (trim != trim_now) hop_table(trim); }
            c16 = back ? o.cfo16 : dir * (way[w].hz - trim_hz(trim_now - base)) * 8 / 1587 / (1 << (8 - L_sf)); fine = 256 * c16; F.cfo = c16; per = slot_for(dir * c16); const bool same = !way[w].channel && base == trim_set && abs(heard - again_c) < 3 << (8 - L_sf);
            int place[9], places = 0, at = 0, turns = 0; if (back) place[places++] = held.idx; else for (int ch = 0; ch < 3; ch++) for (int k = 0, m = 0; k < 240 && m < 3; k++) if (seq[k] == HOME + way[w].channel + (ch == 2 ? -10 : 10 * ch)) { place[places++] = k; m++; }
            int idx = place[0], n = nref, miss = 0, got = 0, cur = -1; uint32_t t = tref; int lim = 60, left = 150, ws = 0, wv = 0, far = 0; int perf = again && same ? near_perf() : per << 6; const int hm = rp->hop - 1; L_pack = R.pack;
            for (;;) {
                // next slot that can still be reached
                const uint32_t start_off = (uint32_t)R.from;
                do { t += perf >> 6; n++; if ((n & hm) == 0) { idx = (idx + 1) % 240; for (int k = 0; k < places; k++) place[k] = (place[k] + 1) % 240; } if (!got && !locked) { at = (at + 1) % (places > 3 && ++turns < 11 ? 3 : places); idx = place[at]; } F.slots += locked; if (locked && !ours(n) && (int32_t)(t + start_off - cyc()) < 6000) { F.late++; miss++; NOTE(W7.late[0][n & 7]++); } } while ((int32_t)(t + start_off - cyc()) < 6000);
                TICK(); if (used >= total) break;
#ifdef BENCH
                if (cal_on && locked) { A.at = n >> 2 & 3; agc_set(); }
#endif
                if (seq[idx] != cur) { cur = seq[idx]; const uint32_t c = cyc(); hop(cur); const uint32_t d = cyc() - c; if (d > F.hop_max) F.hop_max = d; }
                const int32_t room = (int32_t)(t + start_off - cyc()); if (room < 0) { NOTE(W7.late[1][n & 7] += locked); F.late += locked; miss += locked; continue; }
                now_us = (int64_t)used * 32 / 5; bool re = false;
                if (locked && ours(n + 1)) { const uint32_t c = cyc(); re = reply_plan(n + 1, now_us); const int to = seq[(idx + !((n + 1) & hm)) % 240]; if (re && T.mark && !C.on && to >= 33 && to <= 46) USF(0) = '!'; const uint32_t d = cyc() - c; if (d > T.plan_max) T.plan_max = d; if ((int32_t)(t + start_off - cyc()) < 0) { F.late++; NOTE(W7.late[2][n & 7]++); continue; } }
                if (C.on) while ((int32_t)(t + start_off - cyc()) > 40000) crsf_listen();      // the recording takes over 3 ms at 150 Hz, and the input buffer holds no more
                const uint32_t start = t + start_off; take(re ? R.brief : R.n, start ? start : 1); uint32_t c = cyc(); if (re) for (int k = 0; k < 128 && (USS(0) & 0xff); k++) ring_take(); else if (C.on) crsf_listen();
                if (re) { cur = seq[(idx + !((n + 1) & hm)) % 240];     // at 1:2 every other reply is in the middle of a hop
                    turnaround(t + (perf >> 6) - (rp->launch - T.shift) * 160, cur); if (C.on) crsf_listen(); }
                c = cyc();       // reply first, decode this packet afterwards
                L_keep = L_sf >= 7 || (L_sf == 6 && C.on) ? buf + R.work : nullptr; int fr = 0, drift = 0; F.tried += locked;
#ifdef BENCH
                if (cap_on && L_sf == 6 && C.on && locked && !X.left && !ours(n)) cap_take();
                cap_pump();
#endif
                int *const dp = (L_sf == 5 ? extra_time(n) : (n & 3) == 1) ? &drift : nullptr; bool ok = L_sf >= 7 ? lora7_track(LEAD * 13, c16, &o, &fr, dp, 448) : L_sf == 5 ? lora5_track(LEAD * 13, c16, &o, &fr, dp) : lora_track(LEAD * 13, c16, &o, &fr, dp); const uint32_t d = cyc() - c; if (d > F.dec_max) F.dec_max = d; F.dec_sum += d / 160;
#ifdef BENCH
                if (deaf()) ok = false;
                if (hurt_on && ok && locked && (hurt_on == 1 || (C.sure && (n & 15) > 3))) { R16.g[n % 11] ^= 21; R16.q[n % 11] = 1; if (hurt_on == 2) for (int k = 0; k < 9; k += 2) { R16.g[k] ^= 9; R16.q[k] = 255; } if (L_sf != 6) lora7_plain(&o); else lora_bits(R16.g, 11, &o); }      // 2: only lora_soft() can still do it
#endif
                const int x = o.init ^ seed_now(); bool v = false, doubt = false;
                if (!ok) F.nofix += locked;
                else {
                    const int next = ours(n + 1) ? 2 : 1; fix_n = n;       // left free: 175 us, a new channel 340 us, the plan for a reply up to 240 us
                    fix_until = t + next * (perf >> 6) + start_off - 28000 - (((n + next) & hm) == 0 ? 54000 : 0) - (ours(n + next + 1) ? 38000 : 0);
                    if (fits(&o, n)) { v = true; doubt = !lora_check(fix_early); }
                    else { v = lora_repair(&o, fix_early, fix_fits); if (!v) { const bool time = fix_soft(); v = time && lora_soft(&o, fix_fits); if (locked) { F.soft_no += !time; F.soft += v; } } doubt = !o.sure; if (locked) F.repaired += v; }
                    if (locked) { F.short_of_time += doubt && R16.have < lora_symbols(12 * L_nb); F.doubt += v && doubt; } const uint32_t d2 = cyc() - c; if (d2 > F.dec_max) F.dec_max = d2;
                }
                if (v && L_nb == 13) full_to_short(o.p, n, (unsigned)seed);
                if (ok && !v) { F.badcrc += locked; if ((x & ~255) == 0) F.other += locked; }
#ifdef BENCH
                if (locked && C.on) bench_history(n, ok, v, fr, c16, drift);
                cap_done(n, idx, c16, !ok ? 0 : !v ? 1 : doubt ? 3 : 2, fr, drift, o.p); cap_pump();
                if (locked && !C.on) bench_keep(n, idx, ok, v, fr, c16, drift, t);
#endif
                if (v) {
                    bool unclear = false; if (!got && !locked) for (int k = 0; k < places; k++) unclear |= k != at && seq[place[k]] == seq[idx];
                    got += !unclear; miss = 0; wv++; fine += drift / 4; c16 = (fine + 128) >> 8;
                    if (locked && (C.sure || !C.on)) { const int off = dir * c16 * (1 << (8 - L_sf)) * 1587 / 8, trim = trim_new(trim_set, off); if (trim != trim_set) { c16 = dir * (off - trim_hz(trim - trim_set)) * 8 / 1587 / (1 << (8 - L_sf)); fine = 256 * c16; hop_table(trim_set = trim); cur = -1; } }
                    F.cfo = c16; if (locked) { const int dev = ((perf >> 6) - R.slot) * 4096; again_dev = again && again_rate == rate_n ? again_dev + (dev - again_dev) / 256 : dev; again = true; again_rate = rate_n; again_c = c16 << (8 - L_sf); again_perf = perf; if (C.sure && !(F.valid & 511)) again_keep(); } if (locked) { F.valid++; F.sync += (o.p[0] & 3) == 2; if ((o.p[0] & 3) == 0) memcpy(last_rc, o.p, 8); note(o.p, n, idx, doubt); if (C.on && !crsf_packet(o.p, n, idx, doubt)) miss = 9999; if (C.sure) { rate_keep(); if (!C.wifi_ask) C.wifi_us = INT64_MAX; } if ((o.p[0] & 3) == 1 && !doubt) wifi_wish(o.p); }
                    int e = abs(fr) > 160 ? 0 : fr * 12; if (e > 300) e = 300; if (e < -300) e = -300;   // cycles: tone high = we are late
                    // Some transmitters send single packets 17 us late (fr about 222): not followed. But when the search caught just such a packet, all the
                    // others are off and nothing would ever correct it: the link then drifts away and is lost. So three in a row mean that we are off.
                    if (abs(fr) > 160) { F.shifted++; if (++far == 3) { t -= fr * 12; far = 0; F.recentred++; } } else far = 0;
                    t -= e / 4; perf -= e / 4; F.per = perf >> 6; F.err_sum += abs(e); F.err_mean += e;
                } else { miss++; if (locked && !ours(n) && agc_missed()) agc_set(); }
                // A wrong place in the hop sequence still gets a few packets (neighbouring channels, about 1 in 15), so ask for many
                if (!locked && got >= (back ? 4 : 12)) {                             // a lost link at its old place: only its next numbers fit
                    locked = found = true; if (!back) last_good = {trim_set, again_c, again_perf, again_dev, again_rate, again}; trim_set = trim_now; held_stat.hits += back; F.locks++; ws = wv = 0;
                    H.valid = 0; H.last_slot = H.rc_slot = H.sync_slot = -1; H.rc_count = 0; H.matched = false; dl_link();      // slot numbers start again
                    if (C.on) crsf_lock(n);
                    if (tab_for != rp) reply_tables();                   // takes a few ms: one packet or two
                    guess.on = false; NOTE(lock_ms = (uint32_t)(C.now / 1000));
                }
                if (locked && ++ws == rp->hz) { if (!C.sure && wv < rp->hz / (back ? 50 : 5)) miss = back ? 9998 : 9999; ws = wv = 0; }      // and drop a lock that hears too little
                if (!locked) { F.tests += ok; if (--left <= 0) break; if (clear && !got && left < 108) { if (w == ways - 1) ghost = {true, min(snr + 6, 44), C.now + 8000000}; break; } if (!got) lim = 60; else if (--lim <= 0 || (lim < 30 && got < 3)) got = 0; }      // got = 0: it was the wrong place, the next one. 44: above that the samples are cut off, and the levels no longer differ
                if (locked && miss > (rate_next >= 0 ? 12 : C.sure ? 2 * rp->hz : 150)) {
                    // an unconfirmed lock from HOME that is lost again was perhaps a wrong one: then the place from before stays
                    if (C.sure || back) { held.on = miss < 9999 && rate_next < 0; held.t = t; held.n = n; held.idx = idx; held.rest = 0; held.slots = 0; held.rate = rate_n; }
                    if (rate_next >= 0) { again_perf = (int)((int64_t)again_perf * elrs_rates[rate_next].us / elrs_rates[again_rate].us); again_dev = 0; again_rate = rate_next; rate_next = -1; }
                    if (C.on && !C.sure && !back) { trim_set = last_good.trim; again_c = last_good.c; again_perf = last_good.perf; again_dev = last_good.dev; again_rate = last_good.rate; again = last_good.again; }      // so what was measured for that place counts again too
                    C.lost_us = C.now; C.sure = false; locked = false; F.lost++; break; }
                ESP.wdtFeed();
            }
            NOTE(log7(-1, idx, n - nref, got, lim, locked, F.cfo, (int)((perf >> 6) - R.slot))); F.per = perf >> 6;
        }
        locked = false;
    }
    xt_wsr_ps(ps); WR(CTRL, RD(CTRL) & 0x7FFA0000u); C.base += (int64_t)used * 32 / 5; if (C.on) return;
    const uint32_t sent = F.slots;
    Serial.printf("OK RUN %d s: slots=%u valid=%u (%u/s) sync=%u badcrc=%u nothing=%u late=%u locks=%u lost=%u acq=%u shifted=%u recentred=%u | us: retune<=%u decode avg=%u max=%u\n", seconds, sent, F.valid, sent ? (uint32_t)((uint64_t)F.valid * rp->hz / sent) : 0, F.sync,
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
    seed = (((int)u[4] << 8 | u[5]) ^ (otaver == 3 ? 3 : 0x0400)) & 0x3fff; seed16 = ((int)u[4] << 8 | u[5]) ^ 0x0400; uid4 = u[4]; uid5 = u[5]; L_mirror = !(u[5] & 1);
}
static int g_rf = 4, g_vga = 4;
static void radio() { hop_table(trim_set); wifi_set_channel(7); delay(40); set_rf_freq_offset(chip6_phy_init_ctrl[1], 2442, -1638); gain(g_rf, g_vga); }     // right before listening: the Wi-Fi code changes the gain
static bool sampling() {                                 // the recording loop must take 128 cycles per sample
    if (!buf) { SAY("ERR no memory\n"); return false; }
    prep(8); const uint32_t ps = xt_rsil(15); (void)record(50, 0, 5); const uint32_t t = record(4000, 0, 5); xt_wsr_ps(ps); const uint32_t c100 = t / 40;      // cycles per sample * 100
    if (c100 >= 12790 && c100 <= 12810) return true;
    SAY("ERR %u.%02u cycles per sample, 128 needed: compiled differently?\n", c100 / 100, c100 % 100); return false;
}
#ifdef BENCH
#include "bench.h"
#include "update.h"
#endif
static bool tlm_on = true;                               // telemetry
// Settings at 7 (BENCH: CRSF at power-on, 0 = off), 8 (Model Match number) 11 (telemetry: 0 = off) and 12 (its power in mW), each with a check byte 2 further on. The sector can hold remains of an earlier
// firmware (on an ESP-01S the original AT firmware had left text there), so a value counts only with its check byte.
static int setting(int at) { const int v = EEPROM.read(at); return EEPROM.read(at + 2) == (v ^ 0xA5) ? v : -1; }
static bool setting_store(int at, uint8_t v) { EEPROM.write(at, v); EEPROM.write(at + 2, v ^ 0xA5); const bool ok = EEPROM.commit(); SAY(ok ? "OK stored\n" : "ERR flash\n"); return ok; }
// At 32: when the web page opens by itself (seconds after the power-on without a link, 0 = never) and the home network.
enum { HOME_AT = 32, SETTINGS = 160, AFTER_USUAL = 60 };
static struct { uint16_t check, after; char ssid[33], pass[65]; } home;
static uint16_t home_check() { const uint8_t *b = (const uint8_t *)&home; unsigned c = 0x5745; for (size_t i = 2; i < sizeof home; i++) c = (c * 31 + b[i]) & 0xffff; return (uint16_t)c; }
static void home_load() { EEPROM.get(HOME_AT, home); if (home.check == home_check()) return; memset(&home, 0, sizeof home); home.after = AFTER_USUAL; }
static bool home_store() { home.check = home_check(); EEPROM.put(HOME_AT, home); return EEPROM.commit(); }
static bool wifi_auto;                                   // may the page open by itself?
static bool crsf_run(int seconds) {                      // 0: until STOP. False: not started
    radio(); if (!sampling()) return false;
    SAY("OK CRSF, %d baud from now on\n", CRSF_BAUD); Serial.flush(); delay(2); Serial.updateBaudRate(CRSF_BAUD);
    (void)rate_free(); trim_set = trim_kept; again_load(); memset(&C, 0, sizeof C); C.on = true; held.on = guess.on = ghost.on = false; rate_next = -1; memset(&held_stat, 0, sizeof held_stat);      // the cycle counter wraps every 27 s: an old place is worth nothing
    for (int k = 0; k < CHANNELS; k++) C.chan[k] = k == 4 || k == 13 ? 191 : 992;      // not received yet: middle, arm switch off
    C.wifi_us = wifi_auto && home.after ? home.after * 1000000ll : INT64_MAX;
    T.mode = tlm_on ? 2 : 0; reply_begin();
    while (!C.stop) {
        const int left = seconds - (int)(C.base / 1000000); if (seconds && left <= 0) break;
        radio(); C.lost_us = C.now = C.base; follow(seconds ? left : 0);
        while (Serial.available()) crsf_in(Serial.read());
    }
#ifdef BENCH
    C.on = C.sure = held.on = false; Serial.flush(); delay(2); Serial.updateBaudRate(921600); while (Serial.available()) Serial.read();
    Serial.printf("\nOK CRSF %d s: channel frames=%u link frames=%u buffer full=%u | first after %d ms, longest gap %u ms, gaps over 100 ms: %u | locks=%u filtered=%u | last part: slots=%u valid=%u late=%u lost=%u repaired=%u doubtful=%u (no time %u) second try=%u (no time %u) decode avg=%u max=%u us shifted=%u recentred=%u lq=%d rssi=%d %d Hz ratio=1:%u %s model=%d\n",
        (int)(C.base / 1000000), C.frames, C.links, C.full, C.frames ? (int)(C.first_us / 1000) : -1, C.gap_max, C.gaps, C.locks, C.gate.jumps, F.slots, F.valid, F.late, F.lost, F.repaired, F.doubt, F.short_of_time, F.soft, F.soft_no, F.tried ? F.dec_sum / F.tried : 0, F.dec_max / 160, F.shifted, F.recentred, C.link.lq, C.link.rssi, rp->hz, H.denom, C.hybrid ? "hybrid" : "wide", H.model == 255 ? -1 : H.model);
#ifdef BENCH
    Serial.printf("LATE slots by their number & 7, before, at and after the preparation of a reply:"); for (int k = 0; k < 24; k++) Serial.printf("%s%u", k & 7 ? " " : " | ", W7.late[k >> 3][k & 7]); Serial.printf("\n");
    Serial.printf("SEARCH probes %u %u %u %u seeks %u seen %u direct %u tries %u starts %u hits %u at ms:", W7.probe[0], W7.probe[1], W7.probe[2], W7.probe[3], W7.seeks, W7.seen, W7.direct, W7.tries, W7.starts, W7.hits); for (uint32_t k = 0; k < 12 && k < W7.hits; k++) Serial.printf(" %u", W7.t[k]); Serial.printf(" | locks at %u sure at %u cfo %d\n", lock_ms, sure_ms, again_c >> 1); for (int k = 0; k < W7.logn; k++) { for (int j = 0; j < 9; j++) Serial.printf(" %d", W7.log[k].a[j]); Serial.printf("\n"); } memset(&W7, 0, sizeof W7);
#endif
    if (held_stat.tries) Serial.printf("Lost link: looked for at its old place %u times, found %u times, last time %d us off after %d s\n", held_stat.tries, held_stat.hits, held_stat.err, held_stat.age);
    if (T.mode) { Serial.printf("Telemetry: frames from the flight controller=%u, replaced by newer=%u, input buffer full=%u\n", D.heard, D.replaced, C.in_full); reply_report(); T.mode = 0; }
    if (H.matched && ((H.model ^ elrs_model) & 63)) {
        if (H.model == 255) Serial.printf("No channels: Model Match is off in the radio, but the receiver has number %d. Type MODEL OFF\n", elrs_model);
        else Serial.printf("No channels: the radio's Model Match does not fit. Switch it off there, or type MODEL %d\n", H.model);
    }
#endif
    return true;
}
static bool store(const uint8_t *u) {                    // u = nullptr: forget
    for (int i = 0; i < 6; i++) EEPROM.write(1 + i, u ? u[i] : 255);
    EEPROM.write(0, u ? 0xE1 : 255); const bool ok = EEPROM.commit(); seed = -1; again = held.on = false; again_c = again_perf = 0; again_keep(); if (u) link_from_uid(u);
    SAY(ok ? "OK stored\n" : "ERR flash\n"); return ok;
}
static void uid_hash(const char *phrase, uint8_t h[16]) { MD5Builder m; m.begin(); m.add(String("-DMY_BINDING_PHRASE=\"") + phrase + "\""); m.calculate(); m.getBytes(h); }      // the first 6 bytes are the UID
static void settings_load() {
    EEPROM.begin(SETTINGS); home_load();
    if (EEPROM.read(0) == 0xE1) { uint8_t u[6]; for (int i = 0; i < 6; i++) u[i] = EEPROM.read(1 + i); link_from_uid(u); }
    if (setting(8) >= 0 && setting(8) < 64) elrs_model = setting(8);
    tlm_on = setting(11) != 0; tlm_power_set(setting(12));
}
static void wifi_quiet() {                               // no scan, no connection: the station has nothing to send
    WiFi.persistent(false); wifi_station_set_auto_connect(0); WiFi.setAutoReconnect(false);
    WiFi.mode(WIFI_STA); wifi_station_set_auto_connect(0); wifi_station_set_reconnect_policy(false); wifi_station_disconnect();
    wifi_set_sleep_type(NONE_SLEEP_T); delay(100);
}
#ifndef BENCH
#include "web.h"
void setup() {
    Serial.setRxBufferSize(1100); Serial.begin(CRSF_BAUD);
#ifdef BOARD_D1MINI
    Serial.swap();                                       // the same UART on D8 (GPIO15, out) and D7 (GPIO13, in; the library switches its pull-up on, as for GPIO3)
#endif
    wifi_quiet(); settings_load();
    if (web_asked() || seed < 0) { web_begin(); return; }
    // A restart after a crash could be in flight, and a receiver with the page open has no link: then only the radio can open it.
    const uint32_t why = ESP.getResetInfoPtr()->reason; wifi_auto = why != REASON_WDT_RST && why != REASON_EXCEPTION_RST && why != REASON_SOFT_WDT_RST;
    buf = (uint32_t *)malloc(4 * MAXN); rate_set(0);
}
void loop() {
    if (web_on) { web_loop(); return; }
    if (crsf_run(0)) web_restart();                      // it ends only for that
    if (wifi_auto && millis() > 60000) web_restart();    // the recording does not work: a new firmware may help
    delay(200);
}
#else
static uint32_t auto_at;                                 // when CRSF starts by itself, 0 = not
void setup() {
    Serial.setRxBufferSize(1100); Serial.begin(921600); wifi_quiet();
    buf = (uint32_t *)malloc(4 * MAXN); rate_set(0); settings_load();
    Serial.printf("\nREADY %s, %s\n", buf ? tlm_on ? "ELRS 500, 333 Full, 250, 150, 100 Full and 50 Hz, telemetry on" : "ELRS 500, 333 Full, 250, 150, 100 Full and 50 Hz, telemetry off" : "ERR no memory", seed >= 0 ? "bound" : "not bound: type BIND <binding phrase>");
    if (buf && seed >= 0 && setting(7) != 0) { auto_at = (millis() + 1500) | 1; Serial.printf("CRSF starts in 1.5 s. A line with only ? prevents it\n"); }
}
void loop() {
    static char l[160]; static unsigned n = 0;
    if (auto_at && (int32_t)(millis() - auto_at) >= 0) { auto_at = 0; if (!crsf_run(0)) auto_at = (millis() + 200) | 1; }
    if (!Serial.available()) return;
    const char c = Serial.read(); if (c == '\r') return; if (c != '\n') { if (n < sizeof l - 1) l[n++] = c; return; }
    l[n] = 0; n = 0; int a = 10, b = 1000; if (!l[0]) return;
    if (auto_at) { if (strcmp(l, "?")) return; auto_at = 0; }       // before the start nothing else counts: it could be noise from a flight controller at another speed
    if (!strcmp(l, "BIND -")) store(nullptr);
    else if (!strncmp(l, "BIND ", 5) && l[5]) {
        uint8_t h[16]; uid_hash(l + 5, h); store(h);
        Serial.printf("UID %u,%u,%u,%u,%u,%u (compare with your radio's; keep it private)\n", h[0], h[1], h[2], h[3], h[4], h[5]);
    } else if (!strncmp(l, "UID ", 4) && strlen(l) == 16) {
        uint8_t u[6]; for (int i = 0; i < 6; i++) { const char h[3] = {l[4 + 2 * i], l[5 + 2 * i], 0}; u[i] = strtol(h, 0, 16); } store(u);
    } else if (sscanf(l, "VER %d", &a) == 1 && (a == 3 || a == 4)) {
        otaver = a; if (EEPROM.read(0) == 0xE1) { uint8_t u[6]; for (int i = 0; i < 6; i++) u[i] = EEPROM.read(1 + i); link_from_uid(u); } Serial.printf("OK version %d.x until reset\n", a);
    } else if (sscanf(l, "OFS %d %d", &a, &b) == 2 && a < b) { ofs_lo = a; ofs_hi = b; Serial.printf("OK offset\n");
    } else if (!strcmp(l, "CRSF ON") || !strcmp(l, "CRSF OFF")) { setting_store(7, l[6] == 'N');
    } else if (!strcmp(l, "TLM ON") || !strcmp(l, "TLM OFF")) { tlm_on = l[5] == 'N'; setting_store(11, tlm_on);
    } else if (sscanf(l, "POWER %d", &a) == 1) { if (tlm_power_set(a)) setting_store(12, (uint8_t)a); else Serial.printf("ERR %d mW now. Possible: 10, 25, 50, 100, 160\n", tlm_powers[tlm_power].mw);
    } else if (!strcmp(l, "MODEL OFF") || (sscanf(l, "MODEL %d", &a) == 1 && a >= 0 && a < 64)) { elrs_model = l[6] == 'O' ? 255 : a; setting_store(8, elrs_model);
    } else if (!strncmp(l, "CRSF", 4)) { a = 0; sscanf(l + 4, "%d", &a); if (seed < 0) Serial.printf("ERR not bound\n"); else if (otaver == 3) Serial.printf("ERR only with VER 4\n"); else crsf_run(constrain(a, 0, 3600));
    } else if (!strcmp(l, "BOOT")) { Serial.printf("OK flash mode\n"); Serial.flush(); delay(50); ESP.rebootIntoUartDownloadMode();
    } else if (!strncmp(l, "UPDATE ", 7)) { unsigned size = 0; char md5[33] = ""; if (sscanf(l + 7, "%u %32s", &size, md5) == 2 && strlen(md5) == 32) update_run(size, md5); else Serial.printf("ERR UPDATE bytes md5\n");
    } else if (!strncmp(l, "DIAG", 4)) {
        int ch = HOME; b = 2500; sscanf(l + 4, "%d %d %d", &a, &b, &ch); a = constrain(a, 1, 60); ch = constrain(ch, 0, 79);
        if (seed < 0 || !buf) Serial.printf(buf ? "ERR not bound\n" : "ERR no memory\n"); else { Serial.printf("listening for %d s\n", a); Serial.flush(); radio(); rate_set(0); diag(a, b, ch); }
    } else if (reply_command(l)) {
#ifdef BENCH
    } else if (!strcmp(l, "DUMP")) { bench_dump();
    } else if (bench_command(l)) {
#endif
    } else if (!strncmp(l, "RUN", 3)) {
        sscanf(l + 3, "%d %d", &a, &b); if (seed < 0) Serial.printf("ERR not bound\n"); else { Serial.printf("listening for %d s\n", a = constrain(a, 1, 300)); Serial.flush(); radio();
            if (sampling()) { if (otaver == 3) T.mode = 0; if (T.mode == 2) a = min(a, 60); radio(); reply_begin(); D.demo = true; radio(); follow(a); if (T.mode) reply_report(); if (T.mode == 2) T.mode = 0; } }
    } else if (sscanf(l, "G %d %d", &a, &b) == 2 && a >= 0 && a <= 6 && b >= 0 && b <= 7) { g_rf = a; g_vga = b; Serial.printf("OK gain\n"); }
    else Serial.printf("%s | BIND <binding phrase>, UID <12 hex>, BIND -, RUN [seconds] [threshold], DIAG [seconds] [threshold] [channel], VER 3|4, OFS lo hi, BOOT, CRSF [seconds], CRSF ON|OFF, TLM ON|OFF, MODEL n|OFF, G rf vga\n", seed >= 0 ? "bound" : "not bound");
}
#endif
