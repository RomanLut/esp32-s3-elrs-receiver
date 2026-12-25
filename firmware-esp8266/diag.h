// SPDX-License-Identifier: GPL-3.0-or-later
// DIAG [seconds] [threshold] [channel]: listen on one channel and list every LoRa packet of the 250 Hz mode, also those of
// another link, another ExpressLRS version or with a frequency offset that RUN refuses. Receive only.
#pragma once
static void diag(int seconds, int thr, int ch) {
    struct hit { uint8_t p[8], mirror; int8_t par; int16_t cfo16; uint16_t init; };
    static struct hit h[40]; int nh = 0, top = 0; uint32_t acq = 0, heard = 0, weak = 0, good_n = 0;
    const bool keep = L_mirror; const uint32_t ps = xt_rsil(15); uint32_t used = 0, mark = cyc(); const uint32_t total = (uint32_t)seconds * 156250u;
    hop(ch);
    while (used < total) {
        int pk; const uint32_t c = cyc(); used += (c - mark) >> 10; mark += (c - mark) & ~1023u; ESP.wdtFeed(); acq++;
        prep(32); const bool on = trigger(thr, 7, 16000000, &pk); prep(8); if (pk > top) top = pk; if (!on) continue;
        heard++; record(5200, 0, 5); L_buf = buf; L_n = 5200;
        for (int m = 0; m < 2; m++) {
            int32_t pos = 40; lora_pkt_t o; L_mirror = m;
            while (lora_find(&pos, &o)) {
                const int par = o.par_n ? o.par_ok * 100 / o.par_n : 0; if (par < 90) { weak++; continue; }
                good_n++; if (nh == 40) continue;
                memcpy(h[nh].p, o.p, 8); h[nh].mirror = m; h[nh].par = par; h[nh].cfo16 = m ? -o.cfo16 : o.cfo16; h[nh].init = o.init; nh++;
            }
        }
    }
    L_mirror = keep; xt_wsr_ps(ps); WR(CTRL, RD(CTRL) & 0x7FFA0000u);
    const int s4 = (((int)uid4 << 8 | uid5) ^ 0x0400) & 0x3fff, s3 = (((int)uid4 << 8 | uid5) ^ 3) & 0x3fff;
    for (int i = 0; i < nh; i++) {
        const int t = h[i].p[0] & 3, x4 = h[i].init ^ s4, x3 = h[i].init ^ s3;
        const bool v4 = t == 2 ? x4 == 0 : (x4 & 0x3f00) == 0, v3 = t == 0 ? (x3 & 0xff) == 0 && x3 >> 8 <= 4 : x3 == 0;       // both: slot 3 of 4.x looks like the last slot of a hop of 3.x
        const char *who = v4 && v3 ? "ours, 4.x or 3.x" : v4 ? "ours, 4.x" : v3 ? "ours, 3.x" : "other key";
        Serial.printf("%s type=%d %s cfo16=%d parity=%d%% init=%04x x4=%04x x3=%04x data=", h[i].mirror ? "mirrored" : "normal  ", t, who, h[i].cfo16, h[i].par, h[i].init, x4, x3);
        for (int k = 0; k < 8; k++) Serial.printf("%02x", h[i].p[k]);
        Serial.printf("\n");
    }
    Serial.printf("OK DIAG %d s, channel %d: acq=%u heard=%u peak=%d packets=%u doubtful=%u\n", seconds, ch, acq, heard, top, good_n, weak);
}
