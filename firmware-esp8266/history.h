// SPDX-License-Identifier: GPL-3.0-or-later
// Bench only: once per second a CRSF frame of type 0x7F with what the receiver sees.
#pragma once
static struct { uint32_t all, ok, bad, none, q, m, at; int err, low, high, e3[4], n3[4], dr, late, bl, be, bd, bq, bn; uint32_t rep; } B;
// CAL: for each gain step, packets expected and received, and the mean level in 0.1 dB, as frame 0x7E.
static struct { uint32_t all[4], ok[4]; float db[4], i[4], q[4]; uint32_t at; } Q;
static void bench_cal(bool v) {
    const int s = A.at; Q.all[s]++; if (v) { Q.ok[s]++; Q.db[s] += 200 * log10f((float)max(1, level())); }
    { int32_t a = 0, b = 0; for (int k = 0; k < 256; k++) { a += (int32_t)buf[100 + 6 * k] >> 16; b += (int16_t)buf[100 + 6 * k]; } Q.i[s] += a / 256.f; Q.q[s] += b / 256.f; }
    if (cyc() - Q.at < 160000000u) return;
    int16_t r[20]; for (int i = 0; i < 4; i++) { r[12 + i] = (int16_t)(10 * Q.i[i] / max(1u, Q.all[i])); r[16 + i] = (int16_t)(10 * Q.q[i] / max(1u, Q.all[i])); } for (int i = 0; i < 4; i++) { r[i] = (int16_t)Q.all[i]; r[4 + i] = (int16_t)Q.ok[i]; r[8 + i] = Q.ok[i] ? (int16_t)(Q.db[i] / Q.ok[i]) : 0; }
    uint8_t f[50]; const int len = frame_crsf(0x7E, (const uint8_t *)r, sizeof r, f); crsf_put(f, len); memset(&Q, 0, sizeof Q); Q.at = cyc();
}
static void bench_history(int slot, bool ok, bool v, int fr, int c16, int drift) {
    if (cal_on) { if (slot & 3) bench_cal(v); return; }
    B.all++; B.ok += v; B.bad += ok && !v; B.none += !ok; if (!B.low) B.low = 32767;
    if (v && abs(fr) < 160) { B.e3[slot & 3] += fr; B.n3[slot & 3]++; B.dr += drift; } B.late += v && abs(fr) >= 160;
    if (ok && !v) { B.bl += level(); B.be += fr; B.bd += drift; B.bn++; B.bq = slot & 3; }
    if (v && (slot & 3) == 1) { B.q += R16.q[0]; B.m++; const int l = level(); B.low = min(B.low, l); B.high = max(B.high, l); }      // far from our reply: there is time
    if (cyc() - B.at < 160000000u) return;
#define M(a, n) (int16_t)((a) / max(1, (int)(n)))
    int16_t r[20] = {(int16_t)B.ok, (int16_t)B.bad, (int16_t)B.none, M(B.q, B.m), (int16_t)B.low, (int16_t)B.high, (int16_t)A.at, (int16_t)A.changes, M(16 * B.e3[1], B.n3[1]), M(16 * B.e3[2], B.n3[2]), M(16 * B.e3[3], B.n3[3]), M(B.dr, B.ok), (int16_t)B.late, M(B.bl, B.bn), M(B.be, B.bn), M(B.bd, B.bn), (int16_t)B.bq, (int16_t)c16, (int16_t)(F.repaired - B.rep), (int16_t)(F.per - R.slot)};
    uint8_t f[50]; const int len = frame_crsf(0x7F, (const uint8_t *)r, sizeof r, f); crsf_put(f, len); memset(&B, 0, sizeof B); B.at = cyc(); B.rep = F.repaired;
}
// CAP: raw recordings of the link to the PC, as frames 0x7D between the control packets, some 8 per second: every kind of slot, also the lost ones. Samples as two signed
// bytes. Block 255 comes first: slot, hop place, offset, gain, result (0 no start, 1 failed, 2 good, 3 doubtful), timing error, the packet. They wait behind L_keep in buf.
static bool cap_on; static struct { int left; uint8_t num, shift, head[24]; } X;
enum { CAP_AT = 2880, CAP_N = 1850, CAP_PIECE = 56, CAP_BLOCKS = (2 * CAP_N + CAP_PIECE - 1) / CAP_PIECE };
static void cap_take() {                                       // before the decoding: it must not depend on the result
    int8_t *p = (int8_t *)(buf + CAP_AT); uint32_t top = 0; for (const uint32_t *x = buf; x < buf + CAP_N; x++) { const int i = (int32_t)(*x + 0x8000u) >> 16, q = (int16_t)*x; top |= (uint32_t)(abs(i) | abs(q)); }
    int s = 0; while (top >> s > 127) s++; X.shift = (uint8_t)s;
    for (const uint32_t *x = buf; x < buf + CAP_N; x++) { *p++ = (int8_t)(((int32_t)(*x + 0x8000u) >> 16) >> s); *p++ = (int8_t)((int16_t)*x >> s); }
    X.left = -1;
}
static void cap_done(int n, int idx, int c16, int result, int fr, int drift, const uint8_t *p) {
    if (X.left != -1) return;
    const int16_t v[7] = {(int16_t)(n & 0x7fff), (int16_t)idx, (int16_t)c16, (int16_t)A.at, (int16_t)result, (int16_t)fr, (int16_t)drift}; memcpy(X.head, v, 14); memcpy(X.head + 14, p, 8); X.head[22] = (uint8_t)(L_mirror | X.shift << 1); X.head[23] = seq[idx];
    X.num++; X.left = CAP_BLOCKS + 1;
}
static void cap_pump() {
    if (!cap_on || X.left <= 0 || ((USS(0) >> USTXC) & 0xff) > 20) return;
    uint8_t c[2 + CAP_PIECE] = {X.num, 255}, f[64]; int n = 24; if (X.left > CAP_BLOCKS) memcpy(c + 2, X.head, 24);
    else { const int b = CAP_BLOCKS - X.left, from = b * CAP_PIECE; c[1] = (uint8_t)b; n = min((int)CAP_PIECE, 2 * CAP_N - from); memcpy(c + 2, (const uint8_t *)(buf + CAP_AT) + from, n); }
    crsf_put(f, frame_crsf(0x7D, c, 2 + n, f)); X.left--;
}
// RUN keeps the recordings of a good packet and of the last two bad ones, DUMP prints them.
static struct { int n, idx, fr, c16, drift, gain, used, lost; } K[3];
static uint16_t ch_all[80], ch_ok[80], ch_none[80];         // packets by channel
static void bench_keep(int n, int idx, bool ok, bool v, int fr, int c16, int drift, uint32_t) {
    ch_all[seq[idx]]++; ch_ok[seq[idx]] += v; ch_none[seq[idx]] += !ok;
    if (L_sf != 6) return;
    static int next = 1; const int k = v ? 0 : next; if (v ? K[0].n + 500 > n && K[0].used : !ok) return;
    memcpy(buf + 1850 + 1100 * k, buf, 4 * 1100); K[k] = {n, idx, fr, c16, drift, A.at, 1, 0}; if (!v) next = 3 - next;
}
static void bench_dump() {
    for (int i = 0; i < 80; i++) Serial.printf("CH %d %u %u %u\n", i, ch_all[i], ch_ok[i], ch_none[i]); memset(ch_all, 0, sizeof ch_all); memset(ch_ok, 0, sizeof ch_ok); memset(ch_none, 0, sizeof ch_none);
    for (int k = 0; k < 3; k++) { if (!K[k].used) continue; Serial.printf("REC %d n=%d slot=%d ch=%d fr=%d c16=%d drift=%d gain=%d mirror=%d seed=%d\n", k, K[k].n, K[k].n & 3, seq[K[k].idx], K[k].fr, K[k].c16, K[k].drift, K[k].gain, L_mirror, seed ^ (K[k].n & 255));
        for (int i = 0; i < 1100; i++) { Serial.printf("%08x", buf[1850 + 1100 * k + i]); if (i % 16 == 15) { Serial.printf("\n"); ESP.wdtFeed(); } } Serial.printf("\n"); }
    memset(K, 0, sizeof K); Serial.printf("OK DUMP\n");
}
