// SPDX-License-Identifier: GPL-3.0-or-later
// The automatic frequency trim (firmware-esp8266/trim.h), used by the ESP8266 and the classic ESP32.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "../firmware-esp8266/trim.h"
#define CHECK(x) do { if (!(x)) { bad++; if (bad < 20) printf("FAILED  line %d: %s\n", __LINE__, #x); } } while (0)
static int bad;
int main(void) {
    // the correction is the same part of the frequency on every channel
    for (int t = -TRIM_MAX; t <= TRIM_MAX; t++) { CHECK(abs(trim_of(trim_hz(t)) - t) <= 1); for (int f = 2396; f < 2481; f++) CHECK(fabs(trim_at(t, f) - t * (double)f / 2440) <= .51); }
    // a packet from the waiting channel or from one beside it, with any difference of the crystals and any trim from before: one of the explanations is right
    static const int folds[2] = {156250, 187500}; int first = 0, all = 0;
    for (int k = 0; k < 2; k++) for (int hz = -TRIM_HEARD; hz <= TRIM_HEARD; hz += 1000) for (int trim = -100; trim <= 100; trim += 50) for (int ch = -1; ch < 2; ch++) {
        if (abs(trim + trim_of(hz)) > TRIM_MAX) continue;
        trim_way_t w[2]; const int shown = hz + ch * folds[k], n = trim_ways(shown, folds[k], trim, w); int right = -1; if (abs(shown) >= 203000 || (ch && shown * ch <= 0)) continue;      // shown at the other side of the recording
        for (int i = 0; i < n; i++) { if (w[i].channel == ch && w[i].hz == hz) right = i; const int now = trim_new(trim, w[i].hz); CHECK(abs(now) <= TRIM_MAX); CHECK(abs(w[i].hz - trim_hz(now - trim)) < TRIM_STEP); }
        CHECK(right >= 0); all++; first += right == 0; if (abs(hz) < folds[k] / 2 - 1000) CHECK(right == 0);
    }
    // the search without the trim: with every receive gain and in every kind of turn (turns 0 and 4 of 8 are special), and never without a trim
    for (int trim = -TRIM_MAX; trim <= TRIM_MAX; trim++) for (int late = 0; late < 2; late++) { int n = 0; for (unsigned t = 0; t < 32; t++) n += trim_without(trim, t, late); CHECK(trim ? n >= 8 : !n); }      // a trim of 1 too: 58 ppm on the other side is out of its range
    for (int late = 0; late < 2; late++) { int kind[8] = {0}, sum = 0; for (unsigned t = 0; t < 64; t++) { const int w = trim_without(50, t, late); sum += w; kind[t & 7] += w; CHECK(!trim_without(0, t, late)); } CHECK(sum == (late ? 32 : 16)); for (int i = 0; i < 8; i++) CHECK(kind[i] > 0 && kind[i] < 8); }
    // the long recordings: the last rate and each of the six others with every combination, in 96 of them (about 25 s)
    for (int known = 0; known < 2; known++) {
        unsigned last = 0, other[6] = {0}; for (unsigned n = 1; n <= 96; n++) { const int w = long_turn(n, known); CHECK(w >= 0 && w < 4); if (n % 4) last |= 1u << w; else other[long_other(n, 1)] |= 1u << w; }
        CHECK(last == (known ? 5 : 15)); for (int i = 0; i < 6; i++) CHECK(other[i] == 15);      // known: the last rate with the trim only
    }
    // no rate from before: every preamble gets every combination too
    { unsigned any[6] = {0}; for (unsigned n = 1; n <= 96; n++) any[long_other(n, 0)] |= 1u << long_turn(n, 0); for (int i = 0; i < 6; i++) CHECK(any[i] == 15); }
    printf(bad ? "%d errors\n" : "ok      trim: %d packets explained, %d at once\n", bad ? bad : all, first); return bad != 0;
}
