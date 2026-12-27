// The filter of the classic ESP32 receiver (firmware-classic, stream_fir.h): tones at 4 MHz + f, recorded in two parts with a gap, must come out as one continuous tone at f.
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <complex.h>
#include "stream_fir.h"
static uint32_t w[8192], y[8192]; static int16_t q[2 * 900];
int main(void) {
    int bad = 0; double worst = -99, least = 99, most = -99;
    for (int s = -3; s < 40; s++) for (int e = -3; e <= 9; e++) { int p; const int r = sfir_place(26 * s - 2 * e, &p); if (r != s || p != (e < 0 ? e + 13 : e)) { printf("FAILED  place %d %d\n", s, e); return 1; } }
    for (double f = -1.3; f <= 1.31; f += .2) for (int gap = 0; gap < 8; gap += 3) {      // MHz, samples
        for (int k = 0; k < 8192; k++) { const double complex v = 200 * cexp(2 * I * M_PI * (4 + f) / 16 * (k + gap)); const int i = (int)lrint(creal(v)), d = (int)lrint(-cimag(v)); w[k] = (i & 1023) | (unsigned)(d & 1023) << 10 | 0xfff00000u; }
        sfir_half(w, 0, 4094, y); const int j0 = 3, x = (128 * j0 - 13 * gap) & ~1; sfir_run(y, 0, x, 820, gap, false, sfir_c, q);
        double complex ref = 0; double err = 0;
        for (int k = 0; k < 2; k++) for (int j = 0; j < 820; j++) {
            const double complex e = cexp(2 * I * M_PI * f / 16 * (17 + 128. * (j0 + j) / 13)), v = q[2 * j] + I * q[2 * j + 1]; if (!k) ref += v * conj(e) / 820; else err += pow(cabs(v - ref * e), 2) / 820 / pow(cabs(ref), 2);
        }
        const double gain = 20 * log10(cabs(ref) / 200 / 16), noise = 10 * log10(err);
        if (fabs(f) > .45) continue;      // the channel is 0.8 MHz wide
        worst = fmax(worst, noise); least = fmin(least, gain); most = fmax(most, gain);
    }
    bad = worst > -30 || most - least > 1.5; printf("%s  filter: error %.1f dB, gain %.2f to %.2f dB\n", bad ? "FAILED" : "ok    ", worst, least, most); return bad;
}
