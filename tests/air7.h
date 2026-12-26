// SPDX-License-Identifier: GPL-3.0-or-later
// Packets of all rates but 250 Hz as the ESP8266 samples them, for the tests: each sample is the sum of 32 values of the converter at 40 MS/s, of which every fourth is computed here.
#include <math.h>
static double gauss(void) { const double u = (rand() + 1.) / (RAND_MAX + 2.), v = rand() / (double)RAND_MAX; return sqrt(-2 * log(u)) * cos(2 * M_PI * v); }
enum { AIR_DOWN = 1000, AIR_QUARTER };
// Adds one packet whose preamble starts at `first` chips after the first sample, in the format set with lora7_format(). off: frequency, 1/16 bin.
static void air7(double *re, double *im, int n, const uint8_t *p, double first, double off, double amp) {
    uint16_t s[64] = {0}; const int N = 1 << L_sf; s[12] = 8; s[13] = 16; s[14] = s[15] = AIR_DOWN; s[16] = AIR_QUARTER; const int fix = L_sf == 5 ? 2 : 0; if (fix) s[17] = s[18] = 1;      // two fixed chirps at SF5 only
    const int len = 17 + fix + encode_li(p, L_nb, s + 17 + fix, L_sf, L_sf == 5 && L_nb == 8 ? 6 : 8);
    for (int k = 0; k < n; k++) for (int w = 0; w < 32; w += 4) {
        const double t = (k * 32 + w - 14) / 40e6 * 812500 - first; if (t < 0) continue;
        int j; double x; if (t < 16 * N) { j = (int)(t / N); x = t - N * j; } else if (t < 16.25 * N) { j = 16; x = t - N * 16; } else { j = 17 + (int)((t - 16.25 * N) / N); x = t - 16.25 * N - N * (j - 17); }
        if (j >= len) continue;
        const int c = s[j]; const double f = off / 16 * t / N, y = x + c, turn = c >= AIR_DOWN ? f - (x * x / 2 - N / 2 * x) / N : (x * x / 2 + (c - N / 2.) * x) / N - (y >= N ? y - N : 0) + f;
        re[k] += amp / 8 * cos(2 * M_PI * turn); im[k] += amp / 8 * sin(2 * M_PI * turn);
    }
}
// The recording as the receiver keeps it: as words, or packed into bytes (L_pack).
static void air_keep(uint32_t *rec, const double *re, const double *im, int n, double noise) {
    for (int k = 0; k < n; k++) {
        long a = lrint(re[k] + noise * gauss() - noise / 4), b = lrint((L_mirror ? -im[k] : im[k]) + noise * gauss() + 2);
        if (L_pack) { a = a > 127 ? 127 : a < -127 ? -127 : a; b = b > 127 ? 127 : b < -127 ? -127 : b; ((int16_t *)rec)[k] = (int16_t)((uint32_t)a << 8 | (b & 0xff)); } else rec[k] = (uint32_t)(int32_t)a << 16 | ((uint32_t)b & 0xffff);
    }
}
