// SPDX-License-Identifier: GPL-3.0-or-later
// Receive gain for the distance. Beside the transmitter the samples were cut off at any gain with the amplifier (LNA) on; with it off the range is short. And the library
// leaves the LNA on or off as its last calibration happened to end. So both are set here: from the level of good packets, and to the highest gain without them.
// The amplifier's register has several gain bits. Its highest value, 0x1fc, is not the best for weak signals: with 0x1f4 the beacons of a Wi-Fi station stood 5 dB
// further above the noise.
// No hardware here; also builds on a PC (tests/).
#pragma once
#include <stdbool.h>
#include <stdint.h>
enum { AGC_STEPS = 4, AGC_HIGH = 1100, AGC_CALM = 24, AGC_DEAF = 12 };      // samples are cut off at 1656; low readings before more gain; lost packets before the highest
// lna: register value, rf: setting of the next stage. low: below this level the next step still fits. noise: measured in slots without a transmitter. db: gain above step 0.
static const struct { uint16_t lna; uint8_t rf; int16_t low, noise, db; } agc_step[AGC_STEPS] = {{0x184, 0, 100, 2, 0}, {0x1b4, 0, 100, 3, 17}, {0x1e4, 1, 50, 4, 30}, {0x1f4, 1, 0, 7, 43}};
static struct { int at, calm, deaf; unsigned changes; } A;
static void agc_reset(void) { A.at = AGC_STEPS - 1; A.calm = A.deaf = 0; }
// Level (root mean square) of a good packet. True: the step has changed.
static bool agc_level(int level) {
    A.deaf = 0;
    if (level > AGC_HIGH) { A.calm = 0; if (!A.at) return false; A.at--; A.changes++; return true; }
    if (A.at == AGC_STEPS - 1 || level >= agc_step[A.at].low) { A.calm = 0; return false; }
    if (++A.calm < AGC_CALM) return false;
    A.calm = 0; A.at++; A.changes++; return true;
}
// A packet was missed. Too much gain still works close by, too little does not far away: so up.
static bool agc_missed(void) {
    if (++A.deaf < AGC_DEAF || A.at == AGC_STEPS - 1) return false;
    A.at = AGC_STEPS - 1; A.calm = A.deaf = 0; A.changes++; return true;
}
