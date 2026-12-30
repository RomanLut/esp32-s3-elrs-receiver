// SPDX-License-Identifier: GPL-3.0-or-later
// Automatic frequency trim. The crystals of the transmitter and of the receiver differ. The receiver measures by how much and tunes its synthesizer to the transmitter's frequencies, also for the
// replies, as ExpressLRS does. Used by the ESP8266 and by the classic ESP32. Also builds on a PC (tests/).
#pragma once
enum { TRIM_MAX = 250, TRIM_HEARD = 143000, TRIM_STEP = 6000, TRIM_KEEP = 8 };      // trim: 1/1024 MHz at 2440 MHz. HEARD: Hz, the largest offset looked for on both sides of the trim. STEP: Hz, less stays. KEEP: less is not stored again. It is stored once per start at most
// The error of a crystal is a part of the frequency: the trim at `mhz`. With 40 ppm it differs by 3 kHz between the first and the last channel, half a tone step of 100 and 150 Hz.
static int trim_at(int trim, int mhz) { const int x = trim * mhz; return (x + (x < 0 ? -1220 : 1220)) / 2440; }
static int trim_hz(int trim) { return trim * 15625 / 16; }
static int trim_of(int hz) { return (hz * 16 + (hz < 0 ? -7812 : 7812)) / 15625; }
typedef struct { int hz, channel; } trim_way_t;                 // offset to the present trim; channel: 0: the one that is tuned, -1 or 1: the one beside it
// A first packet was heard `hz` off. A transmitter that is near is heard on the channel beside its own too, and a recording shows such a packet `fold` Hz off its real offset: up to two
// explanations, the more probable one first. Only following the hops tells which is right.
static int trim_ways(int hz, int fold, int trim, trim_way_t way[2]) {
    int n = 0; trim_way_t w[2] = {{hz, 0}, {hz > 0 ? hz - fold : hz + fold, hz > 0 ? 1 : -1}};
    if ((w[1].hz < 0 ? -w[1].hz : w[1].hz) < (hz < 0 ? -hz : hz)) { const trim_way_t t = w[0]; w[0] = w[1]; w[1] = t; }
    for (int k = 0; k < 2; k++) { const int all = trim + trim_of(w[k].hz); if (w[k].hz >= -TRIM_HEARD && w[k].hz <= TRIM_HEARD && all >= -TRIM_MAX && all <= TRIM_MAX) way[n++] = w[k]; }
    return n;
}
// The trim that takes this offset away. A small one stays: changing all channels takes time. Also for a link that is followed: the first packet gives the offset to some kHz only, and a crystal
// moves as it warms up.
static int trim_new(int trim, int hz) { const int all = trim + trim_of(hz); return (hz > -TRIM_STEP && hz < TRIM_STEP) || all < -TRIM_MAX || all > TRIM_MAX ? trim : all; }
// Another transmitter can be too far from the trim, also from a small one: is this turn of the search without it? Every fourth, and every second one when the link has been away for a while. Not in step with the
// turns that search in another way, which are every fourth or eighth too.
static int trim_without(int trim, unsigned turn, int late) { return trim && (late ? ((turn >> 2 ^ turn >> 3 ^ turn) & 1) == 1 : ((turn >> 3 ^ turn) & 3) == 1); }
enum { TRIM_LATE = 6000000 };                                   // us
// The ESP8266 also takes long recordings, one in eight turns, numbered from 1 on: three of four for the last rate (every fourth for one of the six others in turn, rate_pick()). They have to combine
// everything: the rate, with or without the trim (LONG_PLAIN), and the search that takes twice the time and hears weaker packets (LONG_SLOW). known: there was a link since the start, and
// only every fourth looks for something else, with the trim (the same transmitter at another rate) and without it (another transmitter).
enum { LONG_PLAIN = 1, LONG_SLOW = 2 };
// Which of the six rates to look for in a recording that is not for the last one. kept: a last rate is known, and only every fourth recording is such a one. Without it the order moves on by one
// in every other block of 12, or 150 Hz never got the slow search.
static int long_other(unsigned n, int kept) { return (int)((kept ? n / 4 : n + (n / 12 & 1)) % 6); }
static int long_turn(unsigned n, int known) {
    const unsigned k = n / 4 + n / 24, other = n % 4 == 0;
    return ((k & 1) && (other || !known) ? LONG_PLAIN : 0) | (n % 4 == 2 || (other && ((k + n / 48) & 1)) ? LONG_SLOW : 0);
}
