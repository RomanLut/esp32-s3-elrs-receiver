// SPDX-License-Identifier: GPL-3.0-or-later
// The ESP8266 receive gain (agc.h) on a flight away and back, with slow and fast fades and with gain steps that differ from the table by up to 8 dB.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "../firmware-esp8266/agc.h"
static double gauss(void) { return sqrt(-2 * log((rand() + 1.) / (RAND_MAX + 2.))) * cos(2 * M_PI * rand() / RAND_MAX); }
int main(void) {
    int bad = 0;
    for (int e = 0; e < 9; e++) for (int fade = 0; fade < 4; fade++) {
        const double err[4] = {0, e % 3 * 8 - 8, e / 3 * 8 - 8, 0};                             // dB
        agc_reset(); A.changes = 0; int lost = 0, avoid = 0, n = 0, heard = 0; const int total = 120 * 188;
        for (int i = 0; i < total; i++, n++) {
            const double x = i / (double)total, way = 1 - fabs(2 * x - 1);                          // 0 near, 1 far
            const double depth = fade == 3 ? (i % 2000 < 1000 ? 0 : -50)       // beside the radio, then shadowed
                 : fade ? 8 * sin(i / (fade == 1 ? 400. : 30.)) + 2 * gauss() : 0, dbm = fade == 3 ? -16 + depth : -15 - 78 * pow(way, .4) + depth;
            const double level = pow(10, (dbm + 63 + agc_step[A.at].db + err[A.at]) / 20), noise = agc_step[A.at].noise;
            const bool ok = level > noise * .8, could = pow(10, (dbm + 63 + agc_step[3].db) / 20) > agc_step[3].noise * .8;      // clipped samples do no harm
            lost += !ok; avoid += !ok && could;
            if (!ok) (void)agc_missed(); else if ((heard++ & 3) == 0) (void)agc_level((int)fmin(level + .5, 2100));
        }
        const bool good = avoid < (fade == 3 ? 160 : 40) && A.changes < (fade ? 400 : 30) && (A.at <= 1 || fade == 3); bad += !good;                      // far fewer changes than packets, and low gain again beside the radio
        if (!good || e == 4) printf("%s agc8266: steps off by %+.0f, %+.0f dB, %s: %d of %d packets lost that the highest gain would have heard, %u changes, at the end step %d\n", good ? "ok     " : "FAIL   ", err[1], err[2], fade == 3 ? "sudden drops" : fade == 2 ? "fast fades" : fade ? "slow fades" : "steady", avoid, n, A.changes, A.at);
    }
    return bad != 0;
}
