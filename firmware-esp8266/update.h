// SPDX-License-Identifier: GPL-3.0-or-later
// UPDATE <bytes> <md5>: new firmware over the serial line (../tools/update.py), without flash mode and without unplugging the board.
// It goes to the free half of the flash first. Only when all of it is there and the checksum fits does the start program copy it over, at the restart.
// During that copy, a few seconds after "OK updated", the power must stay on: a half copied program does not start, and only the flash mode (GPIO0) helps then.
#pragma once
#include <Updater.h>
static void update_run(unsigned size, const char *md5) {
    if (size < 1024 || size > 1000000) { Serial.printf("ERR update size\n"); return; }
    if (!Update.begin(size) || !Update.setMD5(md5)) { Serial.printf("ERR update %d\n", Update.getError()); return; }
    Serial.printf("OK send blocks of 1024\n"); static uint8_t b[1024]; Serial.setTimeout(3000);
    for (unsigned at = 0; at < size;) {
        const unsigned n = min(size - at, (unsigned)sizeof b); const bool ok = Serial.readBytes(b, n) == n && Update.write(b, n) == n;
        if (!ok) { Serial.printf("ERR update stopped at %u\n", at); Serial.flush(); ESP.restart(); }       // back to work with the old program; Update cannot begin twice after an error
        at += n; Serial.write('.');
    }
    if (!Update.end()) { Serial.printf("ERR update %d\n", Update.getError()); Serial.flush(); ESP.restart(); }
    Serial.printf("OK updated, restart\n"); Serial.flush(); delay(50); ESP.restart();
}
