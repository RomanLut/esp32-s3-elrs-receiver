// SPDX-License-Identifier: GPL-3.0-or-later
// "Enable Rx WiFi" of the radio (firmware-esp8266/telemetry.h) on a PC. The sending side does what StubbornSender of ExpressLRS 4.0.0 does: a message in pieces of 5 or 10 bytes,
// each again until it is confirmed, the last one as number 0, and a message of one piece followed by an empty number 0.
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "telemetry.h"
unsigned elrs_crc14(const uint8_t *d, int n, unsigned crc) {
    for (int i = 0; i < n; i++) { crc ^= (unsigned)d[i] << 6; for (int b = 0; b < 8; b++) crc = crc & 0x2000 ? (crc << 1) ^ 0x2E57 : crc << 1; crc &= 0x3fff; }
    return crc;
}
static int bad; static history_t H; static int32_t slot; static const unsigned seed = 0x1635, seed16 = 0x5c3d;
#define CHECK(x) do { if (!(x)) { bad++; printf("FAILED  line %d: %s\n", __LINE__, #x); } } while (0)
// One data packet through the same steps as on the chip. full: 13 bytes.
static bool packet(bool full, unsigned index, const uint8_t *data, int size) {
    uint8_t p[13] = {1}; slot++;
    if (full) { p[0] = (uint8_t)(1 | index << 3); memcpy(p + 1, data, (size_t)size); full_to_short(p, slot, seed); }
    else { p[1] = (uint8_t)index; memcpy(p + 2, data, (size_t)size); const unsigned c = elrs_crc14(p, 7, seed ^ (slot & 255)); p[0] |= (uint8_t)((c >> 8) << 2); p[7] = (uint8_t)c; }
    record_frame(&H, p, slot, slot, seed, 1, 2, 0, -60, 20, 0);
    return wifi_message(p[1] & 127, full ? full_packet[1] : p[2]);
}
// loss: percent of the packets, and of the confirmations. confirm: false without telemetry. Returns how often the web page would open.
static int message(bool full, const uint8_t *m, int size, int loss, bool confirm) {
    const int room = full ? 10 : 5; int asked = 0, at = 0, piece = 1; const uint8_t none[10] = {0};
    for (int tries = 0; tries < 3000; tries++) {
        const int left = size - at, n = left < room ? left : room; const bool blank = left <= 0; const unsigned index = blank || (piece > 1 && at + n >= size) ? 0 : (unsigned)piece;
        const bool was = H.ul_confirm; bool heard = false;
        if (rand() % 100 >= loss) { asked += packet(full, index, blank ? none : m + at, blank ? 0 : n); heard = true; }
        static bool waiting; if (heard && H.ul_confirm != was) waiting = true;                         // taken, the confirmation may be lost for some time
        if (!confirm || !waiting || rand() % 100 < loss) continue;
        waiting = false; if (index == 0) return asked; at += n; piece++;
    }
    return asked;
}
int main(void) {
    (void)seed16; const uint8_t wifi[] = {0x0E}, bind[] = {0x09, 1, 2, 3, 4}; uint8_t lua[24] = {0xEE, 0x0E, 0x0E, 0x0E, 0x0E, 0x0E, 0x0E, 0x0E, 0x0E, 0x0E, 0x0E, 0x0E, 0x0E}, odd[24] = {0x0E, 22, 3};
    for (int full = 0; full < 2; full++) for (int loss = 0; loss <= 80; loss += 40) for (int k = 0; k < 200; k++) {
        CHECK(message(full, wifi, 1, loss, true) >= 1); CHECK(message(full, lua, 24, loss, true) == 0); CHECK(message(full, bind, 5, loss, true) == 0);
    }
    for (int full = 0; full < 2; full++) {
        CHECK(message(full, odd, 24, 0, true) == 0);                      // a longer message that begins with the same byte
        CHECK(message(full, wifi, 1, 40, false) >= 1);                    // telemetry off: only piece 1, again and again
        CHECK(message(full, lua, 24, 40, false) == 0);
        const uint8_t none[10] = {0}; packet(full, 14, none, 0); packet(full, 2, lua, 5); CHECK(!packet(full, 0, none, 0));      // an end without a beginning
    }
    if (!bad) printf("ok      ESP8266 web page: opened by the radio's request, by no other message\n");
    return bad != 0;
}
