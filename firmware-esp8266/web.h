// SPDX-License-Identifier: GPL-3.0-or-later
// The web page with the settings and the firmware update. It has the chip for itself: web_restart() restarts into it, and the next restart leads back to the receiver.
// So the Wi-Fi library finds the radio as after a power-on, and the memory of the recordings is free for the server.
// It opens when the radio asks for it (Lua script, "Enable Rx WiFi"), when no link was found for some time after the power-on, and without a binding. As in ExpressLRS,
// a receiver that had a link once never opens it by itself: a lost link in flight must stay a search for the link.
#pragma once
#include <DNSServer.h>
#include <ESP8266WebServer.h>
#include <ESP8266mDNS.h>
#include <Updater.h>
#include "page.h"
#include "version.h"
#define WEB_NAME "ELRS RX " PAGE_BOARD
#define WEB_PASS "expresslrs"
#define WEB_HOST "elrs_rx"
enum { WEB_ASK = 0x57454221, WEB_ASK_AT = 64, WEB_LED = 2, AFTER_LEAST = 20 };      // RTC memory: 40 to 45 are again_keep()'s. The search for the link can take 16 s, so no shorter time

static bool web_on; static ESP8266WebServer web(80); static DNSServer web_dns;
static bool web_joining; static uint32_t web_since, web_reboot;      // web_reboot: restart at this time, 0 = not
static size_t up_at; static bool up_ok; static String up_error;

static void web_restart() { tx_scale_back(); uint32_t w = WEB_ASK; ESP.rtcUserMemoryWrite(WEB_ASK_AT, &w, 4); ESP.restart(); for (;;) delay(10); }
static bool web_asked() { uint32_t w = 0; if (!ESP.rtcUserMemoryRead(WEB_ASK_AT, &w, 4) || w != WEB_ASK) return false; w = 0; ESP.rtcUserMemoryWrite(WEB_ASK_AT, &w, 4); return true; }

static String web_quote(const char *s) {
    String r = "\""; for (; *s; s++) { if (*s == '"' || *s == '\\') { r += '\\'; r += *s; } else if ((uint8_t)*s < 32) { char b[8]; snprintf(b, sizeof b, "\\u%04x", *s); r += b; } else r += *s; }
    return r + "\"";
}
// Other web pages in the same browser can send forms here too, but not with a header of their own.
static bool web_refused() { if (web.hasHeader("X-Page")) return false; web.send(403, "text/plain", "Only from the receiver's own page"); return true; }
static void web_say(int code, const char *text) { web.send(code, "text/plain", text); }

static void web_config() {
    String s = "{\"bound\":"; s += seed >= 0 ? "true" : "false"; s += ",\"uid\":\"";
    if (seed >= 0) for (int i = 0; i < 6; i++) { if (i) s += ','; s += EEPROM.read(1 + i); }
    s += "\",\"tlm\":"; s += tlm_on ? "true" : "false"; s += ",\"power\":"; s += tlm_powers[tlm_power].mw; s += ",\"max\":"; s += tlm_powers[TLM_POWERS - 1].mw; s += ",\"model\":"; s += elrs_model == 255 ? -1 : (int)elrs_model;
    s += ",\"after\":"; s += home.after; s += ",\"ssid\":"; s += web_quote(home.ssid); s += ",\"version\":\"" ELRS_RX_VERSION ELRS_RX_SUFFIX "\",\"build\":\"" __DATE__ " " __TIME__ "\",\"space\":"; s += ESP.getFreeSketchSpace(); s += "}";
    web.sendHeader("Cache-Control", "no-store"); web.send(200, "application/json", s);
}
// Six numbers with commas between them: the UID itself, as on the page of ExpressLRS. Anything else is a phrase.
static void uid_from_text(const String &t, uint8_t u[6]) {
    int v[6], end = 0; if (sscanf(t.c_str(), "%d ,%d ,%d ,%d ,%d ,%d %n", v, v + 1, v + 2, v + 3, v + 4, v + 5, &end) == 6 && end == (int)t.length()) {
        bool ok = true; for (int x : v) ok &= x >= 0 && x < 256;
        if (ok) { for (int i = 0; i < 6; i++) u[i] = (uint8_t)v[i]; return; }
    }
    uint8_t h[16]; uid_hash(t.c_str(), h); memcpy(u, h, 6);
}
static bool web_number(const String &t, int least, int most, int *v) { char *e; if (!t.length()) return false; const long x = strtol(t.c_str(), &e, 10); if (*e || x < least || x > most) return false; *v = (int)x; return true; }
static void web_save() {
    if (web_refused()) return;
    int model = 255, after = 0; const String m = web.arg("model"), a = web.arg("after"), p = web.arg("phrase"), w = web.arg("power");
    if (m.length() && !web_number(m, 0, 63, &model)) return web_say(400, "Not saved. The receiver number is 0 to 63, or empty");
    if (a.length() && !web_number(a, AFTER_LEAST, 65535, &after)) return web_say(400, "Not saved. The Wi-Fi time is 20 to 65535 seconds, or empty");
    if (w.length() && !tlm_power_set(w.toInt())) return web_say(400, "Not saved. The telemetry power is 10, 25, 50, 100 or 160 mW");
    // A new phrase with a mistake in it and no way back to this page would leave only the flash button.
    const bool back = p.length() && !after; if (back) after = AFTER_USUAL;
    bool ok = true; home.after = (uint16_t)after; ok &= home_store();
    tlm_on = web.arg("tlm") == "1"; ok &= setting_store(11, tlm_on); ok &= setting_store(12, tlm_powers[tlm_power].mw); elrs_model = (uint8_t)model; ok &= setting_store(8, elrs_model);
    if (p.length()) { uint8_t u[6]; uid_from_text(p, u); ok &= store(u); }
    web_say(ok ? 200 : 500, !ok ? "The flash memory did not take it" : back ? "Saved. Wi-Fi after 60 s is on again, in case the new phrase has a mistake" : "Saved");
}
static void web_home() {
    if (web_refused()) return;
    const String s = web.arg("ssid"), p = web.arg("pass");
    if (s.length() > 32 || p.length() > 64 || (p.length() && p.length() < 8)) return web_say(400, "Not saved. A name has up to 32 characters and a password 8 to 64");
    strcpy(home.ssid, s.c_str()); strcpy(home.pass, s.length() ? p.c_str() : "");
    if (!home_store()) return web_say(500, "The flash memory did not take it");
    web_say(200, s.length() ? "Saved. From the next time on the receiver joins this network" : "Forgotten");
}
static void web_networks() {
    const int n = WiFi.scanComplete(); web.sendHeader("Cache-Control", "no-store");
    if (n < 0) { if (n != WIFI_SCAN_RUNNING) WiFi.scanNetworks(true); return web_say(202, ""); }
    String s = "["; for (int i = 0; i < n && i < 30; i++) { if (i) s += ','; s += web_quote(WiFi.SSID(i).c_str()); }
    WiFi.scanDelete(); web.send(200, "application/json", s + "]");
}
// The new firmware goes to the free half of the flash. Only when all of it is there does the start program copy it over, at the restart.
static void web_chunk() {
    HTTPUpload &u = web.upload();
    if (u.status == UPLOAD_FILE_START) {
        up_at = 0; up_ok = false; up_error = ""; if (Update.isRunning()) Update.end();
        Update.clearError(); const long size = web.header("X-Size").toInt();
        if (!web.hasHeader("X-Page")) up_error = "Only from the receiver's own page";
        else if (size < 1024) up_error = "This file is no firmware";
        else if (!Update.begin((size_t)size)) up_error = Update.getErrorString();
    } else if (u.status == UPLOAD_FILE_WRITE && !up_error.length()) {
        // Start of a program for the ESP8266: 0xE9, and the start address in its instruction memory. ESP32 files begin with 0xE9 too.
        if (!up_at && (u.currentSize < 8 || u.buf[0] != 0xE9 || u.buf[7] != 0x40 || (u.buf[6] & 0xF0) != 0x10)) { up_error = "This file is no firmware for the ESP8266"; Update.end(); return; }
        if (Update.write(u.buf, u.currentSize) != u.currentSize) { up_error = Update.getErrorString(); Update.end(); return; }
        up_at += u.currentSize;
    } else if (u.status == UPLOAD_FILE_END && !up_error.length()) { const bool all = Update.isFinished(); up_ok = Update.end(); if (!up_ok) up_error = all ? Update.getErrorString() : String("A part of the file is missing"); }
    else if (u.status == UPLOAD_FILE_ABORTED) { up_ok = false; up_error = "Interrupted"; Update.end(); }
}
static void web_updated() {
    if (web_refused()) return;
    if (!up_ok) { const String t = "Not updated. " + (up_error.length() ? up_error : String("No file")); return web_say(400, t.c_str()); }
    web_say(200, "Updated. Keep the power on for 20 seconds"); web_reboot = (millis() + 500) | 1;
}
static void web_point() {                                 // our own network
    web_joining = false; WiFi.mode(WIFI_AP); WiFi.setOutputPower(13.5);      // as ExpressLRS: the supply of small boards is weak
    const IPAddress ip(10, 0, 0, 1); WiFi.softAPConfig(ip, ip, IPAddress(255, 255, 255, 0)); WiFi.softAP(WEB_NAME, WEB_PASS); web_dns.start(53, "*", ip);
}
static void web_begin() {
    web_on = true; pinMode(WEB_LED, OUTPUT); web_since = millis();
    if (home.ssid[0]) { web_joining = true; WiFi.mode(WIFI_STA); WiFi.hostname(WEB_HOST); WiFi.setOutputPower(13.5); WiFi.begin(home.ssid, home.pass); } else web_point();
    web.collectHeaders("X-Page", "X-Size");
    web.on("/", HTTP_GET, [] { web.sendHeader("Cache-Control", "no-store"); web.send_P(200, "text/html", PAGE); });
    web.on("/config", HTTP_GET, web_config); web.on("/config", HTTP_POST, web_save); web.on("/home", HTTP_POST, web_home); web.on("/networks", HTTP_GET, web_networks);
    web.on("/update", HTTP_POST, web_updated, web_chunk);
    web.on("/reboot", HTTP_POST, [] { if (web_refused()) return; web_say(200, "Restarting as a receiver"); web_reboot = (millis() + 500) | 1; });
    web.onNotFound([] { if (WiFi.getMode() & WIFI_AP) { web.sendHeader("Location", "http://10.0.0.1/"); web.send(302, "text/plain", ""); } else web_say(404, "Not found"); });      // opens the page on phones
    web.begin(); MDNS.begin(WEB_HOST); MDNS.addService("http", "tcp", 80);
}
static void web_loop() {
    if (web_joining) { if (WiFi.status() == WL_CONNECTED) web_joining = false; else if (millis() - web_since > 30000) { WiFi.disconnect(); web_point(); } }
    web_dns.processNextRequest(); web.handleClient(); MDNS.update();
    digitalWrite(WEB_LED, millis() / 100 & 1);             // quick blinking, as ExpressLRS
    if (web_reboot && (int32_t)(millis() - web_reboot) >= 0) ESP.restart();
    delay(1);
}
