// SPDX-License-Identifier: GPL-3.0-or-later
// The web page with the settings and the firmware update: the page, the addresses and the rules of ../../../../../firmware-esp8266 (web.h there). It has the chip for itself: web_restart()
// restarts into it, and the next restart leads back to the receiver. It opens when the radio asks for it (Lua script, "Enable Rx WiFi"), when no link was found for some time after
// the power-on, without a binding, and with the BOOT button. A receiver that had a link once never opens it by itself: a lost link in flight must stay a search for the link.
#pragma once
#include "esp_http_server.h"
#include "esp_netif.h"
#include "esp_ota_ops.h"
#include "esp_app_format.h"
#include "esp_app_desc.h"
#include "lwip/sockets.h"
#define PROGMEM
#define PAGE_BOARD "ESP32"
#define PAGE_LOCAL ", at <code>http://elrs_rx.local</code>"
#define PAGE_SEND "x"
#include "../../../../../firmware-esp8266/page.h"
#include "../../../../../firmware-esp8266/version.h"
#define WEB_NAME "ELRS RX ESP32"
#define WEB_PASS "expresslrs"
#define WEB_HOST "elrs_rx"
static RTC_NOINIT_ATTR uint32_t web_flag; enum { WEB_ASK = 0x57454221 };
static volatile int64_t web_reboot; static volatile bool web_joining, web_joined, web_own; static int64_t web_since; static esp_netif_t *web_ap, *web_sta;
static void web_restart(void) { web_flag = WEB_ASK; esp_restart(); }
static bool web_asked(void) { const bool y = web_flag == WEB_ASK; web_flag = 0; return y; }

static esp_err_t web_say(httpd_req_t *r, const char *status, const char *text) { httpd_resp_set_status(r, status); httpd_resp_set_type(r, "text/plain"); return httpd_resp_sendstr(r, text); }
// Other web pages in the same browser can send forms here too, but not with a header of their own.
static bool web_refused(httpd_req_t *r) { if (httpd_req_get_hdr_value_len(r, "X-Page")) return false; web_say(r, "403 Forbidden", "Only from the receiver's own page"); return true; }
static void web_quote(char *o, size_t room, const char *s) {      // as a JSON string
    size_t n = 0; o[n++] = '"'; for (; *s && n + 8 < room; s++) { if (*s == '"' || *s == '\\') { o[n++] = '\\'; o[n++] = *s; } else if ((uint8_t)*s < 32) n += (size_t)snprintf(o + n, room - n, "\\u%04x", *s); else o[n++] = *s; } o[n++] = '"'; o[n] = 0;
}
static void web_decode(char *s) {
    char *o = s; for (; *s; s++) { int v; if (*s == '+') *o++ = ' '; else if (*s == '%' && s[1] && s[2] && sscanf(s + 1, "%2x", (unsigned *)&v) == 1) { *o++ = (char)v; s += 2; } else *o++ = *s; } *o = 0;
}
static char web_body[1024];
static bool web_form(httpd_req_t *r) {
    int n = 0; if (r->content_len >= sizeof web_body) return false;
    while (n < (int)r->content_len) { const int k = httpd_req_recv(r, web_body + n, r->content_len - (size_t)n); if (k == HTTPD_SOCK_ERR_TIMEOUT) continue; if (k <= 0) return false; n += k; }
    web_body[n] = 0; return true;
}
static void web_arg(const char *name, char *o, size_t room) { if (httpd_query_key_value(web_body, name, o, room) != ESP_OK) o[0] = 0; web_decode(o); }
static bool web_number(const char *t, int least, int most, int *v) { char *e; const long x = strtol(t, &e, 10); if (!*t || *e || x < least || x > most) return false; *v = (int)x; return true; }

static esp_err_t web_page(httpd_req_t *r) { httpd_resp_set_type(r, "text/html"); httpd_resp_set_hdr(r, "Cache-Control", "no-store"); return httpd_resp_send(r, PAGE, sizeof PAGE - 1); }
static esp_err_t web_config(httpd_req_t *r) {
    char s[480], uid[32] = "", name[80]; if (S.bound) snprintf(uid, sizeof uid, "%u,%u,%u,%u,%u,%u", S.uid[0], S.uid[1], S.uid[2], S.uid[3], S.uid[4], S.uid[5]);
    web_quote(name, sizeof name, S.ssid); httpd_resp_set_type(r, "application/json"); httpd_resp_set_hdr(r, "Cache-Control", "no-store");
    snprintf(s, sizeof s, "{\"bound\":%s,\"uid\":\"%s\",\"tlm\":%s,\"power\":%d,\"max\":%d,\"model\":%d,\"after\":%u,\"ssid\":%s,\"version\":\"" ELRS_RX_VERSION ELRS_RX_SUFFIX "\",\"build\":\"" __DATE__ " " __TIME__ "\"}", S.bound ? "true" : "false", uid, tlm_on ? "true" : "false", tlm_powers[tlm_power].mw, tlm_powers[TLM_POWERS - 1].mw, elrs_model == 255 ? -1 : elrs_model, S.after, name);
    return httpd_resp_sendstr(r, s);
}
static esp_err_t web_save(httpd_req_t *r) {
    if (web_refused(r)) return ESP_OK;
    char p[400], m[12], a[12], t[4], w[12]; int model = 255, after = 0, mw = 0; if (!web_form(r)) return web_say(r, "400 Bad Request", "Not saved. Too long");
    web_arg("phrase", p, sizeof p); web_arg("model", m, sizeof m); web_arg("after", a, sizeof a); web_arg("tlm", t, sizeof t); web_arg("power", w, sizeof w);
    if (*m && !web_number(m, 0, 63, &model)) return web_say(r, "400 Bad Request", "Not saved. The receiver number is 0 to 63, or empty");
    if (*a && !web_number(a, AFTER_LEAST, 65535, &after)) return web_say(r, "400 Bad Request", "Not saved. The Wi-Fi time is 20 to 65535 seconds, or empty");
    if (*w && !(web_number(w, 1, 255, &mw) && tlm_power_set(mw))) return web_say(r, "400 Bad Request", "Not saved. The telemetry power is 10, 25, 50, 100 or 130 mW");
    const bool back = *p && !after; if (back) after = AFTER_USUAL;        // a new phrase with a mistake in it needs a way back to this page
    S.after = (uint16_t)after; elrs_model = (uint8_t)model; tlm_on = *t == '1'; if (*p) { uid_from_text(p, S.uid); S.bound = true; }
    return settings_store() ? web_say(r, "200 OK", back ? "Saved. Wi-Fi after 60 s is on again, in case the new phrase has a mistake" : "Saved") : web_say(r, "500 Internal Server Error", "The flash memory did not take it");
}
static esp_err_t web_home(httpd_req_t *r) {
    if (web_refused(r)) return ESP_OK;
    char s[120], p[220]; if (!web_form(r)) return web_say(r, "400 Bad Request", "Not saved. Too long");
    web_arg("ssid", s, sizeof s); web_arg("pass", p, sizeof p); if (strlen(s) > 32 || strlen(p) > 64 || (*p && strlen(p) < 8)) return web_say(r, "400 Bad Request", "Not saved. A name has up to 32 characters and a password 8 to 64");
    strcpy(S.ssid, s); strcpy(S.pass, *s ? p : ""); return settings_store() ? web_say(r, "200 OK", *s ? "Saved. From the next time on the receiver joins this network" : "Forgotten") : web_say(r, "500 Internal Server Error", "The flash memory did not take it");
}
static volatile int web_scan;                     // 0 nothing, 1 running, 2 done
static esp_err_t web_networks(httpd_req_t *r) {
    httpd_resp_set_hdr(r, "Cache-Control", "no-store"); if (web_scan != 2) { if (!web_scan) web_scan = esp_wifi_scan_start(NULL, false) == ESP_OK; return web_say(r, "202 Accepted", ""); }
    uint16_t n = 30; wifi_ap_record_t *const a = calloc(n, sizeof *a); web_scan = 0; if (!a || esp_wifi_scan_get_ap_records(&n, a) != ESP_OK) n = 0;
    httpd_resp_set_type(r, "application/json"); httpd_resp_sendstr_chunk(r, "[");
    for (int i = 0; i < n; i++) { char q[210]; q[0] = ','; web_quote(q + (i > 0), sizeof q - 1, (const char *)a[i].ssid); httpd_resp_sendstr_chunk(r, q); }
    free(a); httpd_resp_sendstr_chunk(r, "]"); return httpd_resp_sendstr_chunk(r, NULL);
}
// The new firmware goes to the half of the flash that is not in use. It becomes the one to start only when all of it is there and its checksum is right.
static esp_err_t web_update(httpd_req_t *r) {
    if (web_refused(r)) return ESP_OK;
    static uint8_t b[4096]; const size_t size = r->content_len; const esp_partition_t *to = esp_ota_get_next_update_partition(NULL); esp_ota_handle_t h = 0; const char *bad = NULL; size_t at = 0, in = 0; bool gone = false;
    enum { HEAD = sizeof(esp_image_header_t) + sizeof(esp_image_segment_header_t) + sizeof(esp_app_desc_t) };
    if (!size) bad = "No file"; else if (size < 65536) bad = "This file is no firmware for the ESP32"; else if (!to || size > to->size) bad = "This file is too large";
    while (!bad && at < size) {
        size_t n = 0; const size_t part = size - at < sizeof b ? size - at : sizeof b;
        while (n < part) { const int k = httpd_req_recv(r, (char *)b + n, part - n); if (k == HTTPD_SOCK_ERR_TIMEOUT) continue; if (k <= 0) { bad = "Interrupted"; gone = true; break; } n += (size_t)k; in += (size_t)k; }
        if (bad) break;
        if (!at) {      // the start of a program for this chip, and a name in it: a complete image of the flash has neither here
            const esp_image_header_t *i = (const void *)b; const esp_app_desc_t *d = (const void *)(b + HEAD - sizeof(esp_app_desc_t));
            if (n < HEAD || i->magic != ESP_IMAGE_HEADER_MAGIC || i->chip_id != ESP_CHIP_ID_ESP32 || d->magic_word != ESP_APP_DESC_MAGIC_WORD) { bad = "This file is no firmware for the ESP32"; break; }
            if (esp_ota_begin(to, OTA_WITH_SEQUENTIAL_WRITES, &h) != ESP_OK) { bad = "The flash memory did not take it"; break; }
        }
        if (esp_ota_write(h, b, n) != ESP_OK) bad = "The flash memory did not take it";
        at += n;
    }
    if (bad) { if (h) esp_ota_abort(h); } else if (esp_ota_end(h) != ESP_OK) bad = "The file is damaged"; else if (esp_ota_set_boot_partition(to) != ESP_OK) bad = "The flash memory did not take it";
    while (bad && !gone && in < size) { const int k = httpd_req_recv(r, (char *)b, size - in < sizeof b ? size - in : sizeof b); if (k == HTTPD_SOCK_ERR_TIMEOUT) continue; if (k <= 0) gone = true; else in += (size_t)k; }      // a browser shows the answer only after it has sent everything
    if (gone) return ESP_FAIL;
    if (bad) { char t[80]; snprintf(t, sizeof t, "Not updated. %s", bad); return web_say(r, "400 Bad Request", t); }
    web_reboot = esp_timer_get_time() + 700000; return web_say(r, "200 OK", "Updated. The receiver restarts");
}
static esp_err_t web_leave(httpd_req_t *r) { if (web_refused(r)) return ESP_OK; web_reboot = esp_timer_get_time() + 700000; return web_say(r, "200 OK", "Restarting as a receiver"); }
static esp_err_t web_other(httpd_req_t *r, httpd_err_code_t e) {      // opens the page on phones
    (void)e; if (!web_own) return web_say(r, "404 Not Found", "Not found"); httpd_resp_set_hdr(r, "Location", "http://10.0.0.1/"); return web_say(r, "302 Found", "");
}
// Names: on the receiver's own network every name leads to it (that opens the page on phones). On both it answers for elrs_rx.local, a question to all (mDNS).
static int name_answer(const uint8_t *q, int n, bool all, uint32_t ip, uint8_t *o) {
    static const uint8_t own[] = "\x07" WEB_HOST "\x05" "local"; if (n < 17 || q[2] & 0x80 || !(q[4] | q[5])) return 0;
    int e = 12; while (e < n && q[e]) e += q[e] + 1; e++; if (e + 4 > n || q[e] || (q[e + 1] != 1 && q[e + 1] != 255)) return 0;      // only questions for an address
    if (all && (e - 12 != (int)sizeof own || strncasecmp((const char *)q + 12, (const char *)own, sizeof own))) return 0;
    memset(o, 0, 12); if (!all) memcpy(o, q, 2); o[2] = 0x84; o[7] = 1; int at = 12;
    if (!all) { o[5] = 1; memcpy(o + 12, q + 12, (size_t)(e + 4 - 12)); at = e + 4; o[at++] = 0xc0; o[at++] = 12; } else { memcpy(o + 12, own, sizeof own); at += sizeof own; }
    const uint8_t t[] = {0, 1, all ? 0x80 : 0, 1, 0, 0, 0, 60, 0, 4}; memcpy(o + at, t, sizeof t); at += sizeof t; memcpy(o + at, &ip, 4); return at + 4;
}
static void name_run(void *arg) {
    const bool all = arg != NULL; static uint8_t buffers[2][2][400]; uint8_t *const q = buffers[all][0], *const o = buffers[all][1];
    const int s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP); struct sockaddr_in a = {.sin_family = AF_INET, .sin_port = htons(all ? 5353 : 53), .sin_addr.s_addr = htonl(INADDR_ANY)};
    if (s < 0 || bind(s, (struct sockaddr *)&a, sizeof a) < 0) vTaskDelete(NULL);
    for (bool member = false;;) {
        esp_netif_ip_info_t ip = {0}; if (all && !member && (web_own || web_joined) && esp_netif_get_ip_info(web_own ? web_ap : web_sta, &ip) == ESP_OK) {
            const struct ip_mreq m = {.imr_multiaddr.s_addr = inet_addr("224.0.0.251"), .imr_interface.s_addr = ip.ip.addr}; member = setsockopt(s, IPPROTO_IP, IP_ADD_MEMBERSHIP, &m, sizeof m) == 0; }
        struct sockaddr_in from; socklen_t l = sizeof from; const struct timeval wait = {.tv_sec = 1}; setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &wait, sizeof wait); const int n = recvfrom(s, q, 400, 0, (struct sockaddr *)&from, &l); if (n <= 0 || (!all && !web_own)) continue;
        if (esp_netif_get_ip_info(web_own ? web_ap : web_sta, &ip) != ESP_OK) continue;
        const int k = n > 340 ? 0 : name_answer(q, n, all, ip.ip.addr, o); if (!k) continue;
        if (all) from.sin_addr.s_addr = inet_addr("224.0.0.251"), from.sin_port = htons(5353);
        sendto(s, o, (size_t)k, 0, (struct sockaddr *)&from, sizeof from);
    }
}
static void web_event(void *arg, esp_event_base_t base, int32_t id, void *data) {
    (void)arg; (void)data; if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) { web_joining = false; web_joined = true; }
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED && !web_own) { web_joined = false; esp_wifi_connect(); }
    if (base == WIFI_EVENT && id == WIFI_EVENT_SCAN_DONE) web_scan = 2;
}
static void web_point(void) {                     // our own network. The station half is only for the search for networks
    web_own = true; web_joining = false; esp_wifi_disconnect(); wifi_config_t c = {.ap = {.ssid = WEB_NAME, .password = WEB_PASS, .authmode = WIFI_AUTH_WPA2_PSK, .max_connection = 4, .channel = 1}};
    esp_wifi_set_mode(WIFI_MODE_APSTA); esp_wifi_set_config(WIFI_IF_AP, &c); esp_wifi_set_max_tx_power(54);      // 13.5 dBm
}
static void __attribute__((noreturn)) web_run(void) {
    ESP_ERROR_CHECK(esp_netif_init()); web_ap = esp_netif_create_default_wifi_ap(); web_sta = esp_netif_create_default_wifi_sta(); esp_netif_set_hostname(web_sta, WEB_HOST);
    const esp_netif_ip_info_t ip = {.ip.addr = ESP_IP4TOADDR(10, 0, 0, 1), .gw.addr = ESP_IP4TOADDR(10, 0, 0, 1), .netmask.addr = ESP_IP4TOADDR(255, 255, 255, 0)}; esp_netif_dhcps_stop(web_ap); esp_netif_set_ip_info(web_ap, &ip);
    esp_netif_dns_info_t dns = {.ip.type = ESP_IPADDR_TYPE_V4, .ip.u_addr.ip4 = ip.ip}; uint8_t offer = 2; esp_netif_dhcps_option(web_ap, ESP_NETIF_OP_SET, ESP_NETIF_DOMAIN_NAME_SERVER, &offer, sizeof offer); esp_netif_set_dns_info(web_ap, ESP_NETIF_DNS_MAIN, &dns); esp_netif_dhcps_start(web_ap);
    const wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT(); ESP_ERROR_CHECK(esp_wifi_init(&cfg)); ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, web_event, NULL); esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, web_event, NULL);
    if (S.ssid[0]) {
        web_joining = true; wifi_config_t c = {0}; memcpy(c.sta.ssid, S.ssid, strlen(S.ssid)); memcpy(c.sta.password, S.pass, strlen(S.pass)); esp_wifi_set_mode(WIFI_MODE_STA); esp_wifi_set_config(WIFI_IF_STA, &c); ESP_ERROR_CHECK(esp_wifi_start()); esp_wifi_set_max_tx_power(54); esp_wifi_connect();
    } else { web_point(); ESP_ERROR_CHECK(esp_wifi_start()); esp_wifi_set_max_tx_power(54); }
    httpd_handle_t srv = NULL; httpd_config_t hc = HTTPD_DEFAULT_CONFIG(); hc.stack_size = 6144; hc.lru_purge_enable = true; ESP_ERROR_CHECK(httpd_start(&srv, &hc));
    static const httpd_uri_t at[] = {{.uri = "/", .method = HTTP_GET, .handler = web_page}, {.uri = "/config", .method = HTTP_GET, .handler = web_config}, {.uri = "/config", .method = HTTP_POST, .handler = web_save}, {.uri = "/home", .method = HTTP_POST, .handler = web_home},
        {.uri = "/networks", .method = HTTP_GET, .handler = web_networks}, {.uri = "/update", .method = HTTP_POST, .handler = web_update}, {.uri = "/reboot", .method = HTTP_POST, .handler = web_leave}};
    for (unsigned k = 0; k < sizeof at / sizeof *at; k++) httpd_register_uri_handler(srv, &at[k]);
    httpd_register_err_handler(srv, HTTPD_404_NOT_FOUND, web_other); xTaskCreate(name_run, "dns", 3072, NULL, 4, NULL); xTaskCreate(name_run, "mdns", 3072, (void *)1, 4, NULL);
    for (web_since = esp_timer_get_time();;) {
        const int64_t now = esp_timer_get_time(); if (web_joining && now - web_since > 30000000) web_point();
        gpio_set_level((gpio_num_t)PIN_LED, (int)(now / 100000 & 1)); if (web_reboot && now > web_reboot) esp_restart();      // quick blinking, as ExpressLRS
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
