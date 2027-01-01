// WiFi (own hotspot + optional home network, via the on-board ESP32-C6) and
// the small phone page. Scanning never depends on this: if WiFi fails, the
// button still works.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "cJSON.h"
#include "calstream.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "lwip/ip4_addr.h"
#include "sdkconfig.h"
#include "vlp_head.h"

static const char *TAG = "webui";
extern const char index_html_start[] asm("_binary_index_html_start");
extern const char index_html_end[] asm("_binary_index_html_end");
extern const char calib_js_start[] asm("_binary_calib_js_start");
extern const char calib_js_end[] asm("_binary_calib_js_end");
// Branding, embedded straight from the repo's branding/ folder so the page
// shows the logo on the scanner's own hotspot (no internet).
extern const char logo_svg_start[] asm("_binary_vlp_logo_svg_start");
extern const char logo_svg_end[] asm("_binary_vlp_logo_svg_end");
extern const char icon_svg_start[] asm("_binary_vlp_icon_svg_start");
extern const char icon_svg_end[] asm("_binary_vlp_icon_svg_end");
extern const char icon_png_start[] asm("_binary_vlp_icon_256_png_start");
extern const char icon_png_end[] asm("_binary_vlp_icon_256_png_end");

typedef struct {
    const char *type, *start, *end;
} asset_t;
static const asset_t a_logo = {"image/svg+xml", logo_svg_start, logo_svg_end};
static const asset_t a_icon = {"image/svg+xml", icon_svg_start, icon_svg_end};
static const asset_t a_icon_png = {"image/png", icon_png_start, icon_png_end};

static char s_sta_ip[16] = "";
const char *webui_ip(void) { return s_sta_ip; }

static esp_netif_t *s_sta_if;
static esp_netif_ip_info_t s_static;   // ip 0 = DHCP

// Same order as Espressif's static_ip example: stop DHCP and set the address
// once the link is up; esp_netif then posts IP_EVENT_STA_GOT_IP.
static void apply_static_ip(void)
{
    esp_netif_dhcpc_stop(s_sta_if);
    if (esp_netif_set_ip_info(s_sta_if, &s_static) != ESP_OK) {
        ESP_LOGW(TAG, "could not set static IP");
        return;
    }
    esp_netif_dns_info_t dns = {0};
    dns.ip.type = ESP_IPADDR_TYPE_V4;
    dns.ip.u_addr.ip4.addr = s_static.gw.addr;
    esp_netif_set_dns_info(s_sta_if, ESP_NETIF_DNS_MAIN, &dns);
}

// Home WiFi state for the phone page: "" = not set up.
static char s_sta_state[64] = "";
const char *webui_sta_state(void) { return s_sta_state; }

static const char *reason_text(uint8_t r)
{
    switch (r) {
    case WIFI_REASON_NO_AP_FOUND:
        return "network not found (it must be 2.4 GHz)";
    case WIFI_REASON_NO_AP_FOUND_W_COMPATIBLE_SECURITY:
    case WIFI_REASON_NO_AP_FOUND_IN_AUTHMODE_THRESHOLD:
        return "network found, but its security type isn't supported";
    case WIFI_REASON_NO_AP_FOUND_IN_RSSI_THRESHOLD:
        return "signal too weak";
    case WIFI_REASON_AUTH_FAIL:
    case WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT:
    case WIFI_REASON_HANDSHAKE_TIMEOUT:
    case WIFI_REASON_802_1X_AUTH_FAILED:
        return "wrong password?";
    case WIFI_REASON_ASSOC_FAIL:
    case WIFI_REASON_AUTH_EXPIRE:
    case WIFI_REASON_ASSOC_EXPIRE:
        return "router didn't answer";
    case WIFI_REASON_BEACON_TIMEOUT:
        return "lost the signal";
    default:
        return NULL;
    }
}

// Retry the home WiFi with growing gaps. Retrying at once, forever, keeps the
// shared radio scanning other channels, and the hotspot (the only way to fix
// wrong details) stops answering.
static esp_timer_handle_t s_retry;
static int s_fails;

static void retry_cb(void *arg) { esp_wifi_connect(); }

static void wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_CONNECTED) {
        snprintf(s_sta_state, sizeof(s_sta_state), "joined, getting address");
        if (s_static.ip.addr) apply_static_ip();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_event_sta_disconnected_t *d = data;
        s_sta_ip[0] = 0;
        s_fails++;
        static const int gaps_s[] = {2, 5, 10, 30, 60};
        int n = s_fails - 1 < 4 ? s_fails - 1 : 4;
        const char *why = reason_text(d->reason);
        if (why) snprintf(s_sta_state, sizeof(s_sta_state), "not connected: %s", why);
        else snprintf(s_sta_state, sizeof(s_sta_state), "not connected (reason %u)", d->reason);
        ESP_LOGW(TAG, "home WiFi %.*s: %s (reason %u, rssi %d), retry in %d s", (int)d->ssid_len, (char *)d->ssid,
                 why ? why : "disconnected", d->reason, d->rssi, gaps_s[n]);
        esp_timer_stop(s_retry);
        esp_timer_start_once(s_retry, (uint64_t)gaps_s[n] * 1000000);
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = data;
        s_fails = 0;
        snprintf(s_sta_ip, sizeof(s_sta_ip), IPSTR, IP2STR(&e->ip_info.ip));
        snprintf(s_sta_state, sizeof(s_sta_state), "connected, %s", s_sta_ip);
        ESP_LOGI(TAG, "home WiFi address %s", s_sta_ip);
    }
}

// Home WiFi static address. Blank IP = DHCP; blank gateway = x.x.x.1 on the
// same network; blank mask = 255.255.255.0. Returns NULL if usable, else why
// not. The address must stay off the lidar Ethernet network and the hotspot
// network, or replies to the lidar or the phone would go out the wrong way.
static const char *static_ip_check(const char *ip_s, const char *gw_s, const char *mask_s,
                                   esp_netif_ip_info_t *out)
{
    esp_netif_ip_info_t i = {0};
    ip4_addr_t a;
    if (!ip4addr_aton(ip_s, &a) || a.addr == 0) return "Static IP is not a valid address";
    i.ip.addr = a.addr;
    if (mask_s[0]) {
        // Also take "/24" or "24".
        const char *p = mask_s[0] == '/' ? mask_s + 1 : mask_s;
        char *end;
        long bits = strtol(p, &end, 10);
        if (*p && *end == 0 && bits >= 1 && bits <= 32) a.addr = lwip_htonl(bits == 32 ? 0xFFFFFFFFu : ~(0xFFFFFFFFu >> bits));
        else if (!ip4addr_aton(mask_s, &a)) return "Subnet mask is not valid (use 255.255.255.0)";
        uint32_t m = lwip_ntohl(a.addr);
        if (m == 0 || (~m & (~m + 1)) != 0) return "Subnet mask is not valid (use 255.255.255.0)";
        i.netmask.addr = a.addr;
    } else {
        i.netmask.addr = lwip_htonl(0xFFFFFF00u);
    }
    uint32_t ip = lwip_ntohl(i.ip.addr), m = lwip_ntohl(i.netmask.addr);
    if ((ip & ~m) == 0 || (ip & ~m) == ~m) return "Static IP can't be the network or broadcast address";
    if (gw_s[0]) {
        if (!ip4addr_aton(gw_s, &a)) return "Gateway is not a valid address";
        i.gw.addr = a.addr;
    } else {
        i.gw.addr = lwip_htonl((ip & m) | 1);
    }
    uint32_t gw = lwip_ntohl(i.gw.addr);
    if ((gw & m) != (ip & m)) return "Gateway must be on the same network as the static IP";
    if (gw == ip) return "Gateway can't be the scanner's own address";
    uint32_t eth = lwip_ntohl(ipaddr_addr(CONFIG_VLP_ETH_IP));
    uint32_t ap = lwip_ntohl(ipaddr_addr(VLP_AP_IP_STR));
    // Clash if either network contains the other's addresses.
    if ((eth & m) == (ip & m) || (ip & 0xFFFFFF00u) == (eth & 0xFFFFFF00u))
        return "That address and mask overlap the lidar network (" CONFIG_VLP_ETH_IP "). Use mask 255.255.255.0";
    if ((ap & m) == (ip & m) || (ip & 0xFFFFFF00u) == (ap & 0xFFFFFF00u))
        return "Static IP clashes with the scanner hotspot (" VLP_AP_IP_STR ")";
    if (out) *out = i;
    return NULL;
}

static esp_err_t wifi_start(const vlp_settings_t *c)
{
    captive_init(esp_netif_create_default_wifi_ap());   // hotspot sign-in pop-up (captive.c)
    s_sta_if = esp_netif_create_default_wifi_sta();
    if (c->wifi_ssid[0] && c->sta_ip[0]) {
        const char *why = static_ip_check(c->sta_ip, c->sta_gw, c->sta_mask, &s_static);
        if (why) {
            memset(&s_static, 0, sizeof(s_static));
            ESP_LOGW(TAG, "home WiFi static IP ignored (%s), using DHCP", why);
        } else {
            ESP_LOGI(TAG, "home WiFi static " IPSTR " gw " IPSTR " mask " IPSTR, IP2STR(&s_static.ip),
                     IP2STR(&s_static.gw), IP2STR(&s_static.netmask));
        }
    }
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_err_t err = esp_wifi_init(&cfg);
    if (err != ESP_OK) return err;
    const esp_timer_create_args_t rt = {.callback = retry_cb, .name = "sta_retry"};
    esp_timer_create(&rt, &s_retry);
    esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event, NULL);
    wifi_config_t ap = {0};
    strncpy((char *)ap.ap.ssid, CONFIG_VLP_AP_SSID, sizeof(ap.ap.ssid) - 1);
    ap.ap.ssid_len = strlen(CONFIG_VLP_AP_SSID);
    strncpy((char *)ap.ap.password, c->ap_pass, sizeof(ap.ap.password) - 1);
    ap.ap.authmode = WIFI_AUTH_WPA2_PSK;
    ap.ap.max_connection = 4;
    ap.ap.channel = 6;
    esp_wifi_set_mode(c->wifi_ssid[0] ? WIFI_MODE_APSTA : WIFI_MODE_AP);
    esp_wifi_set_config(WIFI_IF_AP, &ap);
    if (c->wifi_ssid[0]) {
        wifi_config_t sta = {0};
        strncpy((char *)sta.sta.ssid, c->wifi_ssid, sizeof(sta.sta.ssid) - 1);
        strncpy((char *)sta.sta.password, c->wifi_pass, sizeof(sta.sta.password) - 1);
        sta.sta.pmf_cfg.capable = true;               // WPA2/WPA3 mixed routers
        sta.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;      // WPA3-only routers
        snprintf(s_sta_state, sizeof(s_sta_state), "connecting");
        esp_wifi_set_config(WIFI_IF_STA, &sta);
    }
    err = esp_wifi_start();
    if (err == ESP_OK && c->wifi_ssid[0]) esp_wifi_connect();
    ESP_LOGI(TAG, "hotspot %s (http://" VLP_AP_IP_STR ")", CONFIG_VLP_AP_SSID);
    return err;
}

// ---------- HTTP ----------
static esp_err_t send_json(httpd_req_t *r, cJSON *j)
{
    char *s = cJSON_PrintUnformatted(j);
    cJSON_Delete(j);
    httpd_resp_set_type(r, "application/json");
    esp_err_t err = httpd_resp_sendstr(r, s);
    free(s);
    return err;
}

static cJSON *read_body_max(httpd_req_t *r, size_t max)
{
    if (r->content_len > max) return NULL;
    char *buf = malloc(r->content_len + 1);
    if (!buf) return NULL;
    int len = r->content_len, got = 0;
    while (got < len) {
        int n = httpd_req_recv(r, buf + got, len - got);
        if (n <= 0) {
            free(buf);
            return NULL;
        }
        got += n;
    }
    buf[got] = 0;
    cJSON *j = cJSON_Parse(buf);
    free(buf);
    return j;
}

static cJSON *read_body(httpd_req_t *r) { return read_body_max(r, 511); }

static esp_err_t ok(httpd_req_t *r, esp_err_t err, const char *msg)
{
    cJSON *j = cJSON_CreateObject();
    cJSON_AddBoolToObject(j, "ok", err == ESP_OK);
    if (msg) cJSON_AddStringToObject(j, "message", msg);
    return send_json(r, j);
}

static const char *STATE_NAMES[] = {"idle", "checking", "starting", "scanning", "stopping", "done", "fault", "encoder_calibration", "countdown"};

static esp_err_t h_index(httpd_req_t *r)
{
    if (captive_wrong_host(r)) return captive_redirect(r);
    httpd_resp_set_type(r, "text/html");
    return httpd_resp_send(r, index_html_start, index_html_end - index_html_start);
}

static esp_err_t h_calib_js(httpd_req_t *r)
{
    httpd_resp_set_type(r, "application/javascript");
    return httpd_resp_send(r, calib_js_start, calib_js_end - calib_js_start);
}

static esp_err_t h_asset(httpd_req_t *r)
{
    const asset_t *a = r->user_ctx;
    httpd_resp_set_type(r, a->type);
    httpd_resp_set_hdr(r, "Cache-Control", "max-age=86400");
    return httpd_resp_send(r, a->start, a->end - a->start);
}

// The hotspot's default password is in the public repo; the page suggests
// changing it (updates work either way, Leon's choice 2026-12-29).
static bool hotspot_default(const vlp_settings_t *c) { return strcmp(c->ap_pass, CONFIG_VLP_AP_DEFAULT_PASS) == 0; }

static const char *update_blocked(const vlp_settings_t *c, const scan_status_t *st)
{
    if (st->state == SCAN_PRECHECK || st->state == SCAN_SPINUP || st->state == SCAN_RUNNING ||
        st->state == SCAN_SPINDOWN || st->state == SCAN_ENCODER_CAL || rawlog_active())
        return "Not while scanning";
    if (ota_trial()) return "Checking the new firmware; wait a few seconds";
    return NULL;
}

static esp_err_t h_status(httpd_req_t *r)
{
    scan_status_t st;
    scan_get_status(&st);
    vlp_settings_t c;
    settings_get(&c);
    cJSON *j = cJSON_CreateObject();
    cJSON_AddStringToObject(j, "state", STATE_NAMES[st.state]);
    cJSON_AddStringToObject(j, "message", st.message);
    cJSON_AddBoolToObject(j, "ready", st.ready);
    cJSON_AddStringToObject(j, "not_ready", st.not_ready_reason);
    cJSON_AddStringToObject(j, "last_result", st.last_result);
    cJSON_AddStringToObject(j, "last_dir", st.last_dir);
    char cal_dir[112];
    scan_last_calibration(cal_dir, sizeof(cal_dir), NULL);
    cJSON_AddStringToObject(j, "last_calibration_dir", cal_dir);
    cJSON_AddNumberToObject(j, "progress", st.progress);
    cJSON_AddNumberToObject(j, "countdown_s", (st.countdown_ms + 999) / 1000);
    cJSON_AddNumberToObject(j, "head_deg", st.head_deg);
    cJSON_AddBoolToObject(j, "stalled", st.stalled);
    cJSON_AddBoolToObject(j, "calibration_stale", scan_calibration_stale());
    cJSON_AddNumberToObject(j, "scans_since_calibration", c.scans_since_cal);
    cJSON_AddNumberToObject(j, "lidar_pps", vlp_rx_packets_per_s());
    // What the puck's packets say right now ("" = no data), and the phone's
    // last change of it (Settings -> Lidar return mode).
    // While resting, the mode it had when it last sent data.
    cJSON_AddStringToObject(j, "return_mode", vlp_rx_packets_per_s() || puck_resting() ? puck_mode_name(vlp_rx_return_mode()) : "");
    // Resting between scans (Settings switches, on by default).
    cJSON_AddBoolToObject(j, "puck_rest", c.puck_rest);
    cJSON_AddBoolToObject(j, "puck_resting", puck_resting());
    cJSON_AddBoolToObject(j, "puck_reachable", puck_reachable());
    cJSON_AddBoolToObject(j, "motor_free", c.motor_free);
    cJSON_AddBoolToObject(j, "motor_released", scan_motor_free());
    cJSON_AddBoolToObject(j, "return_mode_changing", puck_busy());
    cJSON_AddStringToObject(j, "return_mode_result", puck_result());
    cJSON_AddNumberToObject(j, "battery_mv", battery_mv());
    // Status light + battery icon on the phone page.
    cJSON_AddBoolToObject(j, "battery_present", battery_present());
    cJSON_AddNumberToObject(j, "battery_pct", battery_pct());
    cJSON_AddNumberToObject(j, "battery_warn_mv", CONFIG_VLP_BATTERY_WARN_MV);
    cJSON_AddNumberToObject(j, "battery_refuse_mv", CONFIG_VLP_BATTERY_REFUSE_MV);
    cJSON_AddNumberToObject(j, "battery_trim", battery_trim());
    cJSON_AddBoolToObject(j, "sd_ok", rawlog_sd_ok());
    cJSON_AddStringToObject(j, "sd_state", rawlog_sd_state());
    cJSON_AddStringToObject(j, "sd_format_result", rawlog_sd_format_result());
    cJSON_AddStringToObject(j, "sd_bus", rawlog_sd_bus());
    cJSON_AddStringToObject(j, "sd_selftest", rawlog_sd_selftest_result());
    cJSON_AddBoolToObject(j, "backup_offer", backup_offer());
    cJSON_AddNumberToObject(j, "sd_free_mb", (double)(rawlog_sd_free_bytes() / (1024 * 1024)));
    cJSON_AddNumberToObject(j, "sd_total_mb", (double)(rawlog_sd_total_bytes() / (1024 * 1024)));
    cJSON_AddBoolToObject(j, "mks_ok", st.mks_ok);   // = a motor is answering (either kind)
    // Which motor and head encoder were found, and how the encoder is doing.
    cJSON_AddStringToObject(j, "motor", motor_name());          // brushless / stepper / none
    cJSON_AddStringToObject(j, "motor_protocol", motor_protocol());   // ddsm210 / ddsm115 / mks
    cJSON_AddNumberToObject(j, "rpm_step", motor_rpm_step());
    cJSON_AddStringToObject(j, "encoder", headenc_name());      // mt6835 / mks / motor / none
    {
        static const char *CAL[] = {"none", "running", "failed", "ok"};
        int cs = headenc_cal_state();
        cJSON_AddStringToObject(j, "encoder_cal", cs >= 0 && cs <= 3 ? CAL[cs] : "");
        uint8_t es = headenc_status();
        cJSON_AddBoolToObject(j, "encoder_weak", es & 0x02);
        cJSON_AddBoolToObject(j, "encoder_low_voltage", es & 0x04);
        cJSON_AddBoolToObject(j, "encoder_crc", headenc_kind() != HEADENC_MT6835 || mt6835_crc_checked());
        cJSON_AddBoolToObject(j, "encoder_wired", CONFIG_VLP_ENC_CS_GPIO >= 0);
        cJSON_AddNumberToObject(j, "motor_temp_c", motor_temp_c());
        char f[64];
        cJSON_AddStringToObject(j, "motor_fault", motor_fault_text(motor_fault_bits(), f, sizeof(f)));
        cJSON_AddNumberToObject(j, "encoder_cal_rpm", CONFIG_VLP_ENC_CAL_RPM);
    }
    cJSON_AddBoolToObject(j, "calibration_scan", st.calibration_scan);
    cJSON_AddBoolToObject(j, "lidar_link", vlp_rx_link_up());
    cJSON_AddBoolToObject(j, "clock_set", clock_epoch_s() != 0);
    cJSON_AddStringToObject(j, "home_wifi_ip", s_sta_ip);
    cJSON_AddStringToObject(j, "home_wifi_state", s_sta_state);
    cJSON_AddStringToObject(j, "project", c.project);
    {
        char recent[RECENT_PROJECTS_MAX][48];
        int n = settings_recent_projects(recent, RECENT_PROJECTS_MAX);
        cJSON *a = cJSON_AddArrayToObject(j, "recent_projects");
        for (int i = 0; i < n; i++) cJSON_AddItemToArray(a, cJSON_CreateString(recent[i]));
    }
    cJSON_AddStringToObject(j, "scan_name", c.scan_name);
    cJSON_AddStringToObject(j, "note", c.note);
    cJSON_AddNumberToObject(j, "rpm", c.rpm);
    cJSON_AddNumberToObject(j, "duration_s", c.duration_s);
    cJSON_AddStringToObject(j, "wifi_ssid", c.wifi_ssid);
    cJSON_AddStringToObject(j, "sta_ip", c.sta_ip);
    cJSON_AddStringToObject(j, "sta_gw", c.sta_gw);
    cJSON_AddStringToObject(j, "sta_mask", c.sta_mask);
    cJSON_AddStringToObject(j, "firmware", VLP_FW_VERSION);
    cJSON_AddStringToObject(j, "build", ota_build());
    cJSON_AddStringToObject(j, "update_note", ota_notice());
    const char *why = update_blocked(&c, &st);
    cJSON_AddStringToObject(j, "update_blocked", why ? why : "");
    cJSON_AddBoolToObject(j, "hotspot_default_pass", hotspot_default(&c));
    return send_json(r, j);
}

static void copy_str(cJSON *j, const char *k, char *dst, size_t n)
{
    cJSON *v = cJSON_GetObjectItem(j, k);
    if (!cJSON_IsString(v)) return;
    snprintf(dst, n, "%s", v->valuestring);
    // If the text was cut, don't leave half a UTF-8 character at the end.
    size_t len = strlen(dst);
    if (len == n - 1 && strlen(v->valuestring) > len) {
        size_t i = len;
        while (i > 0 && ((unsigned char)dst[i - 1] & 0xC0) == 0x80) i--;   // continuation bytes
        if (i > 0 && ((unsigned char)dst[i - 1] & 0x80)) {                  // lead byte of the cut character
            unsigned char lead = (unsigned char)dst[i - 1];
            size_t need = lead >= 0xF0 ? 4 : lead >= 0xE0 ? 3 : 2;
            if (len - (i - 1) < need) dst[i - 1] = 0;
        }
    }
}

static esp_err_t h_settings(httpd_req_t *r)
{
    cJSON *j = read_body_max(r, 1023);   // room for a long note in non-English text
    if (!j) return ok(r, ESP_ERR_INVALID_ARG, "bad request");
    vlp_settings_t c;
    settings_get(&c);
    copy_str(j, "project", c.project, sizeof(c.project));
    copy_str(j, "scan_name", c.scan_name, sizeof(c.scan_name));
    copy_str(j, "note", c.note, sizeof(c.note));
    cJSON *v;
    if (cJSON_IsNumber(v = cJSON_GetObjectItem(j, "rpm"))) c.rpm = (float)v->valuedouble;
    if (cJSON_IsNumber(v = cJSON_GetObjectItem(j, "duration_s"))) c.duration_s = (uint32_t)v->valuedouble;
    if (cJSON_IsBool(v = cJSON_GetObjectItem(j, "puck_rest"))) c.puck_rest = cJSON_IsTrue(v);
    if (cJSON_IsBool(v = cJSON_GetObjectItem(j, "motor_free"))) c.motor_free = cJSON_IsTrue(v);
    bool wifi_changed = cJSON_GetObjectItem(j, "wifi_ssid") != NULL;
    char old_ssid[sizeof(c.wifi_ssid)];
    memcpy(old_ssid, c.wifi_ssid, sizeof(old_ssid));
    copy_str(j, "wifi_ssid", c.wifi_ssid, sizeof(c.wifi_ssid));
    // The page never shows the saved password, so blank = keep it, unless the
    // network name changed (then blank = an open network).
    char pass[sizeof(c.wifi_pass)] = "";
    copy_str(j, "wifi_pass", pass, sizeof(pass));
    if (pass[0] || strcmp(old_ssid, c.wifi_ssid) != 0) memcpy(c.wifi_pass, pass, sizeof(pass));
    copy_str(j, "sta_ip", c.sta_ip, sizeof(c.sta_ip));
    copy_str(j, "sta_gw", c.sta_gw, sizeof(c.sta_gw));
    copy_str(j, "sta_mask", c.sta_mask, sizeof(c.sta_mask));
    // Hotspot password: only when given (blank = keep). settings_set wants 8+.
    char ap_pass[sizeof(c.ap_pass)] = "";
    copy_str(j, "ap_pass", ap_pass, sizeof(ap_pass));
    bool ap_changed = ap_pass[0] && strcmp(ap_pass, c.ap_pass) != 0;
    if (ap_pass[0]) {
        if (strlen(ap_pass) < 8) {
            cJSON_Delete(j);
            return ok(r, ESP_ERR_INVALID_ARG, "Hotspot password needs 8 or more characters");
        }
        if (strcmp(ap_pass, CONFIG_VLP_AP_DEFAULT_PASS) == 0) {
            cJSON_Delete(j);
            return ok(r, ESP_ERR_INVALID_ARG, "Pick a hotspot password other than the default");
        }
        memcpy(c.ap_pass, ap_pass, sizeof(c.ap_pass));
    }
    cJSON_Delete(j);
    if (c.sta_ip[0]) {
        const char *why = static_ip_check(c.sta_ip, c.sta_gw, c.sta_mask, NULL);
        if (why) return ok(r, ESP_ERR_INVALID_ARG, why);
    }
    esp_err_t err = settings_set(&c);
    if (err == ESP_OK) backup_auto(false);
    return ok(r, err, err == ESP_OK ? (ap_changed ? "Saved. Restart the scanner, then join the hotspot with the new password."
                                       : wifi_changed ? "Saved. Restart the scanner to join the new WiFi." : "Saved")
                                    : "RPM must be 0.1-20, duration 5-600 s (10 min max)");
}

static esp_err_t h_driver_get(httpd_req_t *r)
{
    mks_config_t m;
    esp_err_t err = scan_driver_read(&m);
    vlp_settings_t c;
    settings_get(&c);
    cJSON *j = cJSON_CreateObject();
    cJSON_AddBoolToObject(j, "ok", err == ESP_OK);
    if (err == ESP_OK) {
        cJSON_AddNumberToObject(j, "work_mode", m.work_mode);
        cJSON_AddNumberToObject(j, "current_ma", m.current_ma);
        cJSON_AddNumberToObject(j, "hold_pct", m.hold_pct);
        cJSON_AddNumberToObject(j, "microstep", m.microstep);
        cJSON_AddBoolToObject(j, "interpolation", m.interpolation);
        cJSON_AddBoolToObject(j, "overcurrent", m.overcurrent);
    } else {
        cJSON_AddStringToObject(j, "message", err == ESP_ERR_INVALID_STATE ? "Not while scanning"
                                              : err == ESP_ERR_NOT_SUPPORTED ? "The brushless motor has no driver settings (direction is still used)"
                                              : "Motor driver not answering");
    }
    cJSON_AddNumberToObject(j, "max_current_ma", MKS_MAX_CURRENT_MA);
    cJSON_AddStringToObject(j, "motor", motor_name());
    cJSON_AddNumberToObject(j, "direction", c.direction);
    cJSON_AddNumberToObject(j, "acc", c.acc);
    return send_json(r, j);
}

static esp_err_t h_driver_post(httpd_req_t *r)
{
    cJSON *j = read_body(r);
    if (!j) return ok(r, ESP_ERR_INVALID_ARG, "bad request");
    cJSON *v;
    // Scanner-side settings (kept on the P4).
    vlp_settings_t c;
    settings_get(&c);
    if (cJSON_IsNumber(v = cJSON_GetObjectItem(j, "direction"))) c.direction = v->valueint ? 1 : 0;
    if (cJSON_IsNumber(v = cJSON_GetObjectItem(j, "acc")) && v->valueint >= 0 && v->valueint <= 255) c.acc = v->valueint;
    settings_set(&c);
    // Driver-side settings (kept in the MKS).
    mks_config_t m;
    esp_err_t rerr = scan_driver_read(&m);
    if (rerr == ESP_ERR_NOT_SUPPORTED) {
        cJSON_Delete(j);
        backup_auto(false);
        return ok(r, ESP_OK, "Direction saved (the brushless motor has no other driver settings)");
    }
    if (rerr != ESP_OK) {
        cJSON_Delete(j);
        return ok(r, ESP_FAIL, "Motor driver not answering (or scanning)");
    }
    if (cJSON_IsNumber(v = cJSON_GetObjectItem(j, "work_mode"))) m.work_mode = v->valueint;
    if (cJSON_IsNumber(v = cJSON_GetObjectItem(j, "current_ma"))) m.current_ma = v->valueint;
    if (cJSON_IsNumber(v = cJSON_GetObjectItem(j, "hold_pct"))) m.hold_pct = v->valueint;
    if (cJSON_IsNumber(v = cJSON_GetObjectItem(j, "microstep"))) m.microstep = v->valueint;
    if (cJSON_IsBool(v = cJSON_GetObjectItem(j, "interpolation"))) m.interpolation = cJSON_IsTrue(v);
    if (cJSON_IsBool(v = cJSON_GetObjectItem(j, "overcurrent"))) m.overcurrent = cJSON_IsTrue(v);
    cJSON_Delete(j);
    char msg[160];
    esp_err_t err = scan_driver_write(&m, msg, sizeof(msg));
    if (err == ESP_ERR_INVALID_ARG) snprintf(msg, sizeof(msg), "Out of range: current 0-%d mA, holding 10-90%%, microstep 1-256", MKS_MAX_CURRENT_MA);
    if (err == ESP_OK) backup_auto(true);
    return ok(r, err, msg);
}

// POST /api/firmware: the body is build/vlp_head.bin. Replies, then restarts.
static esp_err_t h_firmware(httpd_req_t *r)
{
    char msg[128];
    esp_err_t err = ota_receive(r, msg, sizeof(msg));
    return ok(r, err, msg);
}

static esp_err_t h_time(httpd_req_t *r)
{
    cJSON *j = read_body(r);
    cJSON *v = j ? cJSON_GetObjectItem(j, "epoch_ms") : NULL;
    if (cJSON_IsNumber(v)) clock_set_epoch_us((int64_t)v->valuedouble * 1000);
    cJSON_Delete(j);
    return ok(r, ESP_OK, NULL);
}

// POST /api/battery_calibrate {"actual_mv": 20830}: the pack's voltage on a
// multimeter right now; {"actual_mv": 0} clears the correction. Not on the
// phone page (kept minimal); use curl or the browser console.
static esp_err_t h_battery_cal(httpd_req_t *r)
{
    cJSON *j = read_body(r);
    cJSON *v = j ? cJSON_GetObjectItem(j, "actual_mv") : NULL;
    esp_err_t err = ESP_ERR_INVALID_ARG;
    const char *msg = "Send actual_mv";
    if (cJSON_IsNumber(v) && v->valuedouble >= 0 && v->valuedouble < 30000) {
        err = battery_calibrate((uint32_t)v->valuedouble);
        if (err == ESP_OK) backup_auto(false);
        msg = err == ESP_OK ? NULL
            : err == ESP_ERR_INVALID_STATE ? "No battery reading"
            : err == ESP_ERR_INVALID_ARG ? "More than 15 % off: check the divider wiring"
            : "Could not save";
    }
    cJSON_Delete(j);
    return ok(r, err, msg);
}

static esp_err_t h_cmd(httpd_req_t *r)
{
    scan_cmd_t cmd = (scan_cmd_t)(intptr_t)r->user_ctx;
    if (cmd == CMD_ENCODER_CALIBRATION) {
        cJSON *j = read_body(r);
        // Stepper: the base must be disconnected. MT6835: the head spins on its
        // own for about 2 minutes. Either way the page asks first.
        bool confirmed = j && (cJSON_IsTrue(cJSON_GetObjectItem(j, "base_disconnected")) ||
                               cJSON_IsTrue(cJSON_GetObjectItem(j, "confirmed")));
        cJSON_Delete(j);
        if (!confirmed) return ok(r, ESP_ERR_INVALID_ARG, "Confirm first");
    }
    return ok(r, scan_command(cmd), NULL);
}

// POST /api/sd_format {"wipe": true}: Settings -> Format SD card. Starts the
// format and replies at once; the page follows sd_state in /api/status.
static esp_err_t h_sd_format(httpd_req_t *r)
{
    cJSON *j = read_body(r);
    bool confirmed = j && cJSON_IsTrue(cJSON_GetObjectItem(j, "wipe"));
    cJSON_Delete(j);
    if (!confirmed) return ok(r, ESP_ERR_INVALID_ARG, "Confirm the wipe first");
    esp_err_t err = rawlog_sd_format();
    return ok(r, err, err == ESP_OK ? "Formatting the SD card..."
                     : err == ESP_ERR_INVALID_STATE ? "Not while scanning" : "Could not start the format");
}

// POST /api/sd_selftest {"mb":N}: hidden SD write test (no motor, no
// recording). Result in /api/status "sd_selftest".
static esp_err_t h_sd_selftest(httpd_req_t *r)
{
    cJSON *j = read_body(r);
    cJSON *mb = j ? cJSON_GetObjectItem(j, "mb") : NULL;
    uint32_t n = cJSON_IsNumber(mb) ? (uint32_t)mb->valuedouble : 200;
    cJSON *bus = j ? cJSON_GetObjectItem(j, "bus") : NULL;
    int b = cJSON_IsNumber(bus) ? (int)bus->valuedouble : -1;
    cJSON_Delete(j);
    esp_err_t err = rawlog_sd_selftest(n, b);
    return ok(r, err, err == ESP_OK ? "SD write test started" : "Not now (no card, or scanning/formatting)");
}

// GET /api/scans: Settings -> SD card scan list.
// POST /api/scans/delete {"path":"<project>/<scan>","confirm":true}: deletes
// that one scan folder (rawlog.c checks the name and that it is a real scan).
static const char *card_msg(esp_err_t err)
{
    return err == ESP_ERR_INVALID_STATE ? "Not while scanning or formatting"
         : err == ESP_ERR_NOT_FOUND ? "No SD card" : "Could not read the SD card";
}

static esp_err_t h_scans(httpd_req_t *r)
{
    cJSON *j = cJSON_CreateObject();
    cJSON *list = cJSON_AddArrayToObject(j, "scans");
    esp_err_t err = rawlog_list_scans(list);
    cJSON_AddBoolToObject(j, "ok", err == ESP_OK);
    if (err != ESP_OK) cJSON_AddStringToObject(j, "message", card_msg(err));
    return send_json(r, j);
}

static esp_err_t h_scan_delete(httpd_req_t *r)
{
    cJSON *j = read_body(r);
    cJSON *p = j ? cJSON_GetObjectItem(j, "path") : NULL;
    bool confirmed = j && cJSON_IsTrue(cJSON_GetObjectItem(j, "confirm"));
    char rel[100] = "";
    if (cJSON_IsString(p)) snprintf(rel, sizeof(rel), "%s", p->valuestring);
    cJSON_Delete(j);
    if (!confirmed) return ok(r, ESP_ERR_INVALID_ARG, "Confirm the delete first");
    esp_err_t err = rawlog_delete_scan(rel);
    return ok(r, err, err == ESP_OK ? "Scan deleted"
                     : err == ESP_ERR_INVALID_ARG ? "Not a scan name"
                     : err == ESP_ERR_NOT_FOUND ? "That scan is not on the card"
                     : err == ESP_ERR_INVALID_STATE ? card_msg(err) : "Could not delete all of it");
}

// Settings backup on the SD card (backup.c).
// GET /api/backup: what the card's backup holds (date, project, WiFi name).
// POST /api/backup {"action":"save"} writes it; {"action":"restore"} loads
// it, and restarts the scanner if the WiFi settings changed.
static void restart_cb(void *arg) { esp_restart(); }

static esp_err_t h_backup_get(httpd_req_t *r)
{
    cJSON *j = cJSON_CreateObject();
    cJSON_AddBoolToObject(j, "ok", backup_info(j) == ESP_OK);
    return send_json(r, j);
}

static esp_err_t h_backup_post(httpd_req_t *r)
{
    cJSON *j = read_body(r);
    cJSON *a = j ? cJSON_GetObjectItem(j, "action") : NULL;
    bool save = cJSON_IsString(a) && !strcmp(a->valuestring, "save");
    bool restore = cJSON_IsString(a) && !strcmp(a->valuestring, "restore");
    cJSON_Delete(j);
    char msg[200];
    if (save) return ok(r, backup_save(msg, sizeof(msg)), msg);
    if (!restore) return ok(r, ESP_ERR_INVALID_ARG, "Unknown action");
    bool restart = false;
    esp_err_t err = backup_restore(msg, sizeof(msg), &restart);
    if (err == ESP_OK && restart) {
        esp_timer_handle_t t;
        const esp_timer_create_args_t ta = {.callback = restart_cb, .name = "bk_restart"};
        if (esp_timer_create(&ta, &t) == ESP_OK) esp_timer_start_once(t, 2000 * 1000);   // let the reply get out
    }
    cJSON *out = cJSON_CreateObject();
    cJSON_AddBoolToObject(out, "ok", err == ESP_OK);
    cJSON_AddStringToObject(out, "message", msg);
    cJSON_AddBoolToObject(out, "restarting", err == ESP_OK && restart);
    return send_json(r, out);
}

// POST /api/return_mode {"mode":"strongest"|"dual"|"last"}: Settings ->
// Lidar return mode. Starts the change and replies at once; the page follows
// return_mode_changing / return_mode_result in /api/status.
static esp_err_t h_return_mode(httpd_req_t *r)
{
    cJSON *j = read_body(r);
    cJSON *m = j ? cJSON_GetObjectItem(j, "mode") : NULL;
    uint8_t code = 0;
    if (cJSON_IsString(m)) {
        if (!strcmp(m->valuestring, "strongest")) code = VLP_RETURN_STRONGEST;
        else if (!strcmp(m->valuestring, "last")) code = VLP_RETURN_LAST;
        else if (!strcmp(m->valuestring, "dual")) code = VLP_RETURN_DUAL;
    }
    cJSON_Delete(j);
    if (!code) return ok(r, ESP_ERR_INVALID_ARG, "Unknown return mode");
    esp_err_t err = puck_set_return_mode(code);
    return ok(r, err, err == ESP_OK ? "Changing the puck's return mode..."
                     : err == ESP_ERR_INVALID_STATE ? (puck_busy() ? "Already changing it" : "Not while scanning")
                     : "Could not start the change");
}

// ---------- mount calibration on the phone ----------
// GET /api/calibration/data?max_packets=N: a thinned copy of the last
// calibration scan (calstream.h), which the page's solver (calib.js) reads.
// POST /api/calibration: the result the person accepted, saved as
// /sdcard/vlp_calibration.json exactly as the PC app would write it.
#define CAL_TARGET_PACKETS 1200   // ~1.5 MB, ~450k points: plenty for the solver
#define CAL_CHUNK (16 * 1024)

typedef struct {
    httpd_req_t *req;
    uint8_t *buf;
    size_t used;
} chunk_out_t;

static int chunk_emit(void *ctx, const void *data, size_t len)
{
    chunk_out_t *o = ctx;
    const uint8_t *p = data;
    while (len) {
        size_t n = CAL_CHUNK - o->used < len ? CAL_CHUNK - o->used : len;
        memcpy(o->buf + o->used, p, n);
        o->used += n;
        p += n;
        len -= n;
        if (o->used == CAL_CHUNK) {
            if (httpd_resp_send_chunk(o->req, (const char *)o->buf, o->used) != ESP_OK) return 2;
            o->used = 0;
        }
    }
    return 0;
}

// A scan starting mid-download wins: the SD card is needed for recording.
static bool scan_started(void) { return rawlog_active(); }

static esp_err_t h_cal_data(httpd_req_t *r)
{
    static volatile bool s_busy;
    char dir[112];
    uint32_t packets = 0;
    if (!scan_last_calibration(dir, sizeof(dir), &packets)) {
        httpd_resp_set_status(r, "404 Not Found");
        return httpd_resp_sendstr(r, "No calibration scan since the scanner started");
    }
    if (rawlog_active() || s_busy) {
        httpd_resp_set_status(r, "409 Conflict");
        return httpd_resp_sendstr(r, "Busy scanning");
    }
    uint32_t target = CAL_TARGET_PACKETS;
    char q[48], v[12];
    if (httpd_req_get_url_query_str(r, q, sizeof(q)) == ESP_OK &&
        httpd_query_key_value(q, "max_packets", v, sizeof(v)) == ESP_OK) {
        int t = atoi(v);
        if (t >= 100 && t <= 20000) target = t;
    }
    uint32_t step = packets ? (packets + target - 1) / target : 20;
    if (step < 1) step = 1;

    // A calibration scan is a fixed 30 s (~30 MB), so it is always the one
    // file scan.pcap: the scan_002.pcap... split only starts near 4 GB.
    char path[160];
    snprintf(path, sizeof(path), "%s/scan.pcap", dir);
    FILE *f = fopen(path, "rb");
    if (!f) {
        httpd_resp_set_status(r, "404 Not Found");
        return httpd_resp_sendstr(r, "Calibration scan file not found");
    }
    s_busy = true;
    uint8_t *frame = malloc(16384);
    cals_pending_t *pend = malloc(sizeof(cals_pending_t) * CALS_PENDING);
    uint8_t *iobuf = malloc(32 * 1024);
    chunk_out_t o = {.req = r, .buf = malloc(CAL_CHUNK)};
    int rc = -3;
    if (frame && pend && iobuf && o.buf) {
        setvbuf(f, (char *)iobuf, _IOFBF, 32 * 1024);
        httpd_resp_set_type(r, "application/octet-stream");
        httpd_resp_set_hdr(r, "Cache-Control", "no-store");
        rc = cals_run(f, step, chunk_emit, &o, frame, 16384, pend, scan_started);
        if (rc == 0 && o.used) rc = httpd_resp_send_chunk(r, (const char *)o.buf, o.used) == ESP_OK ? 0 : 2;
        if (rc != 2) httpd_resp_send_chunk(r, NULL, 0);   // a short stream tells the page it failed
    }
    fclose(f);
    free(frame);
    free(pend);
    free(iobuf);
    free(o.buf);
    s_busy = false;
    if (rc == -3) {
        httpd_resp_set_status(r, "500 Internal Server Error");
        return httpd_resp_sendstr(r, "Out of memory");
    }
    ESP_LOGI(TAG, "calibration download from %s, every %u packets: %s", dir, (unsigned)step, rc ? "stopped" : "done");
    return ESP_OK;
}

static bool num_in(cJSON *j, const char *k, double lo, double hi, double *out)
{
    cJSON *v = cJSON_GetObjectItem(j, k);
    if (!cJSON_IsNumber(v) || v->valuedouble < lo || v->valuedouble > hi) return false;
    *out = v->valuedouble;
    return true;
}

// calibrated_at must be "YYYY-MM-DDTHH:MM:SS" (local time, no zone), the
// form the PC app writes and scan.c parses.
static bool iso_ok(const char *s)
{
    if (!s || strlen(s) != 19) return false;
    for (int i = 0; i < 19; i++) {
        char c = s[i];
        bool want_digit = !(i == 4 || i == 7 || i == 10 || i == 13 || i == 16);
        if (want_digit ? (c < '0' || c > '9') : (c != (i == 10 ? 'T' : (i < 10 ? '-' : ':')))) return false;
    }
    return true;
}

static esp_err_t h_cal_save(httpd_req_t *r)
{
    cJSON *j = read_body_max(r, 4096);
    if (!j) return ok(r, ESP_ERR_INVALID_ARG, "bad request");
    static const char *keys[] = {"mount_x", "mount_y", "mount_z", "mount_roll_deg", "mount_pitch_deg", "mount_yaw_deg"};
    cJSON *rec = cJSON_CreateObject();
    bool good = true;
    for (int i = 0; i < 6; i++) {
        double v;
        if (!num_in(j, keys[i], i < 3 ? -1.0 : -720.0, i < 3 ? 1.0 : 720.0, &v)) good = false;
        else cJSON_AddNumberToObject(rec, keys[i], v);
    }
    cJSON *at = cJSON_GetObjectItem(j, "calibrated_at");
    if (!cJSON_IsString(at) || !iso_ok(at->valuestring)) good = false;
    if (!good) {
        cJSON_Delete(j);
        cJSON_Delete(rec);
        return ok(r, ESP_ERR_INVALID_ARG, "Calibration values missing or out of range");
    }
    cJSON_AddStringToObject(rec, "calibrated_at", at->valuestring);
    // Optional notes from the solver, kept for the record.
    static const char *strs[] = {"source_scan", "solver_version"};
    for (int i = 0; i < 2; i++) {
        cJSON *v = cJSON_GetObjectItem(j, strs[i]);
        if (cJSON_IsString(v) && strlen(v->valuestring) < 96) cJSON_AddStringToObject(rec, strs[i], v->valuestring);
    }
    static const char *nums[] = {"plane_rms_before_mm", "plane_rms_after_mm", "start_roll_deg", "start_pitch_deg",
                                 "points_used", "planes_used"};
    for (int i = 0; i < 6; i++) {
        double v;
        if (num_in(j, nums[i], -1e9, 1e9, &v)) cJSON_AddNumberToObject(rec, nums[i], v);
    }
    cJSON_AddStringToObject(rec, "solved_on", "phone");
    cJSON_Delete(j);
    char *text = cJSON_Print(rec);
    cJSON_Delete(rec);
    esp_err_t err = text ? scan_save_calibration(text) : ESP_ERR_NO_MEM;
    free(text);
    return ok(r, err, err == ESP_OK ? "Calibration saved on the scanner"
                     : err == ESP_ERR_INVALID_STATE ? "Not while scanning"
                     : err == ESP_ERR_NOT_FOUND ? "No SD card" : "Could not write the SD card");
}

esp_err_t webui_init(void)
{
    vlp_settings_t c;
    settings_get(&c);
    esp_err_t wifi_err = wifi_start(&c), err;
    if (wifi_err != ESP_OK) ESP_LOGE(TAG, "WiFi failed to start (%s); the button still works", esp_err_to_name(wifi_err));

    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.max_uri_handlers = 32;
    // Sockets: the server's own two, the lidar's and the hotspot DNS take 4,
    // one spare. Phone sign-in checks open several connections at once, so
    // the oldest idle one is closed when they run out.
    cfg.max_open_sockets = CONFIG_LWIP_MAX_SOCKETS - 5 > 10 ? 10 : CONFIG_LWIP_MAX_SOCKETS - 5;
    cfg.lru_purge_enable = true;
    cfg.stack_size = 8192;   // firmware upload (ota.c) needs more than the default
    cfg.core_id = 0;
    httpd_handle_t srv;
    if ((err = httpd_start(&srv, &cfg)) != ESP_OK) return err;
    const httpd_uri_t uris[] = {
        {.uri = "/", .method = HTTP_GET, .handler = h_index},
        {.uri = "/calib.js", .method = HTTP_GET, .handler = h_calib_js},
        {.uri = "/logo.svg", .method = HTTP_GET, .handler = h_asset, .user_ctx = (void *)&a_logo},
        {.uri = "/icon.svg", .method = HTTP_GET, .handler = h_asset, .user_ctx = (void *)&a_icon},
        {.uri = "/icon.png", .method = HTTP_GET, .handler = h_asset, .user_ctx = (void *)&a_icon_png},
        {.uri = "/api/calibration/data", .method = HTTP_GET, .handler = h_cal_data},
        {.uri = "/api/calibration", .method = HTTP_POST, .handler = h_cal_save},
        {.uri = "/api/status", .method = HTTP_GET, .handler = h_status},
        {.uri = "/api/settings", .method = HTTP_POST, .handler = h_settings},
        {.uri = "/api/firmware", .method = HTTP_POST, .handler = h_firmware},
        {.uri = "/api/time", .method = HTTP_POST, .handler = h_time},
        {.uri = "/api/battery_calibrate", .method = HTTP_POST, .handler = h_battery_cal},
        {.uri = "/api/sd_format", .method = HTTP_POST, .handler = h_sd_format},
        {.uri = "/api/sd_selftest", .method = HTTP_POST, .handler = h_sd_selftest},
        {.uri = "/api/scans", .method = HTTP_GET, .handler = h_scans},
        {.uri = "/api/scans/delete", .method = HTTP_POST, .handler = h_scan_delete},
        {.uri = "/api/return_mode", .method = HTTP_POST, .handler = h_return_mode},
        {.uri = "/api/backup", .method = HTTP_GET, .handler = h_backup_get},
        {.uri = "/api/backup", .method = HTTP_POST, .handler = h_backup_post},
        {.uri = "/api/start", .method = HTTP_POST, .handler = h_cmd, .user_ctx = (void *)CMD_START},
        {.uri = "/api/stop", .method = HTTP_POST, .handler = h_cmd, .user_ctx = (void *)CMD_STOP},
        {.uri = "/api/calibrate", .method = HTTP_POST, .handler = h_cmd, .user_ctx = (void *)CMD_START_CALIBRATION},
        {.uri = "/api/release_stall", .method = HTTP_POST, .handler = h_cmd, .user_ctx = (void *)CMD_RELEASE_STALL},
        {.uri = "/api/driver", .method = HTTP_GET, .handler = h_driver_get},
        {.uri = "/api/driver", .method = HTTP_POST, .handler = h_driver_post},
        {.uri = "/api/encoder_calibration", .method = HTTP_POST, .handler = h_cmd,
         .user_ctx = (void *)CMD_ENCODER_CALIBRATION},
    };
    for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); i++) httpd_register_uri_handler(srv, &uris[i]);
    captive_http(srv);   // unknown pages on the hotspot -> phone page
    return wifi_err;   // tells ota.c whether a new firmware got WiFi going
}
