// WiFi (own hotspot + optional home network, via the on-board ESP32-C6) and
// the small phone page. Scanning never depends on this: if WiFi fails, the
// button still works.
#include <string.h>
#include "cJSON.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "sdkconfig.h"
#include "vlp_head.h"

static const char *TAG = "webui";
extern const char index_html_start[] asm("_binary_index_html_start");
extern const char index_html_end[] asm("_binary_index_html_end");

static char s_sta_ip[16] = "";
const char *webui_ip(void) { return s_sta_ip; }

static void wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        s_sta_ip[0] = 0;
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = data;
        snprintf(s_sta_ip, sizeof(s_sta_ip), IPSTR, IP2STR(&e->ip_info.ip));
        ESP_LOGI(TAG, "home WiFi address %s", s_sta_ip);
    }
}

static esp_err_t wifi_start(const vlp_settings_t *c)
{
    esp_netif_create_default_wifi_ap();
    esp_netif_create_default_wifi_sta();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_err_t err = esp_wifi_init(&cfg);
    if (err != ESP_OK) return err;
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
        esp_wifi_set_config(WIFI_IF_STA, &sta);
    }
    err = esp_wifi_start();
    if (err == ESP_OK && c->wifi_ssid[0]) esp_wifi_connect();
    ESP_LOGI(TAG, "hotspot %s (http://192.168.4.1)", CONFIG_VLP_AP_SSID);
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

static cJSON *read_body(httpd_req_t *r)
{
    char buf[512];
    int len = r->content_len < (int)sizeof(buf) - 1 ? r->content_len : (int)sizeof(buf) - 1;
    int got = 0;
    while (got < len) {
        int n = httpd_req_recv(r, buf + got, len - got);
        if (n <= 0) return NULL;
        got += n;
    }
    buf[got] = 0;
    return cJSON_Parse(buf);
}

static esp_err_t ok(httpd_req_t *r, esp_err_t err, const char *msg)
{
    cJSON *j = cJSON_CreateObject();
    cJSON_AddBoolToObject(j, "ok", err == ESP_OK);
    if (msg) cJSON_AddStringToObject(j, "message", msg);
    return send_json(r, j);
}

static const char *STATE_NAMES[] = {"idle", "checking", "starting", "scanning", "stopping", "done", "fault", "encoder_calibration"};

static esp_err_t h_index(httpd_req_t *r)
{
    httpd_resp_set_type(r, "text/html");
    return httpd_resp_send(r, index_html_start, index_html_end - index_html_start);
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
    cJSON_AddNumberToObject(j, "progress", st.progress);
    cJSON_AddNumberToObject(j, "head_deg", st.head_deg);
    cJSON_AddBoolToObject(j, "stalled", st.stalled);
    cJSON_AddBoolToObject(j, "calibration_stale", scan_calibration_stale());
    cJSON_AddNumberToObject(j, "scans_since_calibration", c.scans_since_cal);
    cJSON_AddNumberToObject(j, "lidar_pps", vlp_rx_packets_per_s());
    cJSON_AddNumberToObject(j, "battery_mv", battery_mv());
    cJSON_AddNumberToObject(j, "sd_free_mb", (double)(rawlog_sd_free_bytes() / (1024 * 1024)));
    cJSON_AddBoolToObject(j, "clock_set", clock_epoch_s() != 0);
    cJSON_AddStringToObject(j, "home_wifi_ip", s_sta_ip);
    cJSON_AddStringToObject(j, "project", c.project);
    cJSON_AddStringToObject(j, "scan_name", c.scan_name);
    cJSON_AddNumberToObject(j, "rpm", c.rpm);
    cJSON_AddNumberToObject(j, "duration_s", c.duration_s);
    cJSON_AddStringToObject(j, "wifi_ssid", c.wifi_ssid);
    cJSON_AddStringToObject(j, "firmware", VLP_FW_VERSION);
    return send_json(r, j);
}

static void copy_str(cJSON *j, const char *k, char *dst, size_t n)
{
    cJSON *v = cJSON_GetObjectItem(j, k);
    if (cJSON_IsString(v)) snprintf(dst, n, "%s", v->valuestring);
}

static esp_err_t h_settings(httpd_req_t *r)
{
    cJSON *j = read_body(r);
    if (!j) return ok(r, ESP_ERR_INVALID_ARG, "bad request");
    vlp_settings_t c;
    settings_get(&c);
    copy_str(j, "project", c.project, sizeof(c.project));
    copy_str(j, "scan_name", c.scan_name, sizeof(c.scan_name));
    cJSON *v;
    if (cJSON_IsNumber(v = cJSON_GetObjectItem(j, "rpm"))) c.rpm = (float)v->valuedouble;
    if (cJSON_IsNumber(v = cJSON_GetObjectItem(j, "duration_s"))) c.duration_s = (uint32_t)v->valuedouble;
    bool wifi_changed = cJSON_GetObjectItem(j, "wifi_ssid") != NULL;
    copy_str(j, "wifi_ssid", c.wifi_ssid, sizeof(c.wifi_ssid));
    copy_str(j, "wifi_pass", c.wifi_pass, sizeof(c.wifi_pass));
    cJSON_Delete(j);
    esp_err_t err = settings_set(&c);
    return ok(r, err, err == ESP_OK ? (wifi_changed ? "Saved. Restart the scanner to join the new WiFi." : "Saved")
                                    : "RPM must be 0.125-20, duration 5-3600 s");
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
        cJSON_AddStringToObject(j, "message", err == ESP_ERR_INVALID_STATE ? "Not while scanning" : "Motor driver not answering");
    }
    cJSON_AddNumberToObject(j, "max_current_ma", MKS_MAX_CURRENT_MA);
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
    if (scan_driver_read(&m) != ESP_OK) {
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

static esp_err_t h_cmd(httpd_req_t *r)
{
    scan_cmd_t cmd = (scan_cmd_t)(intptr_t)r->user_ctx;
    if (cmd == CMD_ENCODER_CALIBRATION) {
        cJSON *j = read_body(r);
        bool confirmed = j && cJSON_IsTrue(cJSON_GetObjectItem(j, "base_disconnected"));
        cJSON_Delete(j);
        if (!confirmed) return ok(r, ESP_ERR_INVALID_ARG, "Confirm the base is disconnected first");
    }
    return ok(r, scan_command(cmd), NULL);
}

esp_err_t webui_init(void)
{
    vlp_settings_t c;
    settings_get(&c);
    esp_err_t err = wifi_start(&c);
    if (err != ESP_OK) ESP_LOGE(TAG, "WiFi failed to start (%s); the button still works", esp_err_to_name(err));

    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.max_uri_handlers = 14;
    cfg.core_id = 0;
    httpd_handle_t srv;
    if ((err = httpd_start(&srv, &cfg)) != ESP_OK) return err;
    const httpd_uri_t uris[] = {
        {.uri = "/", .method = HTTP_GET, .handler = h_index},
        {.uri = "/api/status", .method = HTTP_GET, .handler = h_status},
        {.uri = "/api/settings", .method = HTTP_POST, .handler = h_settings},
        {.uri = "/api/time", .method = HTTP_POST, .handler = h_time},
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
    return ESP_OK;
}
