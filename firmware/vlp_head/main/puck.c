// Settings on the VLP-16 itself, through its own web server (the same
// /cgi/setting and /cgi/save calls as the VLP-16 manual's curl examples and
// the old Pi version's sensor_client.py). Only the return mode for now:
// phone Settings -> Lidar return mode.
//
// The change runs in a background task so the phone page keeps updating.
// It is checked against the return mode byte in the puck's own data packets
// before it is saved in the puck, so it survives a power cycle.
//
// Resting (phone Settings -> "Rest the lidar between scans", on by default):
// after CONFIG_VLP_PUCK_REST_AFTER_S with no scan, the puck is set to rpm=0,
// which per the VLP-16 manual stops the motor AND turns the lasers off. A
// scan (phone, button or calibration) wakes it with its own rpm again and
// waits until it is back at speed before recording.
// Rest is never saved in the puck (/cgi/save), so a power cycle of the puck
// always brings it back spinning, also for use without this scanner. If the
// P4 restarts while the puck rests, the boot check below sees rpm 0 in
// /cgi/settings.json and sets it back.
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "cJSON.h"
#include "esp_http_client.h"
#include "esp_timer.h"
#include "freertos/semphr.h"
#include "nvs.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/inet.h"
#include "sdkconfig.h"
#include "vlp_head.h"

static const char *TAG = "puck";

static volatile bool s_busy;
static char s_result[96];
static uint8_t s_target;

bool puck_busy(void) { return s_busy; }
const char *puck_result(void) { return s_result; }

const char *puck_mode_name(uint8_t code)
{
    switch (code) {
    case VLP_RETURN_STRONGEST: return "strongest";
    case VLP_RETURN_LAST: return "last";
    case VLP_RETURN_DUAL: return "dual";
    default: return "";
    }
}

static const char *manual_name(uint8_t code)
{
    switch (code) {
    case VLP_RETURN_STRONGEST: return "Strongest";
    case VLP_RETURN_LAST: return "Last";
    default: return "Dual";
    }
}

static const char *nice_name(uint8_t code)
{
    switch (code) {
    case VLP_RETURN_STRONGEST: return "single return (strongest)";
    case VLP_RETURN_LAST: return "single return (last)";
    default: return "dual return";
    }
}

// The puck's address: where its data packets come from, or the factory
// default from menuconfig before any packet has arrived.
static void puck_ip(char *out, size_t n)
{
    uint32_t be = vlp_rx_puck_ip();
    if (be) {
        struct in_addr a = {.s_addr = be};
        snprintf(out, n, "%s", inet_ntoa(a));
    } else {
        snprintf(out, n, "%s", CONFIG_VLP_PUCK_IP);
    }
}

static esp_err_t post_form(const char *ip, const char *path, const char *body, int *status)
{
    char url[64];
    snprintf(url, sizeof(url), "http://%s%s", ip, path);
    esp_http_client_config_t cfg = {
        .url = url,
        .method = HTTP_METHOD_POST,
        .timeout_ms = 4000,
        .disable_auto_redirect = true,   // the puck answers a form post with a redirect to its page
    };
    esp_http_client_handle_t c = esp_http_client_init(&cfg);
    if (!c) return ESP_ERR_NO_MEM;
    esp_http_client_set_header(c, "Content-Type", "application/x-www-form-urlencoded");
    esp_http_client_set_post_field(c, body, strlen(body));
    esp_err_t err = esp_http_client_perform(c);
    *status = esp_http_client_get_status_code(c);
    esp_http_client_cleanup(c);
    ESP_LOGI(TAG, "POST %s %s -> %s, HTTP %d", url, body, esp_err_to_name(err), *status);
    if (err == ESP_OK && (*status < 200 || *status >= 400)) err = ESP_FAIL;
    return err;
}

static bool wake_and_wait(uint32_t timeout_ms);

static void change_task(void *arg)
{
    uint8_t want = s_target;
    char ip[16], body[32];
    int status = 0;
    // A resting puck sends nothing to check against, and /cgi/save would
    // store rpm 0 in it: spin it up first.
    if (!wake_and_wait(35000)) {
        snprintf(s_result, sizeof(s_result), "The puck did not spin up, so nothing was changed");
        goto done;
    }
    puck_ip(ip, sizeof(ip));
    snprintf(body, sizeof(body), "returns=%s", manual_name(want));

    if (post_form(ip, "/cgi/setting", body, &status) != ESP_OK) {
        if (status) snprintf(s_result, sizeof(s_result), "The puck at %s refused the change (HTTP %d)", ip, status);
        else snprintf(s_result, sizeof(s_result), "Could not reach the puck at %s", ip);
        goto done;
    }

    // Wait for the packets to say the new mode (the puck switches within a
    // second or so). With no packets coming there is nothing to check.
    bool confirmed = false, flowing = false;
    for (int i = 0; i < 16 && !confirmed; i++) {
        vTaskDelay(pdMS_TO_TICKS(500));
        flowing = vlp_rx_packets_per_s() > 0;
        confirmed = flowing && vlp_rx_return_mode() == want;
    }
    if (flowing && !confirmed) {
        snprintf(s_result, sizeof(s_result), "The puck took the setting but still sends %s; not saved",
                 nice_name(vlp_rx_return_mode()));
        goto done;
    }

    // Make it permanent in the puck's own memory.
    if (post_form(ip, "/cgi/save", "submit=submit", &status) != ESP_OK) {
        snprintf(s_result, sizeof(s_result), "Now %s, but saving it in the puck failed: it goes back after a power cycle",
                 nice_name(want));
        goto done;
    }
    snprintf(s_result, sizeof(s_result), confirmed ? "Now %s (saved in the puck)"
                                                   : "Set to %s and saved; no data from the puck to check it", nice_name(want));
done:
    ESP_LOGI(TAG, "%s", s_result);
    s_busy = false;
    vTaskDelete(NULL);
}

esp_err_t puck_set_return_mode(uint8_t code)
{
    if (code != VLP_RETURN_STRONGEST && code != VLP_RETURN_LAST && code != VLP_RETURN_DUAL) return ESP_ERR_INVALID_ARG;
    if (s_busy) return ESP_ERR_INVALID_STATE;
    s_busy = true;   // first, so a scan starting now is refused by its pre-check
    if (scan_busy() || rawlog_active()) {
        s_busy = false;
        return ESP_ERR_INVALID_STATE;
    }
    s_target = code;
    s_result[0] = 0;
    if (xTaskCreatePinnedToCore(change_task, "puck_cfg", 6144, NULL, 5, NULL, 0) != pdPASS) {
        s_busy = false;
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

// ---------- resting the puck between scans ----------

#define REST_AFTER_US ((int64_t)CONFIG_VLP_PUCK_REST_AFTER_S * 1000000LL)
#define WAKE_TIMEOUT_US 30000000LL
#define MIN_PPS 100
#define DEFAULT_RPM 600

static SemaphoreHandle_t s_http;        // one rest/wake/check at a time
static volatile bool s_resting;         // set to rpm 0 by us, or spinning back up
static volatile bool s_waking;
static volatile bool s_reachable = true;
static volatile bool s_wake_req;
static volatile int64_t s_last_activity;
static int s_rpm = DEFAULT_RPM;         // the puck's own speed, restored on wake

bool puck_resting(void) { return s_resting; }
bool puck_reachable(void) { return s_reachable; }
bool puck_ready(void) { return !s_resting && vlp_rx_packets_per_s() >= MIN_PPS; }

void puck_wake(void)
{
    s_last_activity = esp_timer_get_time();
    if (s_resting) s_wake_req = true;
}

// GET a JSON page from the puck (settings.json / status.json).
static cJSON *get_json(const char *path)
{
    char ip[16], url[64];
    puck_ip(ip, sizeof(ip));
    snprintf(url, sizeof(url), "http://%s%s", ip, path);
    esp_http_client_config_t cfg = {.url = url, .timeout_ms = 3000};
    esp_http_client_handle_t c = esp_http_client_init(&cfg);
    if (!c) return NULL;
    cJSON *j = NULL;
    if (esp_http_client_open(c, 0) == ESP_OK) {
        esp_http_client_fetch_headers(c);
        if (esp_http_client_get_status_code(c) == 200) {
            char *buf = malloc(2049);
            int n = 0, got;
            while (buf && n < 2048 && (got = esp_http_client_read(c, buf + n, 2048 - n)) > 0) n += got;
            if (buf) {
                buf[n] = 0;
                j = cJSON_Parse(buf);
                free(buf);
            }
        }
    }
    esp_http_client_cleanup(c);
    return j;
}

// The puck's current motor speed setting (settings.json "rpm"), -1 if unknown.
static int read_rpm_setting(void)
{
    cJSON *j = get_json("/cgi/settings.json");
    cJSON *v = j ? cJSON_GetObjectItem(j, "rpm") : NULL;
    int rpm = cJSON_IsNumber(v) ? v->valueint : -1;
    cJSON_Delete(j);
    return rpm;
}

// Measured motor speed (status.json motor.rpm), -1 if unknown.
static int read_motor_rpm(void)
{
    cJSON *j = get_json("/cgi/status.json");
    cJSON *m = j ? cJSON_GetObjectItem(j, "motor") : NULL;
    cJSON *v = m ? cJSON_GetObjectItem(m, "rpm") : NULL;
    int rpm = cJSON_IsNumber(v) ? v->valueint : -1;
    cJSON_Delete(j);
    return rpm;
}

static void keep_rpm(int rpm)
{
    if (rpm < 300 || rpm > 1200 || rpm == s_rpm) return;
    s_rpm = rpm;
    nvs_handle_t h;
    if (nvs_open("vlp", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u16(h, "puck_rpm", (uint16_t)rpm);
        nvs_commit(h);
        nvs_close(h);
    }
}

static bool post_rpm(int rpm)
{
    char ip[16], body[16];
    int status = 0;
    puck_ip(ip, sizeof(ip));
    snprintf(body, sizeof(body), "rpm=%d", rpm);
    return post_form(ip, "/cgi/setting", body, &status) == ESP_OK;
}

static void do_rest(void)
{
    xSemaphoreTake(s_http, portMAX_DELAY);
    keep_rpm(read_rpm_setting());   // remember the speed it was set to
    if (post_rpm(0)) {
        s_resting = true;
        s_reachable = true;
        ESP_LOGI(TAG, "puck resting (motor and lasers off); will wake at %d rpm", s_rpm);
    }
    xSemaphoreGive(s_http);
}

// Spin up and wait until the motor is near its speed and data flows.
static void do_wake(void)
{
    xSemaphoreTake(s_http, portMAX_DELAY);
    s_waking = true;
    s_wake_req = false;
    ESP_LOGI(TAG, "waking the puck (%d rpm)", s_rpm);
    int64_t t0 = esp_timer_get_time();
    bool sent = false;
    int ok_s = 0;
    while (esp_timer_get_time() - t0 < WAKE_TIMEOUT_US) {
        if (!sent) sent = post_rpm(s_rpm);
        vTaskDelay(pdMS_TO_TICKS(1000));
        if (!sent) continue;
        int m = read_motor_rpm();
        bool at_speed = m < 0 ? true : abs(m - s_rpm) * 20 <= s_rpm;   // within 5 % (unknown: go by data)
        ok_s = at_speed && vlp_rx_packets_per_s() >= MIN_PPS ? ok_s + 1 : 0;
        if (ok_s >= (m < 0 ? 3 : 1)) break;
    }
    s_reachable = sent;
    if (ok_s) ESP_LOGI(TAG, "puck back at speed after %.1f s", (esp_timer_get_time() - t0) / 1e6);
    else ESP_LOGW(TAG, "puck did not come back within %d s", (int)(WAKE_TIMEOUT_US / 1000000));
    // Either way it is no longer "resting by us": a scan now sees the real state.
    s_resting = false;
    s_waking = false;
    s_last_activity = esp_timer_get_time();
    xSemaphoreGive(s_http);
}

static bool wake_and_wait(uint32_t timeout_ms)
{
    puck_wake();
    int64_t t0 = esp_timer_get_time();
    while (s_resting && esp_timer_get_time() - t0 < (int64_t)timeout_ms * 1000) vTaskDelay(pdMS_TO_TICKS(200));
    // wait out a rest that was already being sent
    xSemaphoreTake(s_http, portMAX_DELAY);
    xSemaphoreGive(s_http);
    if (s_resting) return false;
    return true;
}

static void rest_task(void *arg)
{
    bool boot_checked = false;
    int64_t last_try = 0, last_check = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        int64_t now = esp_timer_get_time();
        vlp_settings_t c;
        settings_get(&c);

        // Boot: was the puck left resting by an earlier run of this firmware
        // (restart, firmware update)? Then wake it. The puck itself takes ~30 s
        // to boot, so keep asking every 5 s while there is a link.
        if (!boot_checked) {
            if (!vlp_rx_link_up() || now - last_try < 5000000) continue;
            last_try = now;
            int rpm = read_rpm_setting();
            if (rpm < 0) continue;
            boot_checked = true;
            s_last_activity = now;
            if (rpm == 0) {
                ESP_LOGI(TAG, "puck found at rpm 0 at boot: waking it");
                s_resting = true;
                s_wake_req = true;
            } else {
                keep_rpm(rpm);
            }
        }

        if (s_resting && (s_wake_req || !c.puck_rest)) {
            do_wake();
            continue;
        }
        if (s_resting) {
            // Still there? A resting puck sends nothing, so ask it now and then.
            if (now - last_check > 10000000) {
                last_check = now;
                xSemaphoreTake(s_http, portMAX_DELAY);
                s_reachable = vlp_rx_link_up() && read_motor_rpm() >= 0;
                xSemaphoreGive(s_http);
            }
            continue;
        }
        s_reachable = true;
        if (scan_busy() || rawlog_active() || s_busy || vlp_rx_packets_per_s() < MIN_PPS) s_last_activity = now;
        if (c.puck_rest && now - s_last_activity > REST_AFTER_US) do_rest();
    }
}

void puck_rest_init(void)
{
    s_http = xSemaphoreCreateMutex();
    nvs_handle_t h;
    uint16_t rpm;
    if (nvs_open("vlp", NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_u16(h, "puck_rpm", &rpm) == ESP_OK && rpm >= 300 && rpm <= 1200) s_rpm = rpm;
        nvs_close(h);
    }
    s_last_activity = esp_timer_get_time();
    xTaskCreatePinnedToCore(rest_task, "puck_rest", 6144, NULL, 4, NULL, 0);
}
