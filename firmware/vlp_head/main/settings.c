// Settings kept in NVS so the button can start scans with no phone around.
#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "sdkconfig.h"
#include "vlp_head.h"

static const char *TAG = "settings";
static SemaphoreHandle_t s_lock;
static vlp_settings_t s;
static volatile int64_t s_epoch_offset;   // 0 = unknown
static bool s_fresh = true;

void clock_set_epoch_us(int64_t epoch_us)
{
    s_epoch_offset = epoch_us - esp_timer_get_time();
}

int64_t clock_epoch_offset_us(void) { return s_epoch_offset; }

int64_t clock_epoch_s(void)
{
    return s_epoch_offset ? (esp_timer_get_time() + s_epoch_offset) / 1000000 : 0;
}

static void defaults(vlp_settings_t *d)
{
    memset(d, 0, sizeof(*d));
    strcpy(d->project, "default");
    d->rpm = 2.0f;
    d->duration_s = 30;
    d->direction = 0;
    d->acc = 2;
    d->puck_rest = 1;
    d->motor_free = 1;
    strncpy(d->ap_pass, CONFIG_VLP_AP_DEFAULT_PASS, sizeof(d->ap_pass) - 1);
}

static void get_str(nvs_handle_t h, const char *k, char *dst, size_t n)
{
    size_t len = n;
    if (nvs_get_str(h, k, dst, &len) != ESP_OK) return;
}

esp_err_t settings_init(void)
{
    s_lock = xSemaphoreCreateMutex();
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        err = nvs_flash_init();
    }
    if (err != ESP_OK) return err;
    defaults(&s);
    nvs_handle_t h;
    if (nvs_open("vlp", NVS_READONLY, &h) == ESP_OK) {
        s_fresh = false;
        uint32_t u32;
        uint8_t u8;
        int64_t i64;
        get_str(h, "project", s.project, sizeof(s.project));
        get_str(h, "scan_name", s.scan_name, sizeof(s.scan_name));
        get_str(h, "scan_note", s.note, sizeof(s.note));
        if (nvs_get_u32(h, "rpm_milli", &u32) == ESP_OK) s.rpm = u32 / 1000.0f;
        if (nvs_get_u32(h, "duration", &u32) == ESP_OK) s.duration_s = u32;
        // Older firmware allowed up to 3600 s: pull a longer saved value down.
        if (s.duration_s > SCAN_MAX_S) s.duration_s = SCAN_MAX_S;
        if (s.duration_s < SCAN_MIN_S) s.duration_s = SCAN_MIN_S;
        if (nvs_get_u8(h, "direction", &u8) == ESP_OK) s.direction = u8;
        if (nvs_get_u8(h, "acc", &u8) == ESP_OK) s.acc = u8;
        if (nvs_get_u32(h, "since_cal", &u32) == ESP_OK) s.scans_since_cal = u32;
        if (nvs_get_i64(h, "last_cal", &i64) == ESP_OK) s.last_cal_epoch_s = i64;
        if (nvs_get_u32(h, "counter", &u32) == ESP_OK) s.scan_counter = u32;
        get_str(h, "wifi_ssid", s.wifi_ssid, sizeof(s.wifi_ssid));
        get_str(h, "wifi_pass", s.wifi_pass, sizeof(s.wifi_pass));
        get_str(h, "sta_ip", s.sta_ip, sizeof(s.sta_ip));
        get_str(h, "sta_gw", s.sta_gw, sizeof(s.sta_gw));
        get_str(h, "sta_mask", s.sta_mask, sizeof(s.sta_mask));
        get_str(h, "ap_pass", s.ap_pass, sizeof(s.ap_pass));
        get_str(h, "cal_at", s.cal_at, sizeof(s.cal_at));
        if (nvs_get_u8(h, "puck_rest", &u8) == ESP_OK) s.puck_rest = u8 ? 1 : 0;
        if (nvs_get_u8(h, "motor_free", &u8) == ESP_OK) s.motor_free = u8 ? 1 : 0;
        nvs_close(h);
    }
    ESP_LOGI(TAG, "project=%s rpm=%.3f duration=%us scans since calibration=%u", s.project, s.rpm,
             (unsigned)s.duration_s, (unsigned)s.scans_since_cal);
    return ESP_OK;
}

void settings_get(vlp_settings_t *out)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    *out = s;
    xSemaphoreGive(s_lock);
}

esp_err_t settings_set(const vlp_settings_t *in)
{
    if (in->rpm < 0.125f || in->rpm > 20.0f) return ESP_ERR_INVALID_ARG;
    if (in->duration_s < SCAN_MIN_S || in->duration_s > SCAN_MAX_S) return ESP_ERR_INVALID_ARG;
    if (strlen(in->ap_pass) < 8) return ESP_ERR_INVALID_ARG;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s = *in;
    if (s.project[0] == 0) strcpy(s.project, "default");
    nvs_handle_t h;
    esp_err_t err = nvs_open("vlp", NVS_READWRITE, &h);
    if (err == ESP_OK) {
        nvs_set_str(h, "project", s.project);
        nvs_set_str(h, "scan_name", s.scan_name);
        nvs_set_str(h, "scan_note", s.note);
        nvs_set_u32(h, "rpm_milli", (uint32_t)(s.rpm * 1000.0f + 0.5f));
        nvs_set_u32(h, "duration", s.duration_s);
        nvs_set_u8(h, "direction", s.direction);
        nvs_set_u8(h, "acc", s.acc);
        nvs_set_u32(h, "since_cal", s.scans_since_cal);
        nvs_set_i64(h, "last_cal", s.last_cal_epoch_s);
        nvs_set_u32(h, "counter", s.scan_counter);
        nvs_set_str(h, "wifi_ssid", s.wifi_ssid);
        nvs_set_str(h, "wifi_pass", s.wifi_pass);
        nvs_set_str(h, "sta_ip", s.sta_ip);
        nvs_set_str(h, "sta_gw", s.sta_gw);
        nvs_set_str(h, "sta_mask", s.sta_mask);
        nvs_set_str(h, "ap_pass", s.ap_pass);
        nvs_set_str(h, "cal_at", s.cal_at);
        nvs_set_u8(h, "puck_rest", s.puck_rest);
        nvs_set_u8(h, "motor_free", s.motor_free);
        err = nvs_commit(h);
        nvs_close(h);
    }
    xSemaphoreGive(s_lock);
    return err;
}

bool settings_fresh(void) { return s_fresh; }
