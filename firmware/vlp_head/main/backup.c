// Settings backup on the SD card: /sdcard/vlp_settings.json.
// Phone Settings -> SD card -> Settings backup. Lets a wiped or replaced P4
// get every setting back in one tap. Holds the saved settings (WiFi and
// hotspot passwords included: Leon wants a restore to bring back
// everything), the recent projects list, the battery correction and the
// MKS driver's own settings.
// The next scan's name and note, and the calibration counters, are left out:
// they belong to the moment, and the calibration file on the card already
// sets the counters right.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "cJSON.h"
#include "esp_log.h"
#include "nvs.h"
#include "vlp_head.h"

static const char *TAG = "backup";
#define FORMAT_ID "vlp_settings_backup"
#define FORMAT_VERSION 1

static bool s_restored;    // restored (or backed up) since boot
static bool s_offer_checked, s_offer;
static char *s_last;       // settings part of the last backup written (skip unchanged)

// NVS "bk_auto": this board has backed up or restored at least once, so
// it may refresh the card's backup by itself.
static bool auto_on(void)
{
    nvs_handle_t h;
    uint8_t v = 0;
    if (nvs_open("vlp", NVS_READONLY, &h) == ESP_OK) {
        nvs_get_u8(h, "bk_auto", &v);
        nvs_close(h);
    }
    return v != 0;
}

static void set_auto_on(void)
{
    nvs_handle_t h;
    if (nvs_open("vlp", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_u8(h, "bk_auto", 1);
    nvs_commit(h);
    nvs_close(h);
}

static const char *card_err(esp_err_t err)
{
    return err == ESP_ERR_NOT_FOUND ? "No SD card"
         : err == ESP_ERR_INVALID_STATE ? "Not while scanning or formatting" : "Could not write the SD card";
}

static cJSON *read_backup(esp_err_t *err_out)
{
    char *text = NULL;
    size_t len = 0;
    esp_err_t err = rawlog_read_small(RAWLOG_SETTINGS_FILE, &text, &len);
    cJSON *j = NULL;
    if (err == ESP_OK) {
        j = cJSON_ParseWithLength(text, len);
        free(text);
        cJSON *id = j ? cJSON_GetObjectItem(j, "format") : NULL;
        if (!cJSON_IsString(id) || strcmp(id->valuestring, FORMAT_ID) != 0) {
            cJSON_Delete(j);
            j = NULL;
            err = ESP_ERR_INVALID_RESPONSE;
        }
    }
    *err_out = err;
    return j;
}

static void add_driver(cJSON *j, const mks_config_t *m)
{
    cJSON *d = cJSON_AddObjectToObject(j, "driver");
    cJSON_AddNumberToObject(d, "work_mode", m->work_mode);
    cJSON_AddNumberToObject(d, "current_ma", m->current_ma);
    cJSON_AddNumberToObject(d, "hold_pct", m->hold_pct);
    cJSON_AddNumberToObject(d, "microstep", m->microstep);
    cJSON_AddBoolToObject(d, "interpolation", m->interpolation);
    cJSON_AddBoolToObject(d, "overcurrent", m->overcurrent);
}

static esp_err_t write_backup(bool quiet, bool force, char *msg, size_t msg_len)
{
    vlp_settings_t c;
    settings_get(&c);
    cJSON *j = cJSON_CreateObject();
    cJSON_AddStringToObject(j, "format", FORMAT_ID);
    cJSON_AddNumberToObject(j, "version", FORMAT_VERSION);
    cJSON_AddStringToObject(j, "firmware", VLP_FW_VERSION);
    cJSON_AddNumberToObject(j, "saved_at", (double)clock_epoch_s());   // 0 = scanner clock not set
    cJSON *s = cJSON_AddObjectToObject(j, "settings");
    cJSON_AddStringToObject(s, "project", c.project);
    cJSON_AddNumberToObject(s, "rpm", c.rpm);
    cJSON_AddNumberToObject(s, "duration_s", c.duration_s);
    cJSON_AddNumberToObject(s, "direction", c.direction);
    cJSON_AddNumberToObject(s, "acc", c.acc);
    cJSON_AddBoolToObject(s, "puck_rest", c.puck_rest);
    cJSON_AddBoolToObject(s, "motor_free", c.motor_free);
    cJSON_AddStringToObject(s, "wifi_ssid", c.wifi_ssid);
    cJSON_AddStringToObject(s, "wifi_pass", c.wifi_pass);
    cJSON_AddStringToObject(s, "sta_ip", c.sta_ip);
    cJSON_AddStringToObject(s, "sta_gw", c.sta_gw);
    cJSON_AddStringToObject(s, "sta_mask", c.sta_mask);
    cJSON_AddStringToObject(s, "ap_pass", c.ap_pass);
    cJSON_AddNumberToObject(s, "battery_trim", battery_trim());
    // Saving a scan name or note (every Start from the phone) changes none
    // of the above: don't touch the card or the motor driver for that.
    char *same = cJSON_PrintUnformatted(s);
    if (!force && same && s_last && strcmp(same, s_last) == 0) {
        free(same);
        cJSON_Delete(j);
        return ESP_OK;
    }
    cJSON_AddNumberToObject(s, "scan_counter", c.scan_counter);
    char recent[RECENT_PROJECTS_MAX][48];
    int nrec = settings_recent_projects(recent, RECENT_PROJECTS_MAX);
    cJSON *ra = cJSON_AddArrayToObject(s, "recent_projects");
    for (int i = 0; i < nrec; i++) cJSON_AddItemToArray(ra, cJSON_CreateString(recent[i]));

    // Driver settings live in the MKS. If it doesn't answer (unplugged, or
    // busy), keep whatever the last backup had for it.
    mks_config_t m;
    scan_status_t st;
    scan_get_status(&st);   // mks_ok false = no driver on the bus: don't wait for it
    bool have_driver = st.mks_ok && !scan_busy() && scan_driver_read(&m) == ESP_OK;
    if (have_driver) {
        add_driver(j, &m);
    } else {
        esp_err_t e;
        cJSON *old = read_backup(&e);
        cJSON *d = old ? cJSON_DetachItemFromObject(old, "driver") : NULL;
        if (d) cJSON_AddItemToObject(j, "driver", d);
        cJSON_Delete(old);
    }

    char *text = cJSON_Print(j);
    cJSON_Delete(j);
    if (!text) {
        free(same);
        return ESP_ERR_NO_MEM;
    }
    esp_err_t err = rawlog_write_small(RAWLOG_SETTINGS_FILE, text, strlen(text));
    free(text);
    if (err == ESP_OK) {
        free(s_last);
        s_last = same;
        same = NULL;
        if (!quiet) ESP_LOGI(TAG, "settings backed up to the SD card%s", have_driver ? "" : " (motor driver not read)");
        s_offer = false;
        s_offer_checked = true;
    }
    if (msg) {
        if (err == ESP_OK) snprintf(msg, msg_len, "Settings backed up to the SD card%s",
                                    have_driver ? "" : " (motor driver not answering: its settings were not read)");
        else snprintf(msg, msg_len, "%s", card_err(err));
    }
    free(same);
    return err;
}

esp_err_t backup_save(char *msg, size_t msg_len)
{
    esp_err_t err = write_backup(false, true, msg, msg_len);
    if (err == ESP_OK) {
        set_auto_on();
        s_restored = true;
    }
    return err;
}

void backup_auto(bool force)
{
    if (!auto_on() || scan_busy() || !rawlog_sd_ok()) return;
    esp_err_t err = write_backup(true, force, NULL, 0);
    if (err != ESP_OK) ESP_LOGW(TAG, "settings backup not refreshed: %s", esp_err_to_name(err));
}

static void get_str(cJSON *s, const char *k, char *dst, size_t n)
{
    cJSON *v = cJSON_GetObjectItem(s, k);
    if (cJSON_IsString(v)) snprintf(dst, n, "%s", v->valuestring);
}

static bool get_num(cJSON *s, const char *k, double *out)
{
    cJSON *v = cJSON_GetObjectItem(s, k);
    if (!cJSON_IsNumber(v)) return false;
    *out = v->valuedouble;
    return true;
}

static bool get_bool(cJSON *s, const char *k, uint8_t *out)
{
    cJSON *v = cJSON_GetObjectItem(s, k);
    if (!cJSON_IsBool(v)) return false;
    *out = cJSON_IsTrue(v) ? 1 : 0;
    return true;
}

esp_err_t backup_restore(char *msg, size_t msg_len, bool *restart)
{
    *restart = false;
    if (scan_busy()) {
        snprintf(msg, msg_len, "Not while scanning");
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t err;
    cJSON *j = read_backup(&err);
    if (!j) {
        snprintf(msg, msg_len, "%s", err == ESP_ERR_NOT_FOUND ? (rawlog_sd_ok() ? "No settings backup on this card" : "No SD card")
                                   : err == ESP_ERR_INVALID_STATE ? "Not while scanning or formatting"
                                   : "The backup on the card can't be read");
        return err == ESP_OK ? ESP_FAIL : err;
    }
    cJSON *s = cJSON_GetObjectItem(j, "settings");
    if (!cJSON_IsObject(s)) {
        cJSON_Delete(j);
        snprintf(msg, msg_len, "The backup on the card has no settings in it");
        return ESP_ERR_INVALID_RESPONSE;
    }

    vlp_settings_t c, old;
    settings_get(&c);
    old = c;
    double d;
    get_str(s, "project", c.project, sizeof(c.project));
    if (get_num(s, "rpm", &d) && d >= 0.125 && d <= 20) c.rpm = (float)d;
    if (get_num(s, "duration_s", &d) && d >= SCAN_MIN_S && d <= SCAN_MAX_S) c.duration_s = (uint32_t)d;
    if (get_num(s, "direction", &d)) c.direction = d ? 1 : 0;
    if (get_num(s, "acc", &d) && d >= 0 && d <= 255) c.acc = (uint8_t)d;
    get_bool(s, "puck_rest", &c.puck_rest);
    get_bool(s, "motor_free", &c.motor_free);
    // Never go backwards: scan numbers must stay unique.
    if (get_num(s, "scan_counter", &d) && d > c.scan_counter && d < 1e9) c.scan_counter = (uint32_t)d;
    get_str(s, "wifi_ssid", c.wifi_ssid, sizeof(c.wifi_ssid));
    get_str(s, "wifi_pass", c.wifi_pass, sizeof(c.wifi_pass));
    get_str(s, "sta_ip", c.sta_ip, sizeof(c.sta_ip));
    get_str(s, "sta_gw", c.sta_gw, sizeof(c.sta_gw));
    get_str(s, "sta_mask", c.sta_mask, sizeof(c.sta_mask));
    char ap[sizeof(c.ap_pass)] = "";
    get_str(s, "ap_pass", ap, sizeof(ap));
    if (strlen(ap) >= 8) memcpy(c.ap_pass, ap, sizeof(ap));
    err = settings_set(&c);
    if (err != ESP_OK) {
        cJSON_Delete(j);
        snprintf(msg, msg_len, "Could not save the restored settings (%s)", esp_err_to_name(err));
        return err;
    }
    if (get_num(s, "battery_trim", &d) && d > 0) battery_set_trim((uint32_t)d);
    // Recent projects, oldest first so the newest ends up at the top.
    cJSON *ra = cJSON_GetObjectItem(s, "recent_projects");
    for (int i = cJSON_GetArraySize(ra) - 1; cJSON_IsArray(ra) && i >= 0; i--) {
        cJSON *p = cJSON_GetArrayItem(ra, i);
        if (cJSON_IsString(p)) settings_note_project(p->valuestring);
    }

    // Motor driver: written only where it differs, so an unchanged MKS isn't
    // touched. A missing or silent driver doesn't stop the rest.
    const char *drv_note = "";
    cJSON *dj = cJSON_GetObjectItem(j, "driver");
    mks_config_t m;
    if (cJSON_IsObject(dj)) {
        esp_err_t rerr = scan_driver_read(&m);
        if (rerr == ESP_ERR_NOT_SUPPORTED) {
            drv_note = "";   // brushless motor: the stepper driver's saved settings don't apply
        } else if (rerr != ESP_OK) {
            drv_note = " Motor driver not answering: its settings were not restored.";
        } else {
            mks_config_t want = m;
            if (get_num(dj, "work_mode", &d)) want.work_mode = (int)d;
            if (get_num(dj, "current_ma", &d)) want.current_ma = (int)d;
            if (get_num(dj, "hold_pct", &d)) want.hold_pct = (int)d;
            if (get_num(dj, "microstep", &d)) want.microstep = (int)d;
            uint8_t b;
            if (get_bool(dj, "interpolation", &b)) want.interpolation = b;
            if (get_bool(dj, "overcurrent", &b)) want.overcurrent = b;
            if (memcmp(&want, &m, sizeof(m)) != 0) {
                char dmsg[160];
                drv_note = scan_driver_write(&want, dmsg, sizeof(dmsg)) == ESP_OK
                               ? " Motor driver settings restored."
                               : " Motor driver settings could not be restored.";
            }
        }
    }
    cJSON_Delete(j);

    *restart = strcmp(old.wifi_ssid, c.wifi_ssid) || strcmp(old.wifi_pass, c.wifi_pass) ||
               strcmp(old.sta_ip, c.sta_ip) || strcmp(old.sta_gw, c.sta_gw) ||
               strcmp(old.sta_mask, c.sta_mask) || strcmp(old.ap_pass, c.ap_pass);
    set_auto_on();
    s_restored = true;
    s_offer = false;
    s_offer_checked = true;
    snprintf(msg, msg_len, "Settings restored.%s%s", drv_note,
             *restart ? " Restarting the scanner to use the restored WiFi settings..." : "");
    ESP_LOGI(TAG, "settings restored from the SD card%s", *restart ? "; restarting for WiFi" : "");
    return ESP_OK;
}

esp_err_t backup_info(cJSON *out)
{
    esp_err_t err;
    cJSON *j = read_backup(&err);
    cJSON_AddBoolToObject(out, "exists", j != NULL);
    cJSON_AddBoolToObject(out, "auto", auto_on());
    if (!j) {
        cJSON_AddStringToObject(out, "message", err == ESP_ERR_NOT_FOUND ? (rawlog_sd_ok() ? "No settings backup on this card" : "No SD card")
                                              : err == ESP_ERR_INVALID_STATE ? "Card busy (scanning or formatting)"
                                              : "The backup on the card can't be read");
        return err;
    }
    cJSON *v = cJSON_GetObjectItem(j, "saved_at");
    cJSON_AddNumberToObject(out, "saved_at", cJSON_IsNumber(v) ? v->valuedouble : 0);
    cJSON *s = cJSON_GetObjectItem(j, "settings");
    cJSON *p = s ? cJSON_GetObjectItem(s, "project") : NULL;
    cJSON *w = s ? cJSON_GetObjectItem(s, "wifi_ssid") : NULL;
    cJSON_AddStringToObject(out, "project", cJSON_IsString(p) ? p->valuestring : "");
    cJSON_AddStringToObject(out, "wifi_ssid", cJSON_IsString(w) ? w->valuestring : "");
    cJSON_AddBoolToObject(out, "has_driver", cJSON_IsObject(cJSON_GetObjectItem(j, "driver")));
    cJSON_Delete(j);
    return ESP_OK;
}

// A fresh board (nothing in NVS at boot) that finds a backup on its card
// offers a restore on the phone page. Checked once, when the card is idle.
bool backup_offer(void)
{
    if (s_restored || !settings_fresh()) return false;
    if (!s_offer_checked && rawlog_sd_ok() && !scan_busy()) {
        esp_err_t err;
        cJSON *j = read_backup(&err);
        if (err != ESP_ERR_INVALID_STATE) s_offer_checked = true;
        s_offer = j != NULL;
        cJSON_Delete(j);
    }
    return s_offer;
}
