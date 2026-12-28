// Firmware updates over WiFi. The flash has two app slots (partitions.csv):
// an upload goes into the slot that is not running, is checked, and becomes
// the one to boot. The bootloader starts it once on trial; if it crashes or
// never gets the phone page up, the next restart goes back to the old one.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_app_desc.h"
#include "esp_app_format.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "vlp_head.h"

static const char *TAG = "ota";

#define OTA_BUF (8 * 1024)
#define TRIAL_OK_AFTER_US (20 * 1000000LL)   // up this long with WiFi working = keep it
#define TRIAL_FAIL_RESTART_US (10 * 1000000LL)

static bool s_trial;                 // this boot is a new firmware's trial run
static char s_notice[128];

static void mark_good(void *arg)
{
    if (esp_ota_mark_app_valid_cancel_rollback() == ESP_OK) {
        s_trial = false;
        ESP_LOGI(TAG, "new firmware started fine; keeping it");
    }
}

static void restart_cb(void *arg)
{
    ESP_LOGW(TAG, "restarting");
    esp_restart();
}

static void after(int64_t us, void (*cb)(void *), const char *name)
{
    esp_timer_handle_t t;
    const esp_timer_create_args_t a = {.callback = cb, .name = name};
    if (esp_timer_create(&a, &t) == ESP_OK) esp_timer_start_once(t, us);
}

const char *ota_build(void) { return esp_app_get_description()->version; }
const char *ota_notice(void) { return s_notice; }
bool ota_trial(void) { return s_trial; }

void ota_boot_check(void)
{
    const esp_partition_t *run = esp_ota_get_running_partition();
    esp_ota_img_states_t st;
    if (run && esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY) s_trial = true;
    ESP_LOGI(TAG, "running %s from %s%s", ota_build(), run ? run->label : "?", s_trial ? " (trial run after update)" : "");
    if (!esp_ota_get_next_update_partition(NULL)) {
        snprintf(s_notice, sizeof(s_notice), "WiFi updates need one USB flash of this firmware first");
        return;
    }
    // An update that failed its trial stays marked invalid until the next
    // update overwrites it, so this note shows until then.
    const esp_partition_t *bad = esp_ota_get_last_invalid_partition();
    esp_app_desc_t d;
    if (bad && esp_ota_get_partition_description(bad, &d) == ESP_OK)
        snprintf(s_notice, sizeof(s_notice), "Update to %.32s did not start, so the scanner went back to this one",
                 d.version);
}

void ota_startup_done(bool web_ok)
{
    if (!s_trial) return;
    if (web_ok) {
        after(TRIAL_OK_AFTER_US, mark_good, "ota_good");
    } else {
        // Without WiFi no further update could fix it, so give up on it.
        ESP_LOGE(TAG, "new firmware could not start WiFi; going back to the old one");
        after(TRIAL_FAIL_RESTART_US, restart_cb, "ota_back");
    }
}

static int recv_full(httpd_req_t *r, uint8_t *buf, size_t want)
{
    size_t have = 0;
    int timeouts = 0;
    while (have < want) {
        int k = httpd_req_recv(r, (char *)buf + have, want - have);
        if (k == HTTPD_SOCK_ERR_TIMEOUT && ++timeouts < 6) continue;
        if (k <= 0) return -1;
        have += k;
        timeouts = 0;
    }
    return (int)have;
}

esp_err_t ota_receive(httpd_req_t *r, char *msg, size_t n)
{
    static volatile bool s_busy;
    const esp_partition_t *part = esp_ota_get_next_update_partition(NULL);
    if (!part) {
        snprintf(msg, n, "This scanner still has the old flash layout: flash it once over USB first");
        return ESP_ERR_NOT_SUPPORTED;
    }
    if (s_trial) {
        snprintf(msg, n, "The last update is still on trial; try again in a few seconds");
        return ESP_ERR_INVALID_STATE;
    }
    size_t len = r->content_len;
    const size_t hdr = sizeof(esp_image_header_t) + sizeof(esp_image_segment_header_t) + sizeof(esp_app_desc_t);
    if (len < hdr || len > part->size) {
        snprintf(msg, n, "Not a scanner firmware file (wrong size)");
        return ESP_ERR_INVALID_SIZE;
    }
    if (s_busy) {
        snprintf(msg, n, "An update is already running");
        return ESP_ERR_INVALID_STATE;
    }
    s_busy = true;
    // No scan may start from here on (button or phone), and none may be running.
    scan_hold(true);
    vTaskDelay(pdMS_TO_TICKS(100));
    if (scan_busy() || rawlog_active()) {
        scan_hold(false);
        s_busy = false;
        snprintf(msg, n, "Not while scanning");
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err = ESP_OK;
    esp_ota_handle_t h = 0;
    bool begun = false;
    char ver[33] = "";
    uint8_t *buf = malloc(OTA_BUF);
    if (!buf) {
        err = ESP_ERR_NO_MEM;
        snprintf(msg, n, "Out of memory");
        goto out;
    }
    size_t got = 0;
    int64_t t0 = esp_timer_get_time();
    while (got < len) {
        size_t want = len - got < OTA_BUF ? len - got : OTA_BUF;
        if (recv_full(r, buf, want) < 0) {
            err = ESP_FAIL;
            snprintf(msg, n, "Upload cut off after %u of %u KB", (unsigned)(got / 1024), (unsigned)(len / 1024));
            goto out;
        }
        if (got == 0) {
            // Refuse anything that isn't this project's app image (a
            // bootloader, the C6 WiFi firmware, some other project...).
            const esp_image_header_t *ih = (const void *)buf;
            const esp_app_desc_t *d = (const void *)(buf + sizeof(esp_image_header_t) + sizeof(esp_image_segment_header_t));
            if (ih->magic != ESP_IMAGE_HEADER_MAGIC || d->magic_word != ESP_APP_DESC_MAGIC_WORD ||
                strncmp(d->project_name, esp_app_get_description()->project_name, sizeof(d->project_name)) != 0) {
                err = ESP_ERR_INVALID_VERSION;
                snprintf(msg, n, "Not a VLP_LIDAR scanner firmware (use build/vlp_head.bin)");
                goto out;
            }
            if (ih->chip_id != CONFIG_IDF_FIRMWARE_CHIP_ID) {
                err = ESP_ERR_INVALID_VERSION;
                snprintf(msg, n, "Firmware is built for a different chip");
                goto out;
            }
            snprintf(ver, sizeof(ver), "%.32s", d->version);
            ESP_LOGI(TAG, "receiving %s (%u KB) into %s", ver, (unsigned)(len / 1024), part->label);
            if ((err = esp_ota_begin(part, len, &h)) != ESP_OK) {
                snprintf(msg, n, "Could not prepare the flash (%s)", esp_err_to_name(err));
                goto out;
            }
            begun = true;
        }
        if ((err = esp_ota_write(h, buf, want)) != ESP_OK) {
            snprintf(msg, n, "Flash write failed (%s)", esp_err_to_name(err));
            goto out;
        }
        got += want;
    }
    begun = false;
    if ((err = esp_ota_end(h)) != ESP_OK) {
        snprintf(msg, n, err == ESP_ERR_OTA_VALIDATE_FAILED ? "The file is damaged or incomplete; nothing changed"
                                                            : "Could not finish the update; nothing changed");
        goto out;
    }
    if ((err = esp_ota_set_boot_partition(part)) != ESP_OK) {
        snprintf(msg, n, "Could not switch to the new firmware (%s)", esp_err_to_name(err));
        goto out;
    }
    ESP_LOGI(TAG, "%s installed in %.1f s; restarting", ver, (esp_timer_get_time() - t0) / 1e6);
    snprintf(msg, n, "Installed %s. Restarting...", ver);
    after(1500 * 1000, restart_cb, "ota_restart");   // time for the reply to get out

out:
    if (begun) esp_ota_abort(h);
    free(buf);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "update refused: %s", msg);
        scan_hold(false);
        s_busy = false;
    }
    return err;
}
