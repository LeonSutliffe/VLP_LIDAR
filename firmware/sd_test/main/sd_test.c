// Bare SD card test v3 for the ESP32-P4-NANO: no WiFi, nothing else running.
// v2 showed the card answers CMD0/CMD8/ACMD41 but never reports "powered
// up". v3 varies the SD IO supply (on-chip LDO 4) and the GPIO45 power
// switch, starting with a cold attempt that touches neither, and times how
// long the card keeps answering. Flash it, read the log, then flash vlp_head.
#include <dirent.h>
#include <stdio.h>
#include "driver/gpio.h"
#include "driver/sdmmc_host.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_vfs_fat.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sd_pwr_ctrl_by_on_chip_ldo.h"
#include "sdmmc_cmd.h"

static const char *TAG = "sd_test";
static sd_pwr_ctrl_handle_t s_pwr;

typedef struct {
    int gpio45;      // -1 = never touched, 0 = low, 1 = high
    int ldo_mv;      // 0 = don't create/use LDO 4
    const char *name;
} try_t;

static const try_t TRIES[] = {
    {-1, 0, "cold: GPIO45 untouched, no LDO control"},
    {-1, 3300, "GPIO45 untouched, LDO4 3.3 V (Waveshare BSP way)"},
    {0, 3300, "GPIO45 low, LDO4 3.3 V"},
    {0, 3000, "GPIO45 low, LDO4 3.0 V"},
    {0, 2700, "GPIO45 low, LDO4 2.7 V"},
    {1, 3300, "GPIO45 high, LDO4 3.3 V"},
    {1, 2700, "GPIO45 high, LDO4 2.7 V"},
};

static esp_err_t run(const try_t *t, sdmmc_card_t **card)
{
    if (t->gpio45 >= 0) {
        gpio_set_direction(45, GPIO_MODE_INPUT_OUTPUT);
        gpio_set_level(45, t->gpio45);
        vTaskDelay(pdMS_TO_TICKS(300));
    }
    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.slot = SDMMC_HOST_SLOT_0;
    host.max_freq_khz = SDMMC_FREQ_PROBING;
    if (t->ldo_mv) {
        if (!s_pwr) {
            sd_pwr_ctrl_ldo_config_t ldo = {.ldo_chan_id = 4};
            esp_err_t e = sd_pwr_ctrl_new_on_chip_ldo(&ldo, &s_pwr);
            ESP_LOGI(TAG, "LDO4 create: %s", esp_err_to_name(e));
        }
        if (s_pwr) {
            esp_err_t e = sd_pwr_ctrl_set_io_voltage(s_pwr, t->ldo_mv);
            ESP_LOGI(TAG, "LDO4 set %d mV: %s", t->ldo_mv, esp_err_to_name(e));
            vTaskDelay(pdMS_TO_TICKS(100));
        }
        host.pwr_ctrl_handle = s_pwr;
        host.io_voltage = t->ldo_mv / 1000.0f;
    }
    sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();
    slot.width = 1;
    slot.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;
    esp_vfs_fat_sdmmc_mount_config_t m = {.format_if_mount_failed = false, .max_files = 4,
                                          .allocation_unit_size = 32 * 1024};
    return esp_vfs_fat_sdmmc_mount("/sdcard", &host, &slot, &m, card);
}

void app_main(void)
{
    ESP_LOGI(TAG, "bare SD test v3, no WiFi; GPIO45 at boot = %d", gpio_get_level(45));
    esp_log_level_set("sdmmc_common", ESP_LOG_DEBUG);
    sdmmc_card_t *card = NULL;
    int n = sizeof TRIES / sizeof TRIES[0], ok = -1;
    for (int i = 0; i < n && ok < 0; i++) {
        ESP_LOGI(TAG, "=== try %d/%d: %s", i + 1, n, TRIES[i].name);
        int64_t t0 = esp_timer_get_time();
        esp_err_t err = run(&TRIES[i], &card);
        ESP_LOGI(TAG, "=== try %d: %s after %d ms (about 30 ms = card went silent, about 10 s = card answered but never got ready)",
                 i + 1, esp_err_to_name(err), (int)((esp_timer_get_time() - t0) / 1000));
        if (err == ESP_OK) ok = i;
        else if (err == ESP_FAIL) { ESP_LOGE(TAG, "card talks but has no FAT32 filesystem"); break; }
    }
    if (ok >= 0) {
        sdmmc_card_print_info(stdout, card);
        DIR *d = opendir("/sdcard");
        struct dirent *e;
        while (d && (e = readdir(d))) ESP_LOGI(TAG, "  /%s", e->d_name);
        if (d) closedir(d);
        ESP_LOGI(TAG, "RESULT: SD WORKS with: %s", TRIES[ok].name);
    } else {
        ESP_LOGE(TAG, "RESULT: SD FAILS in every try");
    }
    while (1) vTaskDelay(pdMS_TO_TICKS(1000));
}
