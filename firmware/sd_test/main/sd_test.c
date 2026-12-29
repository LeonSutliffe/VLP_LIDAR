// Bare SD card test for the ESP32-P4-NANO: no WiFi (no esp_hosted on the
// other SDMMC slot), nothing else running. Mounts the card the way
// Waveshare's BSP does, lists the root folder and writes a test file.
// Flash it, read the log, then flash vlp_head again.
#include <dirent.h>
#include <stdio.h>
#include "driver/gpio.h"
#include "driver/sdmmc_host.h"
#include "esp_log.h"
#include "esp_vfs_fat.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sd_pwr_ctrl_by_on_chip_ldo.h"
#include "sdmmc_cmd.h"

static const char *TAG = "sd_test";

static esp_err_t try_mount(sd_pwr_ctrl_handle_t pwr, int freq, int width, bool pullups, sdmmc_card_t **card)
{
    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.slot = SDMMC_HOST_SLOT_0;
    host.max_freq_khz = freq;
    host.pwr_ctrl_handle = pwr;
    sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();
    slot.width = width;
    if (pullups) slot.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;
    esp_vfs_fat_sdmmc_mount_config_t m = {.format_if_mount_failed = false, .max_files = 4,
                                          .allocation_unit_size = 32 * 1024};
    return esp_vfs_fat_sdmmc_mount("/sdcard", &host, &slot, &m, card);
}

static void power(int level, int settle_ms)
{
    gpio_set_direction(45, GPIO_MODE_INPUT_OUTPUT);
    gpio_set_level(45, level);
    vTaskDelay(pdMS_TO_TICKS(settle_ms));
}

void app_main(void)
{
    ESP_LOGI(TAG, "bare SD test v2, no WiFi");
    esp_log_level_set("sdmmc_cmd", ESP_LOG_VERBOSE);
    esp_log_level_set("sdmmc_common", ESP_LOG_DEBUG);
    esp_log_level_set("sdmmc_init", ESP_LOG_DEBUG);
    esp_log_level_set("sdmmc_sd", ESP_LOG_DEBUG);

    sd_pwr_ctrl_ldo_config_t ldo = {.ldo_chan_id = 4};
    sd_pwr_ctrl_handle_t pwr = NULL;
    esp_err_t err = sd_pwr_ctrl_new_on_chip_ldo(&ldo, &pwr);
    ESP_LOGI(TAG, "LDO4: %s", esp_err_to_name(err));

    static const struct { int gpio45, settle_ms; bool use_ldo; const char *name; } tries[] = {
        {0, 300, true, "GPIO45 low, LDO4, 400 kHz 1-bit"},
        {1, 300, true, "GPIO45 high, LDO4, 400 kHz 1-bit"},
        {1, 1500, true, "GPIO45 high, 1.5 s settle, LDO4, 400 kHz 1-bit"},
        {1, 300, false, "GPIO45 high, no LDO control, 400 kHz 1-bit"},
        {0, 300, false, "GPIO45 low, no LDO control, 400 kHz 1-bit"},
    };
    sdmmc_card_t *card = NULL;
    int ok = -1;
    for (int i = 0; i < 5 && ok < 0; i++) {
        power(!tries[i].gpio45, 200);   // power-cycle: other level first
        power(tries[i].gpio45, tries[i].settle_ms);
        ESP_LOGI(TAG, "=== try %d: %s", i + 1, tries[i].name);
        err = try_mount(tries[i].use_ldo ? pwr : NULL, SDMMC_FREQ_PROBING, 1, true, &card);
        ESP_LOGI(TAG, "=== try %d (%s): %s", i + 1, tries[i].name, esp_err_to_name(err));
        if (err == ESP_OK) ok = i;
    }
    if (ok >= 0) {
        sdmmc_card_print_info(stdout, card);
        DIR *d = opendir("/sdcard");
        struct dirent *e;
        while (d && (e = readdir(d))) ESP_LOGI(TAG, "  /%s", e->d_name);
        if (d) closedir(d);
        ESP_LOGI(TAG, "RESULT: SD WORKS with %s", tries[ok].name);
    } else {
        ESP_LOGE(TAG, "RESULT: SD FAILS in every try");
    }
    // Hold each GPIO45 level for 60 s so the card's VDD pin can be measured.
    while (1) {
        power(0, 0);
        ESP_LOGI(TAG, "NOW GPIO45 LOW for 60 s (measure card pin 4)");
        vTaskDelay(pdMS_TO_TICKS(60000));
        power(1, 0);
        ESP_LOGI(TAG, "NOW GPIO45 HIGH for 60 s (measure card pin 4)");
        vTaskDelay(pdMS_TO_TICKS(60000));
    }
}
