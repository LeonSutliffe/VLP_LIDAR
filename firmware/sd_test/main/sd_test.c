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

void app_main(void)
{
    ESP_LOGI(TAG, "bare SD test, no WiFi");
    gpio_set_direction(45, GPIO_MODE_OUTPUT);
    gpio_set_level(45, 0);   // SD VDD on (P-MOSFET)
    vTaskDelay(pdMS_TO_TICKS(100));

    sd_pwr_ctrl_ldo_config_t ldo = {.ldo_chan_id = 4};
    sd_pwr_ctrl_handle_t pwr = NULL;
    esp_err_t err = sd_pwr_ctrl_new_on_chip_ldo(&ldo, &pwr);
    ESP_LOGI(TAG, "LDO4: %s", esp_err_to_name(err));

    static const struct { int freq, width; bool pu; const char *name; } tries[] = {
        {SDMMC_FREQ_HIGHSPEED, 4, true, "4-bit 40 MHz pull-ups"},
        {SDMMC_FREQ_DEFAULT, 1, true, "1-bit 20 MHz pull-ups"},
        {SDMMC_FREQ_PROBING, 1, true, "1-bit 400 kHz pull-ups"},
    };
    sdmmc_card_t *card = NULL;
    for (int i = 0; i < 3; i++) {
        err = try_mount(pwr, tries[i].freq, tries[i].width, tries[i].pu, &card);
        ESP_LOGI(TAG, "try %d (%s): %s", i + 1, tries[i].name, esp_err_to_name(err));
        if (err == ESP_OK) break;
        vTaskDelay(pdMS_TO_TICKS(200));
    }
    if (err == ESP_OK) {
        sdmmc_card_print_info(stdout, card);
        DIR *d = opendir("/sdcard");
        struct dirent *e;
        while (d && (e = readdir(d))) ESP_LOGI(TAG, "  /%s", e->d_name);
        if (d) closedir(d);
        FILE *f = fopen("/sdcard/sdtest.txt", "w");
        ESP_LOGI(TAG, "write test file: %s", f ? "ok" : "FAILED");
        if (f) { fputs("VLP SD test ok\n", f); fclose(f); }
        ESP_LOGI(TAG, "RESULT: SD WORKS WITHOUT WIFI");
    } else {
        ESP_LOGE(TAG, "RESULT: SD FAILS EVEN WITHOUT WIFI");
    }
    while (1) vTaskDelay(pdMS_TO_TICKS(1000));
}
