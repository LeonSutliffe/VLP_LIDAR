// VLP_LIDAR head firmware for the ESP32-P4-NANO.
// See docs/esp32p4/ARCHITECTURE.md. Start order: settings, then anything a
// scan needs (SD, Ethernet, motor), then the indicator/button, then WiFi
// last so a WiFi problem can't stop the scanner from working.
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "vlp_head.h"

static const char *TAG = "main";

static void step(const char *what, esp_err_t err)
{
    if (err == ESP_OK) ESP_LOGI(TAG, "%s: ok", what);
    else ESP_LOGE(TAG, "%s: %s", what, esp_err_to_name(err));
}

void app_main(void)
{
    ESP_LOGI(TAG, "VLP_LIDAR head firmware %s", VLP_FW_VERSION);
    ota_boot_check();
    step("settings", settings_init());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    step("SD card", rawlog_init());
    step("Ethernet / VLP-16", vlp_rx_init());
    puck_rest_init();
    step("motor driver", scan_init());
    step("button / indicator / battery", io_init());
    esp_err_t web = webui_init();
    step("WiFi / phone page", web);
    ota_startup_done(web == ESP_OK);
}
