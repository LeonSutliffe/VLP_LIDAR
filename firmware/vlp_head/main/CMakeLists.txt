idf_component_register(
    SRCS "main.c" "mks.c" "ddt.c" "mt6835.c" "motor.c" "vlp_rx.c" "rawlog.c" "scan.c" "settings.c" "io.c" "webui.c" "captive.c" "ota.c" "puck.c" "backup.c"
    INCLUDE_DIRS "."
    EMBED_TXTFILES "index.html"
    EMBED_FILES "calib.js"
                "../../../branding/vlp_logo.svg" "../../../branding/vlp_icon.svg"
                "../../../branding/export/vlp_icon_256.png"
    REQUIRES esp_driver_uart esp_driver_spi esp_driver_gpio esp_driver_ledc esp_adc esp_eth esp_netif esp_event esp_timer
             esp_http_server esp_http_client esp_wifi nvs_flash app_update esp_app_format fatfs sdmmc esp_driver_sdmmc esp_ringbuf json lwip vfs
)
