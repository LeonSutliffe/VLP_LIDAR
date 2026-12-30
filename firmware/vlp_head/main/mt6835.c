// MT6835 head encoder on SPI (pins in menuconfig, VLP_LIDAR -> Head encoder).
// The chip sits on the turning head and its magnet on the fixed shaft (or the
// other way round); either way it measures the head's angle on the base to
// 21 bits, ±0.07° after its own self-calibration. Only the scan task calls
// these (no lock).
#include <string.h>
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"
#include "mt6835_frame.h"
#include "vlp_head.h"

static const char *TAG = "mt6835";

static spi_device_handle_t s_dev;
static bool s_bus_ok;
// Which CRC start value the chip uses: -1 not known yet, else 0x00 or 0xFF.
// 0x100 = neither ever matched although the data looks alive: CRC not checked.
static int s_crc_init = -1;
static uint32_t s_crc_misses;
static uint32_t s_errors;

esp_err_t mt6835_init(void)
{
    if (CONFIG_VLP_ENC_CS_GPIO < 0) return ESP_ERR_NOT_SUPPORTED;
    if (CONFIG_VLP_ENC_CAL_EN_GPIO >= 0) {
        // Low before anything else, so self-calibration can't start by accident
        // (a 10k pull-down holds it low while the P4 boots).
        gpio_config_t g = {.pin_bit_mask = 1ULL << CONFIG_VLP_ENC_CAL_EN_GPIO, .mode = GPIO_MODE_OUTPUT};
        gpio_config(&g);
        gpio_set_level(CONFIG_VLP_ENC_CAL_EN_GPIO, 0);
    }
    spi_bus_config_t bus = {
        .mosi_io_num = CONFIG_VLP_ENC_MOSI_GPIO,
        .miso_io_num = CONFIG_VLP_ENC_MISO_GPIO,
        .sclk_io_num = CONFIG_VLP_ENC_SCK_GPIO,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 16,
    };
    esp_err_t err = spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_DISABLED);
    if (err != ESP_OK) return err;
    spi_device_interface_config_t dev = {
        .mode = 3,
        .clock_speed_hz = CONFIG_VLP_ENC_SPI_KHZ * 1000,
        .spics_io_num = CONFIG_VLP_ENC_CS_GPIO,
        .queue_size = 1,
        .cs_ena_pretrans = 1,
        .cs_ena_posttrans = 1,
    };
    err = spi_bus_add_device(SPI2_HOST, &dev, &s_dev);
    if (err != ESP_OK) return err;
    // MISO floats when nothing drives it; a pull-up makes "no chip" read 0xFF.
    gpio_set_pull_mode(CONFIG_VLP_ENC_MISO_GPIO, GPIO_PULLUP_ONLY);
    s_bus_ok = true;
    ESP_LOGI(TAG, "SPI SCK=%d MOSI=%d MISO=%d CS=%d CAL_EN=%d @%d kHz", CONFIG_VLP_ENC_SCK_GPIO,
             CONFIG_VLP_ENC_MOSI_GPIO, CONFIG_VLP_ENC_MISO_GPIO, CONFIG_VLP_ENC_CS_GPIO,
             CONFIG_VLP_ENC_CAL_EN_GPIO, CONFIG_VLP_ENC_SPI_KHZ);
    return ESP_OK;
}

uint32_t mt6835_error_count(void) { return s_errors; }
bool mt6835_crc_checked(void) { return s_crc_init == 0x00 || s_crc_init == 0xFF; }

static esp_err_t xfer(const uint8_t *tx, uint8_t *rx, size_t n)
{
    if (!s_bus_ok) return ESP_ERR_INVALID_STATE;
    spi_transaction_t t = {.length = n * 8, .tx_buffer = tx, .rx_buffer = rx};
    return spi_device_polling_transmit(s_dev, &t);
}

esp_err_t mt6835_read(uint32_t *angle, uint8_t *status, int64_t *t_us, uint32_t *dur_us)
{
    uint8_t tx[6] = {0}, rx[6] = {0};
    mt6835_cmd(tx, MT6835_CMD_BURST, MT6835_REG_ANGLE, 0);
    int64_t t0 = esp_timer_get_time();
    esp_err_t err = xfer(tx, rx, 6);   // 2 command bytes, then 0x003..0x006
    int64_t t1 = esp_timer_get_time();
    if (err != ESP_OK) {
        s_errors++;
        return err;
    }
    const uint8_t *d = rx + 2;
    bool dead = (d[0] == 0xFF && d[1] == 0xFF && d[2] == 0xFF && d[3] == 0xFF) ||
                (d[0] == 0 && d[1] == 0 && d[2] == 0 && d[3] == 0);
    if (dead) {
        s_errors++;
        return ESP_ERR_NOT_FOUND;
    }
    bool ok;
    if (s_crc_init == 0x100) {
        ok = true;
    } else if (s_crc_init >= 0) {
        ok = mt6835_crc_ok(d, (uint8_t)s_crc_init);
    } else if (mt6835_crc_ok(d, 0x00)) {
        s_crc_init = 0x00;
        ok = true;
        ESP_LOGI(TAG, "CRC start value 0x00");
    } else if (mt6835_crc_ok(d, 0xFF)) {
        s_crc_init = 0xFF;
        ok = true;
        ESP_LOGI(TAG, "CRC start value 0xFF");
    } else {
        ok = false;
        if (++s_crc_misses >= 200) {
            // Data is alive but no CRC rule fits: read without the check and
            // say so on the phone (status encoder_crc false).
            s_crc_init = 0x100;
            ESP_LOGW(TAG, "CRC never matched: reading without it");
        }
    }
    if (!ok) {
        s_errors++;
        return ESP_ERR_INVALID_CRC;
    }
    *angle = mt6835_angle(d);
    if (status) *status = mt6835_status(d);
    // The chip latches the angle when CS goes low, right at the start.
    if (t_us) *t_us = t0;
    if (dur_us) *dur_us = (uint32_t)(t1 - t0);
    return ESP_OK;
}

esp_err_t mt6835_read_reg(uint16_t addr, uint8_t *val)
{
    uint8_t tx[3], rx[3] = {0};
    mt6835_cmd(tx, MT6835_CMD_READ, addr, 0);
    esp_err_t err = xfer(tx, rx, 3);
    if (err == ESP_OK) *val = rx[2];
    return err;
}

esp_err_t mt6835_write_reg(uint16_t addr, uint8_t val)
{
    uint8_t tx[3], rx[3];
    mt6835_cmd(tx, MT6835_CMD_WRITE, addr, val);
    esp_err_t err = xfer(tx, rx, 3);
    if (err != ESP_OK) return err;
    uint8_t back = 0;
    err = mt6835_read_reg(addr, &back);
    return err == ESP_OK && back != val ? ESP_FAIL : err;
}

int mt6835_cal_state(void)
{
    uint8_t v;
    if (mt6835_read_reg(MT6835_REG_CALSTAT, &v) != ESP_OK) return -1;
    return v >> 6;
}

esp_err_t mt6835_set_autocal_rpm(float rpm)
{
    int band = mt6835_autocal_band(rpm);
    if (band < 0) return ESP_ERR_INVALID_ARG;
    uint8_t v;
    esp_err_t err = mt6835_read_reg(MT6835_REG_AUTOCAL, &v);
    if (err != ESP_OK) return err;
    v = (uint8_t)((v & 0x8F) | (band << 4));
    return mt6835_write_reg(MT6835_REG_AUTOCAL, v);
}

void mt6835_cal_enable(bool on)
{
    if (CONFIG_VLP_ENC_CAL_EN_GPIO >= 0) gpio_set_level(CONFIG_VLP_ENC_CAL_EN_GPIO, on ? 1 : 0);
}

// Copies every register (calibration result included) into the chip's EEPROM.
// Takes a moment; the chip must stay powered.
esp_err_t mt6835_program_eeprom(void)
{
    uint8_t tx[3], rx[3] = {0};
    mt6835_cmd(tx, MT6835_CMD_PROG, 0, 0);
    esp_err_t err = xfer(tx, rx, 3);
    if (err != ESP_OK) return err;
    vTaskDelay(pdMS_TO_TICKS(1000));
    ESP_LOGI(TAG, "EEPROM program answered 0x%02x", rx[2]);
    return rx[2] == MT6835_ACK ? ESP_OK : ESP_FAIL;
}
