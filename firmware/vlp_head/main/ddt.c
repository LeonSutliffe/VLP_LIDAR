// DDT brushless hub motor (M0602C family) over RS485. Same UART, pins and
// MAX3483 as the MKS stepper driver (mks_init() sets the UART up); only one
// of the two is ever on the bus. Same rules as mks.c: every exchange has a
// hard deadline, resync on the reply's first byte, count errors. Only the
// scan task calls these (through motor.c).
#include <string.h>
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"
#include "ddt_frame.h"
#include "vlp_head.h"

static const char *TAG = "ddt";
#define UART_NUM ((uart_port_t)CONFIG_VLP_MKS_UART_NUM)
#define ID ((uint8_t)CONFIG_VLP_DDT_ID)
#define TIMEOUT_MS 25

static uint32_t s_errors;
uint32_t ddt_error_count(void) { return s_errors; }

// One question, one answer. Replies start with the motor's ID; anything
// before that is skipped, and a frame with a bad CRC is searched for a
// later ID byte before giving up.
static esp_err_t xfer(const uint8_t req[DDT_FRAME_LEN], bool query, ddt_feedback_t *fb, int64_t *t_mid_us,
                      uint32_t *rtt_us)
{
    uart_flush_input(UART_NUM);
    int64_t t0 = esp_timer_get_time();
    int64_t deadline = t0 + TIMEOUT_MS * 1000;
    if (uart_write_bytes(UART_NUM, req, DDT_FRAME_LEN) != DDT_FRAME_LEN) {
        s_errors++;
        return ESP_FAIL;
    }
    uint8_t buf[DDT_FRAME_LEN];
    size_t got = 0;
    esp_err_t err = ESP_ERR_TIMEOUT;
    while (esp_timer_get_time() < deadline) {
        TickType_t ticks = pdMS_TO_TICKS((deadline - esp_timer_get_time()) / 1000);
        if (ticks == 0) ticks = 1;
        int n = uart_read_bytes(UART_NUM, buf + got, DDT_FRAME_LEN - got, ticks);
        if (n <= 0) break;
        got += n;
        // Drop bytes until the buffer starts with our ID.
        size_t skip = 0;
        while (skip < got && buf[skip] != ID) skip++;
        if (skip) {
            memmove(buf, buf + skip, got - skip);
            got -= skip;
        }
        if (got < DDT_FRAME_LEN) continue;
        if (ddt_parse(buf, ID, query, fb) == 0) {
            err = ESP_OK;
            break;
        }
        // Bad CRC: maybe the ID byte was data. Slide by one and keep looking.
        memmove(buf, buf + 1, --got);
        err = ESP_ERR_INVALID_CRC;
    }
    int64_t t1 = esp_timer_get_time();
    if (err != ESP_OK) {
        s_errors++;
        return err;
    }
    if (t_mid_us) *t_mid_us = (t0 + t1) / 2;
    if (rtt_us) *rtt_us = (uint32_t)(t1 - t0);
    return ESP_OK;
}

esp_err_t ddt_drive(int16_t setpoint, uint8_t ramp, bool brake, ddt_feedback_t *fb, int64_t *t_mid_us, uint32_t *rtt_us)
{
    uint8_t req[DDT_FRAME_LEN];
    ddt_build_drive(req, ID, setpoint, ramp, brake ? DDT_BRAKE : 0);
    return xfer(req, false, fb, t_mid_us, rtt_us);
}

esp_err_t ddt_query(ddt_feedback_t *fb)
{
    uint8_t req[DDT_FRAME_LEN];
    ddt_build_query(req, ID);
    return xfer(req, true, fb, NULL, NULL);
}

// Switches the control loop and checks the motor took it (its replies carry
// the mode). Neither document says whether the switch itself is answered,
// so any reply to it is thrown away.
esp_err_t ddt_set_mode(uint8_t mode)
{
    uint8_t req[DDT_FRAME_LEN];
    ddt_build_mode(req, ID, mode);
    ddt_feedback_t fb;
    for (int attempt = 0; attempt < 3; attempt++) {
        uart_flush_input(UART_NUM);
        if (uart_write_bytes(UART_NUM, req, DDT_FRAME_LEN) != DDT_FRAME_LEN) return ESP_FAIL;
        vTaskDelay(pdMS_TO_TICKS(15));
        if (ddt_query(&fb) == ESP_OK && fb.mode == mode) return ESP_OK;
    }
    ESP_LOGW(TAG, "mode %d not taken (motor reports %d)", mode, fb.mode);
    return ESP_FAIL;
}
