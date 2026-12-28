// MKS SERVO42D driver over RS485 (UART in hardware half-duplex mode).
// Lessons from the Pi version (mks_driver.py): every exchange has a hard
// deadline, never wait forever; resync on the uplink header byte; count
// errors instead of blocking. Only the scan task calls these.
#include <string.h>
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "sdkconfig.h"
#include "mks_frame.h"
#include "vlp_head.h"

static const char *TAG = "mks";
#define UART_NUM ((uart_port_t)CONFIG_VLP_MKS_UART_NUM)
#define ADDR ((uint8_t)CONFIG_VLP_MKS_ADDRESS)
#define DEFAULT_TIMEOUT_MS 30

static SemaphoreHandle_t s_lock;
static uint32_t s_errors;

esp_err_t mks_init(void)
{
    s_lock = xSemaphoreCreateMutex();
    uart_config_t cfg = {
        .baud_rate = CONFIG_VLP_MKS_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    esp_err_t err = uart_driver_install(UART_NUM, 1024, 0, 0, NULL, 0);
    if (err != ESP_OK) return err;
    if ((err = uart_param_config(UART_NUM, &cfg)) != ESP_OK) return err;
    // RTS drives DE + /RE: high while sending, low while listening.
    if ((err = uart_set_pin(UART_NUM, CONFIG_VLP_RS485_TX_GPIO, CONFIG_VLP_RS485_RX_GPIO,
                            CONFIG_VLP_RS485_DE_GPIO, UART_PIN_NO_CHANGE)) != ESP_OK) return err;
    if ((err = uart_set_mode(UART_NUM, UART_MODE_RS485_HALF_DUPLEX)) != ESP_OK) return err;
    ESP_LOGI(TAG, "RS485 on UART%d TX=%d RX=%d DE=%d @%d", UART_NUM, CONFIG_VLP_RS485_TX_GPIO,
             CONFIG_VLP_RS485_RX_GPIO, CONFIG_VLP_RS485_DE_GPIO, CONFIG_VLP_MKS_BAUD);
    return ESP_OK;
}

uint32_t mks_error_count(void) { return s_errors; }

// Reads one uplink frame for fc with data_len bytes, until deadline_us.
static esp_err_t read_frame(uint8_t fc, uint8_t *reply, size_t data_len, int64_t deadline_us)
{
    size_t need = 4 + data_len;
    size_t got = 0;
    while (got < need) {
        int64_t left_us = deadline_us - esp_timer_get_time();
        if (left_us <= 0) return ESP_ERR_TIMEOUT;
        TickType_t ticks = pdMS_TO_TICKS(left_us / 1000);
        if (ticks == 0) ticks = 1;
        if (got == 0) {
            // Resync: skip anything before the uplink header.
            uint8_t b;
            if (uart_read_bytes(UART_NUM, &b, 1, ticks) != 1) return ESP_ERR_TIMEOUT;
            if (b != MKS_UP) continue;
            reply[got++] = b;
        } else {
            int n = uart_read_bytes(UART_NUM, reply + got, need - got, ticks);
            if (n <= 0) return ESP_ERR_TIMEOUT;
            got += n;
        }
    }
    return mks_check_uplink(reply, data_len, ADDR, fc) == 0 ? ESP_OK : ESP_ERR_INVALID_CRC;
}

static esp_err_t xfer(uint8_t fc, const uint8_t *data, size_t len, uint8_t *out, size_t out_len,
                      uint32_t timeout_ms, int64_t *t_mid_us, uint32_t *rtt_us)
{
    uint8_t req[16], reply[48];
    if (len > sizeof(req) - 4 || out_len > sizeof(reply) - 4) return ESP_ERR_INVALID_ARG;
    size_t n = mks_build(req, ADDR, fc, data, len);
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(timeout_ms + 50)) != pdTRUE) return ESP_ERR_TIMEOUT;
    uart_flush_input(UART_NUM);
    int64_t t0 = esp_timer_get_time();
    esp_err_t err = ESP_FAIL;
    if (uart_write_bytes(UART_NUM, req, n) == (int)n) {
        err = read_frame(fc, reply, out_len, t0 + (int64_t)timeout_ms * 1000);
    }
    int64_t t1 = esp_timer_get_time();
    xSemaphoreGive(s_lock);
    if (err == ESP_OK) {
        if (out) memcpy(out, reply + 3, out_len);
        if (t_mid_us) *t_mid_us = (t0 + t1) / 2;
        if (rtt_us) *rtt_us = (uint32_t)(t1 - t0);
    } else {
        s_errors++;
    }
    return err;
}

esp_err_t mks_read_version(uint8_t *hw, uint8_t fw[3], bool *calibrated)
{
    uint8_t d[4];
    esp_err_t err = xfer(MKS_FC_READ_VERSION, NULL, 0, d, 4, DEFAULT_TIMEOUT_MS, NULL, NULL);
    if (err == ESP_OK) {
        if (calibrated) *calibrated = (d[0] >> 4) != 0;
        if (hw) *hw = d[0] & 0x0F;
        if (fw) memcpy(fw, d + 1, 3);
    }
    return err;
}

esp_err_t mks_read_microstep(int *microstep)
{
    uint8_t d[34];
    esp_err_t err = xfer(MKS_FC_READ_CONFIG, NULL, 0, d, 34, 60, NULL, NULL);
    if (err == ESP_OK) *microstep = d[4] ? d[4] : 256;   // byte 0 means 256
    return err;
}

esp_err_t mks_read_cumulative(int64_t *counts, uint32_t *rtt_us, int64_t *t_mid_us)
{
    uint8_t d[6];
    esp_err_t err = xfer(MKS_FC_READ_CUMULATIVE, NULL, 0, d, 6, DEFAULT_TIMEOUT_MS, t_mid_us, rtt_us);
    if (err == ESP_OK) *counts = mks_int48_be(d);
    return err;
}

static esp_err_t simple(uint8_t fc, const uint8_t *data, size_t len, uint8_t *status, uint32_t timeout_ms)
{
    uint8_t d;
    esp_err_t err = xfer(fc, data, len, &d, 1, timeout_ms, NULL, NULL);
    if (err == ESP_OK && status) *status = d;
    return err;
}

esp_err_t mks_read_stall(bool *stalled)
{
    uint8_t s;
    esp_err_t err = simple(MKS_FC_READ_STALL, NULL, 0, &s, DEFAULT_TIMEOUT_MS);
    if (err == ESP_OK) *stalled = s == 1;
    return err;
}

esp_err_t mks_release_stall(void)
{
    uint8_t s;
    esp_err_t err = simple(MKS_FC_RELEASE_STALL, NULL, 0, &s, DEFAULT_TIMEOUT_MS);
    return (err == ESP_OK && s != 1) ? ESP_FAIL : err;
}

esp_err_t mks_read_motor_status(uint8_t *status)
{
    return simple(MKS_FC_MOTOR_STATUS, NULL, 0, status, DEFAULT_TIMEOUT_MS);
}

esp_err_t mks_set_enable(bool en)
{
    uint8_t d = en ? 1 : 0, s;
    esp_err_t err = simple(MKS_FC_SET_ENABLE, &d, 1, &s, DEFAULT_TIMEOUT_MS);
    return (err == ESP_OK && s != 1) ? ESP_FAIL : err;
}

esp_err_t mks_run_speed(uint8_t dir, uint16_t wire_speed, uint8_t acc)
{
    uint8_t d[3] = {(uint8_t)(((dir & 1) << 7) | ((wire_speed >> 8) & 0x0F)), (uint8_t)(wire_speed & 0xFF), acc};
    uint8_t s;
    esp_err_t err = simple(MKS_FC_RUN_SPEED, d, 3, &s, DEFAULT_TIMEOUT_MS);
    return (err == ESP_OK && s == 0) ? ESP_FAIL : err;
}

esp_err_t mks_stop_speed(uint8_t acc)
{
    uint8_t d[3] = {0, 0, acc}, s;
    esp_err_t err = simple(MKS_FC_RUN_SPEED, d, 3, &s, DEFAULT_TIMEOUT_MS);
    return (err == ESP_OK && s == 0) ? ESP_FAIL : err;
}

esp_err_t mks_set_heartbeat_ms(uint32_t ms)
{
    uint8_t d[4] = {(uint8_t)(ms >> 24), (uint8_t)(ms >> 16), (uint8_t)(ms >> 8), (uint8_t)ms}, s;
    esp_err_t err = simple(MKS_FC_HEARTBEAT, d, 4, &s, DEFAULT_TIMEOUT_MS);
    return (err == ESP_OK && s != 1) ? ESP_FAIL : err;
}

esp_err_t mks_restart(void)
{
    // Manual 5.5.2 (41H): reboots the driver like a power cycle but keeps
    // its settings and calibration. It may reboot before answering, so a
    // missing reply is not treated as a failure.
    uint8_t s = 0;
    esp_err_t err = simple(MKS_FC_RESTART, NULL, 0, &s, 100);
    if (err == ESP_ERR_TIMEOUT) return ESP_OK;
    return (err == ESP_OK && s != 1) ? ESP_FAIL : err;
}

esp_err_t mks_calibrate_encoder(uint32_t timeout_ms, uint8_t *result)
{
    // Reply 0 = calibrating, 1 = success, 2 = failed. The driver may send
    // the "calibrating" frame first and the result later, so keep reading.
    uint8_t req[8], reply[8];
    uint8_t zero = 0;
    size_t n = mks_build(req, ADDR, MKS_FC_CALIBRATE, &zero, 1);
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(1000)) != pdTRUE) return ESP_ERR_TIMEOUT;
    uart_flush_input(UART_NUM);
    int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
    esp_err_t err = uart_write_bytes(UART_NUM, req, n) == (int)n ? ESP_OK : ESP_FAIL;
    *result = 0;
    while (err == ESP_OK) {
        err = read_frame(MKS_FC_CALIBRATE, reply, 1, deadline);
        if (err != ESP_OK) break;
        *result = reply[3];
        if (*result != 0) break;
    }
    xSemaphoreGive(s_lock);
    return err;
}

esp_err_t mks_read_config(mks_config_t *out)
{
    uint8_t d[34];
    esp_err_t err = xfer(MKS_FC_READ_CONFIG, NULL, 0, d, 34, 60, NULL, NULL);
    if (err != ESP_OK) return err;
    out->work_mode = d[0];
    out->current_ma = (d[1] << 8) | d[2];
    out->hold_pct = (d[3] + 1) * 10;      // ratio 0..8 = 10..90 %
    out->microstep = d[4] ? d[4] : 256;
    out->overcurrent = d[8] != 0;
    out->interpolation = d[9] != 0;
    return ESP_OK;
}

static esp_err_t set1(uint8_t fc, uint8_t v)
{
    uint8_t s;
    esp_err_t err = simple(fc, &v, 1, &s, 100);
    return (err == ESP_OK && s != 1) ? ESP_FAIL : err;
}

// Writes only what changed, in a safe order, and says what it did.
esp_err_t mks_write_config(const mks_config_t *c, const mks_config_t *old, char *msg, size_t n)
{
    if (c->work_mode < 3 || c->work_mode > 5) return ESP_ERR_INVALID_ARG;
    if (c->current_ma < 0 || c->current_ma > MKS_MAX_CURRENT_MA) return ESP_ERR_INVALID_ARG;
    if (c->hold_pct < 10 || c->hold_pct > 90) return ESP_ERR_INVALID_ARG;
    if (c->microstep < 1 || c->microstep > 256) return ESP_ERR_INVALID_ARG;
    msg[0] = 0;
    size_t used = 0;
#define STEP(cond, label, call)                                                        \
    if (cond) {                                                                        \
        esp_err_t e = (call);                                                          \
        used += snprintf(msg + used, used < n ? n - used : 0, "%s%s %s", used ? ", " : "", \
                         label, e == ESP_OK ? "ok" : "FAILED");                        \
        if (e != ESP_OK) return e;                                                     \
    }
    STEP(c->work_mode != old->work_mode, "work mode", set1(MKS_FC_SET_WORK_MODE, (uint8_t)c->work_mode));
    if (c->current_ma != old->current_ma) {
        uint8_t d[2] = {(uint8_t)(c->current_ma >> 8), (uint8_t)c->current_ma}, s;
        esp_err_t e = simple(MKS_FC_SET_CURRENT, d, 2, &s, 100);
        if (e == ESP_OK && s == 0) e = ESP_FAIL;
        STEP(true, "current", e);
    }
    STEP(c->hold_pct != old->hold_pct, "holding current", set1(MKS_FC_SET_HOLD, (uint8_t)(c->hold_pct / 10 - 1)));
    STEP(c->microstep != old->microstep, "microstep", set1(MKS_FC_SET_MICROSTEP, (uint8_t)(c->microstep % 256)));
    STEP(c->interpolation != old->interpolation, "interpolation", set1(MKS_FC_SET_INTERP, c->interpolation));
    STEP(c->overcurrent != old->overcurrent, "overcurrent protection", set1(MKS_FC_SET_OVERCURRENT, c->overcurrent));
#undef STEP
    if (!used) snprintf(msg, n, "nothing changed");
    return ESP_OK;
}
