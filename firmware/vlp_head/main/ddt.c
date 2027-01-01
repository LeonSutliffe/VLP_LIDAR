// DDT / Waveshare DDSM brushless hub motor over RS485. Same UART, pins and
// MAX3483 as the MKS stepper driver (mks_init() sets the UART up); only one
// motor is ever on the bus. Two protocol versions (DDSM210 and DDSM115 /
// M0602C, see ddt_frame.h); ddt_find() works out which one the motor speaks
// with a harmless read. Same rules as mks.c: every exchange has a hard
// deadline, resync on the reply's first byte, count errors. Only the scan
// task calls these (through motor.c).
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
static ddt_proto_t s_proto;
uint32_t ddt_error_count(void) { return s_errors; }
ddt_proto_t ddt_proto(void) { return s_proto; }

// Sends req and reads one 10-byte frame that starts with our ID and has a
// good CRC (bytes before the ID are skipped; a bad frame is searched for a
// later ID byte). raw gets the frame.
static esp_err_t exchange(const uint8_t req[DDT_FRAME_LEN], uint8_t raw[DDT_FRAME_LEN], bool need_crc,
                          int64_t *t_mid_us, uint32_t *rtt_us)
{
    uart_flush_input(UART_NUM);
    int64_t t0 = esp_timer_get_time();
    int64_t deadline = t0 + TIMEOUT_MS * 1000;
    if (uart_write_bytes(UART_NUM, req, DDT_FRAME_LEN) != DDT_FRAME_LEN) return ESP_FAIL;
    size_t got = 0;
    esp_err_t err = ESP_ERR_TIMEOUT;
    while (esp_timer_get_time() < deadline) {
        TickType_t ticks = pdMS_TO_TICKS((deadline - esp_timer_get_time()) / 1000);
        if (ticks == 0) ticks = 1;
        int n = uart_read_bytes(UART_NUM, raw + got, DDT_FRAME_LEN - got, ticks);
        if (n <= 0) break;
        got += n;
        size_t skip = 0;
        while (skip < got && raw[skip] != ID) skip++;
        if (skip) {
            memmove(raw, raw + skip, got - skip);
            got -= skip;
        }
        if (got < DDT_FRAME_LEN) continue;
        if (!need_crc || ddt_crc8(raw, 9) == raw[9]) {
            err = ESP_OK;
            break;
        }
        memmove(raw, raw + 1, --got);
        err = ESP_ERR_INVALID_CRC;
    }
    int64_t t1 = esp_timer_get_time();
    if (err != ESP_OK) return err;
    if (t_mid_us) *t_mid_us = (t0 + t1) / 2;
    if (rtt_us) *rtt_us = (uint32_t)(t1 - t0);
    return ESP_OK;
}

static esp_err_t xfer(const uint8_t req[DDT_FRAME_LEN], uint8_t cmd, ddt_feedback_t *fb, int64_t *t_mid_us,
                      uint32_t *rtt_us)
{
    if (s_proto == DDT_PROTO_UNKNOWN) return ESP_ERR_INVALID_STATE;
    uint8_t raw[DDT_FRAME_LEN];
    esp_err_t err = exchange(req, raw, true, t_mid_us, rtt_us);
    if (err == ESP_OK && ddt_parse(raw, s_proto, ID, cmd, fb) != 0) err = ESP_ERR_INVALID_RESPONSE;
    if (err != ESP_OK) s_errors++;
    return err;
}

// Which protocol, by the reply to the 0x74 read (the same harmless request in
// both). UNKNOWN = nothing (or something else) answered.
ddt_proto_t ddt_find(void)
{
    uint8_t req[DDT_FRAME_LEN], raw[DDT_FRAME_LEN];
    ddt_build_query(req, ID, DDT_CMD_QUERY);
    ddt_proto_t p = DDT_PROTO_UNKNOWN;
    if (exchange(req, raw, true, NULL, NULL) == ESP_OK) p = ddt_detect(raw, ID);
    if (p != s_proto && p != DDT_PROTO_UNKNOWN)
        ESP_LOGI(TAG, "brushless motor speaks the %s protocol (reply %02x %02x ...)",
                 p == DDT_PROTO_210 ? "DDSM210" : "DDSM115/M0602C", raw[0], raw[1]);
    s_proto = p;
    return p;
}

esp_err_t ddt_drive(int16_t setpoint, uint8_t ramp, bool brake, ddt_feedback_t *fb, int64_t *t_mid_us, uint32_t *rtt_us)
{
    uint8_t req[DDT_FRAME_LEN];
    ddt_build_drive(req, s_proto, ID, setpoint, ramp, brake ? DDT_BRAKE : 0);
    return xfer(req, DDT_CMD_DRIVE, fb, t_mid_us, rtt_us);
}

// 0x74: DDSM210 = laps + 16-bit position + error; DDSM115 = temperature, 8-bit angle, fault.
esp_err_t ddt_query(ddt_feedback_t *fb, int64_t *t_mid_us, uint32_t *rtt_us)
{
    uint8_t req[DDT_FRAME_LEN];
    ddt_build_query(req, ID, DDT_CMD_QUERY);
    return xfer(req, DDT_CMD_QUERY, fb, t_mid_us, rtt_us);
}

// The control loop it is in now, -1 if unknown.
int ddt_read_mode(void)
{
    uint8_t req[DDT_FRAME_LEN];
    ddt_feedback_t fb;
    if (s_proto == DDT_PROTO_210) {
        ddt_build_query(req, ID, DDT_CMD_MODEQ);
        return xfer(req, DDT_CMD_MODEQ, &fb, NULL, NULL) == ESP_OK ? fb.mode : -1;
    }
    return ddt_query(&fb, NULL, NULL) == ESP_OK ? fb.mode : -1;
}

// Switches the control loop and checks the motor took it.
esp_err_t ddt_set_mode(uint8_t mode)
{
    if (s_proto == DDT_PROTO_UNKNOWN) return ESP_ERR_INVALID_STATE;
    uint8_t req[DDT_FRAME_LEN], raw[DDT_FRAME_LEN];
    ddt_build_mode(req, s_proto, ID, mode);
    int now = -1;
    for (int attempt = 0; attempt < 3; attempt++) {
        // DDSM210 echoes the frame; the DDSM115 isn't documented to answer.
        exchange(req, raw, s_proto == DDT_PROTO_210, NULL, NULL);
        vTaskDelay(pdMS_TO_TICKS(10));
        now = ddt_read_mode();
        if (now == mode) return ESP_OK;
    }
    ESP_LOGW(TAG, "mode %d not taken (motor reports %d)", mode, now);
    return ESP_FAIL;
}
