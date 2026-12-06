// Start button, status indicator (WS2812 ring/strip) and battery voltage.
#include <math.h>
#include <string.h>
#include "driver/gpio.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "led_strip.h"
#include "sdkconfig.h"
#include "vlp_head.h"

static const char *TAG = "io";

static led_strip_handle_t s_strip;
static adc_oneshot_unit_handle_t s_adc;
static adc_cali_handle_t s_cali;
static adc_channel_t s_chan;
static volatile uint32_t s_batt_mv;

uint32_t battery_mv(void) { return s_batt_mv; }
bool battery_present(void) { return s_batt_mv > 5000; }   // below 5 V = no divider fitted

// ---------- battery ----------
static void battery_init(void)
{
#if CONFIG_VLP_BATTERY_GPIO >= 0
    adc_unit_t unit;
    if (adc_oneshot_io_to_channel(CONFIG_VLP_BATTERY_GPIO, &unit, &s_chan) != ESP_OK) {
        ESP_LOGW(TAG, "GPIO%d is not an ADC pin", CONFIG_VLP_BATTERY_GPIO);
        return;
    }
    adc_oneshot_unit_init_cfg_t ucfg = {.unit_id = unit};
    if (adc_oneshot_new_unit(&ucfg, &s_adc) != ESP_OK) return;
    adc_oneshot_chan_cfg_t ccfg = {.atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_DEFAULT};
    adc_oneshot_config_channel(s_adc, s_chan, &ccfg);
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_curve_fitting_config_t cc = {.unit_id = unit, .chan = s_chan, .atten = ADC_ATTEN_DB_12,
                                          .bitwidth = ADC_BITWIDTH_DEFAULT};
    adc_cali_create_scheme_curve_fitting(&cc, &s_cali);
#elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    adc_cali_line_fitting_config_t lc = {.unit_id = unit, .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_DEFAULT};
    adc_cali_create_scheme_line_fitting(&lc, &s_cali);
#endif
#endif
}

static void battery_sample(void)
{
    if (!s_adc) return;
    int sum = 0, n = 0;
    for (int i = 0; i < 8; i++) {
        int raw, mv;
        if (adc_oneshot_read(s_adc, s_chan, &raw) != ESP_OK) continue;
        if (s_cali && adc_cali_raw_to_voltage(s_cali, raw, &mv) == ESP_OK) sum += mv;
        else sum += raw * 3300 / 4095;
        n++;
    }
    if (!n) return;
    uint32_t pin_mv = sum / n;
    uint32_t mv = (uint32_t)((uint64_t)pin_mv * CONFIG_VLP_BATTERY_RATIO_X1000 / 1000);
    s_batt_mv = s_batt_mv ? (s_batt_mv * 3 + mv) / 4 : mv;   // light smoothing
}

// ---------- indicator ----------
static void fill(uint8_t r, uint8_t g, uint8_t b)
{
    for (int i = 0; i < CONFIG_VLP_LED_COUNT; i++) led_strip_set_pixel(s_strip, i, r, g, b);
}

static uint8_t sc8(int v) { return (uint8_t)(v * CONFIG_VLP_LED_BRIGHTNESS / 255); }

static void indicator_draw(uint32_t frame)
{
    if (!s_strip) return;
    scan_status_t st;
    scan_get_status(&st);
    bool blink = (frame / 10) % 2;              // 1 Hz at 20 fps
    float pulse = 0.5f + 0.5f * sinf(frame * 0.15f);
    switch (st.state) {
    case SCAN_PRECHECK:
        fill(sc8(255), sc8(255), sc8(255));
        break;
    case SCAN_SPINUP:
    case SCAN_RUNNING:
    case SCAN_SPINDOWN: {
        // Progress around the ring; blue for scans, purple for calibration.
        int lit = (int)(st.progress * CONFIG_VLP_LED_COUNT + 0.999f);
        for (int i = 0; i < CONFIG_VLP_LED_COUNT; i++) {
            bool on = i < lit || (i == lit && blink);
            if (st.calibration_scan) led_strip_set_pixel(s_strip, i, on ? sc8(160) : 0, 0, on ? sc8(255) : 0);
            else led_strip_set_pixel(s_strip, i, 0, on ? sc8(60) : 0, on ? sc8(255) : 0);
        }
        break;
    }
    case SCAN_ENCODER_CAL:
        fill(sc8((int)(160 * pulse)), 0, sc8((int)(255 * pulse)));
        break;
    case SCAN_DONE:
        if (!strcmp(st.last_result, "warn")) fill(sc8(255), sc8(120), 0);
        else if (!strcmp(st.last_result, "fail")) fill(blink ? sc8(255) : 0, 0, 0);
        else fill(0, sc8(255), 0);
        break;
    case SCAN_FAULT:
        fill(blink ? sc8(255) : 0, 0, 0);
        break;
    case SCAN_IDLE:
    default:
        if (battery_present() && battery_mv() < CONFIG_VLP_BATTERY_WARN_MV && blink) fill(sc8(255), 0, 0);
        else if (st.ready && scan_calibration_stale()) fill(sc8(255), sc8(120), 0);   // ready, calibration due
        else if (st.ready) fill(0, sc8(255), 0);
        else fill(sc8((int)(255 * pulse)), sc8((int)(120 * pulse)), 0);          // not ready: amber pulse
        break;
    }
    led_strip_refresh(s_strip);
}

static void indicator_init(void)
{
    if (CONFIG_VLP_LED_COUNT <= 0) return;
    led_strip_config_t cfg = {
        .strip_gpio_num = CONFIG_VLP_LED_GPIO,
        .max_leds = CONFIG_VLP_LED_COUNT,
        .led_model = LED_MODEL_WS2812,
    };
    led_strip_rmt_config_t rmt = {.resolution_hz = 10 * 1000 * 1000};
    if (led_strip_new_rmt_device(&cfg, &rmt, &s_strip) != ESP_OK) {
        ESP_LOGW(TAG, "no indicator");
        s_strip = NULL;
        return;
    }
    led_strip_clear(s_strip);
}

// ---------- task: button (debounced), indicator at 20 fps, battery at 2 Hz ----------
static void io_task(void *arg)
{
    int stable = 1, count = 0;
    uint32_t frame = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(50));
        frame++;
        int lvl = gpio_get_level(CONFIG_VLP_BUTTON_GPIO);
        if (lvl != stable) {
            if (++count >= 2) {          // 100 ms stable
                stable = lvl;
                count = 0;
                if (stable == 0) {
                    ESP_LOGI(TAG, "button: start scan");
                    scan_command(CMD_START);   // press = start, nothing else
                }
            }
        } else {
            count = 0;
        }
        indicator_draw(frame);
        if (frame % 10 == 0) {
            battery_sample();
            if (rawlog_active() && frame % 200 == 0) {
                uint32_t mv = s_batt_mv;
                rawlog_record(esp_timer_get_time(), REC_BATTERY, &mv, 4);
            }
        }
    }
}

esp_err_t io_init(void)
{
    gpio_config_t b = {
        .pin_bit_mask = 1ULL << CONFIG_VLP_BUTTON_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&b);
    indicator_init();
    battery_init();
    battery_sample();
    xTaskCreatePinnedToCore(io_task, "io", 4096, NULL, 5, NULL, 0);
    return ESP_OK;
}
