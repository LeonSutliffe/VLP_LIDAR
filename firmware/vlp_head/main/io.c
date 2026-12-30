// Start button with its built-in LED, and battery voltage.
#include <math.h>
#include <string.h>
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "sdkconfig.h"
#include "vlp_head.h"

static const char *TAG = "io";

static adc_oneshot_unit_handle_t s_adc;
static adc_cali_handle_t s_cali;
static adc_channel_t s_chan;
static volatile uint32_t s_batt_mv;   // corrected, smoothed
static volatile uint32_t s_raw_mv;    // before the trim below, smoothed
// Per-scanner correction for resistor tolerance and ADC error, x10000
// (10000 = none). Set from a multimeter reading via POST /api/battery_calibrate,
// kept in NVS ("vlp"/"batt_trim"). No setting on the phone page on purpose.
static volatile uint32_t s_trim = 10000;
#define TRIM_MIN 8500
#define TRIM_MAX 11500

uint32_t battery_mv(void) { return s_batt_mv; }
bool battery_present(void) { return s_batt_mv > 5000; }   // below 5 V = no divider fitted

// Rough charge left in the Makita 18 V (5S Li-ion) pack from its voltage.
// Resting voltage per cell vs charge; reads a little low while the motor
// pulls current. Clamped to 0 % at the "refuse to scan" voltage.
int battery_pct(void)
{
    if (!battery_present()) return -1;
    // 100 % from 3.95 V/cell (19.75 V): Leon's pack measures 19.9 V straight
    // off the charger (2026-12-29), so this leaves a little margin for a rested
    // pack to still read full. Below that, the usual Li-ion shape down to 0 % at
    // 3.1 V/cell (the 15.5 V refusal).
    static const uint16_t cell[] = {3950, 3900, 3800, 3700, 3600, 3500, 3400, 3300, 3100};
    static const uint8_t pct[]   = { 100,   93,   80,   64,   46,   30,   17,    8,    0};
    const int n = sizeof(cell) / sizeof(cell[0]);
    uint32_t mv = s_batt_mv;
    if (mv <= CONFIG_VLP_BATTERY_REFUSE_MV) return 0;
    uint32_t c = mv / 5;
    if (c >= cell[0]) return 100;
    for (int i = 1; i < n; i++) {
        if (c >= cell[i]) {
            int p = pct[i] + (int)((c - cell[i]) * (pct[i - 1] - pct[i]) / (cell[i - 1] - cell[i]));
            return p < 0 ? 0 : (p > 100 ? 100 : p);
        }
    }
    return 0;
}

// ---------- battery ----------
uint32_t battery_trim(void) { return s_trim; }

esp_err_t battery_calibrate(uint32_t actual_mv)
{
    uint32_t t = 10000;   // actual_mv 0 = back to no correction
    if (actual_mv) {
        if (!s_raw_mv || !battery_present()) return ESP_ERR_INVALID_STATE;
        t = (uint32_t)((uint64_t)actual_mv * 10000 / s_raw_mv);
        if (t < TRIM_MIN || t > TRIM_MAX) return ESP_ERR_INVALID_ARG;   // >15 % off: wiring, not tolerance
    }
    nvs_handle_t h;
    esp_err_t err = nvs_open("vlp", NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_set_u32(h, "batt_trim", t);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    if (err != ESP_OK) return err;
    s_trim = t;
    s_batt_mv = (uint32_t)((uint64_t)s_raw_mv * t / 10000);
    ESP_LOGI(TAG, "battery trim %u (reads %u mV)", (unsigned)t, (unsigned)s_batt_mv);
    return ESP_OK;
}

esp_err_t battery_set_trim(uint32_t t)
{
    if (t < TRIM_MIN || t > TRIM_MAX) return ESP_ERR_INVALID_ARG;
    if (t == s_trim) return ESP_OK;
    nvs_handle_t h;
    esp_err_t err = nvs_open("vlp", NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_set_u32(h, "batt_trim", t);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    if (err != ESP_OK) return err;
    s_trim = t;
    s_batt_mv = (uint32_t)((uint64_t)s_raw_mv * t / 10000);
    return ESP_OK;
}

static void battery_init(void)
{
    nvs_handle_t h;
    if (nvs_open("vlp", NVS_READONLY, &h) == ESP_OK) {
        uint32_t t;
        if (nvs_get_u32(h, "batt_trim", &t) == ESP_OK && t >= TRIM_MIN && t <= TRIM_MAX) s_trim = t;
        nvs_close(h);
    }
#if CONFIG_VLP_BATT_ADC_GPIO >= 0
    adc_unit_t unit;
    if (adc_oneshot_io_to_channel(CONFIG_VLP_BATT_ADC_GPIO, &unit, &s_chan) != ESP_OK) {
        ESP_LOGW(TAG, "GPIO%d is not an ADC pin", CONFIG_VLP_BATT_ADC_GPIO);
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
    uint32_t mv = (uint32_t)((uint64_t)pin_mv * CONFIG_VLP_BATT_DIVIDER_X1000 / 1000);
    s_raw_mv = s_raw_mv ? (s_raw_mv * 3 + mv) / 4 : mv;   // light smoothing
    s_batt_mv = (uint32_t)((uint64_t)s_raw_mv * s_trim / 10000);
}

// ---------- indicator: the start button's built-in LED ----------
// Common positive (anode to 3.3 V), each colour's cathode to a GPIO through a
// resistor: GPIO low = on. Works with one colour fitted too: every state has
// its own blink pattern, colour is extra.
//
// Red and green are PWM (LEDC, output inverted for the active-low cathodes) so
// green can be dimmed whenever red is lit with it: a green die is far brighter
// than a red one at the same current, and at full power "amber" just looks
// green. Blue stays a plain GPIO (it is on GPIO1, a crystal pad).
enum { R = 1, G = 2, B = 4 };
static const int s_led_pins[3] = {CONFIG_VLP_LED_RED_GPIO, CONFIG_VLP_LED_GREEN_GPIO, CONFIG_VLP_LED_BLUE_GPIO};
#define LED_PWM_BITS   LEDC_TIMER_10_BIT
#define LED_PWM_MAX    1023
static bool s_led_pwm[2];     // red, green driven by LEDC (else plain GPIO)

static void led_level(int i, uint32_t duty)   // duty 0..LED_PWM_MAX
{
    if (s_led_pins[i] < 0) return;
    if (i < 2 && s_led_pwm[i]) {
        ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)i, duty);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)i);
    } else {
        gpio_set_level(s_led_pins[i], duty ? 0 : 1);
    }
}

static void led_set(int colours)
{
    static int last = -1;
    if (colours == last) return;
    last = colours;
    uint32_t g = LED_PWM_MAX;
    if (colours & R) g = (colours & B) ? LED_PWM_MAX * CONFIG_VLP_LED_GREEN_WHITE_PCT / 100
                                       : LED_PWM_MAX * CONFIG_VLP_LED_GREEN_AMBER_PCT / 100;
    led_level(0, (colours & R) ? LED_PWM_MAX : 0);
    led_level(1, (colours & G) ? g : 0);
    led_level(2, (colours & B) ? LED_PWM_MAX : 0);
}

// Pattern: 16 steps of 100 ms (1.6 s loop), bit set = LED on.
#define P_SOLID      0xFFFF
#define P_SLOW       0xFF00   // 0.8 s on / 0.8 s off
#define P_FAST       0xCCCC   // 2.5 Hz
#define P_FLICKER    0xAAAA   // 5 Hz
#define P_DOUBLE     0xA000   // two short blinks, pause
#define P_SOLID_GAP  0xFFFE   // on with a short gap each loop
#define P_TRIPLE     0xA800   // three short blinks, pause

// Countdown after a button press: white flashes whose period shrinks steadily
// from CD_SLOW_MS to CD_FAST_MS, then solid for the last CD_SOLID_MS.
#define CD_SLOW_MS  1000.0f
#define CD_FAST_MS  100.0f
#define CD_SOLID_MS 500

static bool countdown_on(const scan_status_t *st)
{
    if (st->countdown_ms <= CD_SOLID_MS || !st->countdown_total_ms) return true;
    float T = st->countdown_total_ms;
    float t = T - st->countdown_ms;                              // ms since the press
    float p = CD_SLOW_MS - (CD_SLOW_MS - CD_FAST_MS) * t / T;    // current period
    float flashes = T / (CD_SLOW_MS - CD_FAST_MS) * logf(CD_SLOW_MS / p);   // integral of 1/period
    return flashes - floorf(flashes) < 0.5f;                     // on first, then off
}

static void indicator_draw(uint32_t step)
{
    scan_status_t st;
    scan_get_status(&st);
    uint16_t pat;
    int col;
    switch (st.state) {
    case SCAN_COUNTDOWN:
        led_set(countdown_on(&st) ? (R | G | B) : 0);
        return;
    case SCAN_PRECHECK:
        pat = P_SOLID; col = R | G | B;                         // white
        break;
    case SCAN_SPINUP:
    case SCAN_RUNNING:
    case SCAN_SPINDOWN:
        pat = P_SLOW; col = st.calibration_scan ? (R | B) : B;  // blue, purple for calibration
        break;
    case SCAN_ENCODER_CAL:
        pat = P_FAST; col = R | B;
        break;
    case SCAN_DONE:
        if (!strcmp(st.last_result, "warn")) { pat = P_TRIPLE; col = R | G; }   // amber triple
        else if (!strcmp(st.last_result, "fail")) { pat = P_FLICKER; col = R; }
        else { pat = P_SOLID; col = G; }
        break;
    case SCAN_FAULT:
        pat = st.stalled ? P_DOUBLE : P_FLICKER; col = R;      // stalled: hold button to release
        break;
    case SCAN_IDLE:
    default:
        if (st.stalled) { pat = P_DOUBLE; col = R; }
        else if (battery_present() && battery_mv() < CONFIG_VLP_BATTERY_WARN_MV) { pat = P_SLOW; col = R; }
        else if (!st.ready) { pat = P_FAST; col = R | G; }                       // amber: not ready
        else if (scan_calibration_stale()) { pat = P_SOLID_GAP; col = R | G; }   // ready, calibration due
        else { pat = P_SOLID; col = G; }                                         // ready
        break;
    }
    led_set((pat >> (15 - (step % 16))) & 1 ? col : 0);
}

static void indicator_init(void)
{
    for (int i = 0; i < 3; i++) {
        if (s_led_pins[i] < 0) continue;
        gpio_reset_pin(s_led_pins[i]);      // plain GPIO (GPIO0/1 can carry the 32 kHz crystal)
        gpio_set_level(s_led_pins[i], 1);   // off before it becomes an output
        gpio_set_direction(s_led_pins[i], GPIO_MODE_OUTPUT);
    }
    ledc_timer_config_t t = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LED_PWM_BITS,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = 5000,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    if (ledc_timer_config(&t) != ESP_OK) {
        ESP_LOGW(TAG, "LED PWM timer failed; red/green stay on/off (amber may look green)");
        return;
    }
    for (int i = 0; i < 2; i++) {
        if (s_led_pins[i] < 0) continue;
        ledc_channel_config_t c = {
            .gpio_num = s_led_pins[i],
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = (ledc_channel_t)i,
            .timer_sel = LEDC_TIMER_0,
            .duty = 0,
            .flags.output_invert = 1,       // cathode: high duty = pin low = LED on
        };
        s_led_pwm[i] = ledc_channel_config(&c) == ESP_OK;
    }
}

// ---------- task: button, indicator, battery ----------
// Short press (released before the long-press time) starts the countdown to
// a scan, or cancels it; holding it for the long-press time releases a motor
// stall instead. 25 ms loop so the countdown flashes stay smooth.
#define IO_TICK_MS 25
static void io_task(void *arg)
{
    int stable = 1, count = 0;
    int64_t pressed_at = 0;
    bool long_done = false;
    uint32_t tick = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(IO_TICK_MS));
        tick++;
        int lvl = gpio_get_level(CONFIG_VLP_BUTTON_GPIO);
        int64_t now = esp_timer_get_time();
        if (lvl != stable) {
            if (++count >= 100 / IO_TICK_MS) {   // 100 ms stable
                stable = lvl;
                count = 0;
                if (stable == 0) {
                    pressed_at = now;
                    long_done = false;
                } else if (pressed_at && !long_done) {
                    ESP_LOGI(TAG, "button: start countdown / cancel");
                    scan_command(CMD_BUTTON);
                }
            }
        } else {
            count = 0;
        }
        if (stable == 0 && !long_done && pressed_at &&
            now - pressed_at >= (int64_t)CONFIG_VLP_LONG_PRESS_MS * 1000) {
            long_done = true;
            ESP_LOGI(TAG, "button held: release stall");
            scan_command(CMD_RELEASE_STALL);
        }
        indicator_draw((uint32_t)(now / 100000));   // patterns in 100 ms steps
        if (tick % (500 / IO_TICK_MS) == 0) {
            battery_sample();
            if (rawlog_active() && tick % (10000 / IO_TICK_MS) == 0) {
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
