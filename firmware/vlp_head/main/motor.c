// One face for the head motor and the head angle, whichever parts are fitted.
//
// Motor (RS485, same pins): found by asking at boot and again while idle
// when nothing answered:
//   - DDT brushless hub motor (ddt.c): whole-rpm velocity loop, no driver
//     settings, no heartbeat (the scan task re-sends the speed every poll).
//   - MKS SERVO42D stepper (mks.c): the old setup, still fully supported.
// Head angle, best first:
//   - MT6835 on SPI (mt6835.c), 21 bits per turn, if it answers;
//   - the MKS driver's own encoder (16384 per turn);
//   - the DDT motor's own angle (unwrapped, rough; only until the MT6835 is in).
// Only the scan task calls these.
#include <math.h>
#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"
#include "ddt_frame.h"
#include "mks_frame.h"
#include "mt6835_frame.h"
#include "vlp_head.h"

static const char *TAG = "motor";

static motor_kind_t s_kind = MOTOR_NONE;
static int s_microstep;            // MKS only
static bool s_enc;                 // MT6835 answering
static uint8_t s_enc_status;       // last MT6835 status bits
static int s_enc_cal = -1;         // MT6835 self-calibration state, -1 unknown

// DDT state
static int16_t s_setpoint;         // what every drive frame sends (rpm, or current in free mode)
static bool s_ddt_free;            // in current mode at 0 A (turns by hand)
static ddt_feedback_t s_fb;        // last drive reply
static int64_t s_fb_t;
static uint8_t s_fault;            // last fault byte seen
static int s_temp_c = -1;

// Unwrapping a single-turn angle into a running count.
static int64_t s_counts;
static uint32_t s_last_raw;
static bool s_have_raw;

#ifdef CONFIG_VLP_ENC_REVERSE
static int enc_sign(void) { return -1; }
#else
static int enc_sign(void) { return 1; }
#endif

motor_kind_t motor_kind(void) { return s_kind; }
const char *motor_name(void) { return s_kind == MOTOR_DDT ? "brushless" : s_kind == MOTOR_MKS ? "stepper" : "none"; }
int motor_microstep(void) { return s_kind == MOTOR_MKS ? s_microstep : 0; }
int motor_temp_c(void) { return s_kind == MOTOR_DDT ? s_temp_c : -1; }
uint8_t motor_fault_bits(void) { return s_kind == MOTOR_DDT ? s_fault : 0; }

const char *motor_fault_text(uint8_t f, char *out, size_t n)
{
    out[0] = 0;
    size_t used = 0;
    static const struct { uint8_t bit; const char *name; } names[] = {
        {DDT_FAULT_BUS_OVERCURRENT, "overcurrent"}, {DDT_FAULT_PHASE_OVERCURRENT, "phase overcurrent"},
        {DDT_FAULT_STALL, "stalled"}, {DDT_FAULT_OVERHEAT, "too hot"}, {DDT_FAULT_SENSOR, "sensor fault"},
    };
    for (size_t i = 0; i < sizeof(names) / sizeof(names[0]); i++)
        if (f & names[i].bit) used += snprintf(out + used, used < n ? n - used : 0, "%s%s", used ? ", " : "", names[i].name);
    if (!used && f) snprintf(out, n, "fault 0x%02x", f);
    return out;
}

// The motor's own angle, unwrapped, for the cross-check against the MT6835
// (motor_own_deg). Drive replies only.
static int64_t s_own;
static uint32_t s_own_last;
static bool s_own_have;

static void note_fb(const ddt_feedback_t *fb, int64_t t)
{
    s_fb = *fb;
    s_fb_t = t;
    s_fault = fb->fault;
    uint32_t a = fb->angle & (DDT_ANGLE_PER_REV - 1);
    if (s_own_have) {
        int32_t d = (int32_t)(a - s_own_last) & (DDT_ANGLE_PER_REV - 1);
        if (d >= DDT_ANGLE_PER_REV / 2) d -= DDT_ANGLE_PER_REV;
        s_own += d;
    }
    s_own_last = a;
    s_own_have = true;
}

// Turn of the motor by its own encoder, in degrees (any start, any sign).
// DDT: from the last drive reply (call after motor_poll). MKS: one read.
esp_err_t motor_own_deg(double *deg)
{
    if (s_kind == MOTOR_DDT) {
        if (!s_own_have || esp_timer_get_time() - s_fb_t > 200000) return ESP_ERR_TIMEOUT;
        *deg = (double)s_own * 360.0 / DDT_ANGLE_PER_REV;
        return ESP_OK;
    }
    if (s_kind == MOTOR_MKS) {
        int64_t c;
        esp_err_t err = mks_read_cumulative(&c, NULL, NULL);
        if (err == ESP_OK) *deg = (double)c * 360.0 / MKS_COUNTS_PER_REV;
        return err;
    }
    return ESP_ERR_NOT_FOUND;
}

// Finds out which motor is on the bus. Safe to call again while idle.
motor_kind_t motor_probe(void)
{
    ddt_feedback_t fb;
    if (ddt_query(&fb) == ESP_OK) {
        if (s_kind != MOTOR_DDT) {
            ESP_LOGI(TAG, "brushless motor answering (mode %d, %d °C, fault 0x%02x)", fb.mode, fb.temp_c, fb.fault);
            s_kind = MOTOR_DDT;
            s_have_raw = false;
            // Never trust what it was doing before a restart: stand still.
            s_setpoint = 0;
            s_ddt_free = fb.mode == DDT_MODE_CURRENT;
            int64_t t;
            if (ddt_drive(0, 0, false, &fb, &t, NULL) == ESP_OK) note_fb(&fb, t);
        }
        s_temp_c = fb.temp_c;
        s_fault = fb.fault;
        return s_kind;
    }
    int ms;
    if (mks_read_microstep(&ms) == ESP_OK) {
        if (s_kind != MOTOR_MKS) ESP_LOGI(TAG, "stepper driver answering, microstep %d", ms);
        s_kind = MOTOR_MKS;
        s_microstep = ms;
        mks_set_heartbeat_ms(0);
        return s_kind;
    }
    if (s_kind != MOTOR_NONE) ESP_LOGW(TAG, "%s motor stopped answering", motor_name());
    s_kind = MOTOR_NONE;
    return s_kind;
}

bool headenc_probe(void)
{
    uint32_t a;
    uint8_t st;
    int good = 0;
    for (int i = 0; i < 5; i++)
        if (mt6835_read(&a, &st, NULL, NULL) == ESP_OK) good++;
    bool was = s_enc;
    s_enc = good >= 4;
    if (s_enc != was) {
        ESP_LOGI(TAG, "MT6835 head encoder %s", s_enc ? "answering" : "not answering");
        s_have_raw = false;
        s_enc_cal = s_enc ? mt6835_cal_state() : -1;
    }
    return s_enc;
}

esp_err_t motor_init(void)
{
    esp_err_t err = mks_init();   // the RS485 UART, used by both motor types
    if (err != ESP_OK) return err;
    err = mt6835_init();
    if (err != ESP_OK && err != ESP_ERR_NOT_SUPPORTED) ESP_LOGE(TAG, "MT6835 SPI: %s", esp_err_to_name(err));
    motor_probe();
    headenc_probe();
    return ESP_OK;
}

headenc_kind_t headenc_kind(void)
{
    if (s_enc) return HEADENC_MT6835;
    if (s_kind == MOTOR_MKS) return HEADENC_MKS;
    if (s_kind == MOTOR_DDT) return HEADENC_DDT;
    return HEADENC_NONE;
}

const char *headenc_name(void)
{
    switch (headenc_kind()) {
    case HEADENC_MT6835: return "mt6835";
    case HEADENC_MKS: return "mks";
    case HEADENC_DDT: return "motor";
    default: return "none";
    }
}

uint32_t headenc_cpr(void)
{
    switch (headenc_kind()) {
    case HEADENC_MT6835: return MT6835_CPR;
    case HEADENC_MKS: return MKS_COUNTS_PER_REV;
    case HEADENC_DDT: return DDT_ANGLE_PER_REV;
    default: return 1;
    }
}

uint8_t headenc_status(void) { return s_enc ? s_enc_status : 0; }
int headenc_cal_state(void) { return s_enc ? s_enc_cal : -1; }
void headenc_refresh_cal_state(void) { if (s_enc) s_enc_cal = mt6835_cal_state(); }

static void unwrap(uint32_t raw, uint32_t cpr)
{
    if (s_have_raw) {
        int32_t d = (int32_t)(raw - s_last_raw) & (int32_t)(cpr - 1);
        if (d >= (int32_t)(cpr / 2)) d -= (int32_t)cpr;
        s_counts += (int64_t)enc_sign() * d;
    } else {
        s_counts = (int64_t)enc_sign() * raw;
        s_have_raw = true;
    }
    s_last_raw = raw;
}

static void log_motor(int64_t t)
{
    // REC_MOTOR body: i16 current, i16 rpm, u16 angle, u8 fault, u8 mode, i16 setpoint
    uint8_t b[10];
    memcpy(b, &s_fb.current, 2);
    memcpy(b + 2, &s_fb.rpm, 2);
    memcpy(b + 4, &s_fb.angle, 2);
    b[6] = s_fb.fault;
    b[7] = s_fb.mode;
    memcpy(b + 8, &s_setpoint, 2);
    rawlog_record(t, REC_MOTOR, b, sizeof(b));
}

// DDT: sends the current setpoint (keeps it running) and keeps the reply.
static esp_err_t ddt_poll(bool log_it, int64_t *t_out, uint32_t *rtt)
{
    ddt_feedback_t fb;
    int64_t t;
    esp_err_t err = ddt_drive(s_setpoint, CONFIG_VLP_DDT_RAMP, false, &fb, &t, rtt);
    if (err != ESP_OK) return err;
    note_fb(&fb, t);
    if (log_it) log_motor(t);
    if (t_out) *t_out = t;
    return ESP_OK;
}

esp_err_t headenc_read(int64_t *counts, uint32_t *dur_us, int64_t *t_us, uint8_t *flags)
{
    esp_err_t err;
    switch (headenc_kind()) {
    case HEADENC_MT6835: {
        uint32_t raw;
        uint8_t st = 0;
        err = mt6835_read(&raw, &st, t_us, dur_us);
        if (err != ESP_OK) return err;
        s_enc_status = st;
        unwrap(raw, MT6835_CPR);
        if (flags) *flags = st;
        break;
    }
    case HEADENC_MKS:
        err = mks_read_cumulative(counts, dur_us, t_us);
        if (err != ESP_OK) return err;
        if (flags) *flags = 0;
        return ESP_OK;
    case HEADENC_DDT:
        err = ddt_poll(rawlog_active(), t_us, dur_us);
        if (err != ESP_OK) return err;
        unwrap(s_fb.angle & (DDT_ANGLE_PER_REV - 1), DDT_ANGLE_PER_REV);
        if (flags) *flags = 0;
        break;
    default:
        return ESP_ERR_NOT_FOUND;
    }
    *counts = s_counts;
    return ESP_OK;
}

// During a scan, every few encoder reads: keep the DDT motor running and log
// what it says. A no-op for the MKS (its heartbeat does that job) and when
// the DDT's own angle is the head encoder (headenc_read already polled it).
esp_err_t motor_poll(bool log_it)
{
    if (s_kind != MOTOR_DDT || headenc_kind() == HEADENC_DDT) return ESP_OK;
    return ddt_poll(log_it, NULL, NULL);
}

// Answering, and stalled/faulted? Reads the temperature too (DDT).
esp_err_t motor_check(bool *stalled)
{
    *stalled = false;
    if (s_kind == MOTOR_MKS) return mks_read_stall(stalled);
    if (s_kind == MOTOR_DDT) {
        ddt_feedback_t fb;
        esp_err_t err = ddt_query(&fb);
        if (err != ESP_OK) return err;
        s_temp_c = fb.temp_c;
        s_fault = fb.fault;
        *stalled = fb.fault != 0;
        return ESP_OK;
    }
    return ESP_ERR_NOT_FOUND;
}

const char *motor_rpm_check(float rpm, char *why, size_t n)
{
    if (s_kind == MOTOR_MKS) {
        if (!s_microstep && mks_read_microstep(&s_microstep) != ESP_OK) return "Motor driver not answering (settings read)";
        if (mks_rpm_to_wire(rpm, s_microstep) < 0) {
            snprintf(why, n, "RPM %.2f not possible at microstep %d", rpm, s_microstep);
            return why;
        }
        return NULL;
    }
    if (s_kind == MOTOR_DDT) {
        if (rpm < 1 || rpm > DDT_MAX_RPM || fabsf(rpm - roundf(rpm)) > 0.01f) {
            snprintf(why, n, "The brushless motor needs a whole RPM (1, 2, 3...), not %.3g", rpm);
            return why;
        }
        return NULL;
    }
    return "Motor not answering";
}

void motor_forget_microstep(void) { s_microstep = 0; }

esp_err_t motor_start(float rpm, uint8_t dir, uint8_t acc)
{
    if (s_kind == MOTOR_MKS) {
        int wire = mks_rpm_to_wire(rpm, s_microstep);
        if (wire < 0) return ESP_ERR_INVALID_ARG;
        mks_set_heartbeat_ms(1000);
        return mks_run_speed(dir, (uint16_t)wire, acc);
    }
    if (s_kind == MOTOR_DDT) {
        // Velocity is its default loop; only switch when we (or someone) left it.
        if (s_ddt_free || (s_fb.mode >= DDT_MODE_CURRENT && s_fb.mode <= DDT_MODE_POSITION && s_fb.mode != DDT_MODE_VELOCITY)) {
            esp_err_t err = ddt_set_mode(DDT_MODE_VELOCITY);
            if (err != ESP_OK) return err;
            s_ddt_free = false;
        }
        s_setpoint = (int16_t)lroundf(rpm) * (dir ? -1 : 1);
        return ddt_poll(rawlog_active(), NULL, NULL);
    }
    return ESP_ERR_NOT_FOUND;
}

esp_err_t motor_stop(uint8_t acc)
{
    if (s_kind == MOTOR_MKS) return mks_stop_speed(acc);
    if (s_kind == MOTOR_DDT) {
        s_setpoint = 0;
        return ddt_poll(rawlog_active(), NULL, NULL);
    }
    return ESP_ERR_NOT_FOUND;
}

esp_err_t motor_stopped(bool *stopped)
{
    *stopped = false;
    if (s_kind == MOTOR_MKS) {
        uint8_t ms = 0;
        esp_err_t err = mks_read_motor_status(&ms);
        if (err == ESP_OK) *stopped = ms == 1;
        return err;
    }
    if (s_kind == MOTOR_DDT) {
        if (esp_timer_get_time() - s_fb_t > 200000) {
            esp_err_t err = ddt_poll(rawlog_active(), NULL, NULL);
            if (err != ESP_OK) return err;
        }
        *stopped = s_setpoint == 0 && s_fb.rpm == 0;
        return ESP_OK;
    }
    return ESP_ERR_NOT_FOUND;
}

int motor_rpm_now(void) { return s_kind == MOTOR_DDT ? s_fb.rpm : 0; }

// Between scans: off = turns by hand (MKS: driver disabled; DDT: current
// loop at 0 A). On = holds still again.
esp_err_t motor_set_free(bool free)
{
    if (s_kind == MOTOR_MKS) return mks_set_enable(!free);
    if (s_kind == MOTOR_DDT) {
        // If this motor won't switch loops, stop asking (it then just holds
        // still at 0 rpm between scans) instead of retrying every half second.
        static int fails;
        if (free && fails >= 3) return ESP_ERR_NOT_SUPPORTED;
        esp_err_t err = ddt_set_mode(free ? DDT_MODE_CURRENT : DDT_MODE_VELOCITY);
        if (err != ESP_OK) {
            if (free && ++fails == 3) ESP_LOGW(TAG, "mode switch not taken 3 times: motor stays held between scans");
            return err;
        }
        if (free) fails = 0;
        s_ddt_free = free;
        s_setpoint = 0;
        return ddt_poll(false, NULL, NULL);
    }
    return ESP_ERR_NOT_FOUND;
}

esp_err_t motor_release_stall(void)
{
    if (s_kind == MOTOR_MKS) return mks_release_stall();
    if (s_kind == MOTOR_DDT) {
        // The DDT clears its own faults (about 5 s after a stall or
        // overcurrent, once cool after overheating). Just check.
        bool f;
        esp_err_t err = motor_check(&f);
        return err == ESP_OK && f ? ESP_FAIL : err;
    }
    return ESP_ERR_NOT_FOUND;
}

void motor_heartbeat_off(void)
{
    if (s_kind == MOTOR_MKS) mks_set_heartbeat_ms(0);
}

void motor_emergency_stop(void)
{
    if (s_kind == MOTOR_MKS) mks_stop_speed(0);
    else if (s_kind == MOTOR_DDT) {
        s_setpoint = 0;
        ddt_poll(false, NULL, NULL);
    }
}
