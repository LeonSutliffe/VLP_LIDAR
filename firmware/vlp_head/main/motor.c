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
// Brushless protocol (DDSM210-style or DDSM115/M0602C-style) is found by a
// harmless read, see ddt_find().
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

// DDT state (DDSM210 or DDSM115/M0602C protocol, see ddt_frame.h)
static int16_t s_setpoint;         // speed on the wire (0.1 rpm or rpm); 0 in free mode
static bool s_ddt_free;            // open loop / current loop at 0 (turns by hand)
static int s_mode = -1;            // control loop last reported, -1 unknown
static int16_t s_speed_wire;       // last speed feedback
static int16_t s_current;          // DDSM115 only
static uint16_t s_angle;           // last angle, 16 bits per turn
static int64_t s_fb_t;             // when s_angle was read
static int64_t s_speed_t;          // when s_speed_wire was read
static uint32_t s_polls;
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
float motor_rpm_step(void) { return s_kind == MOTOR_DDT ? ddt_rpm_step(ddt_proto()) : 0.125f; }
const char *motor_protocol(void)
{
    if (s_kind == MOTOR_MKS) return "mks";
    if (s_kind != MOTOR_DDT) return "";
    return ddt_proto() == DDT_PROTO_210 ? "ddsm210" : "ddsm115";
}
uint8_t motor_fault_bits(void) { return s_kind == MOTOR_DDT ? s_fault : 0; }

const char *motor_fault_text(uint8_t f, char *out, size_t n)
{
    out[0] = 0;
    size_t used = 0;
    for (int bit = 0; bit < 8; bit++) {
        if (!(f & (1u << bit))) continue;
        const char *name = ddt_fault_name(ddt_proto(), bit);
        char other[16];
        if (!name) {
            snprintf(other, sizeof(other), "fault bit %d", bit);
            name = other;
        }
        used += snprintf(out + used, used < n ? n - used : 0, "%s%s", used ? ", " : "", name);
    }
    return out;
}

// The motor's own angle, unwrapped, for the cross-check against the MT6835
// (motor_own_deg). Drive replies only.
static int64_t s_own;
static uint32_t s_own_last;
static bool s_own_have;

static void note_fb(const ddt_feedback_t *fb, int64_t t)
{
    if (fb->has_fault) s_fault = fb->fault;
    if (fb->temp_c >= 0) s_temp_c = fb->temp_c;
    if (fb->mode >= 0) s_mode = fb->mode;
    if (fb->has_speed) {
        s_speed_wire = fb->speed_wire;
        s_current = fb->current;
        s_speed_t = t;
    }
    if (!fb->has_angle) return;
    s_angle = fb->angle;
    s_fb_t = t;
    if (s_own_have) {
        int32_t d = (int32_t)(fb->angle - s_own_last) & (DDT_ANGLE_PER_REV - 1);
        if (d >= DDT_ANGLE_PER_REV / 2) d -= DDT_ANGLE_PER_REV;
        s_own += d;
    }
    s_own_last = fb->angle;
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
    // One harmless read tells whether a brushless motor is there, and which
    // protocol it speaks (ddt_find). Nothing moves until that is known.
    if (ddt_find() != DDT_PROTO_UNKNOWN) {
        if (s_kind != MOTOR_DDT) {
            s_kind = MOTOR_DDT;
            s_have_raw = false;
            s_own_have = false;
            s_mode = ddt_read_mode();
            s_ddt_free = s_mode == ddt_free_mode(ddt_proto());
            ESP_LOGI(TAG, "brushless motor answering (%s, mode %d)", motor_protocol(), s_mode);
            // Never trust what it was doing before a restart: stand still.
            s_setpoint = 0;
            ddt_feedback_t fb;
            int64_t t;
            if (ddt_drive(0, CONFIG_VLP_DDT_RAMP, false, &fb, &t, NULL) == ESP_OK) note_fb(&fb, t);
        }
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
    // REC_MOTOR body: i16 current (raw, DDSM115 only), i16 speed (0.1 rpm),
    // u16 angle (65536 per turn), u8 fault, u8 mode (0xFF unknown), i16 setpoint (0.1 rpm)
    ddt_proto_t p = ddt_proto();
    int16_t speed = (int16_t)lroundf(ddt_wire_to_rpm(p, s_speed_wire) * 10.0f);
    int16_t set = (int16_t)lroundf(ddt_wire_to_rpm(p, s_setpoint) * 10.0f);
    uint8_t b[10];
    memcpy(b, &s_current, 2);
    memcpy(b + 2, &speed, 2);
    memcpy(b + 4, &s_angle, 2);
    b[6] = s_fault;
    b[7] = s_mode < 0 ? 0xFF : (uint8_t)s_mode;
    memcpy(b + 8, &set, 2);
    rawlog_record(t, REC_MOTOR, b, sizeof(b));
}

// DDT: reads the angle, fault and (now and then) the speed, re-sending the
// speed setpoint as it goes. DDSM115: one drive frame carries all of it.
// DDSM210: the 0x74 read has the angle (16 bits per turn, documented) and
// the error byte; every 5th poll a drive frame adds speed + temperature.
// t_out/rtt: timing of the read that carried the angle.
static esp_err_t ddt_poll(bool log_it, int64_t *t_out, uint32_t *rtt)
{
    ddt_feedback_t fb;
    int64_t t;
    esp_err_t err;
    if (ddt_proto() == DDT_PROTO_210) {
        err = ddt_query(&fb, &t, rtt);
        if (err != ESP_OK) return err;
        note_fb(&fb, t);
        if (s_polls++ % 5 == 0) {
            ddt_feedback_t d;
            int64_t td;
            if (ddt_drive(s_setpoint, CONFIG_VLP_DDT_RAMP, false, &d, &td, NULL) == ESP_OK) {
                d.has_angle = 0;   // position scale in this reply is undocumented; 0x74's is used
                note_fb(&d, td);
            }
        }
    } else {
        err = ddt_drive(s_setpoint, CONFIG_VLP_DDT_RAMP, false, &fb, &t, rtt);
        if (err != ESP_OK) return err;
        note_fb(&fb, t);
    }
    if (log_it) log_motor(t);
    if (t_out) *t_out = t;
    return ESP_OK;
}

// Sends a new speed now (start / stop), then reads back.
static esp_err_t ddt_send(int16_t setpoint)
{
    s_setpoint = setpoint;
    ddt_feedback_t fb;
    int64_t t;
    esp_err_t err = ddt_drive(s_setpoint, CONFIG_VLP_DDT_RAMP, false, &fb, &t, NULL);
    if (err != ESP_OK) return err;
    if (ddt_proto() == DDT_PROTO_210) fb.has_angle = 0;
    note_fb(&fb, t);
    if (rawlog_active()) log_motor(t);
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
        unwrap(s_angle, DDT_ANGLE_PER_REV);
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
        int64_t t;
        esp_err_t err = ddt_query(&fb, &t, NULL);
        if (err != ESP_OK) return err;
        note_fb(&fb, t);
        *stalled = s_fault != 0;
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
        ddt_proto_t p = ddt_proto();
        float step = ddt_rpm_step(p), steps = rpm / step;
        if (rpm < step || rpm > ddt_max_rpm(p) || fabsf(steps - roundf(steps)) > 0.01f) {
            if (p == DDT_PROTO_115) snprintf(why, n, "This motor needs a whole RPM (1, 2, 3...), not %.3g", rpm);
            else snprintf(why, n, "RPM must be 0.1-%.0f in steps of 0.1, not %.3g", ddt_max_rpm(p), rpm);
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
        ddt_proto_t p = ddt_proto();
        if (s_ddt_free || (s_mode >= 0 && s_mode != ddt_velocity_mode(p))) {
            esp_err_t err = ddt_set_mode(ddt_velocity_mode(p));
            if (err != ESP_OK) return err;
            s_ddt_free = false;
            s_mode = ddt_velocity_mode(p);
        }
        return ddt_send((int16_t)(ddt_rpm_to_wire(p, rpm) * (dir ? -1 : 1)));
    }
    return ESP_ERR_NOT_FOUND;
}

esp_err_t motor_stop(uint8_t acc)
{
    if (s_kind == MOTOR_MKS) return mks_stop_speed(acc);
    if (s_kind == MOTOR_DDT) return ddt_send(0);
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
        // Fresh speed reading: the drive frame carries it in both protocols.
        if (esp_timer_get_time() - s_speed_t > 150000) {
            esp_err_t err = ddt_send(s_setpoint);
            if (err != ESP_OK) return err;
        }
        *stopped = s_setpoint == 0 && s_speed_wire == 0;
        return ESP_OK;
    }
    return ESP_ERR_NOT_FOUND;
}

float motor_rpm_now(void) { return s_kind == MOTOR_DDT ? ddt_wire_to_rpm(ddt_proto(), s_speed_wire) : 0; }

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
        ddt_proto_t p = ddt_proto();
        uint8_t want = free ? ddt_free_mode(p) : ddt_velocity_mode(p);
        esp_err_t err = ddt_set_mode(want);
        if (err != ESP_OK) {
            if (free && ++fails == 3) ESP_LOGW(TAG, "mode switch not taken 3 times: motor stays held between scans");
            return err;
        }
        if (free) fails = 0;
        s_ddt_free = free;
        s_mode = want;
        return ddt_send(0);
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
    else if (s_kind == MOTOR_DDT) ddt_send(0);
}
