// Scan state machine: pre-checks, constant-speed 360° rotation for the set
// duration, 100 Hz head-angle logging, stop, completeness check.
// Everything that talks to the motor or the head encoder runs in this one
// task. The motor and encoder behind it (brushless DDT + MT6835, or the old
// MKS stepper) are hidden in motor.c.
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "cJSON.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "mks_frame.h"
#include "mt6835_frame.h"
#include "sdkconfig.h"
#include "vlp_head.h"

static const char *TAG = "scan";

#define CAL_RPM 2.0f                // mount calibration scan: one turn at 2 RPM
#define CAL_DURATION_S 30
#define STALE_SCANS 25
#define STALE_SECONDS (2 * 24 * 3600)
#define MIN_LIDAR_PPS 100
#define STOP_TIMEOUT_US 10000000LL
#define POST_ROLL_US 300000LL
#define PRE_ROLL_US 300000LL
#define MAX_CONSECUTIVE_ERRORS 20
#define MOTOR_POLL_DIV 5                  // brushless: speed re-sent + logged every 5th encoder read (20 Hz)
#define PUCK_WAKE_TIMEOUT_US 40000000LL   // puck_wake() itself gives up after 30 s
#define MOTOR_SETTLE_MS 300               // after switching the motor back on
#define CALIBRATION_FILE "/sdcard/vlp_calibration.json"   // written by the PC app or the phone page

static QueueHandle_t s_cmds;
static SemaphoreHandle_t s_lock;
static scan_status_t s_st;
static cJSON *s_mount;      // contents of CALIBRATION_FILE, copied into each header
static char s_cal_dir[112]; // last calibration scan since boot (phone download)
static uint32_t s_cal_packets;

// Advanced page requests, handed to the scan task (the only motor user).
static SemaphoreHandle_t s_drv_done;
static mks_config_t s_drv_cfg;
static esp_err_t s_drv_err;
static char s_drv_msg[160];

// Head motor switched off between scans (setting motor_free), so the head
// turns by hand and the motor doesn't hum.
static bool s_motor_free;
static uint32_t s_idle_misses;   // motor reads missed in a row while idle
bool scan_motor_free(void) { return s_motor_free; }

// Switch the motor back on before anything moves it. A stall flag that the
// driver raised while it was off (head turned by hand) is cleared.
static esp_err_t motor_hold(void)
{
    if (!s_motor_free) return ESP_OK;
    esp_err_t err = motor_set_free(false);
    if (err != ESP_OK) return err;
    s_motor_free = false;
    vTaskDelay(pdMS_TO_TICKS(MOTOR_SETTLE_MS));
    bool stalled = false;
    if (motor_check(&stalled) == ESP_OK && stalled) motor_release_stall();
    ESP_LOGI(TAG, "motor holding again");
    return ESP_OK;
}

// Cross-check of the MT6835 against the motor's own encoder. Only a check:
// the point cloud uses the MT6835 alone. Both are zeroed at the scan start;
// the motor encoder's direction relative to the MT6835 is learned from the
// first 10° of turn. The motor encoder has its own error that repeats each
// turn (a degree or two), so only these are flagged, each once per scan,
// as warnings (the scan carries on):
//   - the two drift apart by more than XC_GAP_DEG,
//   - the gap jumps by more than XC_JUMP_DEG between two checks (50 ms),
//   - one stops while the other still turns (over 1 s).
#define XC_GAP_DEG 5.0
#define XC_JUMP_DEG 2.0
#define XC_STILL_DEG 0.05
#define XC_MOVED_DEG 1.0
static struct {
    bool on, have0;
    double m0;                 // motor degrees at the start
    int sign;                  // motor direction vs MT6835, 0 = not learned yet
    double m, e;               // latest turn since start: motor, MT6835
    double gap, max_gap;
    int64_t t_win;             // 1 s still-check window
    double m_win, e_win;
    bool warned_gap, warned_jump, warned_enc_still, warned_motor_still;
} xc;

static void xc_warn(bool *once, const char *text)
{
    if (*once) return;
    *once = true;
    ESP_LOGW(TAG, "cross-check: %s", text);
    rawlog_event(esp_timer_get_time(), EV_WARNING, text);
}

static void xc_reset(void)
{
    memset(&xc, 0, sizeof(xc));
    xc.on = headenc_kind() == HEADENC_MT6835 && motor_kind() != MOTOR_NONE;
}

static void xc_tick(int64_t now, double enc_deg)
{
    if (!xc.on) return;
    double md;
    if (motor_own_deg(&md) != ESP_OK) return;
    if (!xc.have0) {
        xc.have0 = true;
        xc.m0 = md;
        xc.t_win = now;
        return;
    }
    double dm = md - xc.m0;
    if (!xc.sign && fabs(enc_deg) > 10.0) xc.sign = (dm * enc_deg > 0) ? 1 : -1;
    xc.m = xc.sign ? xc.sign * dm : fabs(dm);
    xc.e = enc_deg;
    if (xc.sign) {
        double gap = xc.m - xc.e;
        char t[96];
        if (fabs(gap - xc.gap) > XC_JUMP_DEG && xc.gap != 0) {
            snprintf(t, sizeof(t), "motor and head encoder jumped apart by %.1f deg", gap - xc.gap);
            xc_warn(&xc.warned_jump, t);
        }
        xc.gap = gap;
        if (fabs(gap) > xc.max_gap) xc.max_gap = fabs(gap);
        if (fabs(gap) > XC_GAP_DEG) {
            snprintf(t, sizeof(t), "motor and head encoder disagree by %.1f deg", gap);
            xc_warn(&xc.warned_gap, t);
        }
    }
    if (now - xc.t_win >= 1000000) {
        double em = fabs(xc.e - xc.e_win), mm = fabs(xc.m - xc.m_win);
        if (em < XC_STILL_DEG && mm > XC_MOVED_DEG) xc_warn(&xc.warned_enc_still, "head encoder stood still while the motor turned");
        if (mm < XC_STILL_DEG && em > XC_MOVED_DEG) xc_warn(&xc.warned_motor_still, "motor encoder stood still while the head turned");
        xc.t_win = now;
        xc.e_win = xc.e;
        xc.m_win = xc.m;
    }
}

static void add_reason(cJSON *arr, const char *r);
static void xc_footer(cJSON *j, cJSON *reasons, const char **result)
{
    if (!xc.on || !xc.have0) return;
    cJSON *x = cJSON_AddObjectToObject(j, "encoder_check");
    cJSON_AddNumberToObject(x, "motor_turn_deg", round(xc.m * 100) / 100);
    cJSON_AddNumberToObject(x, "encoder_turn_deg", round(xc.e * 100) / 100);
    cJSON_AddNumberToObject(x, "max_gap_deg", round(xc.max_gap * 100) / 100);
    // A ratio far from 1 means the motor's angle scale is not what we think.
    if (fabs(xc.e) > 90) cJSON_AddNumberToObject(x, "ratio", round(xc.m / xc.e * 10000) / 10000);
    bool any = xc.warned_gap || xc.warned_jump || xc.warned_enc_still || xc.warned_motor_still;
    if (any) {
        if (strcmp(*result, "fail")) *result = "warn";
        add_reason(reasons, xc.warned_enc_still ? "head encoder stood still while the motor turned"
                            : xc.warned_motor_still ? "motor encoder stood still while the head turned"
                            : "motor and head encoder disagree (see encoder_check)");
    }
}

// Per-scan bookkeeping.
static struct {
    vlp_settings_t cfg;
    bool calibration;
    uint32_t number;          // this scan's number (name prefix + header)
    float rpm;
    uint32_t duration_s;
    int64_t t_start, t_motion, t_stop_req, t_stopped;
    int64_t start_counts, last_counts, min_counts, max_counts;
    uint32_t enc_samples, enc_errors, consecutive_errors, enc_weak, motor_errors;
    headenc_kind_t enc_kind;    // encoder this scan logs with
    bool enc_self_cal;
    bool user_stop;
    int64_t t_wait;            // waiting for the puck to spin up since (0 = not waiting)
    char fault[96];
    char dir[112];
} sc;

static void set_state(scan_state_t st, const char *msg)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_st.state = st;
    if (st != SCAN_COUNTDOWN) s_st.countdown_ms = s_st.countdown_total_ms = 0;
    if (msg) snprintf(s_st.message, sizeof(s_st.message), "%s", msg);
    xSemaphoreGive(s_lock);
    if (msg) ESP_LOGI(TAG, "%s", msg);
}

void scan_get_status(scan_status_t *out)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    *out = s_st;
    xSemaphoreGive(s_lock);
}

static volatile bool s_hold;   // firmware update in progress
void scan_hold(bool on) { s_hold = on; }

bool scan_busy(void)
{
    scan_state_t st = s_st.state;
    return st == SCAN_PRECHECK || st == SCAN_SPINUP || st == SCAN_RUNNING || st == SCAN_SPINDOWN ||
           st == SCAN_ENCODER_CAL;
}

esp_err_t scan_command(scan_cmd_t cmd)
{
    return xQueueSend(s_cmds, &cmd, 0) == pdTRUE ? ESP_OK : ESP_ERR_TIMEOUT;
}

static esp_err_t driver_request(scan_cmd_t cmd)
{
    xSemaphoreTake(s_drv_done, 0);
    if (scan_command(cmd) != ESP_OK) return ESP_ERR_TIMEOUT;
    if (xSemaphoreTake(s_drv_done, pdMS_TO_TICKS(5000)) != pdTRUE) return ESP_ERR_TIMEOUT;
    return s_drv_err;
}

esp_err_t scan_driver_read(mks_config_t *out)
{
    esp_err_t err = driver_request(CMD_DRIVER_READ);
    if (err == ESP_OK) *out = s_drv_cfg;
    return err;
}

esp_err_t scan_driver_write(const mks_config_t *cfg, char *msg, size_t msg_len)
{
    s_drv_cfg = *cfg;
    s_drv_msg[0] = 0;
    esp_err_t err = driver_request(CMD_DRIVER_WRITE);
    snprintf(msg, msg_len, "%s", s_drv_msg[0] ? s_drv_msg : (err == ESP_OK ? "Saved" : esp_err_to_name(err)));
    return err;
}

bool scan_last_calibration(char *dir, size_t dir_len, uint32_t *lidar_packets)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool have = s_cal_dir[0] != 0;
    snprintf(dir, dir_len, "%s", s_cal_dir);
    if (lidar_packets) *lidar_packets = s_cal_packets;
    xSemaphoreGive(s_lock);
    return have;
}

esp_err_t scan_save_calibration(const char *json)
{
    scan_status_t st;
    scan_get_status(&st);
    if (rawlog_active() || st.state == SCAN_PRECHECK || st.state == SCAN_SPINUP || st.state == SCAN_RUNNING ||
        st.state == SCAN_SPINDOWN)
        return ESP_ERR_INVALID_STATE;
    if (!rawlog_sd_ok()) return ESP_ERR_NOT_FOUND;
    // Write a new file, then swap it in, so a power cut never leaves half a
    // file (FAT can't rename over an existing file).
    const char *tmp = CALIBRATION_FILE ".tmp";
    FILE *f = fopen(tmp, "w");
    if (!f) return ESP_FAIL;
    bool ok = fputs(json, f) >= 0;
    ok = fflush(f) == 0 && ok;
    fsync(fileno(f));
    fclose(f);
    if (!ok) {
        unlink(tmp);
        return ESP_FAIL;
    }
    unlink(CALIBRATION_FILE);
    if (rename(tmp, CALIBRATION_FILE) != 0) return ESP_FAIL;
    ESP_LOGI(TAG, "new calibration saved from the phone");
    // The scan task owns s_mount; it reloads (and resets the count) there.
    return scan_command(CMD_RELOAD_CALIBRATION);
}

bool scan_calibration_stale(void)
{
    vlp_settings_t c;
    settings_get(&c);
    if (c.scans_since_cal >= STALE_SCANS) return true;
    int64_t now = clock_epoch_s();
    if (c.last_cal_epoch_s == 0) return true;
    return now && now - c.last_cal_epoch_s > STALE_SECONDS;
}

static float counts_to_deg(int64_t c) { return (float)((double)c * 360.0 / headenc_cpr()); }

// Why the head encoder can't be used for a scan, or NULL.
static const char *encoder_problem(void)
{
    if (headenc_kind() != HEADENC_MT6835 && CONFIG_VLP_ENC_CS_GPIO >= 0) headenc_probe();
    if (headenc_kind() == HEADENC_NONE) return "No head encoder";
    if (headenc_kind() == HEADENC_MT6835) {
        int64_t c;
        uint8_t f = 0;
        if (headenc_read(&c, NULL, NULL, &f) != ESP_OK) return "Head encoder (MT6835) not answering";
        if (f & MT6835_ST_WEAK_FIELD) return "Encoder magnet too weak (check the magnet gap, 1-3 mm)";
        if (f & MT6835_ST_UNDERVOLT) return "Encoder supply too low (needs 3.3 V)";
    }
    return NULL;
}

// "Motor stalled: ..." / "Motor fault: too hot ..." for the phone.
static const char *stall_text(void)
{
    static char t[80];
    if (motor_kind() != MOTOR_DDT) return "Motor stalled: release stall first";
    char f[48];
    snprintf(t, sizeof(t), "Motor fault: %s (it clears itself after about 5 s)", motor_fault_text(motor_fault_bits(), f, sizeof(f)));
    return t;
}

// Why a scan can't start right now, or NULL.
static const char *precheck(float rpm, uint32_t duration_s, bool *stalled_out)
{
    static char why[64];
    *stalled_out = false;
    if (puck_busy()) return "Changing the lidar return mode";
    if (!rawlog_sd_ok()) return "No SD card (must be FAT32)";
    // A puck resting between scans sends nothing; begin_scan waits for it.
    if (puck_resting()) {
        if (!puck_reachable()) return "No contact with the VLP-16";
    } else if (vlp_rx_packets_per_s() < MIN_LIDAR_PPS) {
        return "No data from the VLP-16";
    }
    uint64_t need = (uint64_t)duration_s * 2000000ULL + 50000000ULL;   // ~2 MB/s worst case
    if (rawlog_sd_free_bytes() < need) return "SD card is full";
    // No MKS version read (0x40) here: Leon's SERVO42D never answers it,
    // while config (0x47), stall (0x3E) and position (0x31) all work. The
    // stall/fault read below is the "motor is there" check.
    if (motor_kind() == MOTOR_NONE && motor_probe() == MOTOR_NONE) return "Motor not answering";
    bool stalled = false;
    if (motor_check(&stalled) != ESP_OK) return "Motor not answering (status read)";
    if (stalled) {
        *stalled_out = true;
        return stall_text();
    }
    const char *bad_rpm = motor_rpm_check(rpm, why, sizeof(why));
    if (bad_rpm) return bad_rpm;
    const char *enc = encoder_problem();
    if (enc) return enc;
    if (battery_present() && battery_mv() < CONFIG_VLP_BATTERY_REFUSE_MV) return "Battery too low";
    return NULL;
}

// Every scan's name starts with its number, so scans sort in order even
// when the head has no clock, then the project, so a file copied anywhere
// still says where it came from: 0007_home_20261230_001234,
// 0007_home_kitchen, 0007_home_calibration_20261230_001234, or 0007_home
// with no clock and no name. rawlog_start() makes it safe for a file name.
static void make_scan_name(const vlp_settings_t *c, bool calibration, uint32_t number, char *out, size_t n)
{
    int64_t now = clock_epoch_s();
    char stamp[24] = "";
    if (now) {
        time_t t = (time_t)now;
        struct tm tm;
        gmtime_r(&t, &tm);
        strftime(stamp, sizeof(stamp), "_%Y%m%d_%H%M%S", &tm);
    }
    const char *proj = c->project[0] ? c->project : "default";
    if (calibration) snprintf(out, n, "%04u_%.12s_calibration%s", (unsigned)number, proj, stamp);
    else if (c->scan_name[0]) snprintf(out, n, "%04u_%.12s_%.28s", (unsigned)number, proj, c->scan_name);
    else snprintf(out, n, "%04u_%.12s%s", (unsigned)number, proj, stamp);
}

// The next number: one past both the saved counter and the highest number
// already on the card, so it keeps going up after a settings wipe too.
static uint32_t next_scan_number(const vlp_settings_t *c)
{
    uint32_t last = c->scan_counter;
    uint32_t on_card = rawlog_highest_scan_number();
    if (on_card > last) last = on_card;
    return last + 1;
}

static char *header_json(const char *name)
{
    cJSON *j = cJSON_CreateObject();
    cJSON_AddStringToObject(j, "format", "vlp_lidar_raw");
    cJSON_AddNumberToObject(j, "version", 1);
    cJSON_AddStringToObject(j, "firmware", VLP_FW_VERSION);
    cJSON_AddStringToObject(j, "project", sc.cfg.project);
    cJSON_AddStringToObject(j, "scan_name", name);
    cJSON_AddNumberToObject(j, "scan_number", sc.number);
    cJSON_AddBoolToObject(j, "calibration", sc.calibration);
    // The note belongs to the next real scan, so a calibration scan leaves it out and keeps it.
    if (!sc.calibration && sc.cfg.note[0]) cJSON_AddStringToObject(j, "note", sc.cfg.note);
    cJSON_AddNumberToObject(j, "rpm", sc.rpm);
    cJSON_AddNumberToObject(j, "duration_s", sc.duration_s);
    cJSON_AddNumberToObject(j, "direction", sc.cfg.direction);
    cJSON_AddNumberToObject(j, "acc", sc.cfg.acc);
    // Head angle: counts per head turn of whichever encoder logged it (the
    // MT6835's direction setting is already applied, so the sign is always 1).
    cJSON_AddNumberToObject(j, "encoder_counts_per_rev", headenc_cpr());
    cJSON_AddNumberToObject(j, "encoder_sign", 1);
    cJSON_AddStringToObject(j, "encoder", headenc_name());   // mt6835 / mks / motor
    cJSON_AddStringToObject(j, "motor", motor_name());       // brushless / stepper
    if (headenc_kind() == HEADENC_MT6835) cJSON_AddNumberToObject(j, "encoder_self_calibrated", headenc_cal_state() == MT6835_CAL_OK);
    if (motor_kind() == MOTOR_MKS) cJSON_AddNumberToObject(j, "microstep", motor_microstep());
    if (motor_kind() == MOTOR_DDT) cJSON_AddNumberToObject(j, "motor_temp_c", motor_temp_c());
    cJSON_AddNumberToObject(j, "epoch_offset_us", (double)clock_epoch_offset_us());
    cJSON_AddNumberToObject(j, "start_counts", (double)sc.start_counts);
    cJSON_AddNumberToObject(j, "scans_since_calibration", sc.cfg.scans_since_cal);
    cJSON_AddNumberToObject(j, "vlp_return_mode", vlp_rx_return_mode());
    cJSON_AddNumberToObject(j, "battery_mv", battery_mv());
    if (s_mount) cJSON_AddItemToObject(j, "mount", cJSON_Duplicate(s_mount, true));
    char *s = cJSON_PrintUnformatted(j);
    cJSON_Delete(j);
    return s;
}

// "2026-12-06T10:15:00..." -> epoch seconds (UTC), 0 if unparseable.
static int64_t parse_iso(const char *s)
{
    int y, mo, d, h = 0, mi = 0, se = 0;
    if (!s || sscanf(s, "%d-%d-%dT%d:%d:%d", &y, &mo, &d, &h, &mi, &se) < 3) return 0;
    static const int cum[] = {0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334};
    if (mo < 1 || mo > 12) return 0;
    int64_t days = (int64_t)(y - 1970) * 365 + ((y - 1969) / 4) + cum[mo - 1] + (d - 1);
    if (mo > 2 && y % 4 == 0) days++;
    return days * 86400 + h * 3600 + mi * 60 + se;
}

// Reads the calibration the PC app put on the SD card. Missing or broken is
// fine: scans then carry no "mount" and the PC app uses its defaults. A new
// calibrated_at resets the "scans since calibration" count.
static void load_calibration_file(void)
{
    if (s_mount) {
        cJSON_Delete(s_mount);
        s_mount = NULL;
    }
    if (!rawlog_sd_ok()) return;
    FILE *f = fopen(CALIBRATION_FILE, "r");
    if (!f) return;
    char *buf = malloc(4097);
    size_t n = buf ? fread(buf, 1, 4096, f) : 0;
    fclose(f);
    if (!buf) return;
    buf[n] = 0;
    cJSON *j = cJSON_Parse(buf);
    free(buf);
    if (!cJSON_IsObject(j)) {
        cJSON_Delete(j);
        ESP_LOGW(TAG, "%s unreadable, ignored", CALIBRATION_FILE);
        return;
    }
    s_mount = j;
    cJSON *at = cJSON_GetObjectItem(j, "calibrated_at");
    vlp_settings_t c;
    settings_get(&c);
    if (cJSON_IsString(at) && strncmp(at->valuestring, c.cal_at, sizeof(c.cal_at) - 1) != 0) {
        snprintf(c.cal_at, sizeof(c.cal_at), "%s", at->valuestring);
        c.scans_since_cal = 0;
        int64_t t = parse_iso(at->valuestring);
        c.last_cal_epoch_s = t ? t : clock_epoch_s();
        settings_set(&c);
        ESP_LOGI(TAG, "new calibration %s: scan count reset", c.cal_at);
    }
}

static void add_reason(cJSON *arr, const char *r) { cJSON_AddItemToArray(arr, cJSON_CreateString(r)); }

static char *footer_json(const char **result_out)
{
    rawlog_stats_t st;
    rawlog_get_stats(&st);
    float turned = counts_to_deg(sc.max_counts - sc.min_counts);
    cJSON *j = cJSON_CreateObject();
    cJSON *reasons = cJSON_CreateArray();
    const char *result = "ok";
    if (sc.fault[0]) {
        result = "fail";
        add_reason(reasons, sc.fault);
    }
    if (turned < 360.0f) {
        if (strcmp(result, "fail")) result = "warn";
        add_reason(reasons, "less than a full turn");
    }
    if (st.max_lidar_gap_ms > 50) {
        if (strcmp(result, "fail")) result = "warn";
        add_reason(reasons, "gap in lidar data");
    }
    if (st.dropped) {
        if (strcmp(result, "fail")) result = "warn";
        add_reason(reasons, "records dropped (SD too slow)");
    }
    if (sc.enc_samples && sc.enc_errors * 100 > sc.enc_samples) {
        if (strcmp(result, "fail")) result = "warn";
        add_reason(reasons, "many motor read errors");
    }
    if (st.write_error) {
        result = "fail";
        add_reason(reasons, "SD write error");
    }
    if (sc.enc_kind == HEADENC_DDT) {
        if (strcmp(result, "fail")) result = "warn";
        add_reason(reasons, "rough head angle (motor's own encoder, no MT6835)");
    }
    if (sc.enc_kind == HEADENC_MT6835 && !sc.enc_self_cal) {
        if (strcmp(result, "fail")) result = "warn";
        add_reason(reasons, "head encoder not self-calibrated");
    }
    if (sc.enc_weak) {
        if (strcmp(result, "fail")) result = "warn";
        add_reason(reasons, "encoder magnet weak at times");
    }
    xc_footer(j, reasons, &result);
    if (sc.user_stop) add_reason(reasons, "stopped by user");
    cJSON_AddNumberToObject(j, "scan_number", sc.number);
    cJSON_AddStringToObject(j, "result", result);
    cJSON_AddItemToObject(j, "reasons", reasons);
    cJSON_AddBoolToObject(j, "calibration", sc.calibration);
    // The note belongs to the next real scan, so a calibration scan leaves it out and keeps it.
    if (!sc.calibration && sc.cfg.note[0]) cJSON_AddStringToObject(j, "note", sc.cfg.note);
    cJSON_AddNumberToObject(j, "degrees_turned", turned);
    cJSON_AddNumberToObject(j, "seconds", (sc.t_stopped - sc.t_start) / 1e6);
    cJSON_AddNumberToObject(j, "lidar_packets", st.lidar_packets);
    cJSON_AddNumberToObject(j, "position_packets", st.position_packets);
    cJSON_AddNumberToObject(j, "max_lidar_gap_ms", st.max_lidar_gap_ms);
    cJSON_AddNumberToObject(j, "dropped_records", st.dropped);
    cJSON_AddNumberToObject(j, "sd_stalls", st.sd_stalls);
    cJSON_AddNumberToObject(j, "bytes", (double)st.bytes);
    cJSON_AddNumberToObject(j, "files", st.parts);   // scan.pcap + scan_002.pcap ...
    cJSON_AddNumberToObject(j, "encoder_samples", sc.enc_samples);
    cJSON_AddNumberToObject(j, "encoder_errors", sc.enc_errors);
    cJSON_AddStringToObject(j, "encoder", headenc_name());
    if (sc.enc_weak) cJSON_AddNumberToObject(j, "encoder_weak_samples", sc.enc_weak);
    if (motor_kind() == MOTOR_DDT) {
        cJSON_AddNumberToObject(j, "motor_temp_c_end", motor_temp_c());
        cJSON_AddNumberToObject(j, "motor_errors", ddt_error_count());
    }
    cJSON_AddNumberToObject(j, "battery_mv_end", battery_mv());
    char *s = cJSON_PrintUnformatted(j);
    cJSON_Delete(j);
    *result_out = result;
    return s;
}

static void poll_encoder(bool log_it)
{
    int64_t counts, t_mid;
    uint32_t rtt;
    uint8_t flags = 0;
    if (headenc_read(&counts, &rtt, &t_mid, &flags) != ESP_OK) {
        sc.enc_errors++;
        sc.consecutive_errors++;
        return;
    }
    sc.consecutive_errors = 0;
    sc.enc_samples++;
    if (flags & MT6835_ST_WEAK_FIELD) sc.enc_weak++;
    sc.last_counts = counts;
    if (counts < sc.min_counts) sc.min_counts = counts;
    if (counts > sc.max_counts) sc.max_counts = counts;
    if (log_it) {
        uint8_t body[13];
        memcpy(body, &counts, 8);       // little-endian on the P4
        memcpy(body + 8, &rtt, 4);
        body[12] = flags;   // MT6835 status bits (0 for the motors' own encoders)
        rawlog_record(t_mid, REC_ENCODER, body, sizeof(body));
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_st.head_deg = counts_to_deg(counts - sc.start_counts);
    s_st.mks_ok = true;
    xSemaphoreGive(s_lock);
}

static void finish_scan(void)
{
    sc.t_stopped = esp_timer_get_time();
    motor_heartbeat_off();
    const char *result;
    char *footer = footer_json(&result);
    esp_err_t err = rawlog_stop(footer, 5000);
    if (err != ESP_OK && !strcmp(result, "ok")) result = "fail";
    free(footer);

    vlp_settings_t c;
    settings_get(&c);
    // scan_counter was already saved when the scan started (begin_scan).
    // The count resets when the PC app writes a new calibration file (see
    // load_calibration_file), not when the calibration scan is taken.
    if (!sc.calibration) {
        c.scans_since_cal++;
        // A typed name and note are used once. One typed during the scan is for
        // the next scan, so only clear what this scan used.
        if (!strcmp(c.scan_name, sc.cfg.scan_name)) c.scan_name[0] = 0;
        if (!strcmp(c.note, sc.cfg.note)) c.note[0] = 0;
    }
    settings_set(&c);

    xSemaphoreTake(s_lock, portMAX_DELAY);
    snprintf(s_st.last_result, sizeof(s_st.last_result), "%s", result);
    snprintf(s_st.last_dir, sizeof(s_st.last_dir), "%s", sc.dir);
    if (sc.calibration) {
        rawlog_stats_t rs;
        rawlog_get_stats(&rs);
        snprintf(s_cal_dir, sizeof(s_cal_dir), "%s", sc.dir);
        s_cal_packets = rs.lidar_packets;
    }
    s_st.progress = 1.0f;
    xSemaphoreGive(s_lock);
    char msg[96];
    snprintf(msg, sizeof(msg), "Scan %s: %s", !strcmp(result, "ok") ? "complete" : "finished", result);
    set_state(SCAN_DONE, msg);
}

static void fault(const char *why)
{
    ESP_LOGE(TAG, "fault: %s", why);
    motor_emergency_stop();
    snprintf(sc.fault, sizeof(sc.fault), "%s", why);
    rawlog_event(esp_timer_get_time(), EV_FAULT, why);
    if (rawlog_active()) finish_scan();
    set_state(SCAN_FAULT, why);
}

static void open_scan(bool calibration);

static void begin_scan(bool calibration)
{
    memset(&sc, 0, sizeof(sc));
    settings_get(&sc.cfg);
    sc.calibration = calibration;
    load_calibration_file();
    settings_get(&sc.cfg);   // the count may have just been reset
    sc.rpm = calibration ? CAL_RPM : sc.cfg.rpm;
    sc.duration_s = calibration ? CAL_DURATION_S : sc.cfg.duration_s;
    if (sc.duration_s > SCAN_MAX_S) sc.duration_s = SCAN_MAX_S;   // hard 10 min limit
    set_state(SCAN_PRECHECK, "Checking...");
    puck_wake();   // spins up a resting puck while the rest is checked
    if (motor_hold() != ESP_OK) {
        set_state(SCAN_FAULT, "Motor driver not answering (switching the motor on)");
        return;
    }
    bool stalled;
    const char *why = precheck(sc.rpm, sc.duration_s, &stalled);
    if (why) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_st.stalled = stalled;
        xSemaphoreGive(s_lock);
        set_state(SCAN_FAULT, why);
        return;
    }
    if (!puck_ready()) {
        // Nothing is recorded until the puck is back at speed (scan task,
        // SCAN_PRECHECK, then open_scan()).
        sc.t_wait = esp_timer_get_time();
        set_state(SCAN_PRECHECK, "Waiting for the lidar to spin up");
        return;
    }
    open_scan(calibration);
}

// Second half of a start: the puck is sending data, everything else checked.
static void open_scan(bool calibration)
{
    sc.enc_kind = headenc_kind();
    xc_reset();
    sc.enc_self_cal = headenc_cal_state() == MT6835_CAL_OK;
    if (headenc_read(&sc.start_counts, NULL, NULL, NULL) != ESP_OK) {
        set_state(SCAN_FAULT, "Head encoder not answering (position read)");
        return;
    }
    sc.min_counts = sc.max_counts = sc.last_counts = sc.start_counts;
    sc.number = next_scan_number(&sc.cfg);
    char name[64];
    make_scan_name(&sc.cfg, calibration, sc.number, name, sizeof(name));
    char *hdr = header_json(name);
    esp_err_t err = rawlog_start(sc.cfg.project, name, hdr, sc.dir, sizeof(sc.dir));
    free(hdr);
    if (err != ESP_OK) {
        set_state(SCAN_FAULT, rawlog_error_text("Could not create the scan file"));
        return;
    }
    settings_note_project(sc.cfg.project);
    // Save the number now, not at the end, so a power cut mid-scan can't
    // hand the same number to the next scan.
    vlp_settings_t c;
    settings_get(&c);
    c.scan_counter = sc.number;
    settings_set(&c);
    sc.cfg.scan_counter = sc.number;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_st.calibration_scan = calibration;
    s_st.progress = 0;
    s_st.last_result[0] = 0;
    xSemaphoreGive(s_lock);
    sc.t_start = esp_timer_get_time();
    set_state(SCAN_SPINUP, calibration ? "Calibration scan running" : "Scanning");
}

// Start button: run the pre-checks now, so a problem (no SD card, stall...)
// shows at the press, then wait CONFIG_VLP_BUTTON_DELAY_S so the operator can
// walk out of the scan. begin_scan() checks again when the wait is over.
static int64_t s_countdown_end;

static void start_countdown(void)
{
    if (CONFIG_VLP_BUTTON_DELAY_S <= 0) {
        begin_scan(false);
        return;
    }
    vlp_settings_t c;
    settings_get(&c);
    set_state(SCAN_PRECHECK, "Checking...");
    puck_wake();   // a resting puck spins up during the countdown
    bool stalled;
    const char *why = precheck(c.rpm, c.duration_s, &stalled);
    if (why) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_st.stalled = stalled;
        xSemaphoreGive(s_lock);
        set_state(SCAN_FAULT, why);
        return;
    }
    s_countdown_end = esp_timer_get_time() + (int64_t)CONFIG_VLP_BUTTON_DELAY_S * 1000000LL;
    set_state(SCAN_COUNTDOWN, "Starting soon (press the button again to cancel)");
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_st.countdown_ms = s_st.countdown_total_ms = CONFIG_VLP_BUTTON_DELAY_S * 1000;
    xSemaphoreGive(s_lock);
}

// ---- encoder calibration ----
// MKS stepper: the driver calibrates its own encoder (blocking, base
// disconnected). MT6835: the head spins at CONFIG_VLP_ENC_CAL_RPM on its base,
// CAL_EN goes high for more than 64 turns, the chip reports the result, and a
// good result is copied into its EEPROM so it survives power-off. That one
// runs as a state in the scan task (SCAN_ENCODER_CAL) so Stop still works.
enum { EC_SPIN = 1, EC_CAL, EC_STOPPING };
static struct {
    int phase;
    int64_t t_phase;
    int64_t t_sec, c_sec;      // speed check: counts at the last whole second
    int steady;                // seconds in a row at the right speed
    int64_t c_cal;             // counts when CAL_EN went high
    int result;                // MT6835_CAL_* once known
    bool seen_running;         // the chip said "calibrating" at least once
    char fail[80];
} ec;

static void run_mks_encoder_calibration(void)
{
    set_state(SCAN_ENCODER_CAL, "Encoder calibration running (base disconnected!)");
    motor_hold();
    motor_heartbeat_off();
    uint8_t result = 0;
    esp_err_t err = mks_calibrate_encoder(120000, &result);
    if (err == ESP_OK && result == 1) set_state(SCAN_DONE, "Encoder calibration succeeded");
    else set_state(SCAN_FAULT, err == ESP_OK ? "Encoder calibration failed" : "Encoder calibration: no answer");
    motor_forget_microstep();
}

static void start_mt6835_calibration(void)
{
    memset(&ec, 0, sizeof(ec));
    if (CONFIG_VLP_ENC_CAL_EN_GPIO < 0) {
        set_state(SCAN_FAULT, "Encoder CAL_EN pin not set in menuconfig");
        return;
    }
    if (motor_hold() != ESP_OK) {
        set_state(SCAN_FAULT, "Motor not answering (switching the motor on)");
        return;
    }
    bool stalled;
    if (motor_check(&stalled) != ESP_OK || stalled) {
        set_state(SCAN_FAULT, stalled ? stall_text() : "Motor not answering");
        return;
    }
    const float rpm = CONFIG_VLP_ENC_CAL_RPM;
    if (mt6835_set_autocal_rpm(rpm) != ESP_OK) {
        set_state(SCAN_FAULT, "Encoder: could not set the calibration speed band");
        return;
    }
    vlp_settings_t c;
    settings_get(&c);
    if (motor_start(rpm, c.direction, c.acc) != ESP_OK) {
        set_state(SCAN_FAULT, "Motor did not accept the start command");
        return;
    }
    memset(&sc, 0, sizeof(sc));
    headenc_read(&sc.start_counts, NULL, NULL, NULL);
    sc.min_counts = sc.max_counts = sc.last_counts = sc.start_counts;
    ec.phase = EC_SPIN;
    ec.t_phase = ec.t_sec = esp_timer_get_time();
    ec.c_sec = sc.start_counts;
    set_state(SCAN_ENCODER_CAL, "Encoder calibration: spinning up");
}

static void end_mt6835_calibration(int result, const char *fail)
{
    mt6835_cal_enable(false);
    motor_stop(0);
    ec.result = result;
    snprintf(ec.fail, sizeof(ec.fail), "%s", fail ? fail : "");
    ec.phase = EC_STOPPING;
    ec.t_phase = esp_timer_get_time();
    set_state(SCAN_ENCODER_CAL, "Encoder calibration: stopping");
}

static void encoder_calibration_tick(uint32_t tick, int64_t now)
{
    if (!ec.phase) return;   // MKS calibration ran in one go
    poll_encoder(false);
    if (ec.phase != EC_STOPPING && sc.consecutive_errors >= MAX_CONSECUTIVE_ERRORS) {
        end_mt6835_calibration(MT6835_CAL_FAILED, "Lost contact with the head encoder");
        return;
    }
    if (tick % 5 == 0 && motor_poll(false) == ESP_OK && motor_fault_bits() && ec.phase != EC_STOPPING) {
        end_mt6835_calibration(MT6835_CAL_FAILED, stall_text());
        return;
    }
    const float rpm = CONFIG_VLP_ENC_CAL_RPM;
    const double cpr = headenc_cpr();
    switch (ec.phase) {
    case EC_SPIN:
        // Steady speed first: within 5 % of the target for 2 s in a row.
        if (now - ec.t_sec >= 1000000) {
            double turns_per_min = fabs((double)(sc.last_counts - ec.c_sec)) / cpr * 60e6 / (double)(now - ec.t_sec);
            ec.steady = fabs(turns_per_min - rpm) < rpm * 0.05 ? ec.steady + 1 : 0;
            ec.t_sec = now;
            ec.c_sec = sc.last_counts;
            if (ec.steady >= 2) {
                mt6835_cal_enable(true);
                ec.c_cal = sc.last_counts;
                ec.phase = EC_CAL;
                ec.t_phase = now;
                set_state(SCAN_ENCODER_CAL, "Encoder calibration: calibrating");
            } else if (now - ec.t_phase > 20000000LL) {
                char m[80];
                snprintf(m, sizeof(m), "Head did not reach a steady %.0f RPM (%.1f)", rpm, turns_per_min);
                end_mt6835_calibration(MT6835_CAL_FAILED, m);
            }
        }
        break;
    case EC_CAL: {
        double turns = fabs((double)(sc.last_counts - ec.c_cal)) / cpr;
        float need_s = 64.0f * 60.0f / rpm;
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_st.progress = (float)(turns / 64.0) > 1 ? 1 : (float)(turns / 64.0);
        xSemaphoreGive(s_lock);
        if (tick % 50) break;
        int cs = mt6835_cal_state();
        char m[96];
        snprintf(m, sizeof(m), "Encoder calibration: %.0f of 64+ turns", turns);
        set_state(SCAN_ENCODER_CAL, m);
        if (cs == MT6835_CAL_RUNNING) ec.seen_running = true;
        // An old result can still read "ok" until the new run starts, so it only
        // counts once the chip has been seen calibrating, or well past 64 turns.
        if (cs == MT6835_CAL_OK && turns >= 64 && (ec.seen_running || turns >= 72)) end_mt6835_calibration(MT6835_CAL_OK, NULL);
        else if (cs == MT6835_CAL_FAILED) end_mt6835_calibration(MT6835_CAL_FAILED, "Encoder reported the calibration failed (uneven speed, or the magnet is off-centre)");
        else if (now - ec.t_phase > (int64_t)((need_s + 60.0f) * 1e6f))
            end_mt6835_calibration(MT6835_CAL_FAILED, cs < 0 ? "Encoder stopped answering" : "Encoder gave no calibration result");
        break;
    }
    case EC_STOPPING: {
        bool stopped = false;
        if (tick % 10) break;
        motor_stopped(&stopped);
        if (!stopped && now - ec.t_phase < STOP_TIMEOUT_US) break;
        motor_heartbeat_off();
        ec.phase = 0;
        if (ec.result != MT6835_CAL_OK) {
            headenc_refresh_cal_state();
            set_state(SCAN_FAULT, ec.fail[0] ? ec.fail : "Encoder calibration failed");
            break;
        }
        // Keep it: copy the result into the chip's EEPROM.
        esp_err_t err = mt6835_program_eeprom();
        headenc_refresh_cal_state();
        set_state(err == ESP_OK ? SCAN_DONE : SCAN_FAULT,
                  err == ESP_OK ? "Encoder calibrated and saved. Switch the scanner off and on to check it stays calibrated."
                                : "Encoder calibrated, but saving it in the chip failed (still used until power-off)");
        break;
    }
    }
}

static void run_encoder_calibration(void)
{
    if (headenc_kind() == HEADENC_MT6835) start_mt6835_calibration();
    else if (motor_kind() == MOTOR_MKS) run_mks_encoder_calibration();
    else set_state(SCAN_FAULT, "Nothing to calibrate: no MT6835 encoder answering");
}

static void scan_task(void *arg)
{
    const TickType_t period = pdMS_TO_TICKS(1000 / CONFIG_VLP_ENCODER_POLL_HZ);
    TickType_t wake = xTaskGetTickCount();
    uint32_t tick = 0;
    int64_t done_at = 0;
    for (;;) {
        vTaskDelayUntil(&wake, period ? period : 1);
        tick++;
        int64_t now = esp_timer_get_time();
        scan_state_t st = s_st.state;
        const scan_state_t st_before = st;

        scan_cmd_t cmd;
        while (xQueueReceive(s_cmds, &cmd, 0) == pdTRUE) {
            bool busy = st == SCAN_PRECHECK || st == SCAN_SPINUP || st == SCAN_RUNNING || st == SCAN_SPINDOWN ||
                        st == SCAN_ENCODER_CAL;
            switch (cmd) {
            case CMD_START:
            case CMD_START_CALIBRATION:
                if (!busy && !s_hold) begin_scan(cmd == CMD_START_CALIBRATION);   // phone: no delay
                break;
            case CMD_BUTTON:
                if (st == SCAN_COUNTDOWN) set_state(SCAN_IDLE, "Start cancelled");
                else if (!busy && !s_hold) start_countdown();
                break;
            case CMD_STOP:
                if (st == SCAN_COUNTDOWN) {
                    set_state(SCAN_IDLE, "Start cancelled");
                } else if (st == SCAN_PRECHECK && sc.t_wait) {
                    sc.t_wait = 0;
                    set_state(SCAN_IDLE, "Start cancelled");
                } else if (st == SCAN_SPINUP) {
                    // Motor not started yet: just close the file.
                    sc.user_stop = true;
                    rawlog_event(now, EV_USER_STOP, "stop pressed");
                    sc.t_stop_req = sc.t_stopped = now;
                    set_state(SCAN_SPINDOWN, "Stopping");
                } else if (st == SCAN_RUNNING) {
                    sc.user_stop = true;
                    rawlog_event(now, EV_USER_STOP, "stop pressed");
                    sc.duration_s = 0;   // RUNNING sees the time is up and stops
                } else if (st == SCAN_ENCODER_CAL && ec.phase && ec.phase != EC_STOPPING) {
                    end_mt6835_calibration(MT6835_CAL_FAILED, "Encoder calibration stopped by user");
                }
                break;
            case CMD_RELEASE_STALL:
                if (!busy) {
                    bool ok = motor_release_stall() == ESP_OK;
                    xSemaphoreTake(s_lock, portMAX_DELAY);
                    s_st.stalled = !ok;
                    xSemaphoreGive(s_lock);
                    set_state(SCAN_IDLE, ok ? "Stall released" : "Could not release stall");
                }
                break;
            case CMD_ENCODER_CALIBRATION:
                if (!busy && !s_hold) run_encoder_calibration();
                break;
            case CMD_RELOAD_CALIBRATION:
                if (!busy) load_calibration_file();
                break;
            case CMD_DRIVER_READ:
            case CMD_DRIVER_WRITE:
                if (busy) {
                    s_drv_err = ESP_ERR_INVALID_STATE;
                    snprintf(s_drv_msg, sizeof(s_drv_msg), "Not while scanning");
                } else if (motor_kind() != MOTOR_MKS) {
                    s_drv_err = ESP_ERR_NOT_SUPPORTED;
                    snprintf(s_drv_msg, sizeof(s_drv_msg), motor_kind() == MOTOR_DDT ? "The brushless motor has no driver settings" : "Motor not answering");
                } else {
                    mks_config_t cur;
                    s_drv_err = mks_read_config(&cur);
                    if (s_drv_err != ESP_OK) {
                        snprintf(s_drv_msg, sizeof(s_drv_msg), "Motor driver not answering");
                    } else if (cmd == CMD_DRIVER_READ) {
                        s_drv_cfg = cur;
                    } else {
                        s_drv_err = mks_write_config(&s_drv_cfg, &cur, s_drv_msg, sizeof(s_drv_msg));
                        motor_forget_microstep();   // re-read before the next scan
                        if (mks_read_config(&cur) == ESP_OK) s_drv_cfg = cur;
                    }
                }
                xSemaphoreGive(s_drv_done);
                break;
            }
            st = s_st.state;
        }
        // A new state from a command: a DONE/FAULT shown before it must not
        // shorten the 10 s display of the next one.
        if (st != st_before) done_at = 0;

        switch (st) {
        case SCAN_PRECHECK:
            // Waiting for a resting puck (begin_scan). Check again, then record.
            if (!sc.t_wait || tick % 10) break;
            if (puck_ready()) {
                bool stalled;
                const char *why = precheck(sc.rpm, sc.duration_s, &stalled);
                sc.t_wait = 0;
                if (why) {
                    xSemaphoreTake(s_lock, portMAX_DELAY);
                    s_st.stalled = stalled;
                    xSemaphoreGive(s_lock);
                    set_state(SCAN_FAULT, why);
                } else {
                    open_scan(sc.calibration);
                }
            } else if (!puck_resting() || now - sc.t_wait > PUCK_WAKE_TIMEOUT_US) {
                sc.t_wait = 0;
                set_state(SCAN_FAULT, "The lidar did not spin up (no data from the VLP-16)");
            }
            break;
        case SCAN_COUNTDOWN:
            if (s_hold) {
                set_state(SCAN_IDLE, "Start cancelled (firmware update)");
            } else if (now >= s_countdown_end) {
                begin_scan(false);
            } else {
                xSemaphoreTake(s_lock, portMAX_DELAY);
                s_st.countdown_ms = (uint32_t)((s_countdown_end - now) / 1000);
                xSemaphoreGive(s_lock);
            }
            break;
        case SCAN_ENCODER_CAL:
            encoder_calibration_tick(tick, now);
            break;
        case SCAN_SPINUP:
            poll_encoder(true);
            if (now - sc.t_start >= PRE_ROLL_US) {
                if (motor_start(sc.rpm, sc.cfg.direction, sc.cfg.acc) != ESP_OK) {
                    fault("Motor did not accept the start command");
                    break;
                }
                sc.t_motion = esp_timer_get_time();
                rawlog_event(sc.t_motion, EV_MOTOR_START, NULL);
                set_state(SCAN_RUNNING, NULL);
            }
            break;
        case SCAN_RUNNING:
            poll_encoder(true);
            if (sc.consecutive_errors >= MAX_CONSECUTIVE_ERRORS) {
                fault(headenc_kind() == HEADENC_MT6835 ? "Lost contact with the head encoder" : "Lost contact with the motor driver");
                break;
            }
            // Brushless: re-send the speed (it has no heartbeat) and log what it says.
            if (tick % MOTOR_POLL_DIV == 0) {
                if (motor_poll(true) != ESP_OK) {
                    if (++sc.motor_errors >= MAX_CONSECUTIVE_ERRORS / 2) {
                        fault("Lost contact with the motor");
                        break;
                    }
                } else {
                    sc.motor_errors = 0;
                    xc_tick(now, counts_to_deg(sc.last_counts - sc.start_counts));
                }
                if (motor_fault_bits()) {
                    xSemaphoreTake(s_lock, portMAX_DELAY);
                    s_st.stalled = true;
                    xSemaphoreGive(s_lock);
                    fault(stall_text());
                    break;
                }
            }
            if (tick % 50 == 0) {
                bool stalled = false;
                if (motor_check(&stalled) == ESP_OK && stalled) {
                    xSemaphoreTake(s_lock, portMAX_DELAY);
                    s_st.stalled = true;
                    xSemaphoreGive(s_lock);
                    fault(motor_kind() == MOTOR_DDT ? stall_text() : "Motor stalled");
                    break;
                }
            }
            if (tick % 50 == 25) {
                // A card pulled mid-scan (or a dying card) shows up as a failed
                // write. Stop at once with a clear fault instead of spinning on.
                rawlog_stats_t rs;
                rawlog_get_stats(&rs);
                if (rs.write_error) {
                    fault(rawlog_error_text("SD card write failed"));
                    break;
                }
            }
            {
                float p = sc.duration_s ? (float)(now - sc.t_motion) / (sc.duration_s * 1e6f) : 1.0f;
                xSemaphoreTake(s_lock, portMAX_DELAY);
                s_st.progress = p > 1 ? 1 : p;
                xSemaphoreGive(s_lock);
            }
            if (now - sc.t_motion >= (int64_t)sc.duration_s * 1000000LL) {
                motor_stop(sc.cfg.acc);
                sc.t_stop_req = esp_timer_get_time();
                rawlog_event(sc.t_stop_req, EV_STOP_REQUESTED, NULL);
                set_state(SCAN_SPINDOWN, "Stopping");
            }
            break;
        case SCAN_SPINDOWN: {
            poll_encoder(true);
            if (tick % MOTOR_POLL_DIV == 0) motor_poll(true);
            if (!sc.t_stopped && tick % 10 == 0) {
                bool stopped = false;
                if ((motor_stopped(&stopped) == ESP_OK && stopped) || now - sc.t_stop_req > STOP_TIMEOUT_US) {
                    sc.t_stopped = now;
                    rawlog_event(now, EV_MOTOR_STOPPED, NULL);
                }
            }
            if (sc.t_stopped && now - sc.t_stopped >= POST_ROLL_US) {
                finish_scan();
                done_at = esp_timer_get_time();
            }
            break;
        }
        case SCAN_DONE:
        case SCAN_FAULT:
            if (!done_at) done_at = now;
            // Results stay on the indicator for 10 s, then back to idle.
            if (now - done_at > 10000000LL) {
                done_at = 0;
                set_state(SCAN_IDLE, "Ready");
            }
            // keep the idle readiness check running
            __attribute__((fallthrough));
        case SCAN_IDLE:
            if (tick % 50 == 0) {
                // 2 Hz: angle for the phone + "would a scan start?" for the indicator.
                // Nothing answered yet (or it went away): ask again every 2 s,
                // the MT6835 every 5 s, so parts plugged in later are found.
                if (motor_kind() == MOTOR_NONE && tick % 200 == 0) motor_probe();
                if (headenc_kind() != HEADENC_MT6835 && CONFIG_VLP_ENC_CS_GPIO >= 0 && tick % 500 == 0) headenc_probe();
                poll_encoder(false);
                bool stalled = false;
                bool answered = motor_check(&stalled) == ESP_OK;
                xSemaphoreTake(s_lock, portMAX_DELAY);
                s_st.mks_ok = answered;
                xSemaphoreGive(s_lock);
                if (!answered && motor_kind() != MOTOR_NONE && ++s_idle_misses >= 10) {
                    motor_probe();   // ten misses in a row (5 s): find out what is there now
                    s_idle_misses = 0;
                } else if (answered) {
                    s_idle_misses = 0;
                }
                // Between scans: motor off so the head turns freely (not
                // after a stall, so it stays visible until released).
                vlp_settings_t c;
                settings_get(&c);
                if (st == SCAN_IDLE && c.motor_free && !s_motor_free && !stalled && s_st.mks_ok && !s_hold) {
                    if (motor_set_free(true) == ESP_OK) {
                        s_motor_free = true;
                        ESP_LOGI(TAG, "motor off between scans (head turns freely)");
                    }
                } else if (s_motor_free && !c.motor_free) {
                    motor_hold();
                }
                if (s_motor_free) stalled = false;   // hand-turning may raise it; cleared at the next start
                const char *why = NULL;
                if (s_hold) why = "Updating firmware";
                else if (puck_busy()) why = "Changing the lidar return mode";
                else if (!rawlog_sd_ok()) why = "No SD card";
                // A resting puck sends nothing and is fine, unless it stopped answering too.
                else if (puck_resting() && !puck_reachable()) why = "No contact with the VLP-16";
                else if (!puck_resting() && vlp_rx_packets_per_s() < MIN_LIDAR_PPS) why = "No data from the VLP-16";
                else if (!s_st.mks_ok) why = "Motor not answering";
                else if (stalled) why = motor_kind() == MOTOR_DDT ? stall_text() : "Motor stalled";
                else if (headenc_kind() == HEADENC_NONE) why = "No head encoder";
                else if (headenc_status() & MT6835_ST_WEAK_FIELD) why = "Encoder magnet too weak (check the magnet gap, 1-3 mm)";
                else if (battery_present() && battery_mv() < CONFIG_VLP_BATTERY_REFUSE_MV) why = "Battery too low";
                xSemaphoreTake(s_lock, portMAX_DELAY);
                s_st.ready = why == NULL;
                s_st.stalled = stalled;
                snprintf(s_st.not_ready_reason, sizeof(s_st.not_ready_reason), "%s", why ? why : "");
                xSemaphoreGive(s_lock);
            }
            break;
        default:
            break;
        }
    }
}

esp_err_t scan_init(void)
{
    s_lock = xSemaphoreCreateMutex();
    s_cmds = xQueueCreate(8, sizeof(scan_cmd_t));
    s_drv_done = xSemaphoreCreateBinary();
    s_st.state = SCAN_IDLE;
    snprintf(s_st.message, sizeof(s_st.message), "Ready");
    esp_err_t err = motor_init();
    if (err != ESP_OK) return err;
    s_st.mks_ok = motor_kind() != MOTOR_NONE;
    ESP_LOGI(TAG, "motor: %s, head encoder: %s", motor_name(), headenc_name());
    load_calibration_file();
    xTaskCreatePinnedToCore(scan_task, "scan", 6144, NULL, 18, NULL, 1);
    return ESP_OK;
}
