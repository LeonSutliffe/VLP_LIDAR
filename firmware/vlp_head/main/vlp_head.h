// Shared declarations for the VLP_LIDAR head firmware.
// Design: docs/esp32p4/ARCHITECTURE.md. Raw format: docs/esp32p4/RAW_FORMAT.md.
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "esp_err.h"

#define VLP_FW_VERSION "0.1.0"
// Hard limits on one scan's length (Leon: never more than 10 minutes).
#define SCAN_MIN_S 5
#define SCAN_MAX_S 600

// ---------- settings (settings.c) ----------
typedef struct {
    char project[48];
    char scan_name[48];        // name for the next scan; cleared after use
    char note[128];            // free text for the next scan's header; cleared after use
    float rpm;
    uint32_t duration_s;
    uint8_t direction;         // 0 or 1, MKS direction bit
    uint8_t acc;               // MKS acceleration byte for start/stop ramps
    uint32_t scans_since_cal;
    int64_t last_cal_epoch_s;  // 0 = never / unknown
    char cal_at[40];           // calibrated_at last seen in /sdcard/vlp_calibration.json
    uint32_t scan_counter;
    char wifi_ssid[33];
    char wifi_pass[65];
    char sta_ip[16];           // home WiFi static address; "" = DHCP
    char sta_gw[16];           // "" = same network, .1
    char sta_mask[16];         // "" = 255.255.255.0
    char ap_pass[65];
    uint8_t puck_rest;         // 1 = stop the VLP-16 (motor + lasers) when idle
    uint8_t motor_free;        // 1 = switch the head motor off when idle (turns by hand)
} vlp_settings_t;

esp_err_t settings_init(void);
void settings_get(vlp_settings_t *out);
esp_err_t settings_set(const vlp_settings_t *in);   // validates + saves to NVS
bool settings_fresh(void);   // nothing saved on this board yet (new or wiped)
// Recent projects for the phone's picker: names scans were saved under, newest first.
#define RECENT_PROJECTS_MAX 8
void settings_note_project(const char *project);    // call when a scan starts
int settings_recent_projects(char out[][48], int max);

// Wall clock from the phone. 0 until set.
void clock_set_epoch_us(int64_t epoch_us);
int64_t clock_epoch_offset_us(void);                 // epoch_us - esp_timer_get_time()
int64_t clock_epoch_s(void);                         // 0 if unknown

// ---------- MKS SERVO42D over RS485 (mks.c) ----------
#define MKS_COUNTS_PER_REV 16384
esp_err_t mks_init(void);
esp_err_t mks_read_version(uint8_t *hw, uint8_t fw[3], bool *calibrated);
esp_err_t mks_read_microstep(int *microstep);
esp_err_t mks_read_cumulative(int64_t *counts, uint32_t *rtt_us, int64_t *t_mid_us);
esp_err_t mks_read_stall(bool *stalled);
esp_err_t mks_release_stall(void);
esp_err_t mks_read_motor_status(uint8_t *status);   // 1 = stopped
esp_err_t mks_set_enable(bool en);
esp_err_t mks_run_speed(uint8_t dir, uint16_t wire_speed, uint8_t acc);
esp_err_t mks_stop_speed(uint8_t acc);
esp_err_t mks_set_heartbeat_ms(uint32_t ms);
esp_err_t mks_calibrate_encoder(uint32_t timeout_ms, uint8_t *result); // 1 ok, 2 failed
uint32_t mks_error_count(void);

// Driver settings shown on the phone's advanced page. Stored in the MKS
// driver's own flash, not on the P4.
typedef struct {
    int work_mode;        // 3 SR_OPEN, 4 SR_CLOSE, 5 SR_vFOC (bus modes)
    int current_ma;       // working current
    int hold_pct;         // holding current 10..90 % (OPEN/CLOSE modes)
    int microstep;        // 1..256
    bool interpolation;   // "MPlyer"
    bool overcurrent;     // overcurrent protection
} mks_config_t;
#define MKS_MAX_CURRENT_MA 3000
esp_err_t mks_read_config(mks_config_t *out);
esp_err_t mks_write_config(const mks_config_t *cfg, const mks_config_t *old, char *msg, size_t msg_len);

// ---------- VLP-16 receive over Ethernet (vlp_rx.c) ----------
esp_err_t vlp_rx_init(void);
uint32_t vlp_rx_packets_per_s(void);
uint8_t vlp_rx_return_mode(void);                    // 0x37/0x38/0x39, 0 unknown
bool vlp_rx_link_up(void);
uint32_t vlp_rx_puck_ip(void);                       // source of the data packets (network order), 0 = none yet
#define VLP_RETURN_STRONGEST 0x37
#define VLP_RETURN_LAST      0x38
#define VLP_RETURN_DUAL      0x39

// ---------- settings on the VLP-16 itself (puck.c) ----------
// Phone Settings -> Lidar return mode. Runs in the background; refused while
// scanning. The puck keeps it (saved in its own memory).
esp_err_t puck_set_return_mode(uint8_t code);
bool puck_busy(void);
const char *puck_result(void);          // last change's message, "" if none
const char *puck_mode_name(uint8_t code);   // strongest / last / dual / ""
// Resting between scans (settings puck_rest). puck_wake() asks for spin-up
// and restarts the idle timer (returns at once). puck_resting(): set to rest
// by us, or still spinning back up. puck_ready(): at speed and sending data.
// puck_reachable(): a resting puck still answers its web page.
void puck_rest_init(void);
void puck_wake(void);
bool puck_resting(void);
bool puck_ready(void);
bool puck_reachable(void);

// ---------- raw logger to SD (rawlog.c) ----------
#define REC_ENCODER 1
#define REC_EVENT   2
#define REC_HEADER  3
#define REC_FOOTER  4
#define REC_BATTERY 5

#define EV_MOTOR_START     1
#define EV_SPEED_REACHED   2
#define EV_STOP_REQUESTED  3
#define EV_MOTOR_STOPPED   4
#define EV_USER_STOP       5
#define EV_WARNING        10
#define EV_FAULT          11

typedef struct {
    uint32_t lidar_packets;
    uint32_t position_packets;
    uint32_t max_lidar_gap_ms;
    uint32_t dropped;          // ring buffer full
    uint32_t sd_stalls;        // writes slower than 200 ms
    uint64_t bytes;
    uint32_t parts;            // scan.pcap + scan_002.pcap ... (FAT32 4 GB limit)
    bool write_error;
} rawlog_stats_t;

esp_err_t rawlog_init(void);
bool rawlog_sd_ok(void);
uint64_t rawlog_sd_free_bytes(void);
uint64_t rawlog_sd_total_bytes(void);
// Phone Settings -> "Format SD card": wipes the card to FAT32 in the
// background (keeps vlp_calibration.json). Refused while scanning.
esp_err_t rawlog_sd_format(void);
esp_err_t rawlog_sd_selftest(uint32_t mb, int bus);   // bus = SD_TRIES index to re-mount with (-1 keep)   // background write test, result in rawlog_sd_selftest_result()
const char *rawlog_sd_selftest_result(void);
const char *rawlog_sd_bus(void);            // e.g. "4-bit 40 MHz"
const char *rawlog_sd_state(void);          // ok | not_fat32 | none | formatting
const char *rawlog_sd_format_result(void);  // last format's message, "" if none
// Phone Settings -> SD card scan list. Both refuse (INVALID_STATE) while a
// scan, format or card check is using the card; NOT_FOUND = no card / no
// such scan; INVALID_ARG = not a "<project>/<scan>" name (scanpath.h).
struct cJSON;
esp_err_t rawlog_list_scans(struct cJSON *out);   // appends {path, bytes, time}
esp_err_t rawlog_delete_scan(const char *rel);
// Small files in the card's top folder (the settings backup). Same card
// rules as the scan list. read: *out is malloc'd (caller frees), NOT_FOUND =
// no card or no file. write: replaces the file safely.
#define RAWLOG_SETTINGS_FILE "vlp_settings.json"
esp_err_t rawlog_read_small(const char *name, char **out, size_t *len);
esp_err_t rawlog_write_small(const char *name, const char *data, size_t len);
// Highest scan number in any <project>/<NNNN_...> folder on the card, 0 if none.
uint32_t rawlog_highest_scan_number(void);
// Opens <project>/<name>/scan.pcap (name made unique), writes the header record.
// Past ~4 GB the scan continues in scan_002.pcap, scan_003.pcap, ...
esp_err_t rawlog_start(const char *project, const char *name, const char *header_json, char *dir_out, size_t dir_len);
bool rawlog_active(void);
// Queue one UDP payload for the file. t_us = esp_timer time.
void rawlog_udp(int64_t t_us, uint32_t src_ip_be, uint16_t sport, uint16_t dport, const void *data, size_t len);
void rawlog_record(int64_t t_us, uint8_t type, const void *body, size_t len);
void rawlog_event(int64_t t_us, uint16_t code, const char *text);
void rawlog_get_stats(rawlog_stats_t *out);
const char *rawlog_error_text(const char *fallback);   // why the last SD write/create failed (fallback if unknown)
// Writes the footer, closes the file, writes scan.json. Blocks until done.
esp_err_t rawlog_stop(const char *footer_json, uint32_t timeout_ms);

// ---------- scan state machine (scan.c) ----------
typedef enum {
    SCAN_IDLE = 0, SCAN_PRECHECK, SCAN_SPINUP, SCAN_RUNNING, SCAN_SPINDOWN,
    SCAN_DONE, SCAN_FAULT, SCAN_ENCODER_CAL,
    SCAN_COUNTDOWN,            // button pressed: waiting before the scan starts
} scan_state_t;

typedef enum {
    CMD_START = 1, CMD_START_CALIBRATION, CMD_STOP, CMD_RELEASE_STALL, CMD_ENCODER_CALIBRATION,
    CMD_DRIVER_READ, CMD_DRIVER_WRITE, CMD_RELOAD_CALIBRATION,
    CMD_BUTTON,                // short press: start the countdown, or cancel it
} scan_cmd_t;

typedef struct {
    scan_state_t state;
    bool calibration_scan;
    char message[96];          // human readable, shown on the phone
    char last_result[8];       // ok / warn / fail / ""
    char last_dir[112];
    float head_deg;            // since scan start (or since boot when idle)
    float progress;            // 0..1 during a scan
    bool mks_ok;
    bool stalled;
    bool ready;                // pre-checks would pass right now
    char not_ready_reason[64];
    uint32_t countdown_ms;     // SCAN_COUNTDOWN: time left before the scan starts
    uint32_t countdown_total_ms;
} scan_status_t;

esp_err_t scan_init(void);
// Advanced page: read/write the motor driver's settings. Only while idle;
// blocks up to a few seconds.
esp_err_t scan_driver_read(mks_config_t *out);
esp_err_t scan_driver_write(const mks_config_t *cfg, char *msg, size_t msg_len);
esp_err_t scan_command(scan_cmd_t cmd);
// WiFi update: while held, no scan starts (button or phone).
void scan_hold(bool on);
bool scan_busy(void);                // a scan or encoder calibration is under way
bool scan_motor_free(void);          // head motor switched off between scans (setting motor_free)
void scan_get_status(scan_status_t *out);
bool scan_calibration_stale(void);
// The last mount calibration scan since boot (folder + lidar packet count),
// for the phone's calibration download. false if none yet.
bool scan_last_calibration(char *dir, size_t dir_len, uint32_t *lidar_packets);
// Saves a new /sdcard/vlp_calibration.json (the phone's result) and loads it
// as if the PC app had written it. Refused while a scan is running.
esp_err_t scan_save_calibration(const char *json);

// ---------- button, indicator, battery (io.c) ----------
esp_err_t io_init(void);
uint32_t battery_mv(void);       // 0 if no divider fitted
bool battery_present(void);
int battery_pct(void);           // rough charge left, -1 if no divider fitted
// Correct the reading so it shows actual_mv now (multimeter across the pack);
// 0 clears the correction. Saved in NVS.
esp_err_t battery_calibrate(uint32_t actual_mv);
uint32_t battery_trim(void);     // x10000, 10000 = no correction
esp_err_t battery_set_trim(uint32_t trim);   // settings restore; INVALID_ARG if out of range

// ---------- settings backup on the SD card (backup.c) ----------
// Phone Settings -> SD card -> Settings backup. /sdcard/vlp_settings.json
// holds every saved setting (WiFi passwords included, Leon's choice), the
// battery correction and the motor driver's settings. Format keeps it.
// Once this scanner has backed up or restored once, every settings save on
// the phone refreshes the backup (backup_auto). A fresh board never
// overwrites a card's backup by itself, so its first job can be a restore.
struct cJSON;
esp_err_t backup_save(char *msg, size_t msg_len);
esp_err_t backup_restore(char *msg, size_t msg_len, bool *restart);
esp_err_t backup_info(struct cJSON *out);   // what the card's backup holds
void backup_auto(bool force);               // after a phone settings save (force: driver changed)
bool backup_offer(void);                    // fresh board + a backup on the card

// ---------- WiFi + phone page (webui.c) ----------
esp_err_t webui_init(void);
const char *webui_ip(void);
// The hotspot's own address. A public-looking one on purpose: some Android
// phones skip the sign-in pop-up when the check address answers with a
// private one (192.168.x.x). Nothing on the hotspot reaches the internet.
#define VLP_AP_IP_STR "4.3.2.1"
#define VLP_AP_IP_HOST 0x04030201u   // same, as a number (host order)
// Hotspot sign-in pop-up (captive.c): DNS + redirect for hotspot clients only.
struct esp_netif_obj;
struct httpd_req;
void captive_init(struct esp_netif_obj *ap_netif);
void captive_http(void *srv);   // httpd_handle_t
bool captive_wrong_host(struct httpd_req *r);
esp_err_t captive_redirect(struct httpd_req *r);

// ---------- WiFi firmware update (ota.c) ----------
struct httpd_req;
void ota_boot_check(void);                 // at boot: notes a trial run or a failed update
void ota_startup_done(bool web_ok);        // keeps a new firmware once WiFi + page are up
const char *ota_build(void);               // build id of the running firmware (git describe)
const char *ota_notice(void);              // "" or a note about updates for the phone
bool ota_trial(void);                      // new firmware not yet confirmed good
// Receives a firmware image as the request body, installs it and restarts.
esp_err_t ota_receive(struct httpd_req *r, char *msg, size_t msg_len);
