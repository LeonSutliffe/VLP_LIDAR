// Raw scan logger: PSRAM ring buffer -> pcap file on the microSD card.
// Producers (lidar receive, scan task, battery) never block: if the ring is
// full the record is dropped and counted, so a slow card can never stall
// lidar receive or the motor loop.
#include <dirent.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <sys/stat.h>
#include <unistd.h>
#include "driver/gpio.h"
#include "driver/sdmmc_host.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_vfs_fat.h"
#include "freertos/FreeRTOS.h"
#include "freertos/ringbuf.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "lwip/inet.h"
#include "sd_pwr_ctrl.h"
#include "sd_pwr_ctrl_by_on_chip_ldo.h"
#include "sdkconfig.h"
#include "sdmmc_cmd.h"
#include "cJSON.h"
#include "pcap_frame.h"
#include "scanpath.h"
#include "vlp_head.h"

static const char *TAG = "rawlog";

#define MOUNT "/sdcard"
#define RING_BYTES (16 * 1024 * 1024)
#define HEAD_PORT 2370
#define CTRL_CLOSE 0xFFFF
#define FSYNC_EVERY_US 2000000
#define STALL_US 200000
// FAT32 files stop at 4 GiB - 1, so a long scan carries on in scan_002.pcap,
// scan_003.pcap, ... (each a complete pcap). Single return reaches this after
// ~70 min, dual after ~35 min. The PC app reads the parts as one scan.
#define PART_MAX_BYTES 4000000000ULL

typedef struct {
    int64_t t_us;
    uint32_t src_ip;
    uint16_t sport, dport;
    uint16_t len;
    uint16_t pad;
} item_hdr_t;

static sdmmc_card_t *s_card;
static bool s_sd_ok;
static RingbufHandle_t s_ring;
static volatile bool s_active;
static FILE *s_file;
static char s_dir[112];
static int64_t s_epoch_offset_us;
static uint32_t s_dst_ip;
static rawlog_stats_t s_stats;
static volatile bool s_need_remount;   // an SD write/open failed: re-initialise the card before the next scan
static char s_err_msg[96];   // first SD write failure of the current scan, for the phone
static int64_t s_last_lidar_t;
static SemaphoreHandle_t s_closed;
static char *s_footer;
static uint8_t *s_iobuf;
static uint64_t s_part_bytes;   // bytes in the open part file

static esp_err_t s_sd_err = ESP_ERR_INVALID_STATE;   // last mount result
static volatile bool s_formatting;
static volatile bool s_probing;   // sd_watch is mounting or checking the card
static volatile bool s_deleting;  // the phone is listing or deleting scans
static char s_format_msg[160];
static portMUX_TYPE s_fmt_mux = portMUX_INITIALIZER_UNLOCKED;

bool rawlog_sd_ok(void) { return s_sd_ok; }
bool rawlog_active(void) { return s_active; }
const char *rawlog_error_text(const char *fallback) { return s_err_msg[0] ? s_err_msg : fallback; }
void rawlog_get_stats(rawlog_stats_t *out) { *out = s_stats; }

uint64_t rawlog_sd_free_bytes(void)
{
    uint64_t total = 0, free_b = 0;
    if (!s_sd_ok || esp_vfs_fat_info(MOUNT, &total, &free_b) != ESP_OK) return 0;
    return free_b;
}

uint64_t rawlog_sd_total_bytes(void)
{
    uint64_t total = 0, free_b = 0;
    if (!s_sd_ok || esp_vfs_fat_info(MOUNT, &total, &free_b) != ESP_OK) return 0;
    return total;
}

// SD card, mounted the way Waveshare's P4-NANO BSP does it: slot 0 (IO MUX
// pins), card IO bank on on-chip LDO 4 at 3.3 V, GPIO45 (the card's power
// switch) left alone. Tested 2026-12-29: a 64 GB card mounts this way; a
// 16 GB card that reads fine on a PC never finishes power-up in this slot
// whatever the bus setup or supply, so some cards just don't work here.
// Tries 1-bit 40 MHz first (see SD_TRIES) and falls back to slower ones, keeping the first
// that works.
static sd_pwr_ctrl_handle_t s_sd_pwr;
static const char *s_bus = "";   // bus setup the card is mounted with

typedef struct {
    const char *name;
    int width;
    int freq_khz;
} sd_try_t;

// 1-bit only: on Leon's P4-NANO every 4-bit setup (40, 20 and 10 MHz)
// failed sustained writes with EIO after 7-9 s and knocked the C6 WiFi link
// over at the same moment, while 1-bit 20 MHz wrote 300 MB cleanly
// (self-test, 2026-12-30). Single return needs ~1 MB/s, dual ~1.9 MB/s.
static const sd_try_t SD_TRIES[] = {
    {"1-bit 40 MHz", 1, SDMMC_FREQ_HIGHSPEED},
    {"1-bit 20 MHz", 1, SDMMC_FREQ_DEFAULT},
    {"1-bit 10 MHz", 1, 10000},
    {"4-bit 40 MHz (test only)", 4, SDMMC_FREQ_HIGHSPEED},
};
#define SD_TRIES_AUTO 3   // the 4-bit entry is only used by the self-test

static esp_err_t sd_try(const sd_try_t *t, bool format_if_unreadable)
{
    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.slot = SDMMC_HOST_SLOT_0;
    host.max_freq_khz = t->freq_khz;
    host.pwr_ctrl_handle = s_sd_pwr;
    sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();
    slot.width = t->width;
    slot.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;
    esp_vfs_fat_sdmmc_mount_config_t mcfg = {
        .format_if_mount_failed = format_if_unreadable,
        .max_files = 4,
        .allocation_unit_size = 32 * 1024,
    };
    return esp_vfs_fat_sdmmc_mount(MOUNT, &host, &slot, &mcfg, &s_card);
}

// A card can mount and read fine yet fail big multi-block writes at a bus
// speed the slot can't carry (Leon's 64 GB card on 2026-12-30: every scan
// failed with EIO at the first 64 KB flush). So each setup is only kept if
// a 1 MB test write and read-back works; otherwise the next, slower one is
// tried.
#define WTEST_PATH MOUNT "/.vlp_wtest"
#define WTEST_CHUNK (32 * 1024)
#define WTEST_CHUNKS 32
static esp_err_t sd_write_test(void)
{
    uint8_t *buf = heap_caps_malloc(WTEST_CHUNK, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
    if (!buf) return ESP_ERR_NO_MEM;
    esp_err_t err = ESP_OK;
    FILE *f = fopen(WTEST_PATH, "wb");
    if (!f) err = ESP_FAIL;
    for (int i = 0; f && err == ESP_OK && i < WTEST_CHUNKS; i++) {
        memset(buf, (uint8_t)(0xA5 ^ i), WTEST_CHUNK);
        if (fwrite(buf, 1, WTEST_CHUNK, f) != WTEST_CHUNK) err = ESP_FAIL;
    }
    if (f) {
        if (fflush(f) != 0 || fsync(fileno(f)) != 0) err = ESP_FAIL;
        fclose(f);
    }
    if (err == ESP_OK && (f = fopen(WTEST_PATH, "rb")) != NULL) {
        for (int i = 0; err == ESP_OK && i < WTEST_CHUNKS; i++) {
            if (fread(buf, 1, WTEST_CHUNK, f) != WTEST_CHUNK) err = ESP_FAIL;
            for (int k = 0; err == ESP_OK && k < WTEST_CHUNK; k += 997)
                if (buf[k] != (uint8_t)(0xA5 ^ i)) err = ESP_ERR_INVALID_CRC;
        }
        fclose(f);
    } else if (err == ESP_OK) {
        err = ESP_FAIL;
    }
    int e = errno;
    unlink(WTEST_PATH);
    free(buf);
    if (err != ESP_OK) ESP_LOGW(TAG, "SD write test failed: %s, errno %d (%s)", esp_err_to_name(err), e, strerror(e));
    return err;
}

static esp_err_t mount_sd(void)
{
#if CONFIG_VLP_SD_PWR_EN_GPIO >= 0
    gpio_set_direction(CONFIG_VLP_SD_PWR_EN_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level(CONFIG_VLP_SD_PWR_EN_GPIO, 0);
    vTaskDelay(pdMS_TO_TICKS(50));
#endif
    esp_err_t err;
    if (s_sd_pwr == NULL) {
        sd_pwr_ctrl_ldo_config_t ldo = {.ldo_chan_id = 4};
        err = sd_pwr_ctrl_new_on_chip_ldo(&ldo, &s_sd_pwr);
        if (err != ESP_OK) ESP_LOGE(TAG, "SD LDO 4 setup failed: %s", esp_err_to_name(err));
    }

    for (size_t i = 0; i < SD_TRIES_AUTO; i++) {
        const sd_try_t *t = &SD_TRIES[i];
        err = sd_try(t, false);
        if (err == ESP_OK && sd_write_test() != ESP_OK) {
            ESP_LOGW(TAG, "SD card mounts at %s but can't write reliably there; trying slower", t->name);
            esp_vfs_fat_sdcard_unmount(MOUNT, s_card);
            s_card = NULL;
            err = ESP_ERR_INVALID_RESPONSE;
            continue;
        }
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "SD card mounted (%s, write test ok)", t->name);
            s_bus = t->name;
            sdmmc_card_print_info(stdout, s_card);
            return ESP_OK;
        }
        if (err == ESP_FAIL) {
            ESP_LOGE(TAG, "SD card found but it isn't FAT32 (format it on a PC as FAT32)");
            return err;
        }
        ESP_LOGW(TAG, "SD card not answering at %s: %s", t->name, esp_err_to_name(err));
    }
    ESP_LOGE(TAG, "no SD card, or a card that doesn't work in this slot (try another card)");
    return err;
}


// ---------- Format SD card (phone Settings) ----------
// Wipes the card to FAT32, any size, with one partition covering the whole
// card (a PC reads it as normal). Works on a card that answered at boot but
// wouldn't mount (exFAT, NTFS, blank), and on one put in after boot. The
// mount calibration file is read first and written back, so a format
// doesn't lose it. Runs in its own task: a big card takes several seconds
// and the web server must keep answering status polls meanwhile.
#define CAL_KEEP_PATH MOUNT "/vlp_calibration.json"
#define SET_KEEP_PATH MOUNT "/" RAWLOG_SETTINGS_FILE   // settings backup (backup.c)
#define CAL_KEEP_MAX 16384

static char *read_small_file(const char *path, size_t *len)
{
    FILE *f = fopen(path, "rb");
    if (!f) return NULL;
    char *buf = malloc(CAL_KEEP_MAX);
    size_t n = buf ? fread(buf, 1, CAL_KEEP_MAX, f) : 0;
    bool whole = feof(f);
    fclose(f);
    if (!buf || n == 0 || !whole) {
        free(buf);
        return NULL;
    }
    *len = n;
    return buf;
}

static bool put_file(const char *path, const char *data, size_t len)
{
    FILE *f = fopen(path, "wb");
    if (!f) return false;
    bool done = fwrite(data, 1, len, f) == len;
    if (fflush(f) != 0 || fsync(fileno(f)) != 0) done = false;
    fclose(f);
    return done;
}

// Card not mounted: bring it up, letting the mount format it if it holds no
// FAT filesystem. If it turns out to be FAT already, the caller formats it.
static esp_err_t mount_for_format(bool *formatted)
{
    *formatted = false;
    esp_err_t err = ESP_ERR_NOT_FOUND;
    for (size_t i = 0; i < SD_TRIES_AUTO; i++) {
        err = sd_try(&SD_TRIES[i], false);
        if (err == ESP_OK) return ESP_OK;
        if (err == ESP_FAIL) {
            err = sd_try(&SD_TRIES[i], true);
            if (err == ESP_OK) *formatted = true;
            return err;
        }
    }
    return err;
}

static void format_task(void *arg)
{
    bool was_ok = s_sd_ok;
    s_sd_ok = false;   // nothing else touches the card from here on
    size_t cal_len = 0;
    char *cal = was_ok ? read_small_file(CAL_KEEP_PATH, &cal_len) : NULL;
    size_t set_len = 0;
    char *set = was_ok ? read_small_file(SET_KEEP_PATH, &set_len) : NULL;
    ESP_LOGW(TAG, "formatting SD card as FAT32%s%s", cal ? " (keeping the calibration file)" : "",
             set ? " (keeping the settings backup)" : "");
    int64_t t0 = esp_timer_get_time();

    esp_err_t err = ESP_OK;
    bool formatted = false;
    if (!was_ok) {
        if (s_sd_pwr == NULL) {
            sd_pwr_ctrl_ldo_config_t ldo = {.ldo_chan_id = 4};
            sd_pwr_ctrl_new_on_chip_ldo(&ldo, &s_sd_pwr);
        }
        err = mount_for_format(&formatted);
    }
    if (err == ESP_OK && !formatted) {
        err = esp_vfs_fat_sdcard_format(MOUNT, s_card);
        // On failure the IDF unmounts and frees the card if it can't remount.
        uint64_t total = 0, free_b = 0;
        if (err != ESP_OK && esp_vfs_fat_info(MOUNT, &total, &free_b) != ESP_OK) s_card = NULL;
    }
    bool mounted = false;
    uint64_t total = 0, free_b = 0;
    if (err == ESP_OK) {
        mounted = esp_vfs_fat_info(MOUNT, &total, &free_b) == ESP_OK;
        if (!mounted) err = ESP_FAIL;
    }
    bool cal_kept = mounted && cal && put_file(CAL_KEEP_PATH, cal, cal_len);
    bool set_kept = mounted && set && put_file(SET_KEEP_PATH, set, set_len);
    free(cal);
    free(set);

    s_sd_err = err;
    if (mounted) {
        snprintf(s_format_msg, sizeof(s_format_msg), "SD card formatted as FAT32 (%.1f GB)%s%s",
                 total / 1e9, cal && !cal_kept ? ". The calibration file could not be put back" : "",
                 set && !set_kept ? ". The settings backup could not be put back" : "");
    } else if (err == ESP_ERR_NOT_FOUND || err == ESP_ERR_TIMEOUT || err == ESP_ERR_INVALID_RESPONSE) {
        snprintf(s_format_msg, sizeof(s_format_msg), "No SD card answering; check it is pushed in");
    } else {
        snprintf(s_format_msg, sizeof(s_format_msg), "Format failed (%s); try the card in a PC", esp_err_to_name(err));
    }
    ESP_LOGW(TAG, "%s (%.1f s)", s_format_msg, (esp_timer_get_time() - t0) / 1e6);
    s_sd_ok = mounted;
    if (mounted) s_need_remount = true;   // re-mount with the write test before the next scan
    s_formatting = false;
    vTaskDelete(NULL);
}

// ---------- Card inserted or removed while running ----------
// The P4-NANO slot has no card-detect line, so sd_watch polls every 3 s
// while nothing else is using the card (no scan, no format):
// - no card mounted: one quick probe at the fastest bus setup (about 30 ms
//   when the slot is empty). Anything that answers gets the full mount, so a
//   slow card still falls back to the slower setups.
// - card mounted: a status command (CMD13). Two misses in a row = removed,
//   so it is unmounted and the phone shows "No SD card".
// Either way the scan task reloads the calibration file, since it belongs
// to the card. Pulling the card mid-scan can't be made safe; the scan task
// faults on the first failed write instead (see scan.c).
#define SD_WATCH_MS 3000
static const char *SD_QUIET_TAGS[] = {"sdmmc_common", "sdmmc_init", "sdmmc_sd", "vfs_fat_sdmmc", "sdmmc_cmd"};

static void sd_logs_quiet(bool quiet)
{
    for (size_t i = 0; i < sizeof SD_QUIET_TAGS / sizeof SD_QUIET_TAGS[0]; i++)
        esp_log_level_set(SD_QUIET_TAGS[i], quiet ? ESP_LOG_NONE : ESP_LOG_INFO);
}

// Wait (up to 3 s) for a running probe to finish before taking the card.
static void wait_probe(void)
{
    for (int i = 0; i < 300 && s_probing; i++) vTaskDelay(pdMS_TO_TICKS(10));
}

// After a failed write the card may have reset (a supply dip when the motor
// starts can do that) while FATFS still thinks it is mounted, so every later
// mkdir/fopen fails too. Unmount and mount again to re-initialise it.
static esp_err_t sd_remount(const char *why)
{
    ESP_LOGW(TAG, "re-initialising the SD card (%s)", why);
    s_sd_ok = false;
    if (s_card) esp_vfs_fat_sdcard_unmount(MOUNT, s_card);
    s_card = NULL;
    esp_err_t err = mount_sd();
    s_sd_err = err;
    s_sd_ok = err == ESP_OK;
    s_need_remount = false;
    ESP_LOGW(TAG, "SD re-initialise: %s", esp_err_to_name(err));
    return err;
}

static void sd_watch_task(void *arg)
{
    int misses = 0;
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(SD_WATCH_MS));
        taskENTER_CRITICAL(&s_fmt_mux);
        bool go = !s_active && !s_formatting && !s_deleting;
        if (go) s_probing = true;
        taskEXIT_CRITICAL(&s_fmt_mux);
        if (!go) continue;
        if (scan_busy()) {
            s_probing = false;
            continue;
        }
        bool changed = false;
        if (s_sd_ok && s_need_remount) {
            sd_remount("after a write error");
            changed = true;
        } else if (s_sd_ok) {
            if (sdmmc_get_status(s_card) == ESP_OK) {
                misses = 0;
            } else if (++misses >= 2) {
                misses = 0;
                s_sd_ok = false;
                esp_vfs_fat_sdcard_unmount(MOUNT, s_card);
                s_card = NULL;
                s_sd_err = ESP_ERR_NOT_FOUND;
                ESP_LOGW(TAG, "SD card removed");
                changed = true;
            }
        } else {
            sd_logs_quiet(true);
            esp_err_t err = sd_try(&SD_TRIES[0], false);
            sd_logs_quiet(false);
            if (err == ESP_ERR_TIMEOUT) {
                // Empty slot (or a card that never answers).
                if (s_sd_err == ESP_FAIL) ESP_LOGI(TAG, "unusable SD card removed");
                s_sd_err = err;
            } else if (err == ESP_OK && s_sd_err == ESP_ERR_INVALID_RESPONSE) {
                // Same card that failed the write test: don't keep re-testing it.
                esp_vfs_fat_sdcard_unmount(MOUNT, s_card);
                s_card = NULL;
            } else if (err == ESP_OK) {
                // Answered: mount properly (with the write test and fallbacks).
                esp_vfs_fat_sdcard_unmount(MOUNT, s_card);
                s_card = NULL;
                ESP_LOGI(TAG, "SD card inserted");
                err = mount_sd();
                s_sd_err = err;
                if (err != ESP_OK) goto probed;
                s_sd_err = ESP_OK;
                s_sd_ok = true;
                s_need_remount = false;
                changed = true;
            } else if (!(err == ESP_FAIL && s_sd_err == ESP_FAIL)) {
                // Something answered: full mount, with the slower fallbacks.
                ESP_LOGI(TAG, "SD card inserted");
                err = mount_sd();
                s_sd_err = err;
                if (err == ESP_OK) {
                    s_sd_ok = true;
                    s_need_remount = false;
                    changed = true;
                }
            }
        }
    probed:
        s_probing = false;
        if (changed) scan_command(CMD_RELOAD_CALIBRATION);
    }
}

// ---------- SD write self-test (hidden: POST /api/sd_selftest {"mb":N}) ----------
// Writes N MB the way a scan does (1264-byte records from PSRAM through the
// 64 KB stdio buffer, fsync every 2 s), with the motor and lidar recording
// idle, then deletes the file. Tells a card/slot/driver fault apart from
// motor noise.
static volatile bool s_selftest;
static char s_selftest_msg[128];
static uint32_t s_selftest_mb;
static int s_selftest_bus = -1;   // SD_TRIES index to re-mount with first, -1 = keep

static void selftest_task(void *arg)
{
    if (s_selftest_bus >= 0 && s_selftest_bus < (int)(sizeof SD_TRIES / sizeof SD_TRIES[0])) {
        s_sd_ok = false;
        if (s_card) esp_vfs_fat_sdcard_unmount(MOUNT, s_card);
        s_card = NULL;
        esp_err_t me = sd_try(&SD_TRIES[s_selftest_bus], false);
        s_sd_ok = me == ESP_OK;
        s_sd_err = me;
        s_bus = SD_TRIES[s_selftest_bus].name;
        ESP_LOGW(TAG, "self-test: re-mounted at %s: %s", s_bus, esp_err_to_name(me));
        if (me != ESP_OK) {
            snprintf(s_selftest_msg, sizeof s_selftest_msg, "FAILED: could not mount at %s (%s)", s_bus, esp_err_to_name(me));
            s_selftest = false;
            s_formatting = false;
            vTaskDelete(NULL);
        }
    }
    const char *path = MOUNT "/.vlp_selftest";
    uint8_t *rec = heap_caps_malloc(1264, MALLOC_CAP_SPIRAM);
    FILE *f = rec ? fopen(path, "wb") : NULL;
    uint64_t target = (uint64_t)s_selftest_mb << 20, done = 0;
    int64_t t0 = esp_timer_get_time(), last_sync = t0;
    int e = 0;
    const char *what = NULL;
    if (!f) { e = errno; what = "open"; }
    else setvbuf(f, (char *)s_iobuf, _IOFBF, 64 * 1024);
    for (uint32_t i = 0; f && !what && done < target; i++) {
        memset(rec, (uint8_t)i, 1264);
        errno = 0;
        if (fwrite(rec, 1, 1264, f) != 1264) { e = errno; what = "write"; break; }
        done += 1264;
        int64_t now = esp_timer_get_time();
        if (now - last_sync > FSYNC_EVERY_US) {
            errno = 0;
            if (fflush(f) || fsync(fileno(f))) { e = errno; what = "flush"; break; }
            last_sync = now;
        }
    }
    if (f) {
        errno = 0;
        if (!what && (fflush(f) || fsync(fileno(f)))) { e = errno; what = "flush"; }
        fclose(f);
    }
    unlink(path);
    free(rec);
    double secs = (esp_timer_get_time() - t0) / 1e6;
    if (what)
        snprintf(s_selftest_msg, sizeof s_selftest_msg, "FAILED: %s errno %d (%s) after %.1f MB, %.1f s, bus %s", what, e,
                 strerror(e), done / 1048576.0, secs, s_bus);
    else
        snprintf(s_selftest_msg, sizeof s_selftest_msg, "OK: %.0f MB in %.1f s (%.1f MB/s), bus %s", done / 1048576.0, secs,
                 secs > 0 ? done / 1048576.0 / secs : 0, s_bus);
    ESP_LOGW(TAG, "SD self-test %s", s_selftest_msg);
    if (what) s_need_remount = true;
    s_selftest = false;
    s_formatting = false;
    vTaskDelete(NULL);
}

esp_err_t rawlog_sd_selftest(uint32_t mb, int bus)
{
    wait_probe();
    taskENTER_CRITICAL(&s_fmt_mux);
    bool refuse = !s_sd_ok || s_active || s_formatting || s_probing || s_deleting || scan_busy();
    if (!refuse) { s_formatting = true; s_selftest = true; }
    taskEXIT_CRITICAL(&s_fmt_mux);
    if (refuse) return ESP_ERR_INVALID_STATE;
    s_selftest_mb = mb < 1 ? 1 : mb > 4000 ? 4000 : mb;
    s_selftest_bus = bus;
    snprintf(s_selftest_msg, sizeof s_selftest_msg, "running (%u MB)", (unsigned)s_selftest_mb);
    if (xTaskCreatePinnedToCore(selftest_task, "sdselftest", 6144, NULL, 5, NULL, 0) != pdPASS) {
        s_selftest = false;
        s_formatting = false;
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

const char *rawlog_sd_selftest_result(void) { return s_selftest_msg; }
const char *rawlog_sd_bus(void) { return s_sd_ok ? s_bus : ""; }

esp_err_t rawlog_sd_format(void)
{
    wait_probe();
    taskENTER_CRITICAL(&s_fmt_mux);
    bool refuse = s_active || s_formatting || s_probing || s_deleting || scan_busy();
    if (!refuse) s_formatting = true;
    taskEXIT_CRITICAL(&s_fmt_mux);
    if (refuse) return ESP_ERR_INVALID_STATE;
    s_format_msg[0] = 0;
    if (xTaskCreatePinnedToCore(format_task, "sdformat", 6144, NULL, 5, NULL, 0) != pdPASS) {
        s_formatting = false;
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

// ---------- Scan list and delete (phone Settings -> SD card) ----------
// Only while the card is idle: no scan, no format, no hot-plug probe. Each
// call holds s_deleting so none of those can start until it is done; a scan
// that starts meanwhile waits for it (wait_delete in rawlog_start).
#define SCANS_MAX 300

static void wait_delete(void)
{
    for (int i = 0; i < 3000 && s_deleting; i++) vTaskDelay(pdMS_TO_TICKS(10));   // up to 30 s
}

static bool take_card(void)
{
    wait_probe();
    taskENTER_CRITICAL(&s_fmt_mux);
    bool refuse = !s_sd_ok || s_active || s_formatting || s_probing || s_deleting || scan_busy();
    if (!refuse) s_deleting = true;
    taskEXIT_CRITICAL(&s_fmt_mux);
    return !refuse;
}

static bool is_dir(const char *p)
{
    struct stat st;
    return stat(p, &st) == 0 && S_ISDIR(st.st_mode);
}

static bool is_pcap(const char *name)
{
    size_t n = strlen(name);
    return n > 5 && !strcasecmp(name + n - 5, ".pcap");
}

// Looks inside one scan folder: total bytes of its plain files and the
// newest .pcap time. A scan that went past 4 GB is split into several .pcap
// files in the same folder, so they all count as one scan. Returns the
// number of .pcap files (0 = not a scan folder).
static int scan_dir_info(const char *dir, uint64_t *bytes, time_t *newest)
{
    int pcaps = 0;
    *bytes = 0;
    *newest = 0;
    char path[200];
    DIR *d = opendir(dir);
    struct dirent *fe;
    while (d && (fe = readdir(d))) {
        if (strlen(fe->d_name) > 63) continue;
        struct stat st;
        snprintf(path, sizeof(path), "%s/%.63s", dir, fe->d_name);
        if (stat(path, &st) != 0 || !S_ISREG(st.st_mode)) continue;
        *bytes += (uint64_t)st.st_size;
        if (is_pcap(fe->d_name)) {
            pcaps++;
            if (st.st_mtime > *newest) *newest = st.st_mtime;
        }
    }
    if (d) closedir(d);
    return pcaps;
}

// Adds every <project>/<scan>/ folder that holds a .pcap. Time = when its
// newest .pcap was last written (card clock, which comes from the phone).
esp_err_t rawlog_list_scans(cJSON *out)
{
    if (!take_card()) return s_sd_ok ? ESP_ERR_INVALID_STATE : ESP_ERR_NOT_FOUND;
    int count = 0;
    char proj_dir[64], dir[120];
    DIR *top = opendir(MOUNT);
    struct dirent *pe;
    while (top && count < SCANS_MAX && (pe = readdir(top))) {
        if (!scanpath_part_ok(pe->d_name, strlen(pe->d_name))) continue;
        snprintf(proj_dir, sizeof(proj_dir), MOUNT "/%.47s", pe->d_name);
        DIR *proj = is_dir(proj_dir) ? opendir(proj_dir) : NULL;
        struct dirent *se;
        while (proj && count < SCANS_MAX && (se = readdir(proj))) {
            if (!scanpath_part_ok(se->d_name, strlen(se->d_name))) continue;
            snprintf(dir, sizeof(dir), "%s/%.47s", proj_dir, se->d_name);
            uint64_t bytes;
            time_t newest;
            if (!is_dir(dir) || scan_dir_info(dir, &bytes, &newest) == 0) continue;
            cJSON *e = cJSON_CreateObject();
            cJSON_AddStringToObject(e, "path", dir + strlen(MOUNT "/"));
            cJSON_AddNumberToObject(e, "bytes", (double)bytes);
            cJSON_AddNumberToObject(e, "time", (double)newest);
            cJSON_AddItemToArray(out, e);
            count++;
        }
        if (proj) closedir(proj);
    }
    if (top) closedir(top);
    s_deleting = false;
    return ESP_OK;
}

// Deletes one scan: rel must be "<project>/<scan>" (scanpath.h) naming a
// folder that holds at least one .pcap. Only plain files directly inside it
// are removed (all parts of a split scan, scan.json, ...), then the folder,
// then the project folder if that leaves it empty. Nothing at the card's
// root (the calibration file) can be reached.
#define SCAN_FILES_MAX 64
static esp_err_t delete_scan_dir(char *dir)
{
    uint64_t bytes;
    time_t newest;
    if (!is_dir(dir) || scan_dir_info(dir, &bytes, &newest) == 0) return ESP_ERR_NOT_FOUND;
    // Collect names first, then unlink: no changes while the folder is open.
    char (*names)[64] = calloc(SCAN_FILES_MAX, sizeof *names);
    if (!names) return ESP_ERR_NO_MEM;
    esp_err_t err = ESP_OK;
    int n = 0;
    char path[200];
    struct stat st;
    DIR *d = opendir(dir);
    if (!d) err = ESP_FAIL;
    struct dirent *fe;
    while (d && (fe = readdir(d))) {
        if (!strcmp(fe->d_name, ".") || !strcmp(fe->d_name, "..")) continue;
        if (n == SCAN_FILES_MAX || strlen(fe->d_name) > 63) {
            err = ESP_FAIL;   // not what a scan folder looks like: leave it alone
            break;
        }
        snprintf(path, sizeof(path), "%s/%.63s", dir, fe->d_name);
        if (stat(path, &st) != 0 || !S_ISREG(st.st_mode)) {
            err = ESP_FAIL;   // a sub-folder: not ours, leave it all alone
            break;
        }
        snprintf(names[n++], sizeof names[0], "%.63s", fe->d_name);
    }
    if (d) closedir(d);
    for (int i = 0; err == ESP_OK && i < n; i++) {
        snprintf(path, sizeof(path), "%s/%s", dir, names[i]);
        if (unlink(path) != 0) {
            ESP_LOGE(TAG, "delete %s failed: %d", path, errno);
            err = ESP_FAIL;
        }
    }
    free(names);
    if (err == ESP_OK && rmdir(dir) != 0) {
        ESP_LOGE(TAG, "rmdir %s failed: %d", dir, errno);
        err = ESP_FAIL;
    }
    if (err == ESP_OK) {
        *strrchr(dir, '/') = 0;
        rmdir(dir);   // the project folder, only if now empty
    }
    return err;
}

esp_err_t rawlog_delete_scan(const char *rel)
{
    if (!scanpath_valid(rel)) return ESP_ERR_INVALID_ARG;
    if (!take_card()) return s_sd_ok ? ESP_ERR_INVALID_STATE : ESP_ERR_NOT_FOUND;
    char dir[120];
    snprintf(dir, sizeof(dir), MOUNT "/%.99s", rel);
    esp_err_t err = delete_scan_dir(dir);
    if (err == ESP_OK) ESP_LOGW(TAG, "deleted scan %s", rel);
    s_deleting = false;
    return err;
}

const char *rawlog_sd_state(void)
{
    if (s_selftest) return "testing";
    if (s_formatting) return "formatting";
    if (s_sd_ok) return "ok";
    return s_sd_err == ESP_FAIL ? "not_fat32" : "none";
}

const char *rawlog_sd_format_result(void) { return s_formatting ? "" : s_format_msg; }

static void sanitize(char *dst, size_t n, const char *src)
{
    size_t j = 0;
    for (size_t i = 0; src[i] && j + 1 < n; i++) {
        char c = src[i];
        bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '-' || c == '_' || c == '.';
        dst[j++] = ok ? c : '_';
    }
    if (j == 0) dst[j++] = 'x';
    dst[j] = 0;
}

static bool exists(const char *p)
{
    struct stat st;
    return stat(p, &st) == 0;
}

// Opens <scan dir>/scan.pcap (part 1) or scan_NNN.pcap and writes the pcap
// global header.
static FILE *open_part(uint32_t part)
{
    char path[160];
    if (part <= 1) snprintf(path, sizeof(path), "%s/scan.pcap", s_dir);
    else snprintf(path, sizeof(path), "%s/scan_%03u.pcap", s_dir, (unsigned)part);
    FILE *f = fopen(path, "wb");
    if (!f) return NULL;
    setvbuf(f, (char *)s_iobuf, _IOFBF, 64 * 1024);
    uint8_t g[PCAP_GLOBAL_LEN];
    pcap_global_header(g);
    fwrite(g, 1, sizeof(g), f);
    s_part_bytes = sizeof(g);
    return f;
}

static void next_part(void)
{
    fflush(s_file);
    fsync(fileno(s_file));
    fclose(s_file);
    s_file = open_part(s_stats.parts + 1);
    if (!s_file) {
        ESP_LOGE(TAG, "could not open part %u: %d", (unsigned)(s_stats.parts + 1), errno);
        s_stats.write_error = true;
        s_need_remount = true;
        return;
    }
    s_stats.parts++;
    ESP_LOGI(TAG, "file near 4 GB, continuing in part %u", (unsigned)s_stats.parts);
}

// Scan number at the front of a folder name ("0007_kitchen" -> 7), 0 if
// none. 4 to 6 digits only, so an old date-named folder like
// "20261230_001234" (8 digits) is not taken for scan 20 million.
static uint32_t leading_number(const char *s)
{
    uint32_t v = 0;
    int i = 0;
    for (; s[i] >= '0' && s[i] <= '9' && i < 7; i++) v = v * 10 + (uint32_t)(s[i] - '0');
    return (i >= 4 && i <= 6 && (s[i] == 0 || s[i] == '_')) ? v : 0;
}

uint32_t rawlog_highest_scan_number(void)
{
    wait_probe();
    if (!s_sd_ok || s_formatting) return 0;
    uint32_t best = 0;
    DIR *top = opendir(MOUNT);
    if (!top) return 0;
    struct dirent *p;
    char path[300];
    while ((p = readdir(top)) != NULL) {
        if (p->d_type != DT_DIR || p->d_name[0] == '.') continue;
        snprintf(path, sizeof(path), MOUNT "/%s", p->d_name);
        DIR *proj = opendir(path);
        if (!proj) continue;
        struct dirent *e;
        while ((e = readdir(proj)) != NULL) {
            if (e->d_type != DT_DIR) continue;
            uint32_t v = leading_number(e->d_name);
            if (v > best) best = v;
        }
        closedir(proj);
    }
    closedir(top);
    return best;
}

static void write_item(const item_hdr_t *h, const uint8_t *payload)
{
    uint8_t hdr[PCAP_REC_LEN + PCAP_FRAME_HDR_LEN];
    if (s_part_bytes + sizeof(hdr) + h->len > PART_MAX_BYTES) {
        next_part();
        if (!s_file) return;
    }
    uint64_t ts = (uint64_t)(h->t_us + s_epoch_offset_us);
    uint32_t dst = h->dport == HEAD_PORT ? h->src_ip : s_dst_ip;
    pcap_udp_headers(hdr, ts, h->src_ip, dst, h->sport, h->dport, h->len);
    int64_t t0 = esp_timer_get_time();
    errno = 0;
    size_t w1 = fwrite(hdr, 1, sizeof(hdr), s_file);
    size_t w2 = w1 == sizeof(hdr) ? fwrite(payload, 1, h->len, s_file) : 0;
    if (w1 != sizeof(hdr) || w2 != h->len) {
        if (!s_stats.write_error) {
            int e = errno;
            uint64_t total = 0, free_b = 0;
            esp_vfs_fat_info(MOUNT, &total, &free_b);
            snprintf(s_err_msg, sizeof s_err_msg, "SD write failed: e %d (%s) after %llu MB, %llu MB free", e,
                     strerror(e), (unsigned long long)(s_part_bytes >> 20), (unsigned long long)(free_b >> 20));
            ESP_LOGE(TAG, "SD write failed: e %d (%s), wrote %u/%u + %u/%u, port %u, %llu B into part %u, card free %llu MB",
                     e, strerror(e), (unsigned)w1, (unsigned)sizeof(hdr), (unsigned)w2, (unsigned)h->len,
                     (unsigned)h->dport, (unsigned long long)s_part_bytes, (unsigned)s_stats.parts,
                     (unsigned long long)(free_b >> 20));
        }
        s_stats.write_error = true;
        s_need_remount = true;
    }
    if (esp_timer_get_time() - t0 > STALL_US) s_stats.sd_stalls++;
    s_stats.bytes += sizeof(hdr) + h->len;
    s_part_bytes += sizeof(hdr) + h->len;
    if (h->dport == 2368) {
        s_stats.lidar_packets++;
        if (s_last_lidar_t) {
            uint32_t gap_ms = (uint32_t)((h->t_us - s_last_lidar_t) / 1000);
            if (gap_ms > s_stats.max_lidar_gap_ms) s_stats.max_lidar_gap_ms = gap_ms;
        }
        s_last_lidar_t = h->t_us;
    } else if (h->dport == 8308) {
        s_stats.position_packets++;
    }
}

static void close_file(void)
{
    if (s_file) {   // NULL if a new part could not be opened
        fflush(s_file);
        fsync(fileno(s_file));
        fclose(s_file);
        s_file = NULL;
    }
    if (s_footer) {
        char path[160];
        snprintf(path, sizeof(path), "%s/scan.json", s_dir);
        FILE *j = fopen(path, "w");
        if (j) {
            fputs(s_footer, j);
            fflush(j);
            fsync(fileno(j));
            fclose(j);
        }
        free(s_footer);
        s_footer = NULL;
    }
}

static void writer_task(void *arg)
{
    int64_t last_sync = 0;
    for (;;) {
        size_t size = 0;
        uint8_t *it = xRingbufferReceive(s_ring, &size, pdMS_TO_TICKS(100));
        if (it) {
            item_hdr_t h;
            memcpy(&h, it, sizeof(h));
            if (h.dport == CTRL_CLOSE) {
                vRingbufferReturnItem(s_ring, it);
                close_file();
                xSemaphoreGive(s_closed);
                continue;
            }
            if (s_file) write_item(&h, it + sizeof(h));
            vRingbufferReturnItem(s_ring, it);
        }
        int64_t now = esp_timer_get_time();
        if (s_file && now - last_sync > FSYNC_EVERY_US) {
            errno = 0;
            int fe = fflush(s_file);
            int se = fe == 0 ? fsync(fileno(s_file)) : 0;
            if ((fe || se) && !s_stats.write_error) {
                snprintf(s_err_msg, sizeof s_err_msg, "SD %s failed: errno %d (%s) after %llu MB", fe ? "flush" : "fsync",
                         errno, strerror(errno), (unsigned long long)(s_part_bytes >> 20));
                ESP_LOGE(TAG, "SD %s failed: errno %d (%s), %llu B into part %u", fe ? "flush" : "fsync", errno,
                         strerror(errno), (unsigned long long)s_part_bytes, (unsigned)s_stats.parts);
                s_stats.write_error = true;
                s_need_remount = true;
            }
            last_sync = now;
        }
    }
}

static void push(int64_t t_us, uint32_t src_ip, uint16_t sport, uint16_t dport,
                 const void *a, size_t alen, const void *b, size_t blen)
{
    size_t total = sizeof(item_hdr_t) + alen + blen;
    void *slot = NULL;
    if (xRingbufferSendAcquire(s_ring, &slot, total, 0) != pdTRUE) {
        s_stats.dropped++;
        return;
    }
    item_hdr_t h = {.t_us = t_us, .src_ip = src_ip, .sport = sport, .dport = dport, .len = (uint16_t)(alen + blen)};
    memcpy(slot, &h, sizeof(h));
    if (alen) memcpy((uint8_t *)slot + sizeof(h), a, alen);
    if (blen) memcpy((uint8_t *)slot + sizeof(h) + alen, b, blen);
    xRingbufferSendComplete(s_ring, slot);
}

void rawlog_udp(int64_t t_us, uint32_t src_ip_be, uint16_t sport, uint16_t dport, const void *data, size_t len)
{
    if (!s_active) return;
    push(t_us, src_ip_be, sport, dport, data, len, NULL, 0);
}

void rawlog_record(int64_t t_us, uint8_t type, const void *body, size_t len)
{
    if (!s_active || len > 60000) return;
    uint8_t head[VLPH_HEAD_LEN];
    vlph_head(head, type, (uint16_t)len);
    push(t_us, htonl(INADDR_LOOPBACK), HEAD_PORT, HEAD_PORT, head, sizeof(head), body, len);
}

void rawlog_event(int64_t t_us, uint16_t code, const char *text)
{
    uint8_t body[130];
    size_t n = text ? strnlen(text, 128) : 0;
    body[0] = code & 0xFF;
    body[1] = code >> 8;
    if (n) memcpy(body + 2, text, n);
    rawlog_record(t_us, REC_EVENT, body, 2 + n);
}

esp_err_t rawlog_start(const char *project, const char *name, const char *header_json, char *dir_out, size_t dir_len)
{
    wait_probe();
    wait_delete();
    if (!s_sd_ok) return ESP_ERR_INVALID_STATE;
    taskENTER_CRITICAL(&s_fmt_mux);
    bool refuse = s_active || s_formatting || s_probing || s_deleting;
    taskEXIT_CRITICAL(&s_fmt_mux);
    if (refuse) return ESP_ERR_INVALID_STATE;
    s_err_msg[0] = 0;
    if (s_need_remount && sd_remount("before a scan") != ESP_OK) return ESP_FAIL;
    char p[48], n[48];
    sanitize(p, sizeof(p), project);
    sanitize(n, sizeof(n), name);
    snprintf(s_dir, sizeof(s_dir), MOUNT "/%s", p);
    mkdir(s_dir, 0777);
    snprintf(s_dir, sizeof(s_dir), MOUNT "/%s/%s", p, n);
    for (int i = 2; exists(s_dir) && i < 1000; i++) snprintf(s_dir, sizeof(s_dir), MOUNT "/%s/%s_%d", p, n, i);
    int tries = 0;
    for (;;) {
        bool made = mkdir(s_dir, 0777) == 0;
        int e = errno;
        if (made) s_file = open_part(1);
        if (made && s_file) break;
        if (!made) ESP_LOGE(TAG, "mkdir %s failed: errno %d (%s)", s_dir, e, strerror(e));
        else ESP_LOGE(TAG, "open %s/scan.pcap failed: errno %d (%s)", s_dir, errno, strerror(errno));
        snprintf(s_err_msg, sizeof s_err_msg, "Could not create the scan file: errno %d (%s)", made ? errno : e,
                 strerror(made ? errno : e));
        if (++tries > 1 || sd_remount("could not create the scan folder") != ESP_OK) return ESP_FAIL;
        snprintf(s_dir, sizeof(s_dir), MOUNT "/%s", p);
        mkdir(s_dir, 0777);
        snprintf(s_dir, sizeof(s_dir), MOUNT "/%s/%s", p, n);
        for (int i = 2; exists(s_dir) && i < 1000; i++) snprintf(s_dir, sizeof(s_dir), MOUNT "/%s/%s_%d", p, n, i);
    }
    memset(&s_stats, 0, sizeof(s_stats));
    s_stats.parts = 1;
    s_last_lidar_t = 0;
    s_epoch_offset_us = clock_epoch_offset_us();
    s_dst_ip = ipaddr_addr(CONFIG_VLP_ETH_IP);
    if (dir_out) snprintf(dir_out, dir_len, "%s", s_dir);
    s_active = true;
    rawlog_record(esp_timer_get_time(), REC_HEADER, header_json, strlen(header_json));
    ESP_LOGI(TAG, "recording to %s/scan.pcap", s_dir);
    return ESP_OK;
}

esp_err_t rawlog_stop(const char *footer_json, uint32_t timeout_ms)
{
    if (!s_active) return ESP_ERR_INVALID_STATE;
    rawlog_record(esp_timer_get_time(), REC_FOOTER, footer_json, strlen(footer_json));
    s_footer = strdup(footer_json);
    s_active = false;
    // The close marker goes in after everything already queued.
    item_hdr_t h = {.dport = CTRL_CLOSE};
    xSemaphoreTake(s_closed, 0);
    while (xRingbufferSend(s_ring, &h, sizeof(h), pdMS_TO_TICKS(100)) != pdTRUE) {
    }
    if (xSemaphoreTake(s_closed, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) return ESP_ERR_TIMEOUT;
    ESP_LOGI(TAG, "closed %s: %u lidar packets, %u dropped, %u SD stalls", s_dir,
             (unsigned)s_stats.lidar_packets, (unsigned)s_stats.dropped, (unsigned)s_stats.sd_stalls);
    return s_stats.write_error ? ESP_FAIL : ESP_OK;
}

esp_err_t rawlog_init(void)
{
    s_closed = xSemaphoreCreateBinary();
    s_ring = xRingbufferCreateWithCaps(RING_BYTES, RINGBUF_TYPE_NOSPLIT, MALLOC_CAP_SPIRAM);
    s_iobuf = heap_caps_malloc(64 * 1024, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
    if (!s_ring || !s_iobuf) return ESP_ERR_NO_MEM;
    s_sd_err = mount_sd();
    s_sd_ok = s_sd_err == ESP_OK;
    xTaskCreatePinnedToCore(writer_task, "rawlog", 6144, NULL, 10, NULL, 0);
    xTaskCreatePinnedToCore(sd_watch_task, "sdwatch", 4096, NULL, 3, NULL, 0);
    return s_sd_ok ? ESP_OK : ESP_FAIL;
}

// ---------- Small files in the card's top folder (settings backup) ----------
// Same rule as the scan list: only while the card is idle.
static bool small_name_ok(const char *name)
{
    if (!name || !name[0] || strlen(name) > 40) return false;
    for (const char *c = name; *c; c++)
        if (!((*c >= 'a' && *c <= 'z') || (*c >= '0' && *c <= '9') || *c == '_' || *c == '.')) return false;
    return name[0] != '.';
}

esp_err_t rawlog_read_small(const char *name, char **out, size_t *len)
{
    *out = NULL;
    if (!small_name_ok(name)) return ESP_ERR_INVALID_ARG;
    if (!s_sd_ok) return ESP_ERR_NOT_FOUND;
    if (!take_card()) return ESP_ERR_INVALID_STATE;
    char path[64];
    snprintf(path, sizeof(path), MOUNT "/%s", name);
    struct stat st;
    esp_err_t err = ESP_OK;
    if (stat(path, &st) != 0) {
        // A swap cut short after the old file went: the new one is complete.
        strlcat(path, ".new", sizeof(path));
        if (stat(path, &st) != 0) err = ESP_ERR_NOT_FOUND;
    }
    if (err == ESP_OK && (st.st_size <= 0 || st.st_size >= CAL_KEEP_MAX)) err = ESP_ERR_INVALID_SIZE;
    if (err == ESP_OK && !(*out = read_small_file(path, len))) err = ESP_FAIL;
    s_deleting = false;
    return err;
}

esp_err_t rawlog_write_small(const char *name, const char *data, size_t len)
{
    if (!small_name_ok(name) || len == 0 || len >= CAL_KEEP_MAX) return ESP_ERR_INVALID_ARG;
    if (!s_sd_ok) return ESP_ERR_NOT_FOUND;
    if (!take_card()) return ESP_ERR_INVALID_STATE;
    // Written beside the old one and swapped in, so a pulled card or power
    // cut mid-write leaves the previous backup rather than half a file.
    char path[64], tmp[72];
    snprintf(path, sizeof(path), MOUNT "/%s", name);
    snprintf(tmp, sizeof(tmp), "%s.new", path);
    esp_err_t err = put_file(tmp, data, len) ? ESP_OK : ESP_FAIL;
    if (err == ESP_OK) {
        unlink(path);   // FAT can't rename over an existing file
        if (rename(tmp, path) != 0) err = ESP_FAIL;
    } else {
        unlink(tmp);
    }
    s_deleting = false;
    return err;
}
