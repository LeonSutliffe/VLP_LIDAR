// Raw scan logger: PSRAM ring buffer -> pcap file on the microSD card.
// Producers (lidar receive, scan task, battery) never block: if the ring is
// full the record is dropped and counted, so a slow card can never stall
// lidar receive or the motor loop.
#include <errno.h>
#include <stdio.h>
#include <string.h>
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
#include "pcap_frame.h"
#include "vlp_head.h"

static const char *TAG = "rawlog";

#define MOUNT "/sdcard"
#define RING_BYTES (16 * 1024 * 1024)
#define HEAD_PORT 2370
#define CTRL_CLOSE 0xFFFF
#define FSYNC_EVERY_US 2000000
#define STALL_US 200000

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
static int64_t s_last_lidar_t;
static SemaphoreHandle_t s_closed;
static char *s_footer;
static uint8_t *s_iobuf;

bool rawlog_sd_ok(void) { return s_sd_ok; }
bool rawlog_active(void) { return s_active; }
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

// SD power: the P4-NANO switches the card's VDD with a P-MOSFET (Q1) whose
// gate is GPIO45 (low = on), and the card IO bank runs from on-chip LDO 4.
// The first boots on Leon's board never got an answer from the card (ACMD41
// timeout, card present or not), so mount_sd() power-cycles the card, sets
// the LDO itself, waits for it to settle, and then tries a few bus setups
// in turn, logging each one. The first that answers is kept.
static sd_pwr_ctrl_handle_t s_sd_pwr;

typedef struct {
    const char *name;
    int pwr_level;      // GPIO45 level while trying: 0 = on (normal), 1 = inverted, -1 = leave as input
    bool pullups;       // internal pull-ups on CMD/D0-D3
    int width;          // 4 or 1
    int freq_khz;
} sd_try_t;

static const sd_try_t SD_TRIES[] = {
    {"4-bit 40 MHz, pull-ups", 0, true, 4, SDMMC_FREQ_HIGHSPEED},
    {"4-bit 20 MHz, no pull-ups", 0, false, 4, SDMMC_FREQ_DEFAULT},
    {"1-bit 20 MHz, pull-ups", 0, true, 1, SDMMC_FREQ_DEFAULT},
    {"4-bit 20 MHz, pull-ups, GPIO45 high", 1, true, 4, SDMMC_FREQ_DEFAULT},
    {"4-bit 20 MHz, pull-ups, GPIO45 left floating", -1, true, 4, SDMMC_FREQ_DEFAULT},
};

static void sd_power(int level)
{
#if CONFIG_VLP_SD_POWER_GPIO >= 0
    const int pin = CONFIG_VLP_SD_POWER_GPIO;
    if (level < 0) {
        gpio_reset_pin(pin);
        gpio_set_direction(pin, GPIO_MODE_INPUT);
        gpio_set_pull_mode(pin, GPIO_FLOATING);
    } else {
        gpio_set_direction(pin, GPIO_MODE_INPUT_OUTPUT);
        gpio_set_level(pin, level);
    }
#endif
}

static void sd_log_lines(const char *when)
{
    // With the card powered, its board pull-ups (51k) hold these lines high.
    static const int pins[] = {43, 44, 39, 40, 41, 42};
    static const char *names[] = {"CLK", "CMD", "D0", "D1", "D2", "D3"};
    char buf[96];
    int n = 0;
    for (int i = 0; i < 6; i++) {
        gpio_reset_pin(pins[i]);
        gpio_set_direction(pins[i], GPIO_MODE_INPUT);
        gpio_set_pull_mode(pins[i], GPIO_FLOATING);
    }
    vTaskDelay(pdMS_TO_TICKS(5));
    for (int i = 0; i < 6; i++)
        n += snprintf(buf + n, sizeof buf - n, " %s=%d", names[i], gpio_get_level(pins[i]));
#if CONFIG_VLP_SD_POWER_GPIO >= 0
    n += snprintf(buf + n, sizeof buf - n, " GPIO%d=%d", CONFIG_VLP_SD_POWER_GPIO,
                  gpio_get_level(CONFIG_VLP_SD_POWER_GPIO));
#endif
    ESP_LOGI(TAG, "SD lines %s:%s", when, buf);
}

static esp_err_t sd_try(const sd_try_t *t)
{
    // Power-cycle the card so every attempt starts from a clean reset.
    sd_power(1);
    vTaskDelay(pdMS_TO_TICKS(100));
    sd_power(t->pwr_level);
    vTaskDelay(pdMS_TO_TICKS(250));
    sd_log_lines(t->name);

    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.slot = SDMMC_HOST_SLOT_0;
    host.max_freq_khz = t->freq_khz;
    host.pwr_ctrl_handle = s_sd_pwr;
    sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();
    slot.width = t->width;
    if (t->pullups) slot.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;
    esp_vfs_fat_sdmmc_mount_config_t mcfg = {
        .format_if_mount_failed = false,
        .max_files = 4,
        .allocation_unit_size = 32 * 1024,
    };
    return esp_vfs_fat_sdmmc_mount(MOUNT, &host, &slot, &mcfg, &s_card);
}

static esp_err_t mount_sd(void)
{
    sd_pwr_ctrl_ldo_config_t ldo = {.ldo_chan_id = 4};
    esp_err_t err = sd_pwr_ctrl_new_on_chip_ldo(&ldo, &s_sd_pwr);
    if (err == ESP_OK) err = sd_pwr_ctrl_set_io_voltage(s_sd_pwr, 3300);
    if (err != ESP_OK) ESP_LOGE(TAG, "SD LDO 4 setup failed: %s", esp_err_to_name(err));
    sd_power(0);
    vTaskDelay(pdMS_TO_TICKS(50));
    sd_log_lines("after power-on");

    for (size_t i = 0; i < sizeof SD_TRIES / sizeof SD_TRIES[0]; i++) {
        const sd_try_t *t = &SD_TRIES[i];
        ESP_LOGI(TAG, "SD try %u/%u: %s", (unsigned)(i + 1), (unsigned)(sizeof SD_TRIES / sizeof SD_TRIES[0]), t->name);
        err = sd_try(t);
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "SD card mounted with: %s", t->name);
            sdmmc_card_print_info(stdout, s_card);
            return ESP_OK;
        }
        if (err == ESP_FAIL)
            ESP_LOGE(TAG, "SD card answered but has no FAT32 filesystem (%s)", t->name);
        else
            ESP_LOGE(TAG, "SD try failed: %s (%s)", esp_err_to_name(err), t->name);
        if (err == ESP_FAIL) break;   // card talks; trying other bus setups won't change the format
    }
    sd_power(0);
    return err;
}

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

static void write_item(const item_hdr_t *h, const uint8_t *payload)
{
    uint8_t hdr[PCAP_REC_LEN + PCAP_FRAME_HDR_LEN];
    uint64_t ts = (uint64_t)(h->t_us + s_epoch_offset_us);
    uint32_t dst = h->dport == HEAD_PORT ? h->src_ip : s_dst_ip;
    pcap_udp_headers(hdr, ts, h->src_ip, dst, h->sport, h->dport, h->len);
    int64_t t0 = esp_timer_get_time();
    if (fwrite(hdr, 1, sizeof(hdr), s_file) != sizeof(hdr) || fwrite(payload, 1, h->len, s_file) != h->len) {
        s_stats.write_error = true;
    }
    if (esp_timer_get_time() - t0 > STALL_US) s_stats.sd_stalls++;
    s_stats.bytes += sizeof(hdr) + h->len;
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
    fflush(s_file);
    fsync(fileno(s_file));
    fclose(s_file);
    s_file = NULL;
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
                if (s_file) close_file();
                xSemaphoreGive(s_closed);
                continue;
            }
            if (s_file) write_item(&h, it + sizeof(h));
            vRingbufferReturnItem(s_ring, it);
        }
        int64_t now = esp_timer_get_time();
        if (s_file && now - last_sync > FSYNC_EVERY_US) {
            fflush(s_file);
            fsync(fileno(s_file));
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
    if (!s_sd_ok) return ESP_ERR_INVALID_STATE;
    if (s_active) return ESP_ERR_INVALID_STATE;
    char p[48], n[48];
    sanitize(p, sizeof(p), project);
    sanitize(n, sizeof(n), name);
    snprintf(s_dir, sizeof(s_dir), MOUNT "/%s", p);
    mkdir(s_dir, 0777);
    snprintf(s_dir, sizeof(s_dir), MOUNT "/%s/%s", p, n);
    for (int i = 2; exists(s_dir) && i < 1000; i++) snprintf(s_dir, sizeof(s_dir), MOUNT "/%s/%s_%d", p, n, i);
    if (mkdir(s_dir, 0777) != 0) {
        ESP_LOGE(TAG, "mkdir %s failed: %d", s_dir, errno);
        return ESP_FAIL;
    }
    char path[160];
    snprintf(path, sizeof(path), "%s/scan.pcap", s_dir);
    s_file = fopen(path, "wb");
    if (!s_file) return ESP_FAIL;
    setvbuf(s_file, (char *)s_iobuf, _IOFBF, 64 * 1024);
    uint8_t g[PCAP_GLOBAL_LEN];
    pcap_global_header(g);
    fwrite(g, 1, sizeof(g), s_file);
    memset(&s_stats, 0, sizeof(s_stats));
    s_last_lidar_t = 0;
    s_epoch_offset_us = clock_epoch_offset_us();
    s_dst_ip = ipaddr_addr(CONFIG_VLP_ETH_IP);
    if (dir_out) snprintf(dir_out, dir_len, "%s", s_dir);
    s_active = true;
    rawlog_record(esp_timer_get_time(), REC_HEADER, header_json, strlen(header_json));
    ESP_LOGI(TAG, "recording to %s", path);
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
    s_sd_ok = mount_sd() == ESP_OK;
    xTaskCreatePinnedToCore(writer_task, "rawlog", 6144, NULL, 10, NULL, 0);
    return s_sd_ok ? ESP_OK : ESP_FAIL;
}
