// Settings on the VLP-16 itself, through its own web server (the same
// /cgi/setting and /cgi/save calls as the VLP-16 manual's curl examples and
// the old Pi version's sensor_client.py). Only the return mode for now:
// phone Settings -> Lidar return mode.
//
// The change runs in a background task so the phone page keeps updating.
// It is checked against the return mode byte in the puck's own data packets
// before it is saved in the puck, so it survives a power cycle.
#include <stdio.h>
#include <string.h>
#include "esp_http_client.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/inet.h"
#include "sdkconfig.h"
#include "vlp_head.h"

static const char *TAG = "puck";

static volatile bool s_busy;
static char s_result[96];
static uint8_t s_target;

bool puck_busy(void) { return s_busy; }
const char *puck_result(void) { return s_result; }

const char *puck_mode_name(uint8_t code)
{
    switch (code) {
    case VLP_RETURN_STRONGEST: return "strongest";
    case VLP_RETURN_LAST: return "last";
    case VLP_RETURN_DUAL: return "dual";
    default: return "";
    }
}

static const char *manual_name(uint8_t code)
{
    switch (code) {
    case VLP_RETURN_STRONGEST: return "Strongest";
    case VLP_RETURN_LAST: return "Last";
    default: return "Dual";
    }
}

static const char *nice_name(uint8_t code)
{
    switch (code) {
    case VLP_RETURN_STRONGEST: return "single return (strongest)";
    case VLP_RETURN_LAST: return "single return (last)";
    default: return "dual return";
    }
}

// The puck's address: where its data packets come from, or the factory
// default from menuconfig before any packet has arrived.
static void puck_ip(char *out, size_t n)
{
    uint32_t be = vlp_rx_puck_ip();
    if (be) {
        struct in_addr a = {.s_addr = be};
        snprintf(out, n, "%s", inet_ntoa(a));
    } else {
        snprintf(out, n, "%s", CONFIG_VLP_PUCK_IP);
    }
}

static esp_err_t post_form(const char *ip, const char *path, const char *body, int *status)
{
    char url[64];
    snprintf(url, sizeof(url), "http://%s%s", ip, path);
    esp_http_client_config_t cfg = {
        .url = url,
        .method = HTTP_METHOD_POST,
        .timeout_ms = 4000,
        .disable_auto_redirect = true,   // the puck answers a form post with a redirect to its page
    };
    esp_http_client_handle_t c = esp_http_client_init(&cfg);
    if (!c) return ESP_ERR_NO_MEM;
    esp_http_client_set_header(c, "Content-Type", "application/x-www-form-urlencoded");
    esp_http_client_set_post_field(c, body, strlen(body));
    esp_err_t err = esp_http_client_perform(c);
    *status = esp_http_client_get_status_code(c);
    esp_http_client_cleanup(c);
    ESP_LOGI(TAG, "POST %s %s -> %s, HTTP %d", url, body, esp_err_to_name(err), *status);
    if (err == ESP_OK && (*status < 200 || *status >= 400)) err = ESP_FAIL;
    return err;
}

static void change_task(void *arg)
{
    uint8_t want = s_target;
    char ip[16], body[32];
    int status = 0;
    puck_ip(ip, sizeof(ip));
    snprintf(body, sizeof(body), "returns=%s", manual_name(want));

    if (post_form(ip, "/cgi/setting", body, &status) != ESP_OK) {
        if (status) snprintf(s_result, sizeof(s_result), "The puck at %s refused the change (HTTP %d)", ip, status);
        else snprintf(s_result, sizeof(s_result), "Could not reach the puck at %s", ip);
        goto done;
    }

    // Wait for the packets to say the new mode (the puck switches within a
    // second or so). With no packets coming there is nothing to check.
    bool confirmed = false, flowing = false;
    for (int i = 0; i < 16 && !confirmed; i++) {
        vTaskDelay(pdMS_TO_TICKS(500));
        flowing = vlp_rx_packets_per_s() > 0;
        confirmed = flowing && vlp_rx_return_mode() == want;
    }
    if (flowing && !confirmed) {
        snprintf(s_result, sizeof(s_result), "The puck took the setting but still sends %s; not saved",
                 nice_name(vlp_rx_return_mode()));
        goto done;
    }

    // Make it permanent in the puck's own memory.
    if (post_form(ip, "/cgi/save", "submit=submit", &status) != ESP_OK) {
        snprintf(s_result, sizeof(s_result), "Now %s, but saving it in the puck failed: it goes back after a power cycle",
                 nice_name(want));
        goto done;
    }
    snprintf(s_result, sizeof(s_result), confirmed ? "Now %s (saved in the puck)"
                                                   : "Set to %s and saved; no data from the puck to check it", nice_name(want));
done:
    ESP_LOGI(TAG, "%s", s_result);
    s_busy = false;
    vTaskDelete(NULL);
}

esp_err_t puck_set_return_mode(uint8_t code)
{
    if (code != VLP_RETURN_STRONGEST && code != VLP_RETURN_LAST && code != VLP_RETURN_DUAL) return ESP_ERR_INVALID_ARG;
    if (s_busy) return ESP_ERR_INVALID_STATE;
    s_busy = true;   // first, so a scan starting now is refused by its pre-check
    if (scan_busy() || rawlog_active()) {
        s_busy = false;
        return ESP_ERR_INVALID_STATE;
    }
    s_target = code;
    s_result[0] = 0;
    if (xTaskCreatePinnedToCore(change_task, "puck_cfg", 6144, NULL, 5, NULL, 0) != pdPASS) {
        s_busy = false;
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}
