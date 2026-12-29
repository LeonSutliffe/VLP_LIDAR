// Hotspot "sign-in" pop-up: phones and laptops that join the scanner's own
// hotspot open the phone page by themselves, like a hotel WiFi login page.
//
// How: the hotspot's DHCP hands out 192.168.4.1 as the DNS server and as the
// captive-portal address (DHCP option 114). The tiny DNS server below answers
// every name with 192.168.4.1, so the phone's "is there internet?" check
// (captive.apple.com, connectivitycheck.gstatic.com, msftconnecttest.com...)
// lands on our web server, which redirects any unknown page to the phone page.
//
// Only hotspot clients are touched: the DNS server ignores anything not from
// 192.168.4.x and the redirect only happens on connections to 192.168.4.1.
// Clients on the home WiFi use their router's DNS and get a plain 404.
#include <string.h>
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"
#include "vlp_head.h"

static const char *TAG = "captive";

#define AP_IP      0xC0A80401u   // 192.168.4.1 (host order)
#define AP_NET     0xC0A80400u
#define AP_MASK    0xFFFFFF00u
#define PAGE_URL   "http://192.168.4.1/?from=hotspot"

static bool on_hotspot_net(uint32_t ip_host_order) { return (ip_host_order & AP_MASK) == AP_NET; }

// ---------- DNS: every A query -> 192.168.4.1 ----------
// Builds the answer in place. Returns its length, or 0 to stay silent.
static int dns_answer(uint8_t *p, int len, int cap)
{
    if (len < 12 || (p[2] & 0x80)) return 0;                // too short, or a response
    if ((p[2] & 0x78) != 0) return 0;                       // not a standard query
    if (p[4] != 0 || p[5] != 1) return 0;                   // exactly one question
    int i = 12;
    while (i < len && p[i]) {                               // walk the name labels
        if (p[i] & 0xC0) return 0;                          // no compression in questions
        i += p[i] + 1;
    }
    if (i + 5 > len) return 0;
    i++;                                                    // end of name
    uint16_t qtype = (p[i] << 8) | p[i + 1], qclass = (p[i + 2] << 8) | p[i + 3];
    i += 4;                                                 // drop EDNS / anything after the question
    p[2] = 0x84 | (p[2] & 0x01);                            // response, authoritative, keep RD
    p[3] = 0x80;                                            // recursion available, no error
    p[6] = p[7] = p[8] = p[9] = p[10] = p[11] = 0;          // answers / authority / additional = 0
    if (qtype == 1 && (qclass & 0x7FFF) == 1) {             // A, IN: answer with our address
        if (i + 16 > cap) return 0;
        static const uint8_t rr[16] = {0xC0, 0x0C, 0, 1, 0, 1, 0, 0, 0, 60, 0, 4, 192, 168, 4, 1};
        memcpy(p + i, rr, sizeof(rr));
        i += sizeof(rr);
        p[7] = 1;
    }
    // AAAA, HTTPS and the rest: "no such record" (empty answer), so the phone
    // falls back to the IPv4 address above.
    return i;
}

static void dns_task(void *arg)
{
    int s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    struct sockaddr_in a = {.sin_family = AF_INET, .sin_port = htons(53), .sin_addr.s_addr = htonl(INADDR_ANY)};
    if (s < 0 || bind(s, (struct sockaddr *)&a, sizeof(a)) < 0) {
        ESP_LOGE(TAG, "DNS server could not start; the hotspot pop-up won't appear");
        if (s >= 0) close(s);
        vTaskDelete(NULL);
        return;
    }
    static uint8_t buf[512];
    for (;;) {
        struct sockaddr_in from;
        socklen_t fl = sizeof(from);
        int n = recvfrom(s, buf, sizeof(buf), 0, (struct sockaddr *)&from, &fl);
        if (n <= 0 || from.sin_family != AF_INET || !on_hotspot_net(ntohl(from.sin_addr.s_addr))) continue;
        int out = dns_answer(buf, n, sizeof(buf));
        if (out > 0) sendto(s, buf, out, 0, (struct sockaddr *)&from, fl);
    }
}

void captive_init(esp_netif_t *ap_netif)
{
    // DHCP option 114 (RFC 8910): newer iOS and Android go straight to this
    // address instead of guessing. Must be set before the hotspot starts.
    static char uri[] = PAGE_URL;
    esp_err_t err = esp_netif_dhcps_option(ap_netif, ESP_NETIF_OP_SET, ESP_NETIF_CAPTIVEPORTAL_URI, uri, strlen(uri));
    if (err != ESP_OK) ESP_LOGW(TAG, "DHCP portal option not set (%s)", esp_err_to_name(err));
    xTaskCreatePinnedToCore(dns_task, "dns", 3072, NULL, 3, NULL, 0);
}

// ---------- HTTP: unknown page on the hotspot -> phone page ----------
static bool req_on_hotspot(httpd_req_t *r)
{
    struct sockaddr_storage ss;
    socklen_t sl = sizeof(ss);
    if (getsockname(httpd_req_to_sockfd(r), (struct sockaddr *)&ss, &sl) != 0) return false;
    uint32_t ip;
    if (ss.ss_family == AF_INET) {
        ip = ntohl(((struct sockaddr_in *)&ss)->sin_addr.s_addr);
    } else if (ss.ss_family == AF_INET6) {                  // IPv4 seen through an IPv6 socket
        const uint32_t *w = ((struct sockaddr_in6 *)&ss)->sin6_addr.un.u32_addr;
        if (w[0] != 0 || w[1] != 0 || w[2] != htonl(0xFFFF)) return false;
        ip = ntohl(w[3]);
    } else {
        return false;
    }
    return ip == AP_IP;
}

static esp_err_t not_found(httpd_req_t *r, httpd_err_code_t code)
{
    if (!req_on_hotspot(r)) {
        httpd_resp_send_err(r, HTTPD_404_NOT_FOUND, NULL);
        return ESP_FAIL;
    }
    httpd_resp_set_status(r, "302 Found");
    httpd_resp_set_hdr(r, "Location", PAGE_URL);
    httpd_resp_set_hdr(r, "Cache-Control", "no-store");
    httpd_resp_set_type(r, "text/html");
    httpd_resp_sendstr(r, "<a href=\"" PAGE_URL "\">VLP_LIDAR scanner</a>");
    return ESP_OK;
}

void captive_http(httpd_handle_t srv) { httpd_register_err_handler(srv, HTTPD_404_NOT_FOUND, not_found); }
