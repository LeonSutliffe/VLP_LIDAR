// Hotspot "sign-in" pop-up: phones and laptops that join the scanner's own
// hotspot open the phone page by themselves, like a hotel WiFi login page.
//
// How: the hotspot's DHCP hands out its own address (4.3.2.1, see
// vlp_head.h) as the DNS server (lwIP's default). The tiny DNS server below
// answers every name with that address, so the phone's "is there internet?" check
// (captive.apple.com, connectivitycheck.gstatic.com, msftconnecttest.com...)
// lands on our web server, which redirects any unknown page to the phone page.
//
// Only hotspot clients are touched: the DNS server ignores anything not from
// the hotspot network and the redirect only happens on hotspot connections.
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

#define AP_IP      VLP_AP_IP_HOST
#define AP_MASK    0xFFFFFF00u
#define AP_NET     (AP_IP & AP_MASK)
#define PAGE_URL   "http://" VLP_AP_IP_STR "/?from=hotspot"

static bool on_hotspot_net(uint32_t ip_host_order) { return (ip_host_order & AP_MASK) == AP_NET; }

// ---------- DNS: every A query -> the hotspot address ----------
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
        static const uint8_t rr[16] = {0xC0, 0x0C, 0, 1, 0, 1, 0, 0, 0, 60, 0, 4, AP_IP >> 24, (AP_IP >> 16) & 0xFF,
                                       (AP_IP >> 8) & 0xFF, AP_IP & 0xFF};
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
        static int logged;
        if (logged < 40 && n > 13) {   // first few names after boot, for checking the pop-up
            char name[64]; int k = 0;
            for (int i = 12; i < n && buf[i] && k < 62; i += buf[i] + 1) {
                for (int j = 1; j <= buf[i] && i + j < n && k < 62; j++) name[k++] = buf[i + j];
                name[k++] = '.';
            }
            name[k] = 0;
            ESP_LOGI(TAG, "DNS %s from " IPSTR, name, IP2STR((esp_ip4_addr_t *)&from.sin_addr.s_addr));
            logged++;
        }
        int out = dns_answer(buf, n, sizeof(buf));
        if (out > 0) sendto(s, buf, out, 0, (struct sockaddr *)&from, fl);
    }
}

void captive_init(esp_netif_t *ap_netif)
{
    // No DHCP option 114 on purpose: phones expect it to point at an HTTPS
    // JSON API (RFC 8908), and a plain page there can stop the pop-up on
    // some iPhones. The classic "is there internet?" check works everywhere.
    // Hotspot address (default would be 192.168.4.1). DHCP must be stopped
    // to change it, then started again: the hotspot isn't up yet, so the
    // start only re-arms it and it really starts with the hotspot. Without
    // that start it stays off and phones can't get an address.
    esp_netif_ip_info_t ip = {0};
    ip.ip.addr = ip.gw.addr = lwip_htonl(AP_IP);
    ip.netmask.addr = lwip_htonl(AP_MASK);
    esp_netif_dhcps_stop(ap_netif);
    esp_err_t err = esp_netif_set_ip_info(ap_netif, &ip);
    if (err != ESP_OK) ESP_LOGE(TAG, "hotspot address not set (%s)", esp_err_to_name(err));
    err = esp_netif_dhcps_start(ap_netif);
    if (err != ESP_OK) ESP_LOGE(TAG, "hotspot DHCP not started (%s)", esp_err_to_name(err));
    xTaskCreatePinnedToCore(dns_task, "dns", 3072, NULL, 3, NULL, 0);
}

// ---------- HTTP: unknown page on the hotspot -> phone page ----------
// IPv4 address of a socket end, also when seen through an IPv6 socket.
static bool sock_ip4(int fd, bool local, uint32_t *ip)
{
    struct sockaddr_storage ss;
    socklen_t sl = sizeof(ss);
    int rc = local ? getsockname(fd, (struct sockaddr *)&ss, &sl) : getpeername(fd, (struct sockaddr *)&ss, &sl);
    if (rc != 0) return false;
    if (ss.ss_family == AF_INET) {
        *ip = ntohl(((struct sockaddr_in *)&ss)->sin_addr.s_addr);
        return true;
    }
    if (ss.ss_family == AF_INET6) {                         // ::ffff:a.b.c.d
        const uint8_t *b = ((struct sockaddr_in6 *)&ss)->sin6_addr.s6_addr;
        static const uint8_t pre[12] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0xFF, 0xFF};
        if (memcmp(b, pre, 12) != 0) return false;
        *ip = ((uint32_t)b[12] << 24) | (b[13] << 16) | (b[14] << 8) | b[15];
        return true;
    }
    return false;
}

// True for a connection that came in over the scanner's own hotspot.
static bool req_on_hotspot(httpd_req_t *r)
{
    int fd = httpd_req_to_sockfd(r);
    uint32_t ip;
    if (sock_ip4(fd, true, &ip) && ip == AP_IP) return true;
    return sock_ip4(fd, false, &ip) && on_hotspot_net(ip);
}

static esp_err_t redirect(httpd_req_t *r)
{
    if (!req_on_hotspot(r)) {
        ESP_LOGI(TAG, "404 %s (not a hotspot connection)", r->uri);
        httpd_resp_send_err(r, HTTPD_404_NOT_FOUND, NULL);
        return ESP_FAIL;
    }
    char host[64] = "";
    httpd_req_get_hdr_value_str(r, "Host", host, sizeof(host));
    ESP_LOGI(TAG, "redirect %s%s -> phone page", host, r->uri);
    httpd_resp_set_status(r, "302 Found");
    httpd_resp_set_hdr(r, "Location", PAGE_URL);
    httpd_resp_set_hdr(r, "Cache-Control", "no-store");
    httpd_resp_set_type(r, "text/html");
    httpd_resp_sendstr(r, "<a href=\"" PAGE_URL "\">VLP_LIDAR scanner</a>");
    return ESP_OK;
}

static esp_err_t not_found(httpd_req_t *r, httpd_err_code_t code) { return redirect(r); }

// "/" asked for under another name (a probe like http://example.com/) on the
// hotspot also goes to the phone page, so the pop-up shows the real address.
bool captive_wrong_host(httpd_req_t *r)
{
    char host[64] = "";
    if (httpd_req_get_hdr_value_str(r, "Host", host, sizeof(host)) != ESP_OK) return false;
    char *colon = strchr(host, ':');
    if (colon) *colon = 0;
    return strcmp(host, VLP_AP_IP_STR) != 0 && req_on_hotspot(r);
}
esp_err_t captive_redirect(httpd_req_t *r) { return redirect(r); }

void captive_http(httpd_handle_t srv) { httpd_register_err_handler(srv, HTTPD_404_NOT_FOUND, not_found); }
