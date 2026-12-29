// Ethernet to the VLP-16 and the UDP receive task.
// Board wiring (ESP32-P4-NANO, IP101 PHY): RMII default pins, MDC 31,
// MDIO 52, PHY reset 51, PHY address 1. Static IP 192.168.1.100 like the Pi.
#include <string.h>
#include "esp_eth.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"
#include "sdkconfig.h"
#include "vlp_head.h"

static const char *TAG = "vlp_rx";

#define VLP_DATA_PORT 2368
#define VLP_POS_PORT 8308
#define VLP_PACKET_LEN 1206

static volatile bool s_link_up;
static volatile uint32_t s_count_this_s, s_rate;
static volatile uint8_t s_return_mode;
static volatile uint32_t s_puck_ip;

bool vlp_rx_link_up(void) { return s_link_up; }
uint32_t vlp_rx_packets_per_s(void) { return s_rate; }
uint8_t vlp_rx_return_mode(void) { return s_return_mode; }
uint32_t vlp_rx_puck_ip(void) { return s_puck_ip; }

static void eth_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (id == ETHERNET_EVENT_CONNECTED) {
        s_link_up = true;
        ESP_LOGI(TAG, "Ethernet link up");
    } else if (id == ETHERNET_EVENT_DISCONNECTED) {
        s_link_up = false;
        ESP_LOGW(TAG, "Ethernet link down");
    }
}

static void rate_cb(void *arg)
{
    s_rate = s_count_this_s;
    s_count_this_s = 0;
}

static int open_udp(uint16_t port)
{
    int s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s < 0) return -1;
    int one = 1;
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    setsockopt(s, SOL_SOCKET, SO_BROADCAST, &one, sizeof(one));
    struct sockaddr_in a = {.sin_family = AF_INET, .sin_port = htons(port), .sin_addr.s_addr = htonl(INADDR_ANY)};
    if (bind(s, (struct sockaddr *)&a, sizeof(a)) < 0) {
        close(s);
        return -1;
    }
    return s;
}

static void rx_task(void *arg)
{
    int sd = open_udp(VLP_DATA_PORT);
    int sp = open_udp(VLP_POS_PORT);
    if (sd < 0 || sp < 0) {
        ESP_LOGE(TAG, "cannot open UDP sockets");
        vTaskDelete(NULL);
    }
    static uint8_t buf[1600];
    for (;;) {
        fd_set fds;
        FD_ZERO(&fds);
        FD_SET(sd, &fds);
        FD_SET(sp, &fds);
        struct timeval tv = {.tv_sec = 1, .tv_usec = 0};
        int maxfd = sd > sp ? sd : sp;
        if (select(maxfd + 1, &fds, NULL, NULL, &tv) <= 0) continue;
        for (int k = 0; k < 2; k++) {
            int s = k == 0 ? sd : sp;
            if (!FD_ISSET(s, &fds)) continue;
            struct sockaddr_in from;
            socklen_t fl = sizeof(from);
            int n = recvfrom(s, buf, sizeof(buf), MSG_DONTWAIT, (struct sockaddr *)&from, &fl);
            int64_t t = esp_timer_get_time();
            if (n <= 0) continue;
            uint16_t dport = k == 0 ? VLP_DATA_PORT : VLP_POS_PORT;
            if (k == 0 && n == VLP_PACKET_LEN) {
                s_count_this_s++;
                s_return_mode = buf[1204];
                s_puck_ip = from.sin_addr.s_addr;
            }
            if (rawlog_active()) {
                rawlog_udp(t, from.sin_addr.s_addr, ntohs(from.sin_port), dport, buf, n);
            }
        }
    }
}

esp_err_t vlp_rx_init(void)
{
    esp_netif_config_t ncfg = ESP_NETIF_DEFAULT_ETH();
    esp_netif_t *netif = esp_netif_new(&ncfg);

    eth_mac_config_t mac_config = ETH_MAC_DEFAULT_CONFIG();
    eth_esp32_emac_config_t emac_config = ETH_ESP32_EMAC_DEFAULT_CONFIG();
    emac_config.smi_gpio.mdc_num = 31;
    emac_config.smi_gpio.mdio_num = 52;
    esp_eth_mac_t *mac = esp_eth_mac_new_esp32(&emac_config, &mac_config);

    eth_phy_config_t phy_config = ETH_PHY_DEFAULT_CONFIG();
    phy_config.phy_addr = 1;
    phy_config.reset_gpio_num = 51;
    esp_eth_phy_t *phy = esp_eth_phy_new_ip101(&phy_config);

    esp_eth_config_t cfg = ETH_DEFAULT_CONFIG(mac, phy);
    esp_eth_handle_t eth = NULL;
    esp_err_t err = esp_eth_driver_install(&cfg, &eth);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Ethernet driver install failed: %s", esp_err_to_name(err));
        return err;
    }
    esp_netif_attach(netif, esp_eth_new_netif_glue(eth));

    esp_netif_dhcpc_stop(netif);
    esp_netif_ip_info_t ip = {0};
    ip.ip.addr = ipaddr_addr(CONFIG_VLP_ETH_IP);
    ip.netmask.addr = ipaddr_addr("255.255.255.0");
    esp_netif_set_ip_info(netif, &ip);

    esp_event_handler_register(ETH_EVENT, ESP_EVENT_ANY_ID, eth_event, NULL);
    err = esp_eth_start(eth);
    if (err != ESP_OK) return err;

    const esp_timer_create_args_t targs = {.callback = rate_cb, .name = "vlp_rate"};
    esp_timer_handle_t timer;
    esp_timer_create(&targs, &timer);
    esp_timer_start_periodic(timer, 1000000);

    xTaskCreatePinnedToCore(rx_task, "vlp_rx", 4096, NULL, 20, NULL, 1);
    ESP_LOGI(TAG, "listening on %s ports %d/%d", CONFIG_VLP_ETH_IP, VLP_DATA_PORT, VLP_POS_PORT);
    return ESP_OK;
}
