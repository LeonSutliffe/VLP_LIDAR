// pcap framing used for raw scans (docs/esp32p4/RAW_FORMAT.md).
// Header-only and free of ESP-IDF so it can be tested on a PC.
#pragma once
#include <stdint.h>
#include <string.h>

#define PCAP_GLOBAL_LEN 24
#define PCAP_REC_LEN 16
#define PCAP_FRAME_HDR_LEN 42   // Ethernet 14 + IPv4 20 + UDP 8

#define VLPH_HEAD_LEN 8

static inline void put_le16(uint8_t *p, uint16_t v) { p[0] = v; p[1] = v >> 8; }
static inline void put_le32(uint8_t *p, uint32_t v) { for (int i = 0; i < 4; i++) p[i] = v >> (8 * i); }
static inline void put_be16(uint8_t *p, uint16_t v) { p[0] = v >> 8; p[1] = v; }

static inline void pcap_global_header(uint8_t out[PCAP_GLOBAL_LEN])
{
    put_le32(out, 0xA1B2C3D4);
    put_le16(out + 4, 2);
    put_le16(out + 6, 4);
    put_le32(out + 8, 0);
    put_le32(out + 12, 0);
    put_le32(out + 16, 65535);
    put_le32(out + 20, 1);      // LINKTYPE_ETHERNET
}

// Writes the 16-byte pcap record header + 42-byte Ethernet/IPv4/UDP header.
// src_ip/dst_ip are in network byte order as uint32 (lwIP s_addr).
static inline void pcap_udp_headers(uint8_t out[PCAP_REC_LEN + PCAP_FRAME_HDR_LEN], uint64_t ts_us,
                                    uint32_t src_ip, uint32_t dst_ip, uint16_t sport, uint16_t dport,
                                    uint16_t payload_len)
{
    uint32_t frame_len = PCAP_FRAME_HDR_LEN + payload_len;
    put_le32(out, (uint32_t)(ts_us / 1000000ULL));
    put_le32(out + 4, (uint32_t)(ts_us % 1000000ULL));
    put_le32(out + 8, frame_len);
    put_le32(out + 12, frame_len);
    uint8_t *e = out + PCAP_REC_LEN;
    memset(e, 0xFF, 6);                                          // dst MAC: broadcast
    const uint8_t src_mac[6] = {0x02, 0, 0, 0, 0, 0x01};
    memcpy(e + 6, src_mac, 6);
    e[12] = 0x08; e[13] = 0x00;                                  // IPv4
    uint8_t *ip = e + 14;
    ip[0] = 0x45; ip[1] = 0;
    put_be16(ip + 2, 20 + 8 + payload_len);
    put_be16(ip + 4, 0);
    put_be16(ip + 6, 0x4000);
    ip[8] = 64; ip[9] = 17;
    put_be16(ip + 10, 0);
    memcpy(ip + 12, &src_ip, 4);
    memcpy(ip + 16, &dst_ip, 4);
    uint32_t sum = 0;
    for (int i = 0; i < 20; i += 2) sum += (ip[i] << 8) | ip[i + 1];
    while (sum >> 16) sum = (sum & 0xFFFF) + (sum >> 16);
    put_be16(ip + 10, (uint16_t)~sum);
    uint8_t *udp = ip + 20;
    put_be16(udp, sport);
    put_be16(udp + 2, dport);
    put_be16(udp + 4, 8 + payload_len);
    put_be16(udp + 6, 0);
}

// Scanner record head (port 2370): "VLPH", version 1, type, body length.
static inline void vlph_head(uint8_t out[VLPH_HEAD_LEN], uint8_t type, uint16_t body_len)
{
    memcpy(out, "VLPH", 4);
    out[4] = 1;
    out[5] = type;
    put_le16(out + 6, body_len);
}
