// PC unit test for the header-only parts of the firmware (MKS framing and
// pcap framing). Writes frames.pcap for check_frames.py, which reads it with
// the PC tool to prove the firmware and the tool agree on the format.
//   gcc -I../main test_frames.c -o test_frames && ./test_frames && python3 check_frames.py
#include <arpa/inet.h>
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "mks_frame.h"
#include "pcap_frame.h"

int main(void)
{
    // MKS: read cumulative encoder request, addr 1: FA 01 31 2C
    uint8_t f[8];
    size_t n = mks_build(f, 1, MKS_FC_READ_CUMULATIVE, NULL, 0);
    assert(n == 4 && f[0] == 0xFA && f[1] == 1 && f[2] == 0x31 && f[3] == 0x2C);
    // Run speed: dir 1, wire 16 (2 RPM at microstep 128), acc 2.
    assert(mks_rpm_to_wire(2.0f, 128) == 16);
    assert(mks_rpm_to_wire(0.01f, 16) == -1);
    // Uplink checksum check + int48 decode, including negatives.
    uint8_t up[10] = {0xFB, 1, 0x31, 0xFF, 0xFF, 0xFF, 0xFF, 0xC0, 0x00, 0};
    up[9] = mks_checksum(up, 9);
    assert(mks_check_uplink(up, 6, 1, 0x31) == 0);
    assert(mks_int48_be(up + 3) == -16384);
    up[9] ^= 1;
    assert(mks_check_uplink(up, 6, 1, 0x31) == -4);

    FILE *o = fopen("frames.pcap", "wb");
    uint8_t g[PCAP_GLOBAL_LEN];
    pcap_global_header(g);
    fwrite(g, 1, sizeof g, o);
    uint8_t h[PCAP_REC_LEN + PCAP_FRAME_HDR_LEN];
    uint32_t lo = htonl(0x7F000001), vlp = inet_addr("192.168.1.201"), p4 = inet_addr("192.168.1.100");

    const char *hdr = "{\"format\":\"vlp_lidar_raw\",\"start_counts\":100}";
    uint8_t vh[VLPH_HEAD_LEN];
    vlph_head(vh, 3, strlen(hdr));
    pcap_udp_headers(h, 1000000, lo, lo, 2370, 2370, sizeof vh + strlen(hdr));
    fwrite(h, 1, sizeof h, o); fwrite(vh, 1, sizeof vh, o); fwrite(hdr, 1, strlen(hdr), o);

    for (int i = 0; i < 3; i++) {
        int64_t counts = 100 + 4096 * i;  // little-endian host
        uint32_t rtt = 1700;
        uint8_t body[13];
        memcpy(body, &counts, 8); memcpy(body + 8, &rtt, 4); body[12] = 0;
        vlph_head(vh, 1, sizeof body);
        pcap_udp_headers(h, 1000000 + 10000 * (i + 1), lo, lo, 2370, 2370, sizeof vh + sizeof body);
        fwrite(h, 1, sizeof h, o); fwrite(vh, 1, sizeof vh, o); fwrite(body, 1, sizeof body, o);
    }
    uint8_t pkt[1206] = {0};
    pkt[1204] = 0x37; pkt[1205] = 0x22;
    pcap_udp_headers(h, 1015000, vlp, p4, 2368, 2368, sizeof pkt);
    fwrite(h, 1, sizeof h, o); fwrite(pkt, 1, sizeof pkt, o);
    fclose(o);
    puts("C framing tests passed, wrote frames.pcap");
    return 0;
}
