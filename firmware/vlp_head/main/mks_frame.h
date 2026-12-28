// MKS SERVO42D/57D RS485 framing (manual V1.0.9). Header-only and free of
// ESP-IDF so it can be unit-tested on a PC (firmware/vlp_head/test_host).
//   downlink: FA addr fc data... checksum
//   uplink:   FB addr fc data... checksum
//   checksum = low byte of the sum of every preceding byte.
#pragma once
#include <stddef.h>
#include <stdint.h>

#define MKS_DOWN 0xFA
#define MKS_UP   0xFB

#define MKS_FC_READ_CUMULATIVE 0x31
#define MKS_FC_RELEASE_STALL   0x3D
#define MKS_FC_READ_STALL      0x3E
#define MKS_FC_READ_VERSION    0x40
#define MKS_FC_READ_CONFIG     0x47
#define MKS_FC_RESTART         0x41
#define MKS_FC_CALIBRATE       0x80
#define MKS_FC_SET_WORK_MODE   0x82
#define MKS_FC_SET_CURRENT     0x83
#define MKS_FC_SET_MICROSTEP   0x84
#define MKS_FC_SET_OVERCURRENT 0x88
#define MKS_FC_SET_INTERP      0x89
#define MKS_FC_SET_HOLD        0x9B
#define MKS_FC_HEARTBEAT       0x98
#define MKS_FC_MOTOR_STATUS    0xF1
#define MKS_FC_SET_ENABLE      0xF3
#define MKS_FC_RUN_SPEED       0xF6
#define MKS_FC_EMERGENCY_STOP  0xF7

static inline uint8_t mks_checksum(const uint8_t *b, size_t n)
{
    uint32_t s = 0;
    for (size_t i = 0; i < n; i++) s += b[i];
    return (uint8_t)(s & 0xFF);
}

// Returns frame length written to out (needs 4 + len bytes).
static inline size_t mks_build(uint8_t *out, uint8_t addr, uint8_t fc, const uint8_t *data, size_t len)
{
    out[0] = MKS_DOWN;
    out[1] = addr;
    out[2] = fc;
    for (size_t i = 0; i < len; i++) out[3 + i] = data[i];
    out[3 + len] = mks_checksum(out, 3 + len);
    return 4 + len;
}

// Checks a complete uplink frame of 4 + data_len bytes. 0 = ok.
static inline int mks_check_uplink(const uint8_t *b, size_t data_len, uint8_t addr, uint8_t fc)
{
    if (b[0] != MKS_UP) return -1;
    if (b[1] != addr) return -2;
    if (b[2] != fc) return -3;
    if (b[3 + data_len] != mks_checksum(b, 3 + data_len)) return -4;
    return 0;
}

// 0x31 reply: int48 big-endian, 16384 counts per turn.
static inline int64_t mks_int48_be(const uint8_t *d)
{
    uint64_t v = 0;
    for (int i = 0; i < 6; i++) v = (v << 8) | d[i];
    if (v & (1ULL << 47)) v |= 0xFFFF000000000000ULL;
    return (int64_t)v;
}

// Speed-mode field: bit7 = direction, 12-bit wire speed. Real RPM =
// wire * 16 / microstep, so wire = rpm * microstep / 16.
static inline int mks_rpm_to_wire(float rpm, int microstep)
{
    float w = rpm * (float)microstep / 16.0f;
    int wi = (int)(w + 0.5f);
    return (wi < 1 || wi > 3000) ? -1 : wi;
}
