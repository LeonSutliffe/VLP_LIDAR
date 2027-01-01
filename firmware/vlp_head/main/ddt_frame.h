// DDT / Waveshare DDSM brushless hub motors over RS485 (or UART). Header-only
// and free of ESP-IDF so it can be unit-tested on a PC (firmware/vlp_head/test_host).
//
// Two protocol versions share the frame shape: 10 bytes, one question then
// one answer, 115200 8N1, byte 0 = motor ID, byte 1 = command, byte 9 =
// CRC-8/MAXIM of bytes 0..8.
//
// DDSM210 (Leon's motor, 2027-01-01: "an RS485 variant of the DDSM210";
// Waveshare DDSM210 wiki):
//   drive 0x64:  id 64 spH spL fb1 fb2 ramp brake 0 crc
//                speed in 0.1 rpm (-2100..2100 = -210..210 rpm); fb1/fb2 pick
//                what the reply carries (1 speed, 2 bus current, 3 position)
//     reply:     id 64 fb1H fb1L fb2H fb2L ramp temp(°C) error crc
//   other 0x74:  id 74 0... crc
//     reply:     id 74 laps(i32, big-endian) position(u16, 0..65535 = 360°) error crc
//   mode 0xA0:   id A0 mode 0... crc, reply echoes it. 0 open loop, 2 velocity, 3 position
//   mode? 0x75:  id 75 0... crc, reply has the mode in byte 2
//   error bits:  bit 1 overcurrent, bit 4 overheating, the rest reserved
//
// DDSM115 / DDT M0602C (the first guess, kept because it costs nothing):
//   drive 0x64:  id 64 spH spL 0 0 ramp brake 0 crc, speed in whole rpm (±330)
//     reply:     id mode curH curL rpmH rpmL angleH angleL fault crc
//   other 0x74:  reply id mode curH curL rpmH rpmL temp angle8 fault crc
//   mode 0xA0:   id A0 0... mode (no CRC). 1 current, 2 velocity, 3 position
//
// Telling them apart is harmless: both take the same 0x74 request, a read.
// The DDSM210 answers with 0x74 in byte 1, the DDSM115 with its mode (1-3).
#pragma once
#include <stddef.h>
#include <stdint.h>

#define DDT_FRAME_LEN 10
#define DDT_CMD_DRIVE 0x64
#define DDT_CMD_QUERY 0x74
#define DDT_CMD_MODEQ 0x75
#define DDT_CMD_MODE  0xA0

typedef enum { DDT_PROTO_UNKNOWN = 0, DDT_PROTO_210, DDT_PROTO_115 } ddt_proto_t;

// Control loops. "Free" (turns by hand between scans) is open loop at 0 on
// the DDSM210 and the current loop at 0 A on the DDSM115.
#define DDT210_MODE_OPEN     0
#define DDT210_MODE_VELOCITY 2
#define DDT115_MODE_CURRENT  1
#define DDT115_MODE_VELOCITY 2

#define DDT_BRAKE 0xFF
#define DDT_ANGLE_PER_REV 65536   // angles below are always scaled to 16 bits per turn

#define DDT210_FB_SPEED    1
#define DDT210_FB_CURRENT  2
#define DDT210_FB_POSITION 3

// CRC-8/MAXIM (Dallas): poly x^8+x^5+x^4+1, reflected (0x8C), init 0, no final xor.
static inline uint8_t ddt_crc8(const uint8_t *b, size_t n)
{
    uint8_t c = 0;
    for (size_t i = 0; i < n; i++) {
        c ^= b[i];
        for (int k = 0; k < 8; k++) c = (c & 1) ? (uint8_t)((c >> 1) ^ 0x8C) : (uint8_t)(c >> 1);
    }
    return c;
}

static inline float ddt_max_rpm(ddt_proto_t p) { return p == DDT_PROTO_115 ? 330.0f : 210.0f; }
static inline float ddt_rpm_step(ddt_proto_t p) { return p == DDT_PROTO_115 ? 1.0f : 0.1f; }
static inline uint8_t ddt_velocity_mode(ddt_proto_t p) { return p == DDT_PROTO_115 ? DDT115_MODE_VELOCITY : DDT210_MODE_VELOCITY; }
static inline uint8_t ddt_free_mode(ddt_proto_t p) { return p == DDT_PROTO_115 ? DDT115_MODE_CURRENT : DDT210_MODE_OPEN; }

// Speed setpoint on the wire for rpm: 0.1 rpm units (DDSM210) or whole rpm (DDSM115).
static inline int16_t ddt_rpm_to_wire(ddt_proto_t p, float rpm)
{
    float w = p == DDT_PROTO_115 ? rpm : rpm * 10.0f;
    return (int16_t)(w < 0 ? w - 0.5f : w + 0.5f);
}
static inline float ddt_wire_to_rpm(ddt_proto_t p, int16_t w) { return p == DDT_PROTO_115 ? (float)w : (float)w / 10.0f; }

static inline void ddt_zero(uint8_t out[DDT_FRAME_LEN])
{
    for (int i = 0; i < DDT_FRAME_LEN; i++) out[i] = 0;
}

static inline void ddt_build_drive(uint8_t out[DDT_FRAME_LEN], ddt_proto_t p, uint8_t id, int16_t setpoint, uint8_t ramp, uint8_t brake)
{
    uint16_t v = (uint16_t)setpoint;
    ddt_zero(out);
    out[0] = id;
    out[1] = DDT_CMD_DRIVE;
    out[2] = (uint8_t)(v >> 8);
    out[3] = (uint8_t)v;
    if (p == DDT_PROTO_210) {
        out[4] = DDT210_FB_SPEED;      // reply bytes 2-3
        out[5] = DDT210_FB_POSITION;   // reply bytes 4-5
    }
    out[6] = ramp;
    out[7] = brake;
    out[9] = ddt_crc8(out, 9);
}

static inline void ddt_build_query(uint8_t out[DDT_FRAME_LEN], uint8_t id, uint8_t cmd)
{
    ddt_zero(out);
    out[0] = id;
    out[1] = cmd;
    out[9] = ddt_crc8(out, 9);
}

static inline void ddt_build_mode(uint8_t out[DDT_FRAME_LEN], ddt_proto_t p, uint8_t id, uint8_t mode)
{
    ddt_zero(out);
    out[0] = id;
    out[1] = DDT_CMD_MODE;
    if (p == DDT_PROTO_115) {
        out[9] = mode;   // DDSM115: mode in the last byte, no CRC
    } else {
        out[2] = mode;
        out[9] = ddt_crc8(out, 9);
    }
}

// What a reply told us. Fields a reply doesn't carry keep has_* false.
typedef struct {
    int16_t speed_wire;     // setpoint units (0.1 rpm or rpm)
    uint16_t angle;         // 0..65535 per turn
    int32_t laps;           // DDSM210 0x74 only
    int16_t current;        // DDSM115 only, raw
    int16_t temp_c;         // -1 = not in this reply
    int16_t mode;           // -1 = not in this reply
    uint8_t fault;
    uint8_t has_speed, has_angle, has_laps, has_fault;
} ddt_feedback_t;

// Which protocol a reply to the 0x74 query comes from, UNKNOWN if neither.
static inline ddt_proto_t ddt_detect(const uint8_t b[DDT_FRAME_LEN], uint8_t id)
{
    if (b[0] != id || ddt_crc8(b, 9) != b[9]) return DDT_PROTO_UNKNOWN;
    if (b[1] == DDT_CMD_QUERY) return DDT_PROTO_210;
    if (b[1] >= 1 && b[1] <= 3) return DDT_PROTO_115;
    return DDT_PROTO_UNKNOWN;
}

// Checks and decodes a reply to cmd (DDT_CMD_DRIVE / QUERY / MODEQ / MODE).
// 0 = ok, -1 wrong id, -2 bad CRC, -3 not the reply expected.
static inline int ddt_parse(const uint8_t b[DDT_FRAME_LEN], ddt_proto_t p, uint8_t id, uint8_t cmd, ddt_feedback_t *fb)
{
    if (b[0] != id) return -1;
    ddt_feedback_t z = {0};
    z.temp_c = -1;
    z.mode = -1;
    *fb = z;
    if (p == DDT_PROTO_115) {
        if (cmd == DDT_CMD_MODE) return 0;   // not documented as answered
        if (ddt_crc8(b, 9) != b[9]) return -2;
        if (b[1] < 1 || b[1] > 3) return -3;
        fb->mode = b[1];
        fb->current = (int16_t)((b[2] << 8) | b[3]);
        fb->speed_wire = (int16_t)((b[4] << 8) | b[5]);
        fb->has_speed = 1;
        if (cmd == DDT_CMD_QUERY) {
            fb->temp_c = b[6];
            fb->angle = (uint16_t)(b[7] << 8);
        } else {
            // 0..32767 per turn, like its position setpoint (unconfirmed)
            fb->angle = (uint16_t)(((b[6] << 8) | b[7]) << 1);
        }
        fb->has_angle = 1;
        fb->fault = b[8];
        fb->has_fault = 1;
        return 0;
    }
    if (ddt_crc8(b, 9) != b[9]) return -2;
    if (b[1] != cmd) return -3;
    switch (cmd) {
    case DDT_CMD_DRIVE:
        fb->speed_wire = (int16_t)((b[2] << 8) | b[3]);
        fb->angle = (uint16_t)((b[4] << 8) | b[5]);   // scale from the 0x74 reply (see motor.c)
        fb->has_speed = 1;
        fb->temp_c = b[7];
        fb->fault = b[8];
        fb->has_fault = 1;
        break;
    case DDT_CMD_QUERY:
        fb->laps = (int32_t)(((uint32_t)b[2] << 24) | ((uint32_t)b[3] << 16) | ((uint32_t)b[4] << 8) | b[5]);
        fb->has_laps = 1;
        fb->angle = (uint16_t)((b[6] << 8) | b[7]);
        fb->has_angle = 1;
        fb->fault = b[8];
        fb->has_fault = 1;
        break;
    case DDT_CMD_MODEQ:
    case DDT_CMD_MODE:
        fb->mode = b[2];
        break;
    }
    return 0;
}

// Fault names for the phone.
static inline const char *ddt_fault_name(ddt_proto_t p, int bit)
{
    if (p == DDT_PROTO_210) return bit == 1 ? "overcurrent" : bit == 4 ? "too hot" : 0;
    static const char *n115[] = {"overcurrent", "phase overcurrent", "stalled", "too hot", "sensor fault"};
    return bit < 5 ? n115[bit] : 0;
}
