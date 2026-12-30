// DDT brushless hub motor (M0602C family, same protocol as the DDSM115)
// RS485 framing. Header-only and free of ESP-IDF so it can be unit-tested on
// a PC (firmware/vlp_head/test_host).
//
// Every frame is 10 bytes, one question then one answer, 115200 8N1:
//   byte 0  motor ID
//   byte 1  command (0x64 drive, 0x74 other feedback, 0xA0 mode switch)
//   2..8    data
//   byte 9  CRC-8/MAXIM of bytes 0..8 (the mode switch carries the mode
//           here instead and has no CRC)
//
// Drive (0x64): bytes 2-3 setpoint, big-endian, signed. In velocity mode it
// is whole rpm (-330..330), in current mode -32767..32767 = -8..8 A. Byte 6
// is the ramp: 0.1 ms per 1 rpm of change (0 = the motor's default, 1).
// Byte 7 = 0xFF brakes (velocity mode only). Every drive frame is answered
// with: id, mode, current (i16), velocity (i16, rpm), angle (u16), fault, crc.
// Other feedback (0x74): id, mode, current, velocity, winding temp (°C),
// angle (u8, 0-255 = one turn), fault, crc.
//
// Sources: DDT M0602C manual and the Waveshare DDSM115 wiki. Not yet checked
// on Leon's motor: the angle field's scale (taken as 0-32767 = one turn, like
// the position setpoint) and the fault bit names (the two documents differ;
// the M0602C manual's are used). Any non-zero fault stops a scan anyway.
#pragma once
#include <stddef.h>
#include <stdint.h>

#define DDT_FRAME_LEN 10
#define DDT_CMD_DRIVE 0x64
#define DDT_CMD_QUERY 0x74
#define DDT_CMD_MODE  0xA0

#define DDT_MODE_CURRENT  1
#define DDT_MODE_VELOCITY 2
#define DDT_MODE_POSITION 3

#define DDT_BRAKE 0xFF
#define DDT_MAX_RPM 330
#define DDT_ANGLE_PER_REV 32768   // drive-feedback angle field, one turn (unconfirmed)

// Fault byte (M0602C manual).
#define DDT_FAULT_BUS_OVERCURRENT   0x01
#define DDT_FAULT_PHASE_OVERCURRENT 0x02
#define DDT_FAULT_STALL             0x04
#define DDT_FAULT_OVERHEAT          0x08
#define DDT_FAULT_SENSOR            0x10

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

static inline void ddt_build_drive(uint8_t out[DDT_FRAME_LEN], uint8_t id, int16_t setpoint, uint8_t ramp, uint8_t brake)
{
    uint16_t v = (uint16_t)setpoint;
    out[0] = id;
    out[1] = DDT_CMD_DRIVE;
    out[2] = (uint8_t)(v >> 8);
    out[3] = (uint8_t)v;
    out[4] = 0;
    out[5] = 0;
    out[6] = ramp;
    out[7] = brake;
    out[8] = 0;
    out[9] = ddt_crc8(out, 9);
}

static inline void ddt_build_query(uint8_t out[DDT_FRAME_LEN], uint8_t id)
{
    for (int i = 0; i < DDT_FRAME_LEN; i++) out[i] = 0;
    out[0] = id;
    out[1] = DDT_CMD_QUERY;
    out[9] = ddt_crc8(out, 9);
}

// Mode switch: the mode goes in the last byte, no CRC (as both documents show).
static inline void ddt_build_mode(uint8_t out[DDT_FRAME_LEN], uint8_t id, uint8_t mode)
{
    for (int i = 0; i < DDT_FRAME_LEN; i++) out[i] = 0;
    out[0] = id;
    out[1] = DDT_CMD_MODE;
    out[9] = mode;
}

typedef struct {
    uint8_t mode;
    int16_t current;     // raw, 32767 = 8 A
    int16_t rpm;
    uint16_t angle;      // drive reply: 0..32767 per turn (unconfirmed); query reply: 0..255
    uint8_t temp_c;      // query reply only, else 0
    uint8_t fault;
} ddt_feedback_t;

// Checks and decodes a reply. query = it answers a 0x74 (temperature + 8-bit
// angle) rather than a drive frame. 0 = ok, -1 wrong id, -2 bad CRC.
static inline int ddt_parse(const uint8_t b[DDT_FRAME_LEN], uint8_t id, int query, ddt_feedback_t *fb)
{
    if (b[0] != id) return -1;
    if (ddt_crc8(b, 9) != b[9]) return -2;
    fb->mode = b[1];
    fb->current = (int16_t)((b[2] << 8) | b[3]);
    fb->rpm = (int16_t)((b[4] << 8) | b[5]);
    if (query) {
        fb->temp_c = b[6];
        fb->angle = b[7];
    } else {
        fb->temp_c = 0;
        fb->angle = (uint16_t)((b[6] << 8) | b[7]);
    }
    fb->fault = b[8];
    return 0;
}
