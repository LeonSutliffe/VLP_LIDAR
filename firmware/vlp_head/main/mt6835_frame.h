// MagnTek MT6835 21-bit magnetic angle sensor, SPI framing. Header-only and
// free of ESP-IDF so it can be unit-tested on a PC (firmware/vlp_head/test_host).
//
// SPI mode 3. A command is 24 bits: 4-bit command, 12-bit register address,
// 8-bit data. The burst angle read sends the command + address 0x003 and then
// clocks out registers 0x003..0x006:
//   0x003  ANGLE[20:13]
//   0x004  ANGLE[12:5]
//   0x005  ANGLE[4:0] in bits 7..3, STATUS[2:0] in bits 2..0
//   0x006  CRC-8 (poly 0x07) of ANGLE[20:0] + STATUS[2:0], MSB first
// The angle is latched on the CS falling edge.
#pragma once
#include <stddef.h>
#include <stdint.h>

#define MT6835_CPR (1u << 21)          // counts per turn

#define MT6835_CMD_READ  0x3
#define MT6835_CMD_WRITE 0x6
#define MT6835_CMD_PROG  0xC           // copy all registers to EEPROM, answers 0x55
#define MT6835_CMD_ZERO  0x5           // set zero here (RAM only until PROG)
#define MT6835_CMD_BURST 0xA

#define MT6835_REG_ANGLE    0x003
#define MT6835_REG_ROT_DIR  0x00D      // bit 6: 0 = counter-clockwise (default), 1 = clockwise
#define MT6835_REG_AUTOCAL  0x00E      // bits 6..4: AUTOCAL_FREQ, bit 7 GPIO_DS (keep)
#define MT6835_REG_CALSTAT  0x113      // bits 7..6: 00 none, 01 running, 10 failed, 11 ok

#define MT6835_ACK 0x55

#define MT6835_ST_OVERSPEED 0x01
#define MT6835_ST_WEAK_FIELD 0x02
#define MT6835_ST_UNDERVOLT 0x04

#define MT6835_CAL_NONE    0
#define MT6835_CAL_RUNNING 1
#define MT6835_CAL_FAILED  2
#define MT6835_CAL_OK      3

static inline void mt6835_cmd(uint8_t out[3], uint8_t cmd, uint16_t addr, uint8_t data)
{
    out[0] = (uint8_t)((cmd << 4) | ((addr >> 8) & 0x0F));
    out[1] = (uint8_t)addr;
    out[2] = data;
}

// CRC-8, poly x^8+x^2+x+1, over the 24 bits ANGLE[20:0] STATUS[2:0], MSB first.
// The datasheet doesn't give the start value; 0 is the usual one and the
// driver checks which one the chip uses (see mt6835.c).
static inline uint8_t mt6835_crc8(const uint8_t *b, size_t n, uint8_t init)
{
    uint8_t c = init;
    for (size_t i = 0; i < n; i++) {
        c ^= b[i];
        for (int k = 0; k < 8; k++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1);
    }
    return c;
}

// d = the four bytes read for registers 0x003..0x006.
static inline uint32_t mt6835_angle(const uint8_t d[4]) { return ((uint32_t)d[0] << 13) | ((uint32_t)d[1] << 5) | (d[2] >> 3); }
static inline uint8_t mt6835_status(const uint8_t d[4]) { return d[2] & 0x07; }
static inline int mt6835_crc_ok(const uint8_t d[4], uint8_t init) { return mt6835_crc8(d, 3, init) == d[3]; }

// Speed band for self-calibration (AUTOCAL_FREQ), from the turning speed.
// 0x7 = 25-50 RPM ... 0x0 = 3200-6400 RPM. -1 = below 25 RPM (not possible).
static inline int mt6835_autocal_band(float rpm)
{
    float lo = 25.0f;
    for (int band = 7; band >= 0; band--, lo *= 2.0f)
        if (rpm >= lo && rpm <= lo * 2.0f) return band;
    return -1;
}

// Shortest signed step between two readings, across the 0/360° wrap.
static inline int32_t mt6835_delta(uint32_t prev, uint32_t now)
{
    int32_t d = (int32_t)(now - prev) & (int32_t)(MT6835_CPR - 1);
    if (d >= (int32_t)(MT6835_CPR / 2)) d -= (int32_t)MT6835_CPR;
    return d;
}
