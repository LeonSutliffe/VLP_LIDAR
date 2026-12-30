// PC unit test for the brushless motor (DDT) and MT6835 encoder framing.
//   gcc -I../main test_motor_frames.c -o test_motor_frames && ./test_motor_frames
#include <assert.h>
#include <stdio.h>
#include "ddt_frame.h"
#include "mt6835_frame.h"

int main(void)
{
    // CRC-8/MAXIM check value.
    assert(ddt_crc8((const uint8_t *)"123456789", 9) == 0xA1);
    // Drive 50 rpm and -50 rpm (Waveshare examples: 0x0032 / 0xFFCE).
    uint8_t f[10];
    ddt_build_drive(f, 1, 50, 0, 0);
    assert(f[0] == 1 && f[1] == 0x64 && f[2] == 0x00 && f[3] == 0x32 && f[9] == ddt_crc8(f, 9));
    ddt_build_drive(f, 1, -50, 100, DDT_BRAKE);
    assert(f[2] == 0xFF && f[3] == 0xCE && f[6] == 100 && f[7] == 0xFF);
    // Reply decode: id 1, velocity mode, current -2, 4 rpm, angle 16384, no fault.
    uint8_t r[10] = {1, 2, 0xFF, 0xFE, 0x00, 0x04, 0x40, 0x00, 0x00, 0};
    r[9] = ddt_crc8(r, 9);
    ddt_feedback_t fb;
    assert(ddt_parse(r, 1, 0, &fb) == 0);
    assert(fb.mode == 2 && fb.current == -2 && fb.rpm == 4 && fb.angle == 16384 && fb.fault == 0);
    assert(ddt_parse(r, 2, 0, &fb) == -1);
    r[9] ^= 1;
    assert(ddt_parse(r, 1, 0, &fb) == -2);
    // Query reply: temp 31 °C in byte 6, 8-bit angle in byte 7.
    uint8_t q[10] = {1, 2, 0, 0, 0, 0, 31, 128, DDT_FAULT_STALL, 0};
    q[9] = ddt_crc8(q, 9);
    assert(ddt_parse(q, 1, 1, &fb) == 0 && fb.temp_c == 31 && fb.angle == 128 && fb.fault == DDT_FAULT_STALL);
    ddt_build_mode(f, 1, DDT_MODE_CURRENT);
    assert(f[1] == 0xA0 && f[9] == 1);

    // MT6835: burst read command 0xA0 0x03; angle split over three bytes.
    uint8_t c[3];
    mt6835_cmd(c, MT6835_CMD_BURST, MT6835_REG_ANGLE, 0);
    assert(c[0] == 0xA0 && c[1] == 0x03);
    mt6835_cmd(c, MT6835_CMD_READ, MT6835_REG_CALSTAT, 0);
    assert(c[0] == 0x31 && c[1] == 0x13);
    uint32_t a = 0x1ABCDE & (MT6835_CPR - 1);
    uint8_t d[4] = {(uint8_t)(a >> 13), (uint8_t)(a >> 5), (uint8_t)(((a & 0x1F) << 3) | MT6835_ST_WEAK_FIELD), 0};
    d[3] = mt6835_crc8(d, 3, 0);
    assert(mt6835_angle(d) == a && mt6835_status(d) == MT6835_ST_WEAK_FIELD && mt6835_crc_ok(d, 0));
    assert(mt6835_crc8((const uint8_t *)"123456789", 9, 0) == 0xF4);   // CRC-8 (poly 0x07) check value
    // Speed bands.
    assert(mt6835_autocal_band(37) == 7 && mt6835_autocal_band(60) == 6 && mt6835_autocal_band(500) == 3);
    assert(mt6835_autocal_band(10) == -1);
    // Wrap handling.
    assert(mt6835_delta(MT6835_CPR - 10, 5) == 15);
    assert(mt6835_delta(5, MT6835_CPR - 10) == -15);
    printf("motor + encoder framing ok\n");
    return 0;
}
