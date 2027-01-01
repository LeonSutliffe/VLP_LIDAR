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
    uint8_t f[10], r[10];
    ddt_feedback_t fb;
    // DDSM115/M0602C drive: whole rpm (Waveshare: 50 rpm = 0x0032, -50 = 0xFFCE).
    ddt_build_drive(f, DDT_PROTO_115, 1, ddt_rpm_to_wire(DDT_PROTO_115, 50), 0, 0);
    assert(f[0] == 1 && f[1] == 0x64 && f[2] == 0x00 && f[3] == 0x32 && f[4] == 0 && f[9] == ddt_crc8(f, 9));
    ddt_build_drive(f, DDT_PROTO_115, 1, -50, 100, DDT_BRAKE);
    assert(f[2] == 0xFF && f[3] == 0xCE && f[6] == 100 && f[7] == 0xFF);
    // DDSM210 drive: 0.1 rpm units (wiki: 0x0032 = 5 rpm), feedback codes speed + position.
    assert(ddt_rpm_to_wire(DDT_PROTO_210, 5.0f) == 0x32 && ddt_rpm_to_wire(DDT_PROTO_210, -4.3f) == -43);
    ddt_build_drive(f, DDT_PROTO_210, 1, 0x32, 0, 0);
    assert(f[2] == 0 && f[3] == 0x32 && f[4] == 1 && f[5] == 3 && f[9] == ddt_crc8(f, 9));
    // DDSM115 drive reply: id 1, velocity mode, current -2, 4 rpm, angle 16384 (of 32768), no fault.
    uint8_t ra[10] = {1, 2, 0xFF, 0xFE, 0x00, 0x04, 0x40, 0x00, 0x00, 0};
    ra[9] = ddt_crc8(ra, 9);
    assert(ddt_parse(ra, DDT_PROTO_115, 1, DDT_CMD_DRIVE, &fb) == 0);
    assert(fb.mode == 2 && fb.current == -2 && fb.speed_wire == 4 && fb.angle == 32768 && fb.has_angle);
    assert(ddt_parse(ra, DDT_PROTO_115, 2, DDT_CMD_DRIVE, &fb) == -1);
    ra[9] ^= 1;
    assert(ddt_parse(ra, DDT_PROTO_115, 1, DDT_CMD_DRIVE, &fb) == -2);
    // DDSM210 0x74 reply: 3 laps, position 0x4000 (a quarter turn), no error.
    uint8_t q[10] = {1, 0x74, 0, 0, 0, 3, 0x40, 0x00, 0, 0};
    q[9] = ddt_crc8(q, 9);
    assert(ddt_detect(q, 1) == DDT_PROTO_210);
    assert(ddt_parse(q, DDT_PROTO_210, 1, DDT_CMD_QUERY, &fb) == 0 && fb.laps == 3 && fb.angle == 0x4000 && fb.has_angle);
    // DDSM115 0x74 reply: mode 2 in byte 1, temp 31, 8-bit angle, stall fault.
    uint8_t q2[10] = {1, 2, 0, 0, 0, 0, 31, 128, 0x04, 0};
    q2[9] = ddt_crc8(q2, 9);
    assert(ddt_detect(q2, 1) == DDT_PROTO_115);
    assert(ddt_parse(q2, DDT_PROTO_115, 1, DDT_CMD_QUERY, &fb) == 0 && fb.temp_c == 31 && fb.angle == 0x8000 && fb.fault == 4);
    // DDSM210 drive reply: speed 43 (4.3 rpm), temp 30, error 0x10 (too hot).
    uint8_t rd[10] = {1, 0x64, 0, 43, 0x12, 0x34, 100, 30, 0x10, 0};
    rd[9] = ddt_crc8(rd, 9);
    assert(ddt_parse(rd, DDT_PROTO_210, 1, DDT_CMD_DRIVE, &fb) == 0 && fb.speed_wire == 43 && fb.temp_c == 30 && fb.fault == 0x10);
    assert(ddt_parse(rd, DDT_PROTO_210, 1, DDT_CMD_QUERY, &fb) == -3);
    // Mode frames differ: DDSM210 mode in byte 2 + CRC, DDSM115 mode in byte 9.
    ddt_build_mode(f, DDT_PROTO_210, 1, DDT210_MODE_OPEN);
    assert(f[1] == 0xA0 && f[2] == 0 && f[9] == ddt_crc8(f, 9));
    ddt_build_mode(f, DDT_PROTO_115, 1, DDT115_MODE_CURRENT);
    assert(f[1] == 0xA0 && f[9] == 1);
    // Unknown reply (garbage) is not taken for either.
    for (int i = 0; i < 10; i++) r[i] = (uint8_t)(0x50 + i);
    assert(ddt_detect(r, 1) == DDT_PROTO_UNKNOWN);
    assert(ddt_fault_name(DDT_PROTO_210, 1) && !ddt_fault_name(DDT_PROTO_210, 2));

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
