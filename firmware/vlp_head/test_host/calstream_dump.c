// Runs the firmware's calibration-download code (main/calstream.h) on a PC:
// reads a scan.pcap and writes the stream the phone page would receive.
//   gcc -O2 -I../main calstream_dump.c -o calstream_dump
//   ./calstream_dump scan.pcap out.bin [step]
// test_calib_js.py uses it to check the phone solver against the PC solver.
#include <stdio.h>
#include <stdlib.h>
#include "calstream.h"

static int emit(void *ctx, const void *d, size_t n) { return fwrite(d, 1, n, (FILE *)ctx) == n ? 0 : 2; }

int main(int argc, char **argv)
{
    if (argc < 3) {
        fprintf(stderr, "usage: %s scan.pcap out.bin [step]\n", argv[0]);
        return 2;
    }
    FILE *in = fopen(argv[1], "rb"), *out = fopen(argv[2], "wb");
    if (!in || !out) return 2;
    uint32_t step = argc > 3 ? (uint32_t)atoi(argv[3]) : 20;
    static uint8_t buf[16384];
    static cals_pending_t pend[CALS_PENDING];
    int r = cals_run(in, step, emit, out, buf, sizeof(buf), pend, NULL);
    fclose(in);
    fclose(out);
    return r ? 1 : 0;
}
