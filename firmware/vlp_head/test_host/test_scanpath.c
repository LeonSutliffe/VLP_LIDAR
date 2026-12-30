// PC test for the scan-delete name check (main/scanpath.h): only
// "<project>/<scan>" names get through, nothing that could reach the
// calibration file, the card's root or outside it.
//   gcc -I../main test_scanpath.c -o test_scanpath && ./test_scanpath
#include <assert.h>
#include <stdio.h>
#include "scanpath.h"

int main(void)
{
    assert(scanpath_valid("home/scan_2026-12-30_1015"));
    assert(scanpath_valid("home/scan_2"));
    assert(scanpath_valid("default/calibration_0001"));
    assert(scanpath_valid("a-b_c.d/x.y"));

    assert(!scanpath_valid(NULL));
    assert(!scanpath_valid(""));
    assert(!scanpath_valid("vlp_calibration.json"));
    assert(!scanpath_valid("home"));
    assert(!scanpath_valid("home/"));
    assert(!scanpath_valid("/home"));
    assert(!scanpath_valid("/home/scan"));
    assert(!scanpath_valid("home/scan/scan.pcap"));
    assert(!scanpath_valid("home//scan"));
    assert(!scanpath_valid("../home"));
    assert(!scanpath_valid("home/.."));
    assert(!scanpath_valid("home/."));
    assert(!scanpath_valid("./scan"));
    assert(!scanpath_valid("home/.hidden"));
    assert(!scanpath_valid("System Volume Information/x"));
    assert(!scanpath_valid("home/scan 1"));
    assert(!scanpath_valid("home\\scan"));
    assert(!scanpath_valid("home/sc*an"));
    assert(!scanpath_valid("home/012345678901234567890123456789012345678901234567"));   // 48 chars
    assert(scanpath_valid("home/01234567890123456789012345678901234567890123456"));     // 47 chars
    puts("scanpath: all checks passed");
    return 0;
}
