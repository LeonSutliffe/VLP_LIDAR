// Checks the scan name the phone asks to delete, before the card is touched.
// A scan lives at /sdcard/<project>/<scan>/ (rawlog_start), so the only
// names accepted are exactly "<project>/<scan>": two parts, each made of
// the characters rawlog's sanitize() keeps, neither empty, "." or "..", and
// neither starting with a dot. Anything else (the calibration file, the
// card's root, "../", absolute paths, deeper paths) is refused here.
// Header-only so test_host/test_scanpath.c can run it on a PC.
#pragma once
#include <stdbool.h>
#include <string.h>

#define SCANPATH_PART_MAX 47

static inline bool scanpath_char_ok(char c)
{
    return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '-' || c == '_' ||
           c == '.';
}

static inline bool scanpath_part_ok(const char *s, size_t n)
{
    if (n == 0 || n > SCANPATH_PART_MAX || s[0] == '.') return false;
    for (size_t i = 0; i < n; i++)
        if (!scanpath_char_ok(s[i])) return false;
    return true;
}

static inline bool scanpath_valid(const char *rel)
{
    if (!rel) return false;
    const char *slash = strchr(rel, '/');
    if (!slash) return false;
    const char *second = slash + 1;
    if (strchr(second, '/')) return false;
    return scanpath_part_ok(rel, (size_t)(slash - rel)) && scanpath_part_ok(second, strlen(second));
}
