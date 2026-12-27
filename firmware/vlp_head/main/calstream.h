// Thinned calibration download for the phone page (docs/esp32p4/RAW_FORMAT.md,
// "Calibration download"). Reads a scan.pcap, keeps every Nth VLP-16 data
// packet, tags each with the encoder count interpolated at its arrival time
// and hands the result out as a small record stream. The phone solves roll
// and pitch from it; the scan file itself is not changed.
//
// Header-only and free of ESP-IDF so it can be tested on a PC
// (test_host/test_calstream.c).
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define CALS_VERSION 1
#define CALS_T_HEADER 1    // body: the scan's HEADER JSON, as recorded
#define CALS_T_PACKET 2    // body: f64 encoder counts at arrival + 1206-byte VLP packet
#define CALS_T_END 3       // body: u32 packets kept, u32 packets seen, u32 step, u32 dropped
#define CALS_VLP_LEN 1206
#define CALS_PENDING 32
#define CALS_ENC_HIST 4

typedef int (*cals_emit_fn)(void *ctx, const void *data, size_t len);   // 0 = carry on

typedef struct {
    int64_t t;
    uint8_t pkt[CALS_VLP_LEN];
} cals_pending_t;

typedef struct {
    cals_emit_fn emit;
    void *ctx;
    uint32_t step;
    uint32_t seen, kept, dropped;
    int64_t enc_t[CALS_ENC_HIST];
    double enc_c[CALS_ENC_HIST];
    int n_enc;                        // samples in history (newest last)
    int64_t first_enc_t;
    cals_pending_t *pend;             // CALS_PENDING slots, caller-provided
    int n_pend;
    bool header_sent;
} cals_t;

static inline uint32_t cals_le32(const uint8_t *p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }

static inline int cals_record(cals_t *s, uint8_t type, const void *a, size_t alen, const void *b, size_t blen)
{
    uint8_t h[4] = {type, 0, (uint8_t)(alen + blen), (uint8_t)((alen + blen) >> 8)};
    int e = s->emit(s->ctx, h, 4);
    if (!e && alen) e = s->emit(s->ctx, a, alen);
    if (!e && blen) e = s->emit(s->ctx, b, blen);
    return e;
}

// Encoder count at time t from the recent samples (linear, extrapolating
// from the end pair when t is outside them).
static inline double cals_counts_at(const cals_t *s, int64_t t)
{
    int i = 1;
    while (i < s->n_enc - 1 && s->enc_t[i] < t) i++;
    int64_t t0 = s->enc_t[i - 1], t1 = s->enc_t[i];
    double c0 = s->enc_c[i - 1], c1 = s->enc_c[i];
    if (t1 == t0) return c1;
    return c0 + (c1 - c0) * (double)(t - t0) / (double)(t1 - t0);
}

// Sends every waiting packet whose arrival is no later than the newest
// encoder sample. Like the PC tool, packets outside the encoder samples'
// time span are left out.
static inline int cals_flush(cals_t *s)
{
    int keep = 0;
    for (int i = 0; i < s->n_pend; i++) {
        cals_pending_t *p = &s->pend[i];
        if (p->t < s->first_enc_t) continue;
        if (s->n_enc >= 2 && p->t <= s->enc_t[s->n_enc - 1]) {
            double c = cals_counts_at(s, p->t);
            int e = cals_record(s, CALS_T_PACKET, &c, sizeof(c), p->pkt, CALS_VLP_LEN);
            if (e) return e;
            s->kept++;
        } else {
            if (keep != i) s->pend[keep] = *p;
            keep++;
        }
    }
    s->n_pend = keep;
    return 0;
}

static inline void cals_add_encoder(cals_t *s, int64_t t, int64_t counts)
{
    if (s->n_enc == 0 || t < s->first_enc_t) s->first_enc_t = t;
    if (s->n_enc == CALS_ENC_HIST) {
        memmove(s->enc_t, s->enc_t + 1, sizeof(s->enc_t[0]) * (CALS_ENC_HIST - 1));
        memmove(s->enc_c, s->enc_c + 1, sizeof(s->enc_c[0]) * (CALS_ENC_HIST - 1));
        s->n_enc--;
    }
    // Records can reach the file slightly out of time order; keep the
    // history sorted.
    int i = s->n_enc;
    while (i > 0 && s->enc_t[i - 1] > t) {
        s->enc_t[i] = s->enc_t[i - 1];
        s->enc_c[i] = s->enc_c[i - 1];
        i--;
    }
    s->enc_t[i] = t;
    s->enc_c[i] = (double)counts;
    s->n_enc++;
}

// One UDP payload from the pcap. Returns nonzero to stop.
static inline int cals_udp(cals_t *s, int64_t t_us, uint16_t dport, const uint8_t *pl, size_t len)
{
    if (dport == 2368 && len == CALS_VLP_LEN) {
        if (s->seen++ % s->step) return 0;
        if (s->n_enc == 0) return 0;                 // before the first encoder sample
        if (s->n_pend == CALS_PENDING) {             // encoder samples stopped coming
            memmove(s->pend, s->pend + 1, sizeof(s->pend[0]) * (CALS_PENDING - 1));
            s->n_pend--;
            s->dropped++;
        }
        s->pend[s->n_pend].t = t_us;
        memcpy(s->pend[s->n_pend].pkt, pl, CALS_VLP_LEN);
        s->n_pend++;
        return 0;
    }
    if (dport != 2370 || len < 8 || memcmp(pl, "VLPH", 4) != 0) return 0;
    uint8_t type = pl[5];
    size_t blen = pl[6] | pl[7] << 8;
    if (8 + blen > len) return 0;
    const uint8_t *b = pl + 8;
    if (type == 3 && !s->header_sent) {             // HEADER
        s->header_sent = true;
        return cals_record(s, CALS_T_HEADER, b, blen, NULL, 0);
    }
    if (type == 1 && blen >= 8) {                    // ENCODER
        int64_t c = (int64_t)((uint64_t)cals_le32(b) | (uint64_t)cals_le32(b + 4) << 32);
        cals_add_encoder(s, t_us, c);
        return cals_flush(s);
    }
    return 0;
}

// Streams a whole pcap. buf (>= 2048 bytes) is scratch for one frame; pend
// holds CALS_PENDING packets. should_abort may be NULL. Returns 0 when the
// file was read to its end (a truncated last record is fine), -1 if it is
// not a scan file, or the emit callback's nonzero value.
static inline int cals_run(FILE *f, uint32_t step, cals_emit_fn emit, void *ctx, uint8_t *buf, size_t buf_len,
                           cals_pending_t *pend, bool (*should_abort)(void))
{
    cals_t s = {.emit = emit, .ctx = ctx, .step = step ? step : 1, .pend = pend};
    uint8_t g[24];
    if (fread(g, 1, 24, f) != 24 || cals_le32(g) != 0xA1B2C3D4 || cals_le32(g + 20) != 1) return -1;
    uint8_t magic[8] = {'V', 'L', 'P', 'C', CALS_VERSION, 0, 0, 0};
    int e = emit(ctx, magic, sizeof(magic));
    uint32_t n = 0;
    while (!e) {
        uint8_t rh[16];
        if (fread(rh, 1, 16, f) != 16) break;
        int64_t t = (int64_t)cals_le32(rh) * 1000000 + cals_le32(rh + 4);
        uint32_t incl = cals_le32(rh + 8);
        if (incl > buf_len) {
            if (fseek(f, incl, SEEK_CUR) != 0) break;
            continue;
        }
        if (fread(buf, 1, incl, f) != incl) break;   // truncated tail
        if ((++n & 1023) == 0 && should_abort && should_abort()) return 1;
        if (incl < 42 || buf[12] != 0x08 || buf[13] != 0x00 || buf[23] != 17) continue;
        size_t udp = 14 + (size_t)(buf[14] & 0x0F) * 4;
        if (udp + 8 > incl) continue;
        uint16_t dport = buf[udp + 2] << 8 | buf[udp + 3];
        size_t ulen = buf[udp + 4] << 8 | buf[udp + 5];
        if (ulen < 8 || udp + ulen > incl) continue;
        e = cals_udp(&s, t, dport, buf + udp + 8, ulen - 8);
    }
    if (e) return e;
    // Packets still waiting arrived after the last encoder sample: left out.
    uint32_t end[4] = {s.kept, s.seen, s.step, s.dropped};
    return cals_record(&s, CALS_T_END, end, sizeof(end), NULL, 0);
}
