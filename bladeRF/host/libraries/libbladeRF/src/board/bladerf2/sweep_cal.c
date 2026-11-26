/*
 * This file is part of the bladeRF project:
 *   http://www.github.com/nuand/bladeRF
 *
 * Copyright (C) 2026 Nuand LLC
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with this library; if not, write to the Free Software
 * Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA  02110-1301  USA
 */

#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include <libbladeRF.h>

#include "log.h"
#include "thread.h"

#include "board/board.h"

#include "common.h"
#include "sweep_cal.h"
#include "sweep_plan.h"

extern struct board_fns const bladerf2_board_fns;

/* Calibration sweep: full band, 65 % of the sample rate per step, 100 us dwell */
#define SPUR_CAL_START_HZ 400000000ull
#define SPUR_CAL_STOP_HZ 6000000000ull
#define SPUR_CAL_DWELL_NS 100000u
#define SPUR_CAL_BASELINE_BINS 81
#define SPUR_CAL_LO_GUARD_BINS 2

static uint32_t crc32_update(uint32_t crc, const uint8_t *p, size_t n)
{
    size_t i;
    int k;
    crc = ~crc;
    for (i = 0; i < n; i++) {
        crc ^= p[i];
        for (k = 0; k < 8; k++) {
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
        }
    }
    return ~crc;
}

static void put_u16(uint8_t *p, uint16_t v) { p[0] = v & 0xff; p[1] = v >> 8; }
static void put_u32(uint8_t *p, uint32_t v) { put_u16(p, v & 0xffff); put_u16(p + 2, v >> 16); }
static void put_u64(uint8_t *p, uint64_t v) { put_u32(p, (uint32_t)v); put_u32(p + 4, (uint32_t)(v >> 32)); }
static uint16_t get_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t get_u32(const uint8_t *p) { return get_u16(p) | ((uint32_t)get_u16(p + 2) << 16); }
static uint64_t get_u64(const uint8_t *p) { return get_u32(p) | ((uint64_t)get_u32(p + 4) << 32); }

/* Header layout (offsets) */
#define H_MAGIC 0      /* 4 */
#define H_VERSION 4    /* u16 */
#define H_HDRLEN 6     /* u16 */
#define H_SERIAL 8     /* 33 + pad -> 40 */
#define H_TIME 48      /* u64 */
#define H_NRATES 56    /* u8 */
#define H_NGAINS 57    /* u8 */
#define H_CHMASK 58    /* u8 */
#define H_REPS 60      /* u16 */
#define H_GATE 62      /* i16, dB*100 */
#define H_RATES 64     /* u32 x 8 */
#define H_GAINS 96     /* i16 x 16 */
#define H_START 128    /* u64 */
#define H_STOP 136     /* u64 */
#define H_DWELL 144    /* u32 */
#define H_NENT 148     /* u32 */

static uint32_t spur_cal_address(struct bladerf *dev, uint32_t *capacity)
{
    uint32_t eb = dev->flash_arch ? dev->flash_arch->ebsize_bytes : 0x10000;
    uint32_t ts = dev->flash_arch ? dev->flash_arch->tsize_bytes : 0x400000;
    if (capacity) {
        *capacity = eb;
    }
    return ts - eb;
}

void bladerf2_spur_cal_free(struct bladerf2_spur_table **t)
{
    if (t && *t) {
        free((*t)->e);
        free(*t);
        *t = NULL;
    }
}

/* Called from bladerf2_close(); the tables live for the device handle
 * (bladerf2_sweep_release() runs at every plan and must not touch them) */
void bladerf2_spur_cal_release(struct bladerf2_board_data *board_data)
{
    bladerf2_spur_cal_free(&board_data->spur_cal);
    bladerf2_spur_cal_free(&board_data->spur_cal_pending);
}

static struct bladerf2_spur_table *table_new(uint32_t cap)
{
    struct bladerf2_spur_table *t = calloc(1, sizeof(*t));
    if (t == NULL) {
        return NULL;
    }
    t->e = calloc(cap ? cap : 1, sizeof(t->e[0]));
    if (t->e == NULL) {
        free(t);
        return NULL;
    }
    t->cap = cap;
    return t;
}

static int table_push(struct bladerf2_spur_table *t, const struct bladerf2_spur_entry *e)
{
    if (t->n == t->cap) {
        uint32_t nc = t->cap ? t->cap * 2 : 256;
        struct bladerf2_spur_entry *ne = realloc(t->e, nc * sizeof(*ne));
        if (ne == NULL) {
            return BLADERF_ERR_MEM;
        }
        t->e   = ne;
        t->cap = nc;
    }
    t->e[t->n++] = *e;
    return 0;
}

static uint32_t table_bytes(uint32_t entries)
{
    return SPUR_CAL_HDR_BYTES + entries * SPUR_CAL_ENTRY_BYTES + 4;
}

static int table_serialize(struct bladerf *dev,
                           const struct bladerf2_spur_table *t,
                           uint8_t **out,
                           uint32_t *out_len)
{
    uint32_t len = table_bytes(t->n), psize = dev->flash_arch ? dev->flash_arch->psize_bytes : 256;
    uint32_t padded = (len + psize - 1) / psize * psize;
    uint8_t *b = calloc(padded, 1), *p;
    uint32_t i;

    if (b == NULL) {
        return BLADERF_ERR_MEM;
    }
    memset(b, 0xff, padded);
    memset(b, 0, len);
    memcpy(b + H_MAGIC, SPUR_CAL_MAGIC, 4);
    put_u16(b + H_VERSION, SPUR_CAL_VERSION);
    put_u16(b + H_HDRLEN, SPUR_CAL_HDR_BYTES);
    strncpy((char *)b + H_SERIAL, t->info.serial, 33);
    put_u64(b + H_TIME, t->info.timestamp);
    b[H_NRATES] = (uint8_t)t->info.rate_count;
    b[H_NGAINS] = (uint8_t)t->info.gain_count;
    b[H_CHMASK] = (uint8_t)t->info.channel_mask;
    put_u16(b + H_REPS, t->info.repetitions);
    put_u16(b + H_GATE, (uint16_t)(int16_t)lrintf(t->info.gate_db * 100.0f));
    for (i = 0; i < t->info.rate_count; i++) {
        put_u32(b + H_RATES + 4 * i, t->info.rates_hz[i]);
    }
    for (i = 0; i < t->info.gain_count; i++) {
        put_u16(b + H_GAINS + 2 * i, (uint16_t)(int16_t)t->info.gains_db[i]);
    }
    put_u64(b + H_START, t->start_hz);
    put_u64(b + H_STOP, t->stop_hz);
    put_u32(b + H_DWELL, t->dwell_ns);
    put_u32(b + H_NENT, t->n);
    p = b + SPUR_CAL_HDR_BYTES;
    for (i = 0; i < t->n; i++, p += SPUR_CAL_ENTRY_BYTES) {
        const struct bladerf2_spur_entry *e = &t->e[i];
        put_u32(p, e->freq_hz);
        p[4] = e->chan;
        p[5] = e->rate_idx;
        p[6] = e->gain_idx;
        p[7] = e->width;
        put_u16(p + 8, (uint16_t)e->level_cdb);
        put_u16(p + 10, (uint16_t)e->excess_cdb);
    }
    put_u32(p, crc32_update(0, b, len - 4));
    *out     = b;
    *out_len = padded;
    return 0;
}

static int table_parse(const uint8_t *b, uint32_t avail, struct bladerf2_spur_table **out)
{
    struct bladerf2_spur_table *t;
    uint32_t n, len, i;
    const uint8_t *p;

    if (avail < SPUR_CAL_HDR_BYTES || memcmp(b + H_MAGIC, SPUR_CAL_MAGIC, 4) != 0 ||
        get_u16(b + H_VERSION) != SPUR_CAL_VERSION || get_u16(b + H_HDRLEN) != SPUR_CAL_HDR_BYTES) {
        return BLADERF_ERR_INVAL;
    }
    n   = get_u32(b + H_NENT);
    len = table_bytes(n);
    if (len > avail || crc32_update(0, b, len - 4) != get_u32(b + len - 4)) {
        return BLADERF_ERR_INVAL;
    }
    t = table_new(n);
    if (t == NULL) {
        return BLADERF_ERR_MEM;
    }
    memcpy(t->info.serial, b + H_SERIAL, 32);
    t->info.serial[32]  = '\0';
    t->info.timestamp   = get_u64(b + H_TIME);
    t->info.rate_count  = b[H_NRATES] > BLADERF_SWEEP_SPUR_CAL_MAX_RATES ? 0 : b[H_NRATES];
    t->info.gain_count  = b[H_NGAINS] > BLADERF_SWEEP_SPUR_CAL_MAX_GAINS ? 0 : b[H_NGAINS];
    t->info.channel_mask = b[H_CHMASK];
    t->info.repetitions = get_u16(b + H_REPS);
    t->info.gate_db     = (int16_t)get_u16(b + H_GATE) / 100.0f;
    for (i = 0; i < t->info.rate_count; i++) {
        t->info.rates_hz[i] = get_u32(b + H_RATES + 4 * i);
    }
    for (i = 0; i < t->info.gain_count; i++) {
        t->info.gains_db[i] = (int16_t)get_u16(b + H_GAINS + 2 * i);
    }
    t->start_hz = get_u64(b + H_START);
    t->stop_hz  = get_u64(b + H_STOP);
    t->dwell_ns = get_u32(b + H_DWELL);
    p = b + SPUR_CAL_HDR_BYTES;
    for (i = 0; i < n; i++, p += SPUR_CAL_ENTRY_BYTES) {
        struct bladerf2_spur_entry *e = &t->e[i];
        e->freq_hz    = get_u32(p);
        e->chan       = p[4];
        e->rate_idx   = p[5];
        e->gain_idx   = p[6];
        e->width      = p[7];
        e->level_cdb  = (int16_t)get_u16(p + 8);
        e->excess_cdb = (int16_t)get_u16(p + 10);
    }
    t->n = n;
    t->info.present    = true;
    t->info.entries    = n;
    t->info.bytes_used = len;
    *out = t;
    return 0;
}

/* Read the record from flash into board_data->spur_cal (NULL if absent) */
int bladerf2_spur_cal_load(struct bladerf *dev)
{
    struct bladerf2_board_data *board_data = dev->board_data;
    uint32_t cap, addr = spur_cal_address(dev, &cap);
    uint8_t *buf;
    struct bladerf2_spur_table *t = NULL;
    int status;

    bladerf2_spur_cal_free(&board_data->spur_cal);
    board_data->spur_cal_loaded = true;

    buf = malloc(cap);
    if (buf == NULL) {
        return BLADERF_ERR_MEM;
    }
    /* header first; only read what the record needs. The flash driver logs
     * every page read at INFO level, which would clutter `info`. */
    bladerf_log_level lvl = log_get_verbosity();
    if (lvl < BLADERF_LOG_LEVEL_WARNING) {
        bladerf_log_set_verbosity(BLADERF_LOG_LEVEL_WARNING);
    }
    status = bladerf_read_flash_bytes(dev, buf, addr, SPUR_CAL_HDR_BYTES);
    if (status == 0 && memcmp(buf, SPUR_CAL_MAGIC, 4) == 0) {
        uint32_t n = get_u32(buf + H_NENT), len = table_bytes(n), psize;
        psize = dev->flash_arch ? dev->flash_arch->psize_bytes : 256;
        if (len <= cap) {
            uint32_t padded = (len + psize - 1) / psize * psize;
            status = bladerf_read_flash_bytes(dev, buf, addr, padded);
            if (status == 0 && table_parse(buf, padded, &t) == 0) {
                t->info.serial_matches = (strncmp(t->info.serial, dev->ident.serial, 32) == 0);
                t->info.bytes_capacity = cap;
                t->info.flash_address  = addr;
                board_data->spur_cal   = t;
            }
        }
    }
    bladerf_log_set_verbosity(lvl);
    free(buf);
    return status;
}

int bladerf_sweep_spur_cal_info(struct bladerf *dev, struct bladerf_sweep_spur_cal_info *info)
{
    int status;

    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FIRMWARE_LOADED);
    NULL_CHECK(info);

    struct bladerf2_board_data *board_data = dev->board_data;

    status = bladerf2_spur_cal_load(dev);
    memset(info, 0, sizeof(*info));
    info->flash_address  = spur_cal_address(dev, &info->bytes_capacity);
    if (board_data->spur_cal != NULL) {
        *info = board_data->spur_cal->info;
    }
    return status;
}

int bladerf_sweep_spur_cal_estimate(struct bladerf *dev,
                                    const uint32_t *rates_hz,
                                    unsigned rate_count,
                                    const int *gains_db,
                                    unsigned gain_count,
                                    unsigned channel_count,
                                    unsigned repetitions,
                                    double *seconds,
                                    uint32_t *bytes_worst,
                                    uint32_t *bytes_capacity)
{
    double t = 0.0;
    unsigned i;
    uint32_t cap;

    CHECK_BOARD_IS_BLADERF2(dev);
    NULL_CHECK(rates_hz);
    NULL_CHECK(gains_db);

    if (rate_count == 0 || rate_count > BLADERF_SWEEP_SPUR_CAL_MAX_RATES ||
        gain_count == 0 || gain_count > BLADERF_SWEEP_SPUR_CAL_MAX_GAINS ||
        channel_count == 0 || channel_count > 2 || repetitions == 0) {
        return BLADERF_ERR_INVAL;
    }
    for (i = 0; i < rate_count; i++) {
        /* steps ~ span / (0.65 fs); plan ~19 ms per step, sweep ~0.6 ms per step */
        double steps = ceil((double)(SPUR_CAL_STOP_HZ - SPUR_CAL_START_HZ) / (0.65 * rates_hz[i]));
        t += channel_count * (steps * 0.019 + gain_count * (repetitions * steps * 0.0006 + 0.3));
    }
    spur_cal_address(dev, &cap);
    if (seconds) {
        *seconds = t;
    }
    if (bytes_worst) {
        *bytes_worst = table_bytes(rate_count * gain_count * channel_count * SPUR_CAL_WORST_LINES);
    }
    if (bytes_capacity) {
        *bytes_capacity = cap;
    }
    return (table_bytes(rate_count * gain_count * channel_count * SPUR_CAL_WORST_LINES) > cap)
               ? BLADERF_ERR_MEM
               : 0;
}

static int list_index(uint32_t *list, unsigned *count, unsigned max, uint32_t v)
{
    unsigned i;
    for (i = 0; i < *count; i++) {
        if (list[i] == v) {
            return (int)i;
        }
    }
    if (*count >= max) {
        return -1;
    }
    list[(*count)++] = v;
    return (int)*count - 1;
}

static int gain_index(int *list, unsigned *count, unsigned max, int v)
{
    unsigned i;
    for (i = 0; i < *count; i++) {
        if (list[i] == v) {
            return (int)i;
        }
    }
    if (*count >= max) {
        return -1;
    }
    list[(*count)++] = v;
    return (int)*count - 1;
}

/* Running median over SPUR_CAL_BASELINE_BINS of a plane */
static void baseline(const float *x, float *out, uint32_t n)
{
    float win[SPUR_CAL_BASELINE_BINS];
    uint32_t i, j, k, half = SPUR_CAL_BASELINE_BINS / 2;

    for (i = 0; i < n; i++) {
        k = 0;
        for (j = (i < half) ? 0 : i - half; j <= i + half && j < n; j++) {
            if (isfinite(x[j])) {
                win[k++] = x[j];
            }
        }
        if (k == 0) {
            out[i] = x[i];
            continue;
        }
        /* insertion sort, k <= 81 */
        for (j = 1; j < k; j++) {
            float v = win[j];
            uint32_t m = j;
            while (m > 0 && win[m - 1] > v) {
                win[m] = win[m - 1];
                m--;
            }
            win[m] = v;
        }
        out[i] = win[k / 2];
    }
}

/* Measure one (rate, gain) point: `reps` sweeps, mean and std per bin of
 * the AVG plane, line detection, entries appended to `t` */
static int measure_point(struct bladerf *dev,
                         bladerf_channel ch,
                         const struct bladerf_sweep_plan *plan,
                         struct bladerf_sweep_result *res,
                         unsigned reps,
                         uint8_t chan,
                         uint8_t rate_idx,
                         uint8_t gain_idx,
                         struct bladerf2_spur_table *t,
                         bool *lo_bin,
                         float *mean,
                         float *m2,
                         float *base,
                         bladerf_sweep_spur_cal_progress progress,
                         void *arg,
                         double frac0,
                         double frac1)
{
    uint32_t b = plan->output_bin_count, i, r, kept = 0;
    int status;

    memset(mean, 0, b * sizeof(float));
    memset(m2, 0, b * sizeof(float));
    for (r = 0; r < reps; r++) {
        status = bladerf_sweep_run(dev, ch, plan, res, 3000);
        if (status != 0) {
            return status;
        }
        if (res->status_flags & (BLADERF_SWEEP_STATUS_MISSING_STEPS | BLADERF_SWEEP_STATUS_NO_SPECTRUM)) {
            r--;   /* repeat an incomplete sweep */
            continue;
        }
        for (i = 0; i < b; i++) {
            float v = res->power[i], d = v - mean[i];   /* Welford */
            mean[i] += d / (float)(r + 1);
            m2[i] += d * (v - mean[i]);
        }
        if (progress) {
            progress(arg, "sweep", frac0 + (frac1 - frac0) * (r + 1) / (double)reps);
        }
    }
    log_debug("%s: %u sweeps done, computing baseline over %u bins\n", __FUNCTION__, reps, b);
    baseline(mean, base, b);
    log_debug("%s: baseline done\n", __FUNCTION__);
    for (i = 0; i < b; i++) {
        float exc = mean[i] - base[i];
        uint32_t j, k, peak = i;
        struct bladerf2_spur_entry e;
        float sd;

        if (exc <= SPUR_CAL_LINE_DB || lo_bin[i]) {
            continue;
        }
        /* extend over the whole group above threshold */
        for (j = i + 1; j < b && mean[j] - base[j] > SPUR_CAL_LINE_DB; j++) {
            if (mean[j] > mean[peak]) {
                peak = j;
            }
        }
        k  = j - i;
        sd = (reps > 1) ? sqrtf(m2[peak] / (float)(reps - 1)) : 0.0f;
        if (sd <= SPUR_CAL_STABLE_DB && !lo_bin[peak]) {
            e.freq_hz    = (uint32_t)llround(plan->output_start_freq_hz + peak * plan->bin_width_hz);
            e.chan       = chan;
            e.rate_idx   = rate_idx;
            e.gain_idx   = gain_idx;
            e.width      = (uint8_t)(k > 255 ? 255 : k);
            e.level_cdb  = (int16_t)lrintf(mean[peak] * 100.0f);
            e.excess_cdb = (int16_t)lrintf((mean[peak] - base[peak]) * 100.0f);
            status = table_push(t, &e);
            if (status != 0) {
                return status;
            }
            kept++;
        }
        i = j;
    }
    log_debug("%s: chan %u rate %u gain %u: %u lines\n", __FUNCTION__, chan, rate_idx, gain_idx, kept);
    return 0;
}

int bladerf_sweep_spur_cal_run(struct bladerf *dev,
                               bladerf_channel ch,
                               const uint32_t *rates_hz,
                               unsigned rate_count,
                               const int *gains_db,
                               unsigned gain_count,
                               unsigned repetitions,
                               bladerf_sweep_spur_cal_progress progress,
                               void *arg)
{
    struct bladerf_sweep_config cfg;
    struct bladerf_sweep_plan plan;
    struct bladerf_sweep_result res;
    struct bladerf2_spur_table *t;
    float *mean = NULL, *m2 = NULL, *base = NULL;
    bool *lo_bin = NULL;
    uint8_t chan;
    unsigned ri, gi, done = 0, total = rate_count * gain_count;
    uint32_t i, cap, j;
    int status = 0;

    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_INITIALIZED);
    NULL_CHECK(rates_hz);
    NULL_CHECK(gains_db);

    struct bladerf2_board_data *board_data = dev->board_data;

    if (ch != BLADERF_CHANNEL_RX(0) && ch != BLADERF_CHANNEL_RX(1)) {
        return BLADERF_ERR_INVAL;
    }
    chan = (ch == BLADERF_CHANNEL_RX(1)) ? 1 : 0;
    status = bladerf_sweep_spur_cal_estimate(dev, rates_hz, rate_count, gains_db, gain_count, 1,
                                             repetitions, NULL, NULL, &cap);
    if (status != 0 && status != BLADERF_ERR_MEM) {
        return status;
    }

    /* pending record: start from the stored one (same serial) minus this channel */
    if (board_data->spur_cal_pending == NULL) {
        if (!board_data->spur_cal_loaded) {
            bladerf2_spur_cal_load(dev);
        }
        t = table_new(1024);
        if (t == NULL) {
            return BLADERF_ERR_MEM;
        }
        if (board_data->spur_cal != NULL && board_data->spur_cal->info.serial_matches) {
            const struct bladerf2_spur_table *s = board_data->spur_cal;
            t->info = s->info;
            for (i = 0; i < s->n; i++) {
                table_push(t, &s->e[i]);
            }
        }
        t->start_hz = SPUR_CAL_START_HZ;
        t->stop_hz  = SPUR_CAL_STOP_HZ;
        t->dwell_ns = SPUR_CAL_DWELL_NS;
        board_data->spur_cal_pending = t;
    }
    t = board_data->spur_cal_pending;
    for (i = 0, j = 0; i < t->n; i++) {
        if (t->e[i].chan != chan) {
            t->e[j++] = t->e[i];
        }
    }
    t->n = j;
    t->info.channel_mask &= ~(1u << chan);

    memset(&cfg, 0, sizeof(cfg));
    cfg.start_freq_hz  = SPUR_CAL_START_HZ;
    cfg.stop_freq_hz   = SPUR_CAL_STOP_HZ;
    cfg.dwell_time_ns  = SPUR_CAL_DWELL_NS;
    cfg.fft_size       = 1024;
    cfg.power_mask     = BLADERF_SWEEP_POWER_AVG;
    cfg.spur_filter    = BLADERF_SWEEP_SPUR_NONE;
    memset(&res, 0, sizeof(res));

    for (ri = 0; ri < rate_count && status == 0; ri++) {
        int rate_idx = list_index(t->info.rates_hz, &t->info.rate_count,
                                  BLADERF_SWEEP_SPUR_CAL_MAX_RATES, rates_hz[ri]);
        if (rate_idx < 0) {
            status = BLADERF_ERR_INVAL;
            break;
        }
        cfg.sample_rate_hz      = rates_hz[ri];
        cfg.usable_bandwidth_hz = (uint32_t)(rates_hz[ri] * 0.65);
        if (progress) {
            progress(arg, "plan", done / (double)total);
        }
        status = bladerf_sweep_plan(dev, ch, &cfg, &plan);
        if (status != 0) {
            break;
        }
        free(res.power);
        res.power = malloc(plan.result_buffer_bytes);
        res.power_capacity_values = plan.result_value_count;
        mean   = realloc(mean, plan.output_bin_count * sizeof(float));
        m2     = realloc(m2, plan.output_bin_count * sizeof(float));
        base   = realloc(base, plan.output_bin_count * sizeof(float));
        lo_bin = realloc(lo_bin, plan.output_bin_count * sizeof(bool));
        if (res.power == NULL || mean == NULL || m2 == NULL || base == NULL || lo_bin == NULL) {
            status = BLADERF_ERR_MEM;
            break;
        }
        memset(lo_bin, 0, plan.output_bin_count * sizeof(bool));
        for (i = 0; i < plan.step_count; i++) {
            struct bladerf2_sweep_tile tile;
            uint32_t m = (plan.usable_bins - 1) / 2;
            if (bladerf2_sweep_tile(&plan, i, &tile) == 0 && m >= tile.first_local_bin &&
                m < tile.first_local_bin + tile.bin_count) {
                int64_t g = (int64_t)tile.first_global_bin + (m - tile.first_local_bin), d;
                for (d = -SPUR_CAL_LO_GUARD_BINS; d <= SPUR_CAL_LO_GUARD_BINS; d++) {
                    if (g + d >= 0 && g + d < (int64_t)plan.output_bin_count) {
                        lo_bin[g + d] = true;
                    }
                }
            }
        }
        for (gi = 0; gi < gain_count && status == 0; gi++) {
            int gain_idx = gain_index(t->info.gains_db, &t->info.gain_count,
                                      BLADERF_SWEEP_SPUR_CAL_MAX_GAINS, gains_db[gi]);
            if (gain_idx < 0) {
                status = BLADERF_ERR_INVAL;
                break;
            }
            status = bladerf_set_gain_mode(dev, ch, BLADERF_GAIN_MGC);
            if (status == 0) {
                status = bladerf_set_gain(dev, ch, gains_db[gi]);
            }
            if (status != 0) {
                break;
            }
            status = measure_point(dev, ch, &plan, &res, repetitions, chan, (uint8_t)rate_idx,
                                   (uint8_t)gain_idx, t, lo_bin, mean, m2, base, progress, arg,
                                   done / (double)total, (done + 1) / (double)total);
            done++;
            if (status == 0 && table_bytes(t->n) > cap) {
                log_error("%s: calibration record (%u lines) exceeds the flash block (%u bytes)\n",
                          __FUNCTION__, t->n, cap);
                status = BLADERF_ERR_MEM;
            }
        }
    }
    if (status == 0) {
        t->info.channel_mask |= 1u << chan;
        t->info.repetitions = (uint16_t)repetitions;
        t->info.gate_db     = SPUR_CAL_GATE_DB;
        strncpy(t->info.serial, dev->ident.serial, 32);
        t->info.serial[32] = '\0';
        t->info.timestamp  = (uint64_t)time(NULL);
        t->info.entries    = t->n;
        t->info.bytes_used = table_bytes(t->n);
        t->info.bytes_capacity = cap;
        t->info.flash_address  = spur_cal_address(dev, NULL);
        t->info.present        = true;
        t->info.serial_matches = true;
    }
    free(res.power);
    free(mean);
    free(m2);
    free(base);
    free(lo_bin);
    return status;
}

int bladerf_sweep_spur_cal_store(struct bladerf *dev)
{
    uint8_t *buf = NULL;
    uint32_t len, cap, addr;
    int status;

    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FIRMWARE_LOADED);

    struct bladerf2_board_data *board_data = dev->board_data;
    struct bladerf2_spur_table *t          = board_data->spur_cal_pending;

    if (t == NULL) {
        return BLADERF_ERR_INVAL;
    }
    addr = spur_cal_address(dev, &cap);
    if (table_bytes(t->n) > cap) {
        return BLADERF_ERR_MEM;
    }
    status = table_serialize(dev, t, &buf, &len);
    if (status != 0) {
        return status;
    }
    log_debug("%s: writing %u bytes (%u lines) at 0x%06x\n", __FUNCTION__, len, t->n, addr);
    status = bladerf_erase_flash_bytes(dev, addr, cap);
    if (status == 0) {
        status = bladerf_write_flash_bytes(dev, buf, addr, len);
    }
    free(buf);
    if (status == 0) {
        status = bladerf2_spur_cal_load(dev);
        if (status == 0 && board_data->spur_cal == NULL) {
            log_error("%s: record not readable after writing\n", __FUNCTION__);
            status = BLADERF_ERR_UNEXPECTED;
        }
        bladerf2_spur_cal_free(&board_data->spur_cal_pending);
    }
    return status;
}

int bladerf_sweep_spur_cal_erase(struct bladerf *dev)
{
    uint32_t cap, addr;
    int status;

    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FIRMWARE_LOADED);

    struct bladerf2_board_data *board_data = dev->board_data;

    addr   = spur_cal_address(dev, &cap);
    status = bladerf_erase_flash_bytes(dev, addr, cap);
    bladerf2_spur_cal_free(&board_data->spur_cal);
    bladerf2_spur_cal_free(&board_data->spur_cal_pending);
    board_data->spur_cal_loaded = true;
    return status;
}
