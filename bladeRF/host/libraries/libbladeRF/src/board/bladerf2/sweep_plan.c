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

#include <string.h>

#include "sweep_plan.h"

static const uint32_t supported_fft_sizes[] = { 256, 512, 1024 };

static unsigned int detector_count(bladerf_sweep_power_mask_t mask)
{
    unsigned int n = 0;

    if (mask & BLADERF_SWEEP_POWER_AVG) {
        n++;
    }
    if (mask & BLADERF_SWEEP_POWER_MAX) {
        n++;
    }

    return n;
}

int bladerf2_sweep_validate_config(const struct bladerf_sweep_config *cfg)
{
    const uint32_t valid_mask =
        BLADERF_SWEEP_POWER_AVG | BLADERF_SWEEP_POWER_MAX;
    size_t i;
    int fft_ok = 0;

    if (cfg == NULL) {
        return BLADERF_ERR_INVAL;
    }

    if (cfg->start_freq_hz >= cfg->stop_freq_hz) {
        return BLADERF_ERR_INVAL;
    }

    if (cfg->sample_rate_hz == 0 || cfg->usable_bandwidth_hz == 0 ||
        cfg->usable_bandwidth_hz > cfg->sample_rate_hz) {
        return BLADERF_ERR_INVAL;
    }

    if (cfg->dwell_time_ns == 0 ||
        cfg->dwell_time_ns > BLADERF2_SWEEP_MAX_DWELL_NS) {
        return BLADERF_ERR_INVAL;
    }

    for (i = 0; i < sizeof(supported_fft_sizes) / sizeof(supported_fft_sizes[0]);
         i++) {
        if (cfg->fft_size == supported_fft_sizes[i]) {
            fft_ok = 1;
        }
    }
    if (!fft_ok) {
        return BLADERF_ERR_UNSUPPORTED;
    }

    if (cfg->power_mask == 0 || (cfg->power_mask & ~valid_mask) != 0) {
        return BLADERF_ERR_INVAL;
    }

    if ((cfg->spur_filter & ~(BLADERF_SWEEP_SPUR_ALL | BLADERF_SWEEP_SPUR_NONE)) != 0) {
        return BLADERF_ERR_INVAL;
    }

    if (cfg->lo_spur_bins > BLADERF2_SWEEP_MAX_LO_SPUR_BINS ||
        cfg->clock_spur_bins > BLADERF2_SWEEP_MAX_LO_SPUR_BINS) {
        return BLADERF_ERR_INVAL;
    }

    return 0;
}

uint32_t bladerf2_sweep_rf_bandwidth_policy(uint32_t usable_bw_hz,
                                            uint32_t bw_min_hz,
                                            uint32_t bw_max_hz)
{
    /* 25% transition margin so the analog filter rolloff stays outside the
     * retained bins. */
    uint64_t bw = (uint64_t)usable_bw_hz + usable_bw_hz / 4;

    if (bw < bw_min_hz) {
        bw = bw_min_hz;
    }
    if (bw > bw_max_hz) {
        bw = bw_max_hz;
    }

    return (uint32_t)bw;
}

/* Fill every plan field from the grid: u usable bins, b output bins */
static int fill_plan(const struct bladerf_sweep_config *cfg,
                     uint32_t actual_fs_hz,
                     uint32_t actual_rx_rf_bw_hz,
                     uint64_t u,
                     uint64_t b,
                     uint64_t steps,
                     struct bladerf_sweep_plan *plan)
{
    uint64_t n  = cfg->fft_size;
    uint64_t fs = actual_fs_hz;
    uint64_t samples_req, frames;
    unsigned int detectors;

    /* Dwell: whole non-overlapping FFT frames, never shorter than requested */
    samples_req = (cfg->dwell_time_ns * fs + 999999999) / 1000000000;
    frames      = (samples_req + n - 1) / n;
    if (frames == 0) {
        frames = 1;
    }
    if (frames > UINT32_MAX) {
        return BLADERF_ERR_INVAL;
    }

    detectors = detector_count(cfg->power_mask);

    memset(plan, 0, sizeof(*plan));
    plan->requested                 = *cfg;
    plan->actual_sample_rate_hz     = actual_fs_hz;
    plan->actual_rx_rf_bandwidth_hz = actual_rx_rf_bw_hz;
    plan->fft_frames_per_step       = (uint32_t)frames;
    plan->samples_per_step          = frames * n;
    plan->actual_dwell_time_ns =
        (uint64_t)((double)plan->samples_per_step * 1e9 / (double)fs + 0.5);
    plan->bin_width_hz              = (double)fs / (double)n;
    plan->usable_bins               = (uint32_t)u;
    plan->actual_usable_bandwidth_hz = (double)(u * fs) / (double)n;
    plan->sweep_step_hz             = plan->actual_usable_bandwidth_hz;
    plan->step_count                = (uint32_t)steps;
    plan->output_start_freq_hz      = (double)cfg->start_freq_hz;
    plan->output_bin_count          = (uint32_t)b;
    plan->channel_count             = cfg->rx_both ? 2 : 1;
    plan->result_value_count        = (size_t)b * detectors * plan->channel_count;
    plan->result_buffer_bytes       = plan->result_value_count * sizeof(float);
    plan->power_unit                = BLADERF_SWEEP_POWER_DBFS_PER_BIN;

    return 0;
}

/* Nominal LO for a tile whose lowest retained bin is global bin g, rounded
 * to the nearest Hz. Exact value is start + (g + M) * Fs / N. */
static uint64_t tile_lo_hz(uint64_t start_hz,
                           uint64_t g,
                           uint64_t m,
                           uint64_t fs,
                           uint64_t n)
{
    return (start_hz * n + (g + m) * fs + n / 2) / n;
}

int bladerf2_sweep_compute_plan(const struct bladerf_sweep_config *cfg,
                                uint32_t actual_fs_hz,
                                uint32_t actual_rx_rf_bw_hz,
                                uint64_t lo_min_hz,
                                uint64_t lo_max_hz,
                                uint32_t max_steps,
                                struct bladerf_sweep_plan *plan)
{
    int status;
    uint64_t n, fs, u, m, b, n_full, r, steps;
    uint64_t lo_first, lo_last;

    if (plan == NULL) {
        return BLADERF_ERR_INVAL;
    }

    status = bladerf2_sweep_validate_config(cfg);
    if (status != 0) {
        return status;
    }

    if (actual_fs_hz == 0 || max_steps == 0) {
        return BLADERF_ERR_INVAL;
    }

    n  = cfg->fft_size;
    fs = actual_fs_hz;

    /* Usable bins: floor(Breq / bin_width), limited by the analog bandwidth,
     * then forced odd so one bin is centered on the LO. */
    u = ((uint64_t)cfg->usable_bandwidth_hz * n) / fs;
    if ((uint64_t)actual_rx_rf_bw_hz * n / fs < u) {
        u = (uint64_t)actual_rx_rf_bw_hz * n / fs;
    }
    if (u > n) {
        u = n;
    }
    if (u > 0 && (u % 2) == 0) {
        u--;
    }
    if (u < BLADERF2_SWEEP_MIN_USABLE_BINS) {
        return BLADERF_ERR_INVAL;
    }
    m = (u - 1) / 2;

    /* Output bins with inclusive stop bound: floor(span / bin_width) + 1 */
    b = ((cfg->stop_freq_hz - cfg->start_freq_hz) * n) / fs + 1;
    if (b > UINT32_MAX) {
        return BLADERF_ERR_INVAL;
    }

    if (b < u) {
        steps = 1;
    } else {
        n_full = b / u;
        r      = b % u;
        steps  = n_full + (r ? 1 : 0);
    }
    if (steps > max_steps) {
        return BLADERF_ERR_UNSUPPORTED;
    }

    /* LO positions are monotonic, so the range check needs only the ends */
    lo_first = (b < u) ? tile_lo_hz(cfg->start_freq_hz, 0, (b - 1) / 2, fs, n)
                       : tile_lo_hz(cfg->start_freq_hz, 0, m, fs, n);
    lo_last  = (b < u) ? lo_first
                       : tile_lo_hz(cfg->start_freq_hz, b - u, m, fs, n);
    if (lo_first < lo_min_hz || lo_last > lo_max_hz) {
        return BLADERF_ERR_RANGE;
    }

    return fill_plan(cfg, actual_fs_hz, actual_rx_rf_bw_hz, u, b, steps, plan);
}

/* Global bin nearest to an LO at or above the start frequency */
static int64_t lo_bin(uint64_t lo, uint64_t start, uint64_t fs, uint64_t n)
{
    return (int64_t)(((lo - start) * n + fs / 2) / fs);
}

int bladerf2_sweep_compute_profile_plan(const struct bladerf_sweep_config *cfg,
                                        uint32_t actual_fs_hz,
                                        uint32_t actual_rx_rf_bw_hz,
                                        const uint64_t *lo_hz,
                                        uint32_t count,
                                        uint64_t lo_min_hz,
                                        uint64_t lo_max_hz,
                                        uint32_t max_steps,
                                        struct bladerf_sweep_plan *plan,
                                        struct bladerf2_sweep_tile *tiles)
{
    int status;
    uint64_t n, fs, b;
    int64_t m = 0;
    uint32_t i;

    if (plan == NULL || lo_hz == NULL || tiles == NULL) {
        return BLADERF_ERR_INVAL;
    }

    status = bladerf2_sweep_validate_config(cfg);
    if (status != 0) {
        return status;
    }
    if (actual_fs_hz == 0 || count == 0) {
        return BLADERF_ERR_INVAL;
    }
    if (count > max_steps) {
        return BLADERF_ERR_UNSUPPORTED;
    }

    n  = cfg->fft_size;
    fs = actual_fs_hz;
    b  = ((cfg->stop_freq_hz - cfg->start_freq_hz) * n) / fs + 1;
    if (b > INT32_MAX) {
        return BLADERF_ERR_INVAL;
    }

    for (i = 0; i < count; i++) {
        if (lo_hz[i] < lo_min_hz || lo_hz[i] > lo_max_hz) {
            return BLADERF_ERR_RANGE;
        }
        if (lo_hz[i] < cfg->start_freq_hz || lo_hz[i] > cfg->stop_freq_hz ||
            (i > 0 && lo_hz[i] <= lo_hz[i - 1])) {
            return BLADERF_ERR_INVAL;
        }
    }

    /* Each LO owns the bins up to the midpoint to its neighbours. Until m is
     * known, first_local_bin is unset. */
    for (i = 0; i < count; i++) {
        int64_t dc    = lo_bin(lo_hz[i], cfg->start_freq_hz, fs, n);
        int64_t first = (i == 0) ? 0 : (int64_t)tiles[i - 1].first_global_bin +
                                           tiles[i - 1].bin_count;
        int64_t last  = (i == count - 1)
                            ? (int64_t)b - 1
                            : (dc + lo_bin(lo_hz[i + 1], cfg->start_freq_hz, fs, n)) / 2;

        if (last > (int64_t)b - 1) {
            last = (int64_t)b - 1;
        }
        if (last < first) {
            return BLADERF_ERR_INVAL;
        }
        tiles[i].lo_hz            = lo_hz[i];
        tiles[i].first_global_bin = (uint32_t)first;
        tiles[i].bin_count        = (uint32_t)(last - first + 1);
        if (dc - first > m) {
            m = dc - first;
        }
        if (last - dc > m) {
            m = last - dc;
        }
    }

    /* All tiles must lie within the FFT and within the usable bandwidth,
     * with a bin of rounding allowance on either side */
    if ((uint64_t)(2 * m + 1) > n ||
        (uint64_t)(2 * m) * fs > (uint64_t)cfg->usable_bandwidth_hz * n + 2 * fs ||
        2 * m + 1 < BLADERF2_SWEEP_MIN_USABLE_BINS) {
        return BLADERF_ERR_INVAL;
    }

    for (i = 0; i < count; i++) {
        int64_t dc = lo_bin(lo_hz[i], cfg->start_freq_hz, fs, n);
        tiles[i].first_local_bin =
            (uint32_t)(m - (dc - (int64_t)tiles[i].first_global_bin));
    }

    return fill_plan(cfg, actual_fs_hz, actual_rx_rf_bw_hz,
                     (uint64_t)(2 * m + 1), b, count, plan);
}

int bladerf2_sweep_tile(const struct bladerf_sweep_plan *plan,
                        uint32_t step,
                        struct bladerf2_sweep_tile *tile)
{
    uint64_t n, fs, u, m, b, n_full, r, g, c;

    if (plan == NULL || tile == NULL || step >= plan->step_count) {
        return BLADERF_ERR_INVAL;
    }

    n  = plan->requested.fft_size;
    fs = plan->actual_sample_rate_hz;
    u  = plan->usable_bins;
    m  = (u - 1) / 2;
    b  = plan->output_bin_count;

    if (b < u) {
        /* Single tile: center the requested bins on the LO */
        c                      = (b - 1) / 2;
        tile->lo_hz            = tile_lo_hz(plan->requested.start_freq_hz, 0, c, fs, n);
        tile->first_global_bin = 0;
        tile->first_local_bin  = (uint32_t)(m - c);
        tile->bin_count        = (uint32_t)b;
        return 0;
    }

    n_full = b / u;
    r      = b % u;

    if (r != 0 && step == n_full) {
        /* Final tile anchored to the last U bins; it overlaps the previous
         * tile, which then only owns the low-frequency remainder. */
        g = b - u;
        tile->bin_count = (uint32_t)u;
    } else {
        g = (uint64_t)step * u;
        tile->bin_count = (r != 0 && step == n_full - 1) ? (uint32_t)r
                                                         : (uint32_t)u;
    }

    tile->lo_hz            = tile_lo_hz(plan->requested.start_freq_hz, g, m, fs, n);
    tile->first_global_bin = (uint32_t)g;
    tile->first_local_bin  = 0;

    return 0;
}
