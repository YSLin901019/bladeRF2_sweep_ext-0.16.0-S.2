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

#ifndef BLADERF2_SWEEP_PLAN_H_
#define BLADERF2_SWEEP_PLAN_H_

/* Deterministic sweep grid math. No hardware or library state is touched so
 * that it can be unit-tested on its own. */

#include <stdint.h>

#include <libbladeRF.h>

#define BLADERF2_SWEEP_MIN_USABLE_BINS 3
#define BLADERF2_SWEEP_MAX_DWELL_NS UINT64_C(10000000000)

/* Bins a physical step contributes to the logical output grid.
 * local_bin indexes the usable_bins retained around the LO (0 = lowest). */
struct bladerf2_sweep_tile {
    uint64_t lo_hz;
    uint32_t first_global_bin;
    uint32_t first_local_bin;
    uint32_t bin_count;
};

#define BLADERF2_SWEEP_MAX_LO_SPUR_BINS 16

/* Effective spur filter bits of a configuration (0 = default) */
static inline uint32_t bladerf2_sweep_spur_filter(const struct bladerf_sweep_config *cfg)
{
    if (cfg->spur_filter & BLADERF_SWEEP_SPUR_NONE) {
        return 0;
    }
    return cfg->spur_filter ? (cfg->spur_filter & BLADERF_SWEEP_SPUR_ALL)
                            : BLADERF_SWEEP_SPUR_ALL;
}

int bladerf2_sweep_validate_config(const struct bladerf_sweep_config *cfg);

/* AD9361 RX RF bandwidth to request for a given usable bandwidth. */
uint32_t bladerf2_sweep_rf_bandwidth_policy(uint32_t usable_bw_hz,
                                            uint32_t bw_min_hz,
                                            uint32_t bw_max_hz);

int bladerf2_sweep_compute_plan(const struct bladerf_sweep_config *cfg,
                                uint32_t actual_fs_hz,
                                uint32_t actual_rx_rf_bw_hz,
                                uint64_t lo_min_hz,
                                uint64_t lo_max_hz,
                                uint32_t max_steps,
                                struct bladerf_sweep_plan *plan);

/* Plan over caller-supplied LOs; fills one tile per LO (`tiles` has room
 * for `count`). Same grid conventions as bladerf2_sweep_compute_plan(). */
int bladerf2_sweep_compute_profile_plan(const struct bladerf_sweep_config *cfg,
                                        uint32_t actual_fs_hz,
                                        uint32_t actual_rx_rf_bw_hz,
                                        const uint64_t *lo_hz,
                                        uint32_t count,
                                        uint64_t lo_min_hz,
                                        uint64_t lo_max_hz,
                                        uint32_t max_steps,
                                        struct bladerf_sweep_plan *plan,
                                        struct bladerf2_sweep_tile *tiles);

int bladerf2_sweep_tile(const struct bladerf_sweep_plan *plan,
                        uint32_t step,
                        struct bladerf2_sweep_tile *tile);

#endif
