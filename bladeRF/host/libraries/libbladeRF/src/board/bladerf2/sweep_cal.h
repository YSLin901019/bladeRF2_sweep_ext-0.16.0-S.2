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

#ifndef BLADERF2_SWEEP_CAL_H_
#define BLADERF2_SWEEP_CAL_H_

#include <stdbool.h>
#include <stdint.h>

#include <libbladeRF.h>

/*
 * Spur calibration record kept in the last erase block of the SPI flash.
 *
 * On flash (little-endian):
 *   header  (SPUR_CAL_HDR_BYTES)   magic, version, serial, time, rate and
 *                                  gain lists, sweep settings, entry count
 *   entries (12 bytes each)        see bladerf2_spur_entry
 *   crc32   (4 bytes)              over header and entries
 */

#define SPUR_CAL_MAGIC "SPC1"
#define SPUR_CAL_VERSION 1u
#define SPUR_CAL_HDR_BYTES 256u
#define SPUR_CAL_ENTRY_BYTES 12u
#define SPUR_CAL_GATE_DB 3.0f
#define SPUR_CAL_LINE_DB 6.0f     /* detection threshold over the local floor */
#define SPUR_CAL_STABLE_DB 3.0f   /* max std over the sweeps for a line to be kept */
#define SPUR_CAL_WORST_LINES 300u /* per rate/gain/channel, for size estimates */

struct bladerf2_spur_entry {
    uint32_t freq_hz;
    uint8_t chan;      /* 0 = RX1, 1 = RX2 */
    uint8_t rate_idx;  /* index into the record's rate list */
    uint8_t gain_idx;  /* index into the record's gain list */
    uint8_t width;     /* bins above the threshold around the line */
    int16_t level_cdb; /* line level, dBFS/bin * 100 */
    int16_t excess_cdb;/* level over the local floor, dB * 100 */
};

struct bladerf2_spur_table {
    struct bladerf_sweep_spur_cal_info info;
    struct bladerf2_spur_entry *e;
    uint32_t n;
    uint32_t cap;
    uint64_t start_hz;
    uint64_t stop_hz;
    uint32_t dwell_ns;
};

/* Active (flash) and pending (being measured) tables live in board_data */
int bladerf2_spur_cal_load(struct bladerf *dev);
void bladerf2_spur_cal_free(struct bladerf2_spur_table **t);

#endif
