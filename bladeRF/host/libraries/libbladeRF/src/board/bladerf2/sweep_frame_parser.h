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

/* Parser for the FPGA sweep step frames (fpga_common/include/sweep_frame.h)
 * carried in the SC16 Q11 RX sample stream. Pure functions, no device
 * access, so that framing can be unit-tested with synthetic streams. */

#ifndef BLADERF2_SWEEP_FRAME_PARSER_H_
#define BLADERF2_SWEEP_FRAME_PARSER_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "sweep_frame.h" /* fpga_common wire format */

/* Decoded step frame. Plane pointers refer to the parser's buffer and are
 * valid until the next sweep_frame_parser_next() call. */
struct bladerf2_sweep_frame {
    uint8_t flags;      /* SWEEP_FRAME_FLAG_* >> 24 */
    uint8_t tag;        /* run tag, header word 1 [31:28] */
    uint16_t step;
    uint16_t seq;       /* 12-bit sweep sequence */
    uint8_t frames;
    bool window;
    bool avg;
    bool max;
    bool triggered;
    uint8_t shift;      /* raw 4-bit field; see bladerf2_sweep_frame_shift() */
    bool chan1;         /* SWEEP_FRAME_FLAG_CHAN1 */
    uint16_t bins;
    uint16_t dwell_count;
    uint16_t payload_words;
    uint64_t timestamp;
    const uint32_t *avg_plane; /* NULL when absent */
    const uint32_t *max_plane; /* NULL when absent */
};

struct bladerf2_sweep_frame_parser {
    uint32_t *buf;
    size_t cap;        /* words */
    size_t len;        /* valid words in buf */
    size_t pos;        /* next word to examine */
    uint16_t bins;     /* expected bin count (fft_size) */
    bool in_gap;       /* currently skipping non-frame words */
    uint64_t resyncs;  /* gaps of unexpected (nonzero) words */
    uint64_t corrupt;  /* frames rejected */
    uint64_t frames;   /* frames returned */
    uint64_t pad_words;/* zero padding words skipped */
};

/* Allocate a parser able to hold at least two frames of `bins` bins */
int bladerf2_sweep_frame_parser_init(struct bladerf2_sweep_frame_parser *p,
                                     uint16_t bins);
void bladerf2_sweep_frame_parser_deinit(struct bladerf2_sweep_frame_parser *p);

/* Drop buffered data (stream restart); counters are kept */
void bladerf2_sweep_frame_parser_reset(struct bladerf2_sweep_frame_parser *p);

/* Append `count` SC16 Q11 samples (I, Q interleaved int16) as words.
 * Returns the number of samples accepted; fewer than `count` means the
 * buffer is full and sweep_frame_parser_next() must be called first. */
size_t bladerf2_sweep_frame_parser_push(struct bladerf2_sweep_frame_parser *p,
                                        const int16_t *iq,
                                        size_t count);

/* Extract the next complete, valid frame. Returns true and fills `f` when
 * one is available; false when more data is needed. Invalid data is
 * skipped and counted. */
bool bladerf2_sweep_frame_parser_next(struct bladerf2_sweep_frame_parser *p,
                                      struct bladerf2_sweep_frame *f);

/* AVG readout shift of a frame as a signed value (two's complement field) */
static inline int bladerf2_sweep_frame_shift(const struct bladerf2_sweep_frame *f)
{
    return (int)(f->shift & 0xf) - ((f->shift & 0x8) ? 16 : 0);
}

/* Serialize a frame (test helper): writes the header, planes and trailer
 * as words. Returns the number of words written, or 0 if `cap` is too
 * small. Flags are given as the header-word-0 bits [31:24]. */
size_t bladerf2_sweep_frame_build(uint32_t *out,
                                  size_t cap,
                                  const struct bladerf2_sweep_frame *f,
                                  const uint32_t *avg_plane,
                                  const uint32_t *max_plane);

#endif
