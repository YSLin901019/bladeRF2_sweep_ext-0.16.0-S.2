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

#include <stdlib.h>
#include <string.h>

#include <libbladeRF.h>

#include "board/bladerf2/sweep_frame_parser.h"

#define MAX_PLANES 2

static size_t frame_words(uint16_t bins, unsigned planes)
{
    return SWEEP_FRAME_HDR_WORDS + (size_t)planes * bins +
           SWEEP_FRAME_TRAILER_WORDS;
}

int bladerf2_sweep_frame_parser_init(struct bladerf2_sweep_frame_parser *p,
                                     uint16_t bins)
{
    memset(p, 0, sizeof(*p));
    if (bins == 0) {
        return BLADERF_ERR_INVAL;
    }
    p->bins = bins;
    /* two maximal frames plus the padding that follows a frame */
    p->cap = 2 * frame_words(bins, MAX_PLANES) + 4096;
    p->buf = malloc(p->cap * sizeof(p->buf[0]));
    if (p->buf == NULL) {
        return BLADERF_ERR_MEM;
    }
    return 0;
}

void bladerf2_sweep_frame_parser_deinit(struct bladerf2_sweep_frame_parser *p)
{
    free(p->buf);
    p->buf = NULL;
    p->cap = p->len = p->pos = 0;
}

void bladerf2_sweep_frame_parser_reset(struct bladerf2_sweep_frame_parser *p)
{
    p->len    = 0;
    p->pos    = 0;
    p->in_gap = false;
}

static void compact(struct bladerf2_sweep_frame_parser *p)
{
    if (p->pos > 0) {
        memmove(p->buf, p->buf + p->pos, (p->len - p->pos) * sizeof(p->buf[0]));
        p->len -= p->pos;
        p->pos = 0;
    }
}

size_t bladerf2_sweep_frame_parser_push(struct bladerf2_sweep_frame_parser *p,
                                        const int16_t *iq,
                                        size_t count)
{
    size_t i, room;

    compact(p);
    room = p->cap - p->len;
    if (count > room) {
        count = room;
    }
    for (i = 0; i < count; i++) {
        p->buf[p->len + i] = ((uint32_t)(uint16_t)iq[2 * i]) |
                             ((uint32_t)(uint16_t)iq[2 * i + 1] << 16);
    }
    p->len += count;
    return count;
}

/* Decode the header at `w`; returns false if it cannot be a frame start */
static bool decode_header(const uint32_t *w,
                          uint16_t bins,
                          struct bladerf2_sweep_frame *f)
{
    unsigned planes;

    if ((w[0] & 0xffff) != SWEEP_FRAME_MAGIC ||
        ((w[0] >> 16) & 0xff) != SWEEP_FRAME_VERSION) {
        return false;
    }
    f->flags         = (uint8_t)(w[0] >> 24);
    f->tag           = (uint8_t)(w[1] >> 28);
    f->step          = (uint16_t)(w[1] & 0xffff);
    f->seq           = (uint16_t)((w[1] >> 16) & 0xfff);
    f->frames        = (uint8_t)(w[2] & 0xff);
    f->window        = (w[2] >> 8) & 1;
    f->avg           = (w[2] >> 9) & 1;
    f->max           = (w[2] >> 10) & 1;
    f->triggered     = (w[2] >> 11) & 1;
    f->shift         = (uint8_t)((w[2] >> 12) & 0xf);
    f->chan1         = (f->flags & (SWEEP_FRAME_FLAG_CHAN1 >> 24)) != 0;
    f->bins          = (uint16_t)(w[2] >> 16);
    f->dwell_count   = (uint16_t)(w[3] & 0xffff);
    f->payload_words = (uint16_t)(w[3] >> 16);
    f->timestamp     = ((uint64_t)w[5] << 32) | w[4];
    f->avg_plane     = NULL;
    f->max_plane     = NULL;

    planes = (f->avg ? 1 : 0) + (f->max ? 1 : 0);
    if (f->bins != bins || f->frames == 0 ||
        f->payload_words != planes * bins) {
        return false;
    }
    return true;
}

bool bladerf2_sweep_frame_parser_next(struct bladerf2_sweep_frame_parser *p,
                                      struct bladerf2_sweep_frame *f)
{
    while (p->pos < p->len) {
        const uint32_t *w = p->buf + p->pos;
        size_t total, i;
        uint32_t x = 0;

        if (w[0] == 0) {
            /* inter-frame padding */
            p->pad_words++;
            p->pos++;
            continue;
        }

        if (p->pos + SWEEP_FRAME_HDR_WORDS > p->len) {
            return false; /* need the rest of the header */
        }

        if (!decode_header(w, p->bins, f)) {
            if (!p->in_gap) {
                p->in_gap = true;
                p->resyncs++;
            }
            p->pos++;
            continue;
        }

        total = SWEEP_FRAME_HDR_WORDS + f->payload_words + SWEEP_FRAME_TRAILER_WORDS;
        if (p->pos + total > p->len) {
            return false; /* need the rest of this frame */
        }

        for (i = 0; i < total - 1; i++) {
            x ^= w[i];
        }
        if (x != w[total - 1]) {
            /* checksum failure: the header may have been a false start or
             * a payload word was damaged; either way, skip one word */
            p->corrupt++;
            if (!p->in_gap) {
                p->in_gap = true;
                p->resyncs++;
            }
            p->pos++;
            continue;
        }

        i = SWEEP_FRAME_HDR_WORDS;
        if (f->avg) {
            f->avg_plane = w + i;
            i += f->bins;
        }
        if (f->max) {
            f->max_plane = w + i;
        }
        p->in_gap = false;
        p->frames++;
        p->pos += total;
        return true;
    }
    return false;
}

size_t bladerf2_sweep_frame_build(uint32_t *out,
                                  size_t cap,
                                  const struct bladerf2_sweep_frame *f,
                                  const uint32_t *avg_plane,
                                  const uint32_t *max_plane)
{
    unsigned planes = (f->avg ? 1 : 0) + (f->max ? 1 : 0);
    size_t total    = frame_words(f->bins, planes);
    size_t i, k;
    uint32_t x = 0;

    if (cap < total) {
        return 0;
    }
    out[0] = SWEEP_FRAME_MAGIC | (SWEEP_FRAME_VERSION << 16) |
             ((uint32_t)f->flags << 24);
    out[1] = f->step | ((uint32_t)(f->seq & 0xfff) << 16) | ((uint32_t)(f->tag & 0xf) << 28);
    out[2] = f->frames | ((uint32_t)f->window << 8) | ((uint32_t)f->avg << 9) |
             ((uint32_t)f->max << 10) | ((uint32_t)f->triggered << 11) |
             ((uint32_t)(f->shift & 0xf) << 12) | ((uint32_t)f->bins << 16);
    out[3] = f->dwell_count | ((uint32_t)(planes * f->bins) << 16);
    out[4] = (uint32_t)f->timestamp;
    out[5] = (uint32_t)(f->timestamp >> 32);
    k      = SWEEP_FRAME_HDR_WORDS;
    if (f->avg) {
        memcpy(out + k, avg_plane, f->bins * sizeof(uint32_t));
        k += f->bins;
    }
    if (f->max) {
        memcpy(out + k, max_plane, f->bins * sizeof(uint32_t));
        k += f->bins;
    }
    for (i = 0; i < k; i++) {
        x ^= out[i];
    }
    out[k] = x;
    return total;
}
