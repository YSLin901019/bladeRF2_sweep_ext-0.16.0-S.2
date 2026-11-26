/*
 * Host-only unit test of the sweep step frame parser: synthetic streams
 * with arbitrary chunking, padding, garbage, bit errors and truncation.
 */
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sweep_frame_parser.h"

#define N 1024

static unsigned failures = 0, checks = 0;

#define CHECK(cond, ...)                                        \
    do {                                                        \
        checks++;                                               \
        if (!(cond)) {                                          \
            failures++;                                         \
            printf("[FAIL] %s:%d: ", __FUNCTION__, __LINE__);   \
            printf(__VA_ARGS__);                                \
            printf("\n");                                       \
        }                                                       \
    } while (0)

static uint32_t rnd_state = 12345;
static uint32_t rnd(void)
{
    rnd_state = rnd_state * 1664525u + 1013904223u;
    return rnd_state;
}

static void words_to_iq(const uint32_t *w, size_t n, int16_t *iq)
{
    size_t i;
    for (i = 0; i < n; i++) {
        iq[2 * i]     = (int16_t)(w[i] & 0xffff);
        iq[2 * i + 1] = (int16_t)(w[i] >> 16);
    }
}

static void make_frame(struct bladerf2_sweep_frame *f, uint16_t step,
                       uint16_t seq, uint32_t *avg, uint32_t *max)
{
    size_t k;
    memset(f, 0, sizeof(*f));
    f->step        = step;
    f->seq         = seq;
    f->frames      = 6;
    f->window      = true;
    f->avg         = true;
    f->max         = true;
    f->triggered   = true;
    f->shift       = 3;
    f->bins        = N;
    f->dwell_count = step;
    f->timestamp   = 0x123456789ull + step * 1000ull;
    for (k = 0; k < N; k++) {
        avg[k] = rnd();
        max[k] = rnd();
    }
}

/* Push a word stream through the parser in chunks; count frames and
 * verify them against the expected list of (step) values. */
static void run_stream(struct bladerf2_sweep_frame_parser *p,
                       const uint32_t *w, size_t nwords, size_t chunk,
                       const uint16_t *exp_steps, size_t nexp,
                       const uint32_t *exp_avg0)
{
    int16_t *iq = malloc(2 * nwords * sizeof(int16_t));
    size_t off = 0, got = 0;
    struct bladerf2_sweep_frame f;

    words_to_iq(w, nwords, iq);
    while (off < nwords) {
        size_t n = (nwords - off < chunk) ? nwords - off : chunk;
        size_t accepted = 0;
        while (accepted < n) {
            accepted += bladerf2_sweep_frame_parser_push(p, iq + 2 * (off + accepted),
                                                         n - accepted);
            while (bladerf2_sweep_frame_parser_next(p, &f)) {
                CHECK(got < nexp, "unexpected extra frame step %u", f.step);
                if (got < nexp) {
                    CHECK(f.step == exp_steps[got], "frame %zu: step %u, want %u",
                          got, f.step, exp_steps[got]);
                    CHECK(f.bins == N && f.frames == 6 && f.shift == 3 && f.window &&
                              f.avg && f.max && f.triggered,
                          "frame %zu: header fields", got);
                    CHECK(f.payload_words == 2 * N, "frame %zu: payload %u", got,
                          f.payload_words);
                    CHECK(f.timestamp == 0x123456789ull + f.step * 1000ull,
                          "frame %zu: timestamp", got);
                    if (got == 0 && exp_avg0 != NULL) {
                        CHECK(memcmp(f.avg_plane, exp_avg0, N * sizeof(uint32_t)) == 0,
                              "frame 0 AVG plane content");
                    }
                }
                got++;
            }
        }
        off += n;
    }
    CHECK(got == nexp, "got %zu frames, want %zu", got, nexp);
    free(iq);
}

int main(void)
{
    struct bladerf2_sweep_frame_parser p;
    struct bladerf2_sweep_frame f;
    uint32_t *avg = malloc(N * sizeof(uint32_t));
    uint32_t *max = malloc(N * sizeof(uint32_t));
    uint32_t *avg0 = malloc(N * sizeof(uint32_t));
    size_t fw = SWEEP_FRAME_HDR_WORDS + 2 * N + 1;
    uint32_t *stream;
    size_t len, i;
    uint16_t steps[1200];

    CHECK(bladerf2_sweep_frame_parser_init(&p, N) == 0, "init");

    /* 1. single frame, pushed one sample at a time */
    stream = malloc(fw * sizeof(uint32_t));
    make_frame(&f, 7, 0, avg, max);
    memcpy(avg0, avg, N * sizeof(uint32_t));
    len = bladerf2_sweep_frame_build(stream, fw, &f, avg, max);
    CHECK(len == fw, "build length %zu", len);
    steps[0] = 7;
    run_stream(&p, stream, len, 1, steps, 1, avg0);
    CHECK(p.frames == 1 && p.corrupt == 0 && p.resyncs == 0, "counters after single frame");
    free(stream);

    /* 2. 1200 frames with 2048-word padding between them, random chunking */
    {
        size_t per = fw + 2048;
        stream = calloc(1200 * per, sizeof(uint32_t));
        for (i = 0; i < 1200; i++) {
            make_frame(&f, (uint16_t)(i % 140), (uint16_t)(i / 140), avg, max);
            if (i == 0) {
                memcpy(avg0, avg, N * sizeof(uint32_t));
            }
            bladerf2_sweep_frame_build(stream + i * per, fw, &f, avg, max);
            steps[i] = (uint16_t)(i % 140);
        }
        bladerf2_sweep_frame_parser_reset(&p);
        p.frames = p.corrupt = p.resyncs = p.pad_words = 0;
        run_stream(&p, stream, 1200 * per, 1000, steps, 1200, avg0);
        CHECK(p.frames == 1200, "1200 frames: got %" PRIu64, p.frames);
        CHECK(p.corrupt == 0 && p.resyncs == 0, "1200 frames: corrupt %" PRIu64 " resyncs %" PRIu64,
              p.corrupt, p.resyncs);
        CHECK(p.pad_words == 1200 * 2048, "pad words %" PRIu64, p.pad_words);

        /* 3. same stream with: a bit error in frame 3's payload, 17 garbage
         * words before frame 5, frame 9 truncated (its last 100 words
         * removed) */
        stream[3 * per + SWEEP_FRAME_HDR_WORDS + 100] ^= 0x00010000;
        for (i = 0; i < 17; i++) {
            stream[5 * per - 2048 + i] = 0xDEAD0000u | (uint32_t)i | 0x1;
        }
        memmove(stream + 9 * per + fw - 100, stream + 9 * per + fw,
                (1200 * per - (9 * per + fw)) * sizeof(uint32_t));
        {
            size_t total = 1200 * per - 100;
            size_t nexp = 0;
            for (i = 0; i < 1200; i++) {
                if (i != 3 && i != 9) {
                    steps[nexp++] = (uint16_t)(i % 140);
                }
            }
            bladerf2_sweep_frame_parser_reset(&p);
            p.frames = p.corrupt = p.resyncs = p.pad_words = 0;
            run_stream(&p, stream, total, 777, steps, nexp, NULL);
            CHECK(p.frames == nexp, "damaged stream: frames %" PRIu64 ", want %zu", p.frames, nexp);
            CHECK(p.corrupt >= 2, "damaged stream: corrupt %" PRIu64, p.corrupt);
            CHECK(p.resyncs >= 2, "damaged stream: resyncs %" PRIu64, p.resyncs);
        }
        free(stream);
    }

    /* 4. incomplete frame at the end of the data is not returned, and is
     * completed by the next push */
    {
        int16_t *iq;
        stream = malloc(fw * sizeof(uint32_t));
        make_frame(&f, 42, 1, avg, max);
        bladerf2_sweep_frame_build(stream, fw, &f, avg, max);
        iq = malloc(2 * fw * sizeof(int16_t));
        words_to_iq(stream, fw, iq);
        bladerf2_sweep_frame_parser_reset(&p);
        CHECK(bladerf2_sweep_frame_parser_push(&p, iq, fw - 1) == fw - 1, "partial push");
        CHECK(!bladerf2_sweep_frame_parser_next(&p, &f), "incomplete frame returned");
        CHECK(bladerf2_sweep_frame_parser_push(&p, iq + 2 * (fw - 1), 1) == 1, "final push");
        CHECK(bladerf2_sweep_frame_parser_next(&p, &f) && f.step == 42 && f.seq == 1,
              "completed frame");
        CHECK(!bladerf2_sweep_frame_parser_next(&p, &f), "spurious frame");
        free(iq);
        free(stream);
    }

    /* 5. channel-1 flag and the two's complement readout shift field */
    {
        int16_t *iq;
        stream = malloc(fw * sizeof(uint32_t));
        make_frame(&f, 3, 0, avg, max);
        f.flags = (uint8_t)(SWEEP_FRAME_FLAG_CHAN1 >> 24);
        f.shift = (uint8_t)(-4 & 0xf);
        bladerf2_sweep_frame_build(stream, fw, &f, avg, max);
        iq = malloc(2 * fw * sizeof(int16_t));
        words_to_iq(stream, fw, iq);
        bladerf2_sweep_frame_parser_reset(&p);
        CHECK(bladerf2_sweep_frame_parser_push(&p, iq, fw) == fw, "chan1 push");
        CHECK(bladerf2_sweep_frame_parser_next(&p, &f) && f.step == 3, "chan1 frame");
        CHECK(f.chan1, "chan1 flag decoded");
        CHECK(bladerf2_sweep_frame_shift(&f) == -4, "negative shift decoded (%d)",
              bladerf2_sweep_frame_shift(&f));
        f.shift = 7;
        CHECK(bladerf2_sweep_frame_shift(&f) == 7, "positive shift");
        f.shift = 8;
        CHECK(bladerf2_sweep_frame_shift(&f) == -8, "most negative shift");
        make_frame(&f, 4, 0, avg, max);
        bladerf2_sweep_frame_build(stream, fw, &f, avg, max);
        words_to_iq(stream, fw, iq);
        bladerf2_sweep_frame_parser_reset(&p);
        bladerf2_sweep_frame_parser_push(&p, iq, fw);
        CHECK(bladerf2_sweep_frame_parser_next(&p, &f) && !f.chan1, "chan0 frame");
        free(iq);
        free(stream);
    }

    /* 5. a frame header with a wrong bin count is skipped */
    {
        int16_t *iq;
        stream = malloc(fw * sizeof(uint32_t));
        make_frame(&f, 1, 0, avg, max);
        bladerf2_sweep_frame_build(stream, fw, &f, avg, max);
        stream[2] = (stream[2] & 0xffff) | (512u << 16);
        iq = malloc(2 * fw * sizeof(int16_t));
        words_to_iq(stream, fw, iq);
        bladerf2_sweep_frame_parser_reset(&p);
        p.resyncs = 0;
        bladerf2_sweep_frame_parser_push(&p, iq, fw);
        CHECK(!bladerf2_sweep_frame_parser_next(&p, &f), "frame with wrong bin count accepted");
        CHECK(p.resyncs == 1, "wrong bin count: resyncs %" PRIu64, p.resyncs);
        free(iq);
        free(stream);
    }

    bladerf2_sweep_frame_parser_deinit(&p);
    free(avg);
    free(max);
    free(avg0);

    printf("%u checks, %u failures\n", checks, failures);
    return failures ? 1 : 0;
}
