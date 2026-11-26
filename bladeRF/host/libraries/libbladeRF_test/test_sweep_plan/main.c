/*
 * Unit tests for the sweep planning math (no hardware), plus an optional
 * on-device check of bladerf_sweep_plan() / stale-plan detection (--hw).
 */
#include <getopt.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>

#include <libbladeRF.h>

#include "sweep_plan.h"

static unsigned int failures = 0;
static unsigned int checks   = 0;

#define EXPECT(_cond)                                                      \
    do {                                                                   \
        checks++;                                                          \
        if (!(_cond)) {                                                    \
            failures++;                                                    \
            fprintf(stderr, "[FAIL] %s:%d: %s\n", __FUNCTION__, __LINE__,  \
                    #_cond);                                               \
        }                                                                  \
    } while (0)

#define EXPECT_EQ_U64(_a, _b)                                              \
    do {                                                                   \
        uint64_t _va = (uint64_t)(_a), _vb = (uint64_t)(_b);               \
        checks++;                                                          \
        if (_va != _vb) {                                                  \
            failures++;                                                    \
            fprintf(stderr,                                                \
                    "[FAIL] %s:%d: %s = %" PRIu64 ", expected %" PRIu64    \
                    "\n",                                                  \
                    __FUNCTION__, __LINE__, #_a, _va, _vb);                \
        }                                                                  \
    } while (0)

#define LO_MIN UINT64_C(70000000)
#define LO_MAX UINT64_C(6000000000)
#define MAX_STEPS 256
#define BW_MAX 56000000

static struct bladerf_sweep_config base_config(void)
{
    struct bladerf_sweep_config c;
    memset(&c, 0, sizeof(c));
    c.start_freq_hz       = 400000000;
    c.stop_freq_hz        = 6000000000ULL;
    c.sample_rate_hz      = 61440000;
    c.usable_bandwidth_hz = 40000000;
    c.dwell_time_ns       = 100000;
    c.fft_size            = 1024;
    c.power_mask          = BLADERF_SWEEP_POWER_AVG | BLADERF_SWEEP_POWER_MAX;
    return c;
}

static int plan_default(const struct bladerf_sweep_config *c,
                        struct bladerf_sweep_plan *p)
{
    return bladerf2_sweep_compute_plan(c, c->sample_rate_hz, BW_MAX, LO_MIN,
                                       LO_MAX, MAX_STEPS, p);
}

static void test_validation(void)
{
    struct bladerf_sweep_config c;
    struct bladerf_sweep_plan p;

    EXPECT(bladerf2_sweep_validate_config(NULL) == BLADERF_ERR_INVAL);
    EXPECT(plan_default(&c, NULL) == BLADERF_ERR_INVAL);

    c = base_config();
    EXPECT(bladerf2_sweep_validate_config(&c) == 0);

    c = base_config();
    c.stop_freq_hz = c.start_freq_hz;
    EXPECT(bladerf2_sweep_validate_config(&c) == BLADERF_ERR_INVAL);
    c.stop_freq_hz = c.start_freq_hz - 1;
    EXPECT(bladerf2_sweep_validate_config(&c) == BLADERF_ERR_INVAL);

    c = base_config();
    c.sample_rate_hz = 0;
    EXPECT(bladerf2_sweep_validate_config(&c) == BLADERF_ERR_INVAL);

    c = base_config();
    c.usable_bandwidth_hz = 0;
    EXPECT(bladerf2_sweep_validate_config(&c) == BLADERF_ERR_INVAL);
    c.usable_bandwidth_hz = c.sample_rate_hz + 1;
    EXPECT(bladerf2_sweep_validate_config(&c) == BLADERF_ERR_INVAL);

    c = base_config();
    c.dwell_time_ns = 0;
    EXPECT(bladerf2_sweep_validate_config(&c) == BLADERF_ERR_INVAL);
    c.dwell_time_ns = BLADERF2_SWEEP_MAX_DWELL_NS + 1;
    EXPECT(bladerf2_sweep_validate_config(&c) == BLADERF_ERR_INVAL);

    c = base_config();
    c.fft_size = 1000;
    EXPECT(bladerf2_sweep_validate_config(&c) == BLADERF_ERR_UNSUPPORTED);
    c.fft_size = 2048;
    EXPECT(bladerf2_sweep_validate_config(&c) == BLADERF_ERR_UNSUPPORTED);
    c.fft_size = 256;
    EXPECT(bladerf2_sweep_validate_config(&c) == 0);
    c.fft_size = 512;
    EXPECT(bladerf2_sweep_validate_config(&c) == 0);

    c = base_config();
    c.power_mask = 0;
    EXPECT(bladerf2_sweep_validate_config(&c) == BLADERF_ERR_INVAL);
    c.power_mask = (bladerf_sweep_power_mask_t)(1u << 2);
    EXPECT(bladerf2_sweep_validate_config(&c) == BLADERF_ERR_INVAL);
    c.power_mask = (bladerf_sweep_power_mask_t)(BLADERF_SWEEP_POWER_AVG | 8);
    EXPECT(bladerf2_sweep_validate_config(&c) == BLADERF_ERR_INVAL);

    /* Usable bandwidth below three bins is impossible */
    c = base_config();
    c.usable_bandwidth_hz = 100000;
    EXPECT(plan_default(&c, &p) == BLADERF_ERR_INVAL);

    /* Too many LO positions for the Nios profile store */
    c = base_config();
    c.usable_bandwidth_hz = 1000000;
    EXPECT(plan_default(&c, &p) == BLADERF_ERR_UNSUPPORTED);

    /* LO outside the RF range */
    c = base_config();
    c.start_freq_hz = 50000000;
    c.stop_freq_hz  = 100000000;
    EXPECT(plan_default(&c, &p) == BLADERF_ERR_RANGE);
    c = base_config();
    c.stop_freq_hz = 6100000000ULL;
    EXPECT(plan_default(&c, &p) == BLADERF_ERR_RANGE);

    /* Invalid actual values */
    c = base_config();
    EXPECT(bladerf2_sweep_compute_plan(&c, 0, BW_MAX, LO_MIN, LO_MAX, MAX_STEPS,
                                       &p) == BLADERF_ERR_INVAL);
    EXPECT(bladerf2_sweep_compute_plan(&c, c.sample_rate_hz, BW_MAX, LO_MIN,
                                       LO_MAX, 0, &p) == BLADERF_ERR_INVAL);
}

/* Worked example from the project brief, section 23 */
static void test_reference_example(void)
{
    struct bladerf_sweep_config c = base_config();
    struct bladerf_sweep_plan p;
    struct bladerf2_sweep_tile t;

    EXPECT(plan_default(&c, &p) == 0);

    EXPECT(p.bin_width_hz == 60000.0);
    EXPECT_EQ_U64(p.fft_frames_per_step, 6);
    EXPECT_EQ_U64(p.samples_per_step, 6144);
    EXPECT_EQ_U64(p.actual_dwell_time_ns, 100000);
    EXPECT_EQ_U64(p.usable_bins, 665);
    EXPECT(p.actual_usable_bandwidth_hz == 39900000.0);
    EXPECT(p.sweep_step_hz == 39900000.0);
    EXPECT_EQ_U64(p.output_bin_count, 93334);
    EXPECT_EQ_U64(p.step_count, 141);
    EXPECT(p.output_start_freq_hz == 400000000.0);
    EXPECT_EQ_U64(p.result_value_count, 186668);
    EXPECT_EQ_U64(p.result_buffer_bytes, 746672);
    EXPECT_EQ_U64(p.channel_count, 1);
    EXPECT(p.power_unit == BLADERF_SWEEP_POWER_DBFS_PER_BIN);
    EXPECT_EQ_U64(p.actual_sample_rate_hz, 61440000);
    EXPECT_EQ_U64(p.actual_rx_rf_bandwidth_hz, BW_MAX);
    EXPECT(memcmp(&p.requested, &c, sizeof(c)) == 0);

    EXPECT(bladerf2_sweep_tile(&p, 0, &t) == 0);
    EXPECT_EQ_U64(t.lo_hz, 419920000);
    EXPECT_EQ_U64(t.first_global_bin, 0);
    EXPECT_EQ_U64(t.first_local_bin, 0);
    EXPECT_EQ_U64(t.bin_count, 665);

    EXPECT(bladerf2_sweep_tile(&p, 139, &t) == 0);
    EXPECT_EQ_U64(t.first_global_bin, 139 * 665);
    EXPECT_EQ_U64(t.bin_count, 234);

    EXPECT(bladerf2_sweep_tile(&p, 140, &t) == 0);
    EXPECT_EQ_U64(t.lo_hz, 5980060000ULL);
    EXPECT_EQ_U64(t.first_global_bin, 92669);
    EXPECT_EQ_U64(t.bin_count, 665);

    EXPECT(bladerf2_sweep_tile(&p, 141, &t) == BLADERF_ERR_INVAL);

    /* Last bin center stays below the stop bound */
    EXPECT(p.output_start_freq_hz + (p.output_bin_count - 1) * p.bin_width_hz ==
           5999980000.0);
}

/* Every logical bin must be produced exactly once, LOs must be monotonic
 * and in range, and the retained local bins must fit the usable window. */
static void check_coverage(const struct bladerf_sweep_plan *p)
{
    uint32_t b = p->output_bin_count, u = p->usable_bins;
    uint8_t *seen = calloc(b, 1);
    uint64_t prev_lo = 0;
    uint32_t i, k;

    EXPECT(seen != NULL);
    if (seen == NULL) {
        return;
    }

    for (i = 0; i < p->step_count; i++) {
        struct bladerf2_sweep_tile t;
        EXPECT(bladerf2_sweep_tile(p, i, &t) == 0);
        EXPECT(t.bin_count >= 1 && t.bin_count <= u);
        EXPECT(t.first_local_bin + t.bin_count <= u);
        EXPECT(t.first_global_bin + t.bin_count <= b);
        EXPECT(t.lo_hz >= LO_MIN && t.lo_hz <= LO_MAX);
        EXPECT(t.lo_hz > prev_lo);
        prev_lo = t.lo_hz;

        /* Retained bin j of this tile is centered at LO + (j - M) * df;
         * it must coincide with the logical grid position it is mapped to. */
        for (k = 0; k < t.bin_count; k++) {
            uint64_t g = t.first_global_bin + k;
            double f_grid = p->output_start_freq_hz + g * p->bin_width_hz;
            double f_tile = (double)t.lo_hz +
                            ((double)(t.first_local_bin + k) -
                             (double)((u - 1) / 2)) * p->bin_width_hz;
            EXPECT(f_tile - f_grid <= 0.5 && f_grid - f_tile <= 0.5);
            EXPECT(seen[g] == 0);
            seen[g]++;
        }
    }

    for (k = 0; k < b; k++) {
        EXPECT(seen[k] == 1);
    }

    EXPECT(p->output_start_freq_hz + (b - 1) * p->bin_width_hz <=
           (double)p->requested.stop_freq_hz);
    EXPECT(p->output_start_freq_hz + b * p->bin_width_hz >
           (double)p->requested.stop_freq_hz);

    free(seen);
}

/* Build a request whose span yields exactly `bins` output bins */
static struct bladerf_sweep_config config_for_bins(uint32_t bins,
                                                   uint32_t usable_bw)
{
    struct bladerf_sweep_config c = base_config();
    c.usable_bandwidth_hz = usable_bw;
    c.start_freq_hz       = 1000000000;
    c.stop_freq_hz        = c.start_freq_hz + (uint64_t)(bins - 1) * 60000;
    return c;
}

static void test_edge_mapping(void)
{
    struct bladerf_sweep_config c;
    struct bladerf_sweep_plan p;
    struct bladerf2_sweep_tile t;
    const uint32_t u = 665;
    uint32_t cases[] = { 3 * u, 3 * u + 1, 3 * u + (u - 1), u - 1, u, u + 1,
                         1,     2,         3,               u / 2 };
    size_t i;

    for (i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        c = config_for_bins(cases[i], 40000000);
        if (cases[i] == 1) {
            /* start == stop is invalid; use a span smaller than a bin */
            c.stop_freq_hz = c.start_freq_hz + 1;
        }
        EXPECT(plan_default(&c, &p) == 0);
        EXPECT_EQ_U64(p.usable_bins, u);
        EXPECT_EQ_U64(p.output_bin_count, cases[i]);
        if (cases[i] < u) {
            EXPECT_EQ_U64(p.step_count, 1);
        } else {
            EXPECT_EQ_U64(p.step_count, (cases[i] + u - 1) / u);
        }
        check_coverage(&p);
    }

    /* B % U == 0: all tiles full, no overlap */
    c = config_for_bins(3 * u, 40000000);
    EXPECT(plan_default(&c, &p) == 0);
    EXPECT_EQ_U64(p.step_count, 3);
    EXPECT(bladerf2_sweep_tile(&p, 2, &t) == 0);
    EXPECT_EQ_U64(t.first_global_bin, 2 * u);
    EXPECT_EQ_U64(t.bin_count, u);

    /* B % U == 1: penultimate tile owns one bin, last tile shifted back */
    c = config_for_bins(3 * u + 1, 40000000);
    EXPECT(plan_default(&c, &p) == 0);
    EXPECT_EQ_U64(p.step_count, 4);
    EXPECT(bladerf2_sweep_tile(&p, 2, &t) == 0);
    EXPECT_EQ_U64(t.bin_count, 1);
    EXPECT(bladerf2_sweep_tile(&p, 3, &t) == 0);
    EXPECT_EQ_U64(t.first_global_bin, 2 * u + 1);
    EXPECT_EQ_U64(t.bin_count, u);

    /* B < U: single centered tile */
    c = config_for_bins(u / 2, 40000000);
    EXPECT(plan_default(&c, &p) == 0);
    EXPECT(bladerf2_sweep_tile(&p, 0, &t) == 0);
    EXPECT_EQ_U64(t.first_local_bin, (u - 1) / 2 - (u / 2 - 1) / 2);
    EXPECT_EQ_U64(t.bin_count, u / 2);

    /* B == U + 1: two tiles, first owns one bin */
    c = config_for_bins(u + 1, 40000000);
    EXPECT(plan_default(&c, &p) == 0);
    EXPECT_EQ_U64(p.step_count, 2);
    EXPECT(bladerf2_sweep_tile(&p, 0, &t) == 0);
    EXPECT_EQ_U64(t.bin_count, 1);
    EXPECT(bladerf2_sweep_tile(&p, 1, &t) == 0);
    EXPECT_EQ_U64(t.first_global_bin, 1);
}

static void test_non_divisible_rates(void)
{
    struct bladerf_sweep_config c = base_config();
    struct bladerf_sweep_plan p;
    struct bladerf2_sweep_tile t;
    uint32_t i;

    /* 40 MS/s / 1024 = 39062.5 Hz bins; 30 MHz usable */
    c.sample_rate_hz      = 40000000;
    c.usable_bandwidth_hz = 30000000;
    c.start_freq_hz       = 433000000;
    c.stop_freq_hz        = 1000000000;
    c.dwell_time_ns       = 123456;
    EXPECT(plan_default(&c, &p) == 0);
    EXPECT(p.bin_width_hz == 39062.5);
    EXPECT_EQ_U64(p.usable_bins, 767);
    /* ceil(123.456 us * 40 MS/s = 4938.24 samples -> 4939) / 1024 = 5 */
    EXPECT_EQ_U64(p.fft_frames_per_step, 5);
    EXPECT_EQ_U64(p.samples_per_step, 5120);
    EXPECT_EQ_U64(p.actual_dwell_time_ns, 128000);
    EXPECT_EQ_U64(p.output_bin_count, (567000000ULL * 1024) / 40000000 + 1);
    check_coverage(&p);

    /* LO targets follow the exact rational grid, rounded to 1 Hz */
    for (i = 0; i < p.step_count; i++) {
        struct bladerf2_sweep_tile tt;
        uint64_t g, exact_num, exact_den = 1024;
        EXPECT(bladerf2_sweep_tile(&p, i, &tt) == 0);
        g         = tt.first_global_bin + (p.usable_bins - 1) / 2 -
            tt.first_local_bin;
        exact_num = c.start_freq_hz * exact_den + g * 40000000ULL;
        EXPECT_EQ_U64(tt.lo_hz, (exact_num + exact_den / 2) / exact_den);
    }

    /* Odd sample rate: 30.72 MS/s / 512 = 60 kHz; 1 ns dwell -> 1 frame */
    c                     = base_config();
    c.sample_rate_hz      = 30720000;
    c.fft_size            = 512;
    c.usable_bandwidth_hz = 20000000;
    c.dwell_time_ns       = 1;
    c.stop_freq_hz        = 3000000000ULL;
    EXPECT(plan_default(&c, &p) == 0);
    EXPECT(p.bin_width_hz == 60000.0);
    EXPECT_EQ_U64(p.fft_frames_per_step, 1);
    EXPECT_EQ_U64(p.samples_per_step, 512);
    EXPECT_EQ_U64(p.usable_bins, 333);
    check_coverage(&p);
    EXPECT(bladerf2_sweep_tile(&p, 0, &t) == 0);
    EXPECT_EQ_U64(t.lo_hz, 400000000 + 166 * 60000);

    /* Dwell just over a whole frame count rounds up */
    c               = base_config();
    c.dwell_time_ns = 100001;
    EXPECT(plan_default(&c, &p) == 0);
    EXPECT_EQ_U64(p.fft_frames_per_step, 7);
    EXPECT_EQ_U64(p.actual_dwell_time_ns, 116667);
}

static void test_bandwidth_policy(void)
{
    struct bladerf_sweep_config c = base_config();
    struct bladerf_sweep_plan p;

    EXPECT_EQ_U64(bladerf2_sweep_rf_bandwidth_policy(40000000, 200000, BW_MAX),
                  50000000);
    EXPECT_EQ_U64(bladerf2_sweep_rf_bandwidth_policy(50000000, 200000, BW_MAX),
                  BW_MAX);
    EXPECT_EQ_U64(bladerf2_sweep_rf_bandwidth_policy(100000, 200000, BW_MAX),
                  200000);

    /* An analog bandwidth narrower than the request caps the usable bins and
     * never widens them */
    EXPECT(bladerf2_sweep_compute_plan(&c, c.sample_rate_hz, 30000000, LO_MIN,
                                       LO_MAX, MAX_STEPS, &p) == 0);
    EXPECT_EQ_U64(p.usable_bins, 499);
    EXPECT(p.actual_usable_bandwidth_hz <= 30000000.0);
    EXPECT_EQ_U64(p.actual_rx_rf_bandwidth_hz, 30000000);
    check_coverage(&p);

    /* Usable bandwidth equal to the sample rate is capped by the 56 MHz
     * analog bandwidth: floor(56e6 * 1024 / 61.44e6) = 933 (odd) */
    c.usable_bandwidth_hz = c.sample_rate_hz;
    EXPECT(plan_default(&c, &p) == 0);
    EXPECT_EQ_U64(p.usable_bins, 933);

    /* Without the analog cap it would be N - 1 */
    EXPECT(bladerf2_sweep_compute_plan(&c, c.sample_rate_hz, c.sample_rate_hz,
                                       LO_MIN, LO_MAX, MAX_STEPS, &p) == 0);
    EXPECT_EQ_U64(p.usable_bins, 1023);
}

static void test_power_masks(void)
{
    struct bladerf_sweep_config c = base_config();
    struct bladerf_sweep_plan p;

    c.power_mask = BLADERF_SWEEP_POWER_AVG;
    EXPECT(plan_default(&c, &p) == 0);
    EXPECT_EQ_U64(p.result_value_count, p.output_bin_count);
    EXPECT_EQ_U64(p.result_buffer_bytes, p.output_bin_count * sizeof(float));

    c.power_mask = BLADERF_SWEEP_POWER_MAX;
    EXPECT(plan_default(&c, &p) == 0);
    EXPECT_EQ_U64(p.result_value_count, p.output_bin_count);

    c.power_mask = BLADERF_SWEEP_POWER_AVG | BLADERF_SWEEP_POWER_MAX;
    EXPECT(plan_default(&c, &p) == 0);
    EXPECT_EQ_U64(p.result_value_count, 2 * (size_t)p.output_bin_count);
    EXPECT_EQ_U64(p.result_buffer_bytes,
                  2 * (size_t)p.output_bin_count * sizeof(float));
}

static void test_channels(void)
{
    struct bladerf_sweep_config c = base_config();
    struct bladerf_sweep_plan p;

    c.rx_both = true;
    EXPECT(plan_default(&c, &p) == 0);
    EXPECT_EQ_U64(p.channel_count, 2);
    EXPECT_EQ_U64(p.result_value_count, 2 * 2 * (size_t)p.output_bin_count);
    EXPECT_EQ_U64(p.result_buffer_bytes, p.result_value_count * sizeof(float));
    EXPECT_EQ_U64(p.step_count, 141);

    c.power_mask = BLADERF_SWEEP_POWER_MAX;
    EXPECT(plan_default(&c, &p) == 0);
    EXPECT_EQ_U64(p.result_value_count, 2 * (size_t)p.output_bin_count);

    c = base_config();
    EXPECT(bladerf2_sweep_spur_filter(&c) == BLADERF_SWEEP_SPUR_ALL);
    c.spur_filter = BLADERF_SWEEP_SPUR_NONE;
    EXPECT(plan_default(&c, &p) == 0);
    EXPECT(bladerf2_sweep_spur_filter(&p.requested) == 0);
    c.spur_filter = BLADERF_SWEEP_SPUR_LO | BLADERF_SWEEP_SPUR_CAL;
    EXPECT(bladerf2_sweep_spur_filter(&c) == (BLADERF_SWEEP_SPUR_LO | BLADERF_SWEEP_SPUR_CAL));
    c.spur_filter = 1u << 5;
    EXPECT(bladerf2_sweep_validate_config(&c) == BLADERF_ERR_INVAL);
    EXPECT(plan_default(&c, &p) == BLADERF_ERR_INVAL);

    c = base_config();
    c.lo_spur_bins = 16;
    EXPECT(plan_default(&c, &p) == 0);
    c.lo_spur_bins = 17;
    EXPECT(bladerf2_sweep_validate_config(&c) == BLADERF_ERR_INVAL);

    c = base_config();
    c.clock_spur_bins = 17;
    EXPECT(bladerf2_sweep_validate_config(&c) == BLADERF_ERR_INVAL);
}

static int run_hw(const char *devstr, bool fpga_tuning)
{
    struct bladerf *dev = NULL;
    struct bladerf_sweep_config c = base_config();
    struct bladerf_sweep_plan p, p2;
    struct bladerf_sweep_result r;
    float *buf = NULL;
    bladerf_sample_rate rate;
    bladerf_bandwidth bw;
    bladerf_frequency f;
    int status;

    status = bladerf_open(&dev, devstr);
    if (status != 0) {
        fprintf(stderr, "Unable to open device: %s\n", bladerf_strerror(status));
        return status;
    }

    if (fpga_tuning) {
        /* FPGA v0.16.0 with this libbladeRF cannot change the sample rate or
         * bandwidth in FPGA tuning mode, and switching modes re-initializes
         * the RFIC to 30.72 MS/s / 18 MHz. Request exactly those values so
         * the plan takes its "already configured" path. */
        EXPECT(bladerf_set_tuning_mode(dev, BLADERF_TUNING_MODE_FPGA) == 0);
        c.sample_rate_hz      = 30720000;
        c.usable_bandwidth_hz = 14400000;
        /* keep the step count within the 256 Nios profiles */
        c.stop_freq_hz = 3500000000ULL;
    }

    /* Invalid arguments are rejected before touching hardware */
    EXPECT(bladerf_sweep_plan(dev, BLADERF_CHANNEL_TX(0), &c, &p) ==
           BLADERF_ERR_INVAL);
    EXPECT(bladerf_sweep_plan(dev, BLADERF_CHANNEL_RX(0), NULL, &p) ==
           BLADERF_ERR_INVAL);
    EXPECT(bladerf_sweep_plan(dev, BLADERF_CHANNEL_RX(0), &c, NULL) ==
           BLADERF_ERR_INVAL);

    status = bladerf_sweep_plan(dev, BLADERF_CHANNEL_RX(0), &c, &p);
    EXPECT(status == 0);
    if (status != 0) {
        fprintf(stderr, "bladerf_sweep_plan: %s\n", bladerf_strerror(status));
        goto out;
    }

    printf("plan_id=%" PRIu64 " fs=%u bw=%u bin=%.1f U=%u steps=%u B=%u "
           "frames=%u dwell=%" PRIu64 " ns values=%zu\n",
           p.plan_id, p.actual_sample_rate_hz, p.actual_rx_rf_bandwidth_hz,
           p.bin_width_hz, p.usable_bins, p.step_count, p.output_bin_count,
           p.fft_frames_per_step, p.actual_dwell_time_ns, p.result_value_count);

    {
        struct bladerf_sweep_config c2 = c;
        struct bladerf_sweep_plan p2;
        c2.rx_both = true;
        EXPECT(bladerf_sweep_plan(dev, BLADERF_CHANNEL_RX(1), &c2, &p2) ==
               BLADERF_ERR_INVAL);
        EXPECT(bladerf_sweep_plan(dev, BLADERF_CHANNEL_TX(0), &c, &p2) ==
               BLADERF_ERR_INVAL);
    }

    EXPECT(bladerf_get_sample_rate(dev, BLADERF_CHANNEL_RX(0), &rate) == 0);
    EXPECT_EQ_U64(rate, p.actual_sample_rate_hz);
    EXPECT(bladerf_get_bandwidth(dev, BLADERF_CHANNEL_RX(0), &bw) == 0);
    EXPECT_EQ_U64(bw, p.actual_rx_rf_bandwidth_hz);
    EXPECT(bladerf_get_frequency(dev, BLADERF_CHANNEL_RX(0), &f) == 0);
    printf("channel left at %" PRIu64 " Hz (last LO)\n", f);

    buf = malloc(p.result_buffer_bytes);
    EXPECT(buf != NULL);
    memset(&r, 0, sizeof(r));
    r.power                 = buf;
    r.power_capacity_values = p.result_value_count - 1;
    EXPECT(bladerf_sweep_run(dev, BLADERF_CHANNEL_RX(0), &p, &r, 1000) ==
           BLADERF_ERR_INVAL);
    r.power_capacity_values = p.result_value_count;
    EXPECT(bladerf_sweep_run(dev, BLADERF_CHANNEL_RX(1), &p, &r, 1000) ==
           BLADERF_ERR_INVAL);
    /* A valid plan runs the LO sequence and returns the stitched spectrum
     * (the run takes over the RX channel); every value must be finite */
    EXPECT(bladerf_sweep_run(dev, BLADERF_CHANNEL_RX(0), &p, &r, 5000) == 0);
    EXPECT((r.status_flags & (BLADERF_SWEEP_STATUS_NO_SPECTRUM |
                              BLADERF_SWEEP_STATUS_MISSING_STEPS)) == 0);
    EXPECT(r.power_count_values == p.result_value_count);
    EXPECT(r.completed_steps == p.step_count);
    {
        size_t k, nfin = 0;
        for (k = 0; k < r.power_count_values; k++) {
            nfin += (r.power[k] > -200.0f && r.power[k] < 10.0f);
        }
        EXPECT(nfin == r.power_count_values);
    }
    EXPECT(bladerf_sweep_stop(dev) == 0);

    /* Planning again makes the previous plan stale */
    EXPECT(bladerf_sweep_plan(dev, BLADERF_CHANNEL_RX(0), &c, &p2) == 0);
    EXPECT(p2.plan_id != p.plan_id);
    EXPECT(bladerf_sweep_run(dev, BLADERF_CHANNEL_RX(0), &p, &r, 1000) ==
           BLADERF_ERR_INVAL);
    EXPECT(bladerf_sweep_run(dev, BLADERF_CHANNEL_RX(0), &p2, &r, 5000) == 0);
    EXPECT(r.completed_steps == p2.step_count);

    /* A sample-rate change invalidates the plan. In FPGA tuning mode the
     * rate cannot be changed on this FPGA, so switch modes instead, which
     * also counts as a configuration change. */
    if (fpga_tuning) {
        EXPECT(bladerf_set_tuning_mode(dev, BLADERF_TUNING_MODE_HOST) == 0);
        EXPECT(bladerf_set_tuning_mode(dev, BLADERF_TUNING_MODE_FPGA) == 0);
    } else {
        EXPECT(bladerf_set_sample_rate(dev, BLADERF_CHANNEL_RX(0), 30720000,
                                       NULL) == 0);
    }
    EXPECT(bladerf_sweep_run(dev, BLADERF_CHANNEL_RX(0), &p2, &r, 1000) ==
           BLADERF_ERR_INVAL);

    /* Direct quick tune use invalidates the plan */
    EXPECT(bladerf_sweep_plan(dev, BLADERF_CHANNEL_RX(0), &c, &p2) == 0);
    {
        struct bladerf_quick_tune qt;
        EXPECT(bladerf_get_quick_tune(dev, BLADERF_CHANNEL_RX(0), &qt) == 0);
    }
    EXPECT(bladerf_sweep_run(dev, BLADERF_CHANNEL_RX(0), &p2, &r, 1000) ==
           BLADERF_ERR_INVAL);

    /* Normal tuning still works after planning */
    EXPECT(bladerf_set_frequency(dev, BLADERF_CHANNEL_RX(0), 915000000) == 0);
    EXPECT(bladerf_get_frequency(dev, BLADERF_CHANNEL_RX(0), &f) == 0);
    EXPECT(f >= 915000000 - 10 && f <= 915000000 + 10);

out:
    free(buf);
    bladerf_enable_module(dev, BLADERF_CHANNEL_RX(0), false);
    bladerf_close(dev);
    return 0;
}

/* LOs on a 50 MHz raster, as shared with the IQ preload list */
static void test_profile_plan(void)
{
    struct bladerf_sweep_config c = base_config();
    struct bladerf2_sweep_tile t[MAX_STEPS];
    struct bladerf_sweep_plan p;
    uint64_t lo[MAX_STEPS];
    uint64_t next = 0;
    double binw;
    uint32_t i;

    c.start_freq_hz       = 50000000;
    c.usable_bandwidth_hz = 50000000;
    for (i = 0; i < 119; i++) {
        lo[i] = 75000000 + (uint64_t)i * 50000000;
    }

    EXPECT(bladerf2_sweep_compute_profile_plan(&c, 61440000, 50000000, lo, 119,
                                               LO_MIN, LO_MAX, MAX_STEPS, &p,
                                               t) == 0);
    EXPECT_EQ_U64(p.step_count, 119);
    EXPECT_EQ_U64(p.output_bin_count, 99167);
    EXPECT_EQ_U64(p.usable_bins, 835);
    EXPECT_EQ_U64(p.actual_rx_rf_bandwidth_hz, 50000000);
    binw = p.bin_width_hz;
    for (i = 0; i < p.step_count; i++) {
        uint32_t m = (p.usable_bins - 1) / 2;
        /* global bin that holds the LO */
        double dc = (double)t[i].first_global_bin + m - t[i].first_local_bin;
        double err = (double)c.start_freq_hz + dc * binw - (double)lo[i];

        EXPECT_EQ_U64(t[i].lo_hz, lo[i]);
        EXPECT_EQ_U64(t[i].first_global_bin, next); /* no gap, no overlap */
        EXPECT(t[i].first_local_bin + t[i].bin_count <= p.usable_bins);
        EXPECT(err <= binw / 2 && err >= -binw / 2);
        next = (uint64_t)t[i].first_global_bin + t[i].bin_count;
    }
    EXPECT_EQ_U64(next, p.output_bin_count);

    /* a missing LO leaves a hole wider than the usable bandwidth */
    lo[5] = lo[6];
    for (i = 6; i < 118; i++) {
        lo[i] = lo[i + 1];
    }
    EXPECT(bladerf2_sweep_compute_profile_plan(&c, 61440000, 50000000, lo, 118,
                                               LO_MIN, LO_MAX, MAX_STEPS, &p,
                                               t) == BLADERF_ERR_INVAL);

    /* unordered and out of range LOs */
    lo[0] = 125000000;
    lo[1] = 75000000;
    c.stop_freq_hz = 150000000;
    EXPECT(bladerf2_sweep_compute_profile_plan(&c, 61440000, 50000000, lo, 2,
                                               LO_MIN, LO_MAX, MAX_STEPS, &p,
                                               t) == BLADERF_ERR_INVAL);
    lo[0] = 60000000;
    EXPECT(bladerf2_sweep_compute_profile_plan(&c, 61440000, 50000000, lo, 1,
                                               LO_MIN, LO_MAX, MAX_STEPS, &p,
                                               t) == BLADERF_ERR_RANGE);
}

int main(int argc, char *argv[])
{
    bool hw = false, fpga_tuning = false;
    const char *devstr = NULL;
    int c;

    while ((c = getopt(argc, argv, "HFd:")) != -1) {
        if (c == 'H') {
            hw = true;
        } else if (c == 'F') {
            fpga_tuning = true;
        } else if (c == 'd') {
            devstr = optarg;
        }
    }

    test_validation();
    test_reference_example();
    test_edge_mapping();
    test_non_divisible_rates();
    test_bandwidth_policy();
    test_power_masks();
    test_channels();
    test_profile_plan();

    if (hw) {
        run_hw(devstr, fpga_tuning);
    }

    printf("%u checks, %u failures\n", checks, failures);
    return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
