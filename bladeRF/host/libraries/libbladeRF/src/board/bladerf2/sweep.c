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
#include <unistd.h>

#include <libbladeRF.h>

#include "log.h"
#include "thread.h"

#include "board/board.h"

#include "bladerf2_common.h"
#include "common.h"
#include "nios_pkt_8x32.h"
#include "sweep_cal.h"
#include "sweep_frame_parser.h"
#include "sweep_plan.h"

extern struct board_fns const bladerf2_board_fns;

/* Tuning error accepted per LO position, as a fraction of one bin */
#define SWEEP_LO_TOLERANCE_BINS 0.01

/* Only this FFT length exists in the FPGA (fft_r2sdf LOG2N = 10) */
#define SWEEP_FPGA_FFT_SIZE 1024
/* fft_r2sdf scaling schedule for 1024 points, X = FFT(x) / 2^n; images
 * report n in the capability register, older images used 8 */
#define SWEEP_FPGA_FFT_SHIFTS_DEFAULT 8
/* Full-scale sample amplitude of the 12-bit ADC in the SC16 Q11 field */
#define SWEEP_ADC_FULL_SCALE 2047.0
/* Coherent gain of the FPGA Hann window */
#define SWEEP_HANN_COHERENT_GAIN 0.5

/* Sample stream configuration for the spectrum frames. One buffer is one
 * 8 KiB metadata message: the device only produces data while a frame is
 * emitted, and a USB transfer completes when its buffer is full, so large
 * buffers would hold frames back until later steps fill them. */
#define SWEEP_STREAM_BUFFERS 64
#define SWEEP_STREAM_BUFFER_SAMPLES 2048
#define SWEEP_STREAM_TRANSFERS 32
/* USB transfer timeout. The sync worker enforces at least 1 s; a transfer
 * that times out puts the stream into an error state, and nothing arrives
 * while the device is between steps, so keep this well above any sweep. */
#define SWEEP_STREAM_TIMEOUT_MS 30000
/* Per-read wait while assembling a sweep */
#define SWEEP_RX_TIMEOUT_MS 250

static uint32_t _sweep_dsp_word(uint8_t frames,
                                bladerf_sweep_power_mask_t mask,
                                bool window,
                                int8_t acc_shift,
                                bool triggered,
                                uint8_t settle_frames,
                                uint8_t tag,
                                bool chan1,
                                bool dual);

/* Frames the detector drops after switching the FFT input to RX channel 1
 * in a dual-channel step (fft_detector.vhd DUAL_SETTLE) */
#define SWEEP_DUAL_SETTLE_FRAMES 2

static int _sweep_stream_stop(struct bladerf *dev,
                              struct bladerf2_sweep_state *state);
static int _sweep_stream_start(struct bladerf *dev,
                               struct bladerf2_sweep_state *state);
static int _sweep_reg_read(struct bladerf *dev, uint8_t addr, uint32_t *data);

struct bladerf2_sweep_state {
    uint64_t plan_id;
    uint64_t generation;
    bladerf_channel ch;
    struct bladerf_sweep_plan plan;
    struct bladerf_quick_tune *quick_tunes;
    /* Tile of each step for plans over caller-supplied profiles; NULL for
     * the uniform grid of bladerf_sweep_plan() */
    struct bladerf2_sweep_tile *tiles;
    bool meta_written;
    struct bladerf2_sweep_frame_parser parser;
    struct bladerf_sweep_stream_stats stats;
    int16_t *rx_buf;
    size_t rx_buf_samples;
    uint8_t *step_seen;
    bool stream_active;   /* RX enabled, FFT mux, sync stream running */
    bool needs_drain;     /* a run ended early; stale frames are in flight */
    uint8_t run_tag;      /* identifies frames of the current run */
    bool engine_configured; /* static engine registers written */
    uint32_t engine_interval; /* interval they were written with */
    uint32_t channels;    /* result channel planes: 1, or 2 with rx_both */
    bool chan1;           /* single-channel plan on RX(1) */
    bool dual;            /* rx_both: both channels per step */
    unsigned fft_shifts;  /* FFT scaling stages of the loaded image */
};

void bladerf2_sweep_release(struct bladerf2_board_data *board_data)
{
    if (board_data->sweep != NULL) {
        bladerf2_sweep_frame_parser_deinit(&board_data->sweep->parser);
        free(board_data->sweep->rx_buf);
        free(board_data->sweep->step_seen);
        free(board_data->sweep->quick_tunes);
        free(board_data->sweep->tiles);
        free(board_data->sweep);
        board_data->sweep = NULL;
    }
}

static int _sweep_plan_locked(struct bladerf *dev,
                              bladerf_channel ch,
                              const struct bladerf_sweep_config *config,
                              const uint64_t *lo_hz,
                              const struct bladerf_quick_tune *quick_tunes,
                              uint32_t count,
                              struct bladerf_sweep_plan *plan)
{
    struct bladerf2_board_data *board_data = dev->board_data;
    struct bladerf2_sweep_state *state     = NULL;
    const struct bladerf_range *range      = NULL;
    bladerf_sample_rate cur_rate, actual_rate;
    bladerf_bandwidth cur_bw, target_bw, actual_bw;
    uint64_t lo_min, lo_max;
    struct bladerf2_sweep_tile *tiles      = NULL;
    uint32_t i;
    int status;

    if (board_data->sweep != NULL) {
        _sweep_stream_stop(dev, board_data->sweep);
    }
    bladerf2_sweep_release(board_data);

    unsigned fft_shifts = SWEEP_FPGA_FFT_SHIFTS_DEFAULT;
    {
        uint32_t caps = 0, need = NIOS_SWEEP_CAP_DETECTOR;

        status = _sweep_reg_read(dev, NIOS_SWEEP_REG_CAPS, &caps);
        if (status != 0) {
            log_error("%s: the loaded FPGA image has no sweep capability register; "
                      "load the 'sweep' FPGA revision\n", __FUNCTION__);
            return BLADERF_ERR_UNSUPPORTED;
        }
        if (config->rx_both || ch == BLADERF_CHANNEL_RX(1)) {
            need |= NIOS_SWEEP_CAP_RX2;
        }
        if ((caps & need) != need) {
            log_error("%s: the loaded FPGA image has no sweep detector%s "
                      "(caps 0x%x); load the 'sweep' FPGA revision\n",
                      __FUNCTION__, (caps & NIOS_SWEEP_CAP_DETECTOR) ? " for RX2" : "",
                      caps);
            return BLADERF_ERR_UNSUPPORTED;
        }
        if ((caps >> NIOS_SWEEP_CAP_FFT_SHIFTS_SHIFT) & 0xf) {
            fft_shifts = (caps >> NIOS_SWEEP_CAP_FFT_SHIFTS_SHIFT) & 0xf;
        }
    }

    CHECK_STATUS(dev->board->get_frequency_range(dev, ch, &range));
    lo_min = (uint64_t)(range->min * range->scale);
    lo_max = (uint64_t)(range->max * range->scale);

    CHECK_STATUS(dev->board->get_sample_rate(dev, ch, &cur_rate));
    if (lo_hz != NULL) {
        /* The caller's profiles: leave rate and bandwidth as they are */
        if (cur_rate != config->sample_rate_hz) {
            log_error("%s: sample rate is %u, the plan requests %u\n",
                      __FUNCTION__, cur_rate, config->sample_rate_hz);
            return BLADERF_ERR_INVAL;
        }
        CHECK_STATUS(dev->board->get_bandwidth(dev, ch, &actual_bw));
        tiles = calloc(count, sizeof(*tiles));
        if (tiles == NULL) {
            return BLADERF_ERR_MEM;
        }
        status = bladerf2_sweep_compute_profile_plan(
            config, cur_rate, actual_bw, lo_hz, count, lo_min, lo_max,
            NUM_BBP_FASTLOCK_PROFILES, plan, tiles);
        if (status != 0) {
            free(tiles);
            return status;
        }
        goto planned;
    }
    if (cur_rate != config->sample_rate_hz) {
        CHECK_STATUS(dev->board->set_sample_rate(dev, ch, config->sample_rate_hz,
                                                 &actual_rate));
    } else {
        actual_rate = cur_rate;
    }

    target_bw = bladerf2_sweep_rf_bandwidth_policy(
        config->usable_bandwidth_hz,
        (uint32_t)(bladerf2_bandwidth_range.min * bladerf2_bandwidth_range.scale),
        (uint32_t)(bladerf2_bandwidth_range.max * bladerf2_bandwidth_range.scale));
    CHECK_STATUS(dev->board->get_bandwidth(dev, ch, &cur_bw));
    if (cur_bw != target_bw) {
        CHECK_STATUS(dev->board->set_bandwidth(dev, ch, target_bw, &actual_bw));
    } else {
        actual_bw = cur_bw;
    }

    CHECK_STATUS(bladerf2_sweep_compute_plan(config, actual_rate, actual_bw,
                                             lo_min, lo_max,
                                             NUM_BBP_FASTLOCK_PROFILES, plan));

planned:
    state = calloc(1, sizeof(*state));
    if (state == NULL) {
        free(tiles);
        return BLADERF_ERR_MEM;
    }
    state->tiles = tiles;
    state->quick_tunes = calloc(plan->step_count, sizeof(state->quick_tunes[0]));
    state->step_seen   = calloc((size_t)plan->step_count * plan->channel_count,
                                sizeof(state->step_seen[0]));
    state->channels    = plan->channel_count;
    state->dual        = config->rx_both;
    state->chan1       = (ch == BLADERF_CHANNEL_RX(1));
    state->fft_shifts  = fft_shifts;
    state->rx_buf_samples = SWEEP_STREAM_BUFFER_SAMPLES;
    state->rx_buf = malloc(2 * state->rx_buf_samples * sizeof(int16_t));
    if (state->quick_tunes == NULL || state->step_seen == NULL ||
        state->rx_buf == NULL) {
        status = BLADERF_ERR_MEM;
        goto error;
    }
    status = bladerf2_sweep_frame_parser_init(&state->parser,
                                              (uint16_t)config->fft_size);
    if (status != 0) {
        goto error;
    }

    if (state->tiles != NULL) {
        memcpy(state->quick_tunes, quick_tunes,
               plan->step_count * sizeof(state->quick_tunes[0]));
    }

    for (i = 0; state->tiles == NULL && i < plan->step_count; i++) {
        struct bladerf2_sweep_tile tile;
        bladerf_frequency actual_lo;
        double err;

        status = bladerf2_sweep_tile(plan, i, &tile);
        if (status != 0) {
            goto error;
        }

        status = dev->board->set_frequency(dev, ch, tile.lo_hz);
        if (status != 0) {
            goto error;
        }

        status = dev->board->get_frequency(dev, ch, &actual_lo);
        if (status != 0) {
            goto error;
        }

        err = (actual_lo > tile.lo_hz) ? (double)(actual_lo - tile.lo_hz)
                                       : (double)(tile.lo_hz - actual_lo);
        if (err > SWEEP_LO_TOLERANCE_BINS * plan->bin_width_hz) {
            log_error("%s: step %u LO error %.1f Hz exceeds tolerance\n",
                      __FUNCTION__, i, err);
            status = BLADERF_ERR_UNEXPECTED;
            goto error;
        }

        board_data->sweep_planning = true;
        status = dev->board->get_quick_tune(dev, ch, &state->quick_tunes[i]);
        board_data->sweep_planning = false;
        if (status != 0) {
            goto error;
        }
    }

    plan->plan_id     = ++board_data->sweep_plan_seq;
    state->plan_id    = plan->plan_id;
    state->generation = board_data->sweep_generation;
    state->ch         = ch;
    state->plan       = *plan;
    board_data->sweep = state;

    return 0;

error:
    bladerf2_sweep_frame_parser_deinit(&state->parser);
    free(state->rx_buf);
    free(state->step_seen);
    free(state->quick_tunes);
    free(state->tiles);
    free(state);
    return status;
}

int bladerf_sweep_plan(struct bladerf *dev,
                       bladerf_channel ch,
                       const struct bladerf_sweep_config *config,
                       struct bladerf_sweep_plan *plan)
{
    int status;

    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_INITIALIZED);
    NULL_CHECK(config);
    NULL_CHECK(plan);

    if (ch != BLADERF_CHANNEL_RX(0) && ch != BLADERF_CHANNEL_RX(1)) {
        log_error("%s: an RX channel is required\n", __FUNCTION__);
        return BLADERF_ERR_INVAL;
    }
    if (config->rx_both && ch != BLADERF_CHANNEL_RX(0)) {
        log_error("%s: rx_both sweeps are planned on RX channel 0\n", __FUNCTION__);
        return BLADERF_ERR_INVAL;
    }

    CHECK_STATUS(bladerf2_sweep_validate_config(config));

    if (config->fft_size != SWEEP_FPGA_FFT_SIZE) {
        log_error("%s: the FPGA implements a %u-point FFT only\n", __FUNCTION__,
                  SWEEP_FPGA_FFT_SIZE);
        return BLADERF_ERR_UNSUPPORTED;
    }

    /* The spur calibration record is read once per device handle (flash
     * access takes the device lock itself) */
    {
        struct bladerf2_board_data *board_data = dev->board_data;
        if (!board_data->spur_cal_loaded &&
            (bladerf2_sweep_spur_filter(config) & BLADERF_SWEEP_SPUR_CAL)) {
            bladerf2_spur_cal_load(dev);
        }
    }

    MUTEX_LOCK(&dev->lock);
    status = _sweep_plan_locked(dev, ch, config, NULL, NULL, 0, plan);
    MUTEX_UNLOCK(&dev->lock);

    return status;
}

/* Device-side timing policy: discard time after each retune before the
 * dwell, and a floor on the step period so the Nios can activate the current
 * profile and preload the next one within a step. Measured (Stage 8): the LO
 * itself settles within ~30 us after a Fastlock recall, but the RX DC-offset
 * transient decays over ~500 us (LO/DC bin excess over its neighbours: +4.1 dB
 * median at 500 us, +5.0 dB at 400 us, +4.8/+12.7 dB p95 at 300 us; other
 * bins unaffected). 400 us is the default trade-off; the Nios needs
 * ~250 us per profile load plus ~70 us to activate, so 350 us is the floor
 * below which steps are missed. */
#define SWEEP_SETTLE_US 400
#define SWEEP_MIN_STEP_US 350
#define SWEEP_POLL_US 1000



static uint64_t _sweep_now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000 + (uint64_t)ts.tv_nsec / 1000000;
}

static int _sweep_reg_write(struct bladerf *dev, uint8_t addr, uint32_t data)
{
    int status = dev->backend->sweep_reg_write(dev, addr, data);

    if (status == BLADERF_ERR_FPGA_OP) {
        log_error("%s: FPGA has no fast lock sweep engine\n", __FUNCTION__);
        return BLADERF_ERR_UNSUPPORTED;
    }

    return status;
}

static int _sweep_reg_read(struct bladerf *dev, uint8_t addr, uint32_t *data)
{
    int status = dev->backend->sweep_reg_read(dev, addr, data);

    if (status == BLADERF_ERR_FPGA_OP) {
        log_error("%s: FPGA has no fast lock sweep engine\n", __FUNCTION__);
        return BLADERF_ERR_UNSUPPORTED;
    }

    return status;
}

static uint32_t _sweep_settle_us(struct bladerf *dev)
{
    struct bladerf2_board_data *board_data = dev->board_data;
    return board_data->sweep_settle_us ? board_data->sweep_settle_us : SWEEP_SETTLE_US;
}

static uint32_t _sweep_min_step_us(struct bladerf *dev)
{
    struct bladerf2_board_data *board_data = dev->board_data;
    return board_data->sweep_min_step_us ? board_data->sweep_min_step_us
                                         : SWEEP_MIN_STEP_US;
}

static uint8_t _sweep_settle_frames(struct bladerf *dev,
                                    const struct bladerf_sweep_plan *plan)
{
    uint64_t fs      = plan->actual_sample_rate_hz;
    uint64_t n       = plan->requested.fft_size;
    uint64_t samples = fs * _sweep_settle_us(dev) / 1000000;
    uint64_t frames  = (samples + n - 1) / n;

    return (frames > 255) ? 255 : (uint8_t)frames;
}

static unsigned _sweep_planes(const struct bladerf_sweep_plan *plan)
{
    bladerf_sweep_power_mask_t m = plan->requested.power_mask;
    return ((m & BLADERF_SWEEP_POWER_AVG) ? 1 : 0) +
           ((m & BLADERF_SWEEP_POWER_MAX) ? 1 : 0);
}

/* Step period: settle, frame alignment, dwell, frame emission (rounded up
 * to whole frames) and two frames of margin for the Nios activation jitter
 * (~15 us); with rx_both a second settle/dwell/emission for channel 1;
 * never below the Nios step cost floor */
static uint32_t _sweep_step_interval(struct bladerf *dev,
                                     const struct bladerf_sweep_plan *plan)
{
    uint64_t fs    = plan->actual_sample_rate_hz;
    uint64_t n     = plan->requested.fft_size;
    uint64_t emit  = _sweep_planes(plan) * n + SWEEP_FRAME_HDR_WORDS +
                     SWEEP_FRAME_TRAILER_WORDS;
    uint64_t emit_frames = (emit + n - 1) / n;
    uint64_t interval = ((uint64_t)_sweep_settle_frames(dev, plan) + 1 +
                         plan->fft_frames_per_step + emit_frames + 2) * n;
    uint64_t floor_ = fs * _sweep_min_step_us(dev) / 1000000;

    if (plan->requested.rx_both) {
        interval += (SWEEP_DUAL_SETTLE_FRAMES + plan->fft_frames_per_step +
                     emit_frames) * n;
    }

    if (interval < floor_) {
        interval = floor_;
    }
    if (interval > UINT32_MAX) {
        interval = UINT32_MAX;
    }

    return (uint32_t)interval;
}

/* dBFS/bin normalization: a full-scale bin-centered CW (A = 2047) gives
 * |X| = N * A / 2^shifts * CG, so P_fs = (|X|)^2. */
static double _sweep_full_scale_power(const struct bladerf_sweep_plan *plan,
                                      unsigned fft_shifts,
                                      bool window)
{
    double x = (double)plan->requested.fft_size * SWEEP_ADC_FULL_SCALE /
               (double)(1u << fft_shifts);
    if (window) {
        x *= SWEEP_HANN_COHERENT_GAIN;
    }
    return x * x;
}

/* AVG readout shift: the most negative (left) shift whose 32-bit output
 * cannot saturate for 12-bit ADC data. The per-bin power is I^2 + Q^2 with
 * |X| <= sqrt(2) * full-scale magnitude, summed over the dwell frames. */
static int8_t _sweep_auto_shift(const struct bladerf_sweep_plan *plan,
                                unsigned fft_shifts,
                                bool window)
{
    double max_sum = 2.0 * _sweep_full_scale_power(plan, fft_shifts, window) *
                     (double)plan->fft_frames_per_step;
    int shift = (int)ceil(log2(max_sum)) - 32;

    if (shift < -8) {
        shift = -8;
    } else if (shift > 7) {
        shift = 7;
    }
    return (int8_t)shift;
}

/* A zero power word means "below one LSB of the detector output"; report
 * it as half an LSB so that -INFINITY is reserved for missing steps. */
static float _sweep_to_dbfs(double p_lin, double lsb, double p_fs)
{
    if (p_lin < lsb) {
        p_lin = 0.5 * lsb;
    }
    return (float)(10.0 * log10(p_lin / p_fs));
}

/* Replace bins dc-w .. dc+w of a plane by the dB-linear interpolation of
 * the two bins beyond either edge */
static void _sweep_interpolate(float *plane, uint32_t bins, int64_t dc, int w)
{
    int64_t lo, hi, i;
    double left, right;
    bool have_left, have_right;

    lo = dc - w;
    hi = dc + w;
    if (lo < 0) {
        lo = 0;
    }
    if (hi > (int64_t)bins - 1) {
        hi = (int64_t)bins - 1;
    }
    have_left  = (dc - w - 2 >= 0);
    have_right = (dc + w + 2 <= (int64_t)bins - 1);
    if (!have_left && !have_right) {
        return;
    }
    left  = have_left ? 0.5 * (plane[dc - w - 2] + plane[dc - w - 1]) : 0.0;
    right = have_right ? 0.5 * (plane[dc + w + 2] + plane[dc + w + 1]) : 0.0;
    if (!have_left) {
        left = right;
    }
    if (!have_right) {
        right = left;
    }
    for (i = lo; i <= hi; i++) {
        /* left is the mean at dc - w - 1.5, right at dc + w + 1.5 */
        plane[i] = (float)(left + (right - left) * ((double)(i - dc) + w + 1.5) /
                                      (2.0 * w + 3.0));
    }
}

/* Replace the LO (DC) bin of a tile and `w` neighbours on each side (see
 * bladerf_sweep_lo_spur_t) */
static void _sweep_remove_lo(float *plane,
                             uint32_t bins,
                             const struct bladerf2_sweep_tile *tile,
                             uint32_t m,
                             int w)
{
    if (m < tile->first_local_bin || m >= tile->first_local_bin + tile->bin_count) {
        return;
    }
    _sweep_interpolate(plane, bins,
                       (int64_t)tile->first_global_bin + (m - tile->first_local_bin), w);
}

/* Replace the bins at every multiple of fs/2 and of the 38.4 MHz VCTCXO
 * reference in all planes of a result (see bladerf_sweep_clock_spur_t).
 * Values that are -INFINITY (missing steps) are left alone. */
#define SWEEP_REF_CLOCK_HZ 38400000.0

static void _sweep_remove_harmonics(const struct bladerf_sweep_plan *plan,
                                    float *plane,
                                    double fund,
                                    int w,
                                    const uint8_t *handled)
{
    uint32_t b = plan->output_bin_count;
    double f0  = plan->output_start_freq_hz;
    double f1  = f0 + (double)(b - 1) * plan->bin_width_hz;
    int64_t k, k0 = (int64_t)ceil(f0 / fund), k1 = (int64_t)floor(f1 / fund);

    for (k = k0; k <= k1; k++) {
        int64_t g = (int64_t)floor(((double)k * fund - f0) / plan->bin_width_hz + 0.5);
        if (g >= 0 && g < (int64_t)b && isfinite(plane[g]) && !(handled && handled[g])) {
            _sweep_interpolate(plane, b, g, w);
        }
    }
}

static void _sweep_remove_clock_spurs(const struct bladerf_sweep_plan *plan,
                                      struct bladerf_sweep_result *result,
                                      uint32_t channels,
                                      const uint8_t *handled)
{
    uint32_t b      = plan->output_bin_count;
    int w           = plan->requested.clock_spur_bins ? plan->requested.clock_spur_bins : 1;
    unsigned planes = _sweep_planes(plan) * channels, p;

    for (p = 0; p < planes; p++) {
        float *plane = result->power + (size_t)p * b;
        _sweep_remove_harmonics(plan, plane, plan->actual_sample_rate_hz / 2.0, w, handled);
        _sweep_remove_harmonics(plan, plane, SWEEP_REF_CLOCK_HZ, w, handled);
    }
}

/* CAL filter: for every recorded line of this channel at the current
 * sample rate and the nearest calibrated gain, interpolate the bins if the
 * measurement does not exceed the recorded level by more than the gate
 * (widened by the gain mismatch), otherwise subtract the recorded spur
 * power from the peak bin. Marks the bins it touched in `handled`. */
/* k-th smallest of v[0..n-1] (Hoare quickselect, reorders v); afterwards
 * v[0..k-1] <= v[k]. Values must be finite. */
static float _sweep_select(float *v, uint32_t n, uint32_t k)
{
    uint32_t lo = 0, hi = n - 1;

    while (lo < hi) {
        float pivot = v[lo + (hi - lo) / 2];
        uint32_t i = lo, j = hi;
        while (i <= j) {
            while (v[i] < pivot) i++;
            while (v[j] > pivot) j--;
            if (i <= j) {
                float t = v[i];
                v[i] = v[j];
                v[j] = t;
                i++;
                if (j == 0) break;
                j--;
            }
        }
        if (k <= j) {
            hi = j;
        } else if (k >= i) {
            lo = i;
        } else {
            break;
        }
    }
    return v[k];
}

/* Median of v[0..n-1], n > 0, values finite (reorders v). Same result as
 * sorting, in linear time: the flatten filter takes one per tile offset. */
static float _sweep_median(float *v, uint32_t n)
{
    float hi = _sweep_select(v, n, n / 2), lo;
    uint32_t i;

    if (n & 1) {
        return hi;
    }
    for (i = 1, lo = v[0]; i < n / 2; i++) {
        if (v[i] > lo) {
            lo = v[i];
        }
    }
    return 0.5f * (lo + hi);
}

/* Flatten the per-tile response (see bladerf_sweep_config.keep_tile_shape):
 * estimate the common tile profile as the median over all complete tiles at
 * each bin offset, smooth it over +-8 bins, take the median of the central
 * half as the reference and subtract the linear-power excess of each offset
 * from every bin. Within lo_guard of the tile LO the +-8 bin smoothing would
 * smear the LO line into its neighbours, so the unsmoothed median is used
 * there instead: the zero-IF DC offset and flicker noise leave a one-sided
 * shoulder of about +3 dB over the next ~10 bins (61.44 MS/s, 200 us dwell)
 * that otherwise shows as a spike at every LO. The bins the LO filter
 * replaced are corrected the same way, since they were interpolated from
 * that shoulder before flattening; with the LO filter off the raw line and
 * its Hann neighbours are left alone. */
#define SWEEP_FLATTEN_SMOOTH 8
#define SWEEP_DB_TO_LN (M_LN10 / 10.0) /* exp(x * this) == 10^(x/10), faster than pow() */
static void _sweep_flatten_tiles(const struct bladerf_sweep_plan *plan,
                                 const struct bladerf2_sweep_tile *map,
                                 struct bladerf_sweep_result *result,
                                 uint32_t channels)
{
    uint32_t b = plan->output_bin_count, U = plan->usable_bins;
    uint32_t tiles = (U == 0) ? 0
                     : map    ? plan->step_count
                              : b / U; /* complete tiles only */
    unsigned planes = _sweep_planes(plan), p;
    uint32_t c, k, t, i, n;
    float *col, *prof, *sm, ref;
    int lo_guard = plan->requested.lo_spur_bins + SWEEP_FLATTEN_SMOOTH + 1;
    /* half-width of the raw LO line to keep; -1 when the LO filter replaced it */
    int lo_line  = (bladerf2_sweep_spur_filter(&plan->requested) & BLADERF_SWEEP_SPUR_LO) ? -1 : 2;

    if (U < 64 || tiles < 4) {
        return;
    }
    col  = malloc(sizeof(*col) * (tiles > U ? tiles : U));
    prof = malloc(sizeof(*prof) * U);
    sm   = malloc(sizeof(*sm) * U);
    if (col == NULL || prof == NULL || sm == NULL) {
        goto out;
    }
    for (c = 0; c < channels; c++) {
        for (p = 0; p < planes; p++) {
            float *plane = result->power + ((size_t)c * planes + p) * b;

            for (k = 0; k < U; k++) {
                for (t = 0, n = 0; t < tiles; t++) {
                    float v;
                    if (map == NULL) {
                        v = plane[t * U + k];
                    } else if (k >= map[t].first_local_bin &&
                               k - map[t].first_local_bin < map[t].bin_count) {
                        v = plane[map[t].first_global_bin + k -
                                  map[t].first_local_bin];
                    } else {
                        continue;
                    }
                    if (isfinite(v)) {
                        col[n++] = v;
                    }
                }
                prof[k] = (n > 0) ? _sweep_median(col, n) : NAN;
            }
            for (k = 0; k < U; k++) {
                double acc = 0.0;
                int d;
                for (d = -SWEEP_FLATTEN_SMOOTH, n = 0; d <= SWEEP_FLATTEN_SMOOTH; d++) {
                    int64_t j = (int64_t)k + d;
                    if (j >= 0 && j < (int64_t)U && isfinite(prof[j])) {
                        acc += prof[j];
                        n++;
                    }
                }
                sm[k] = (n > 0) ? (float)(acc / n) : NAN;
            }
            for (k = U / 4, n = 0; k < U - U / 4; k++) {
                if (isfinite(sm[k])) {
                    col[n++] = sm[k];
                }
            }
            if (n == 0) {
                continue;
            }
            ref = _sweep_median(col, n);
            /* linear-power excess per offset: none on a kept raw LO line,
             * the unsmoothed profile near the LO, the smoothed one elsewhere */
            for (k = 0; k < U; k++) {
                int64_t d = llabs((int64_t)k - (int64_t)(U / 2));
                float v   = (d <= lo_guard) ? prof[k] : sm[k];
                if (d <= lo_line || !isfinite(v)) {
                    sm[k] = 0.0f;
                } else {
                    sm[k] = (float)(pow(10.0, v / 10.0) - pow(10.0, ref / 10.0));
                }
            }
            for (i = 0, t = 0; i < b; i++) {
                double lin, floor_lin;
                uint32_t off = i % U;
                if (map != NULL) {
                    while (t + 1 < tiles && i >= map[t + 1].first_global_bin) {
                        t++;
                    }
                    off = i - map[t].first_global_bin + map[t].first_local_bin;
                }
                if (!isfinite(plane[i]) || sm[off] == 0.0f) {
                    continue;
                }
                lin       = exp(plane[i] * SWEEP_DB_TO_LN); /* 10^(dB/10) */
                floor_lin = 0.1 * lin; /* never change a bin by more than 10 dB */
                lin -= sm[off];
                if (lin < floor_lin) {
                    lin = floor_lin;
                }
                plane[i] = (float)(10.0 * log10(lin));
            }
        }
    }
out:
    free(col);
    free(prof);
    free(sm);
}

static bool _sweep_apply_cal(struct bladerf *dev,
                             const struct bladerf_sweep_plan *plan,
                             struct bladerf_sweep_result *result,
                             uint32_t chan,
                             bladerf_channel ch,
                             uint8_t *handled)
{
    struct bladerf2_board_data *board_data = dev->board_data;
    const struct bladerf2_spur_table *t    = board_data->spur_cal;
    uint32_t b = plan->output_bin_count, i, best_rate = UINT32_MAX;
    unsigned planes = _sweep_planes(plan), p;
    int gain = 0, best_gain = -1, gain_err = 0;
    bool applied = false;

    if (t == NULL || !t->info.serial_matches || !(t->info.channel_mask & (1u << chan))) {
        return false;
    }
    for (i = 0; i < t->info.rate_count; i++) {
        if (t->info.rates_hz[i] == plan->actual_sample_rate_hz) {
            best_rate = i;
        }
    }
    if (best_rate == UINT32_MAX) {
        return false;
    }
    if (dev->board->get_gain(dev, ch, &gain) != 0) {
        return false;
    }
    for (i = 0; i < t->info.gain_count; i++) {
        int err = abs(t->info.gains_db[i] - gain);
        if (best_gain < 0 || err < gain_err) {
            best_gain = (int)i;
            gain_err  = err;
        }
    }
    if (best_gain < 0) {
        return false;
    }
    for (i = 0; i < t->n; i++) {
        const struct bladerf2_spur_entry *e = &t->e[i];
        int64_t g;
        int hw;
        float level, gate;

        if (e->chan != chan || e->rate_idx != best_rate || e->gain_idx != best_gain) {
            continue;
        }
        g = (int64_t)floor(((double)e->freq_hz - plan->output_start_freq_hz) /
                               plan->bin_width_hz + 0.5);
        if (g < 1 || g >= (int64_t)b - 1) {
            continue;
        }
        hw    = (e->width + 1) / 2;   /* the recorded extent, skirts included */
        if (hw < 1) {
            hw = 1;
        }
        level = e->level_cdb / 100.0f;
        gate  = t->info.gate_db + (float)gain_err;
        for (p = 0; p < planes; p++) {
            float *plane = result->power + ((size_t)chan * planes + p) * b;
            float m = plane[g];
            if (plane[g - 1] > m) m = plane[g - 1];
            if (plane[g + 1] > m) m = plane[g + 1];
            if (!isfinite(m)) {
                continue;
            }
            if (m <= level + gate) {
                _sweep_interpolate(plane, b, g, hw);
            } else {
                double lin = pow(10.0, plane[g] / 10.0) - pow(10.0, level / 10.0);
                if (lin > 0.0) {
                    plane[g] = (float)(10.0 * log10(lin));
                }
            }
        }
        for (int64_t d = -hw; d <= hw; d++) {
            if (g + d >= 0 && g + d < (int64_t)b) {
                handled[g + d] = 1;
            }
        }
        applied = true;
    }
    return applied;
}

/* Place one received step frame into the result planes of channel `chan` */
static int _sweep_store_frame(struct bladerf2_sweep_state *state,
                              const struct bladerf2_sweep_frame *f,
                              struct bladerf_sweep_result *result,
                              uint32_t chan)
{
    const struct bladerf_sweep_plan *plan = &state->plan;
    struct bladerf2_sweep_tile tile;
    uint32_t n   = plan->requested.fft_size;
    uint32_t m   = (plan->usable_bins - 1) / 2;
    uint32_t b   = plan->output_bin_count;
    double p_fs  = _sweep_full_scale_power(plan, state->fft_shifts, f->window);
    double scale = ldexp(1.0, bladerf2_sweep_frame_shift(f)) / (double)f->frames;
    uint32_t j;
    bool want_avg = (plan->requested.power_mask & BLADERF_SWEEP_POWER_AVG) != 0;
    bool want_max = (plan->requested.power_mask & BLADERF_SWEEP_POWER_MAX) != 0;
    float *avg_out = result->power + (size_t)chan * _sweep_planes(plan) * b;
    float *max_out = avg_out + (want_avg ? b : 0);

    if (f->step >= plan->step_count) {
        return BLADERF_ERR_UNEXPECTED;
    }
    if (state->tiles != NULL) {
        tile = state->tiles[f->step];
    } else if (bladerf2_sweep_tile(plan, f->step, &tile) != 0) {
        return BLADERF_ERR_UNEXPECTED;
    }
    if ((want_avg && f->avg_plane == NULL) || (want_max && f->max_plane == NULL)) {
        return BLADERF_ERR_UNEXPECTED;
    }

    for (j = 0; j < tile.bin_count; j++) {
        uint32_t local = tile.first_local_bin + j;        /* 0 .. usable-1 */
        uint32_t k     = (local + n - m) % n;             /* natural FFT bin */
        uint32_t g     = tile.first_global_bin + j;

        if (want_avg) {
            avg_out[g] = _sweep_to_dbfs((double)f->avg_plane[k] * scale, scale, p_fs);
        }
        if (want_max) {
            max_out[g] = _sweep_to_dbfs((double)f->max_plane[k], 1.0, p_fs);
        }
    }

    if (bladerf2_sweep_spur_filter(&plan->requested) & BLADERF_SWEEP_SPUR_LO) {
        int w = plan->requested.lo_spur_bins ? plan->requested.lo_spur_bins : 1;
        if (want_avg) {
            _sweep_remove_lo(avg_out, b, &tile, m, w);
        }
        if (want_max) {
            _sweep_remove_lo(max_out, b, &tile, m, w);
        }
    }

    return 0;
}

static int _sweep_run_locked(struct bladerf *dev,
                             struct bladerf2_sweep_state *state,
                             struct bladerf_sweep_result *result,
                             unsigned int timeout_ms)
{
    struct bladerf2_board_data *board_data = dev->board_data;
    const struct bladerf_sweep_plan *plan  = &state->plan;
    struct bladerf_sweep_stream_stats *st  = &state->stats;
    uint32_t i, status_reg, seq, late, unlocked, lo, hi;
    uint32_t steps_done = 0, steps_got = 0, flags = 0, iter = 0;
    uint32_t frames_expected = plan->step_count * state->channels;
    uint8_t engine_state = NIOS_SWEEP_STATE_IDLE;
    uint64_t t_start, t_done = 0;
    bool have_ts = false, timed_out = false;
    int status, rx_status;

    memset(state->step_seen, 0, frames_expected);
    for (i = 0; i < plan->result_value_count; i++) {
        result->power[i] = -INFINITY;
    }
    result->power_count_values = 0;
    result->completed_steps    = 0;
    result->timestamp          = 0;

    CHECK_STATUS(_sweep_reg_write(dev, NIOS_SWEEP_REG_CTRL, NIOS_SWEEP_CTRL_STOP));
    /* The static engine registers only need to be written once per plan
     * (each write is a USB round trip of ~150 us) */
    {
        uint32_t interval = _sweep_step_interval(dev, plan);
        if (!state->engine_configured || state->engine_interval != interval) {
            CHECK_STATUS(_sweep_reg_write(dev, NIOS_SWEEP_REG_MODULE, 0));
            CHECK_STATUS(_sweep_reg_write(
                dev, NIOS_SWEEP_REG_PROFILES,
                state->quick_tunes[0].nios_profile | ((uint32_t)plan->step_count << 16)));
            CHECK_STATUS(_sweep_reg_write(dev, NIOS_SWEEP_REG_INTERVAL, interval));
            CHECK_STATUS(_sweep_reg_write(dev, NIOS_SWEEP_REG_SWEEPS, 1));
            CHECK_STATUS(_sweep_reg_write(dev, NIOS_SWEEP_REG_START_LO, 0));
            CHECK_STATUS(_sweep_reg_write(dev, NIOS_SWEEP_REG_START_HI, 0));
            state->engine_configured = true;
            state->engine_interval   = interval;
        }
    }

    /* Device-side detector: whole frames per dwell, Hann window, the AVG
     * readout shift, step-triggered dwells after the settle time, FFT
     * input channel */
    {
        uint8_t frames = (plan->fft_frames_per_step > 255)
                             ? 255
                             : (uint8_t)plan->fft_frames_per_step;
        int8_t shift   = board_data->sweep_acc_shift_forced
                             ? board_data->sweep_acc_shift
                             : _sweep_auto_shift(plan, state->fft_shifts, true);
        state->run_tag = (uint8_t)((state->run_tag + 1) & 0xf);
        CHECK_STATUS(_sweep_reg_write(
            dev, NIOS_SWEEP_REG_DSP_CTRL,
            _sweep_dsp_word(frames, plan->requested.power_mask, true, shift,
                            true, _sweep_settle_frames(dev, plan), state->run_tag,
                            state->chan1, state->dual)));
    }

    if (!state->meta_written) {
        for (i = 0; i < plan->step_count; i++) {
            const struct bladerf_quick_tune *qt = &state->quick_tunes[i];
            CHECK_STATUS(_sweep_reg_write(
                dev, NIOS_SWEEP_REG_PROFILE_META,
                ((uint32_t)qt->nios_profile << 24) |
                    ((uint32_t)qt->rffe_profile << 16) |
                    ((uint32_t)qt->port << 8) | qt->spdt));
        }
        state->meta_written = true;
    }

    /* Spectrum frames arrive through the RX sample path in metadata mode
     * (the timestamp counter only runs with metadata enabled). The stream
     * stays up between sweeps; see bladerf_sweep_stop(). */
    if (!state->stream_active) {
        CHECK_STATUS(_sweep_stream_start(dev, state));
    } else if (state->needs_drain) {
        /* A previous run was cut short: frames of the stopped engine are
         * still queued in the device and host buffers, and the host-side
         * overrun that follows leaves the sync stream in an error state.
         * Restart the stream (about 30 ms) instead of draining it. */
        log_debug("%s: restarting the sample stream after an aborted run\n",
                  __FUNCTION__);
        CHECK_STATUS(_sweep_stream_stop(dev, state));
        CHECK_STATUS(_sweep_stream_start(dev, state));
    }
    bladerf2_sweep_frame_parser_reset(&state->parser);

    status = _sweep_reg_write(dev, NIOS_SWEEP_REG_CTRL,
                              NIOS_SWEEP_CTRL_START | NIOS_SWEEP_CTRL_LOCK_CHECK);
    if (status != 0) {
        return status;
    }
    t_start = _sweep_now_ms();
    status_reg = NIOS_SWEEP_STATE_RUNNING;

    /* Read frames until every step of this sweep has arrived. After the
     * engine reports completion, keep draining for a short while so the
     * last frame (which trails the LO activation by settle + dwell) gets
     * through. */
    while (steps_got < frames_expected) {
        struct bladerf_metadata meta;
        struct bladerf2_sweep_frame f;
        size_t pushed = 0;

        memset(&meta, 0, sizeof(meta));
        meta.flags = BLADERF_META_FLAG_RX_NOW;
        rx_status = dev->board->sync_rx(dev, state->rx_buf, state->rx_buf_samples,
                                        &meta, SWEEP_RX_TIMEOUT_MS);
        if (rx_status == BLADERF_ERR_TIMEOUT) {
            log_debug("%s: sync_rx timeout (steps %u/%u, engine 0x%02x)\n",
                      __FUNCTION__, steps_got, plan->step_count, engine_state);
            st->sync_timeouts++;
            meta.actual_count = 0;
        } else if (rx_status != 0) {
            /* stream broken: tear it down so the next run re-arms it */
            log_error("%s: sample stream failed: %s\n", __FUNCTION__,
                      bladerf_strerror(rx_status));
            _sweep_reg_write(dev, NIOS_SWEEP_REG_CTRL, NIOS_SWEEP_CTRL_STOP);
            _sweep_stream_stop(dev, state);
            return rx_status;
        } else {
            st->bytes_received += (uint64_t)meta.actual_count * 4;
        }

        while (pushed < meta.actual_count) {
            pushed += bladerf2_sweep_frame_parser_push(
                &state->parser, state->rx_buf + 2 * pushed,
                meta.actual_count - pushed);
            while (bladerf2_sweep_frame_parser_next(&state->parser, &f)) {
                st->frames_received++;
                if (f.flags & ((SWEEP_FRAME_FLAG_RESTARTED | SWEEP_FRAME_FLAG_TRIG_LATE) >> 24)) {
                    st->dwells_restarted++;
                    flags |= BLADERF_SWEEP_STATUS_DWELL_RESTARTED;
                }
                if (f.flags & (SWEEP_FRAME_FLAG_FFT_OVF >> 24)) {
                    st->fft_overflows++;
                    flags |= BLADERF_SWEEP_STATUS_FFT_OVERFLOW;
                }
                if (f.flags & (SWEEP_FRAME_FLAG_UNLOCKED >> 24)) {
                    flags |= BLADERF_SWEEP_STATUS_UNLOCKED;
                }
                if (f.flags & (SWEEP_FRAME_FLAG_NIOS_LATE >> 24)) {
                    flags |= BLADERF_SWEEP_STATUS_LATE;
                }
                if (!f.triggered || f.tag != state->run_tag || f.seq != 0 ||
                    f.step >= plan->step_count ||
                    (!state->dual && f.chan1 != state->chan1)) {
                    st->frames_foreign++;
                    continue;
                }
                {
                    uint32_t chan = state->dual ? (f.chan1 ? 1 : 0) : 0;
                    uint32_t slot = f.step * state->channels + chan;

                    if (state->step_seen[slot]) {
                        st->steps_duplicate++;
                        continue;
                    }
                    if (_sweep_store_frame(state, &f, result, chan) != 0) {
                        st->frames_corrupt++;
                        flags |= BLADERF_SWEEP_STATUS_CORRUPT;
                        continue;
                    }
                    state->step_seen[slot] = 1;
                }
                steps_got++;
                if (!have_ts) {
                    result->timestamp = f.timestamp;
                    have_ts = true;
                }
            }
        }

        /* Engine progress (a register round trip, so not on every buffer)
         * and exit conditions */
        if (rx_status == BLADERF_ERR_TIMEOUT || (iter++ & 15) == 0 ||
            engine_state == NIOS_SWEEP_STATE_DONE) {
            status = _sweep_reg_read(dev, NIOS_SWEEP_REG_STATUS, &status_reg);
            if (status != 0) {
                return status;
            }
            engine_state = status_reg & 0xff;
            log_debug("%s: rx %u samples, engine state %u cur %u, frames %u/%u, parser frames %llu\n",
                      __FUNCTION__, meta.actual_count, engine_state, status_reg >> 16,
                      steps_got, frames_expected, (unsigned long long)state->parser.frames);
            if (engine_state == NIOS_SWEEP_STATE_ERROR) {
                break;
            }
            if (engine_state == NIOS_SWEEP_STATE_DONE) {
                /* the device flushes the stream after the last step; allow
                 * a little while for the final frames to arrive */
                if (t_done == 0) {
                    t_done = _sweep_now_ms();
                } else if (_sweep_now_ms() - t_done > 200) {
                    break;
                }
            }
        }
        if (_sweep_now_ms() - t_start > timeout_ms) {
            timed_out = true;
            break;
        }
    }

    st->frames_corrupt += state->parser.corrupt;
    st->resyncs        += state->parser.resyncs;
    state->parser.corrupt = 0;
    state->parser.resyncs = 0;

    /* All frames may arrive before the engine has finished its final
     * step bookkeeping and stream flush; give it a moment */
    {
        uint64_t t0 = _sweep_now_ms();
        while (!timed_out && engine_state != NIOS_SWEEP_STATE_DONE &&
               engine_state != NIOS_SWEEP_STATE_ERROR &&
               _sweep_now_ms() - t0 < 100) {
            usleep(500);
            status = _sweep_reg_read(dev, NIOS_SWEEP_REG_STATUS, &status_reg);
            if (status != 0) {
                return status;
            }
            engine_state = status_reg & 0xff;
        }
    }

    status = _sweep_reg_write(dev, NIOS_SWEEP_REG_CTRL, NIOS_SWEEP_CTRL_STOP);
    if (status != 0) {
        return status;
    }
    status = _sweep_reg_read(dev, NIOS_SWEEP_REG_SEQ, &seq);
    if (status == 0) {
        status = _sweep_reg_read(dev, NIOS_SWEEP_REG_LATE, &late);
    }
    if (status == 0) {
        status = _sweep_reg_read(dev, NIOS_SWEEP_REG_UNLOCKED, &unlocked);
    }
    if (status == 0) {
        status = _sweep_reg_write(dev, NIOS_SWEEP_REG_LOG_INDEX, 0);
    }
    if (status == 0) {
        status = _sweep_reg_read(dev, NIOS_SWEEP_REG_LOG_TS_LO, &lo);
    }
    if (status == 0) {
        status = _sweep_reg_read(dev, NIOS_SWEEP_REG_LOG_TS_HI, &hi);
    }
    if (status != 0) {
        return status;
    }

    steps_done = (seq >= 1) ? plan->step_count : (status_reg >> 16);
    if (!have_ts) {
        result->timestamp = ((uint64_t)hi << 32) | lo;
    }
    if (late != 0) {
        flags |= BLADERF_SWEEP_STATUS_LATE;
    }
    if (unlocked != 0) {
        flags |= BLADERF_SWEEP_STATUS_UNLOCKED;
    }
    if (steps_got < frames_expected) {
        st->steps_missing += frames_expected - steps_got;
        flags |= BLADERF_SWEEP_STATUS_MISSING_STEPS;
        state->needs_drain = true;
    }
    if (steps_got == 0) {
        flags |= BLADERF_SWEEP_STATUS_NO_SPECTRUM;
    }

    /* a step counts as completed when every channel's frame arrived */
    {
        uint32_t complete = 0, c;
        for (i = 0; i < plan->step_count; i++) {
            for (c = 0; c < state->channels; c++) {
                if (!state->step_seen[i * state->channels + c]) {
                    break;
                }
            }
            complete += (c == state->channels);
        }
        result->completed_steps = complete;
    }
    if (steps_got > 0) {
        uint32_t filt   = bladerf2_sweep_spur_filter(&plan->requested);
        uint8_t *handled = calloc(plan->output_bin_count, 1);

        if (handled != NULL && (filt & BLADERF_SWEEP_SPUR_CAL)) {
            bool any = _sweep_apply_cal(dev, plan, result, 0, state->ch, handled);
            if (state->dual) {
                any |= _sweep_apply_cal(dev, plan, result, 1, BLADERF_CHANNEL_RX(1), handled);
            }
            if (any) {
                flags |= BLADERF_SWEEP_STATUS_SPUR_CAL_APPLIED;
            }
        }
        if (filt & BLADERF_SWEEP_SPUR_CLOCK) {
            _sweep_remove_clock_spurs(plan, result, state->channels, handled);
        }
        free(handled);
        if (!plan->requested.keep_tile_shape) {
            _sweep_flatten_tiles(plan, state->tiles, result, state->channels);
        }
    }

    result->sequence           = ++board_data->sweep_sequence;
    result->power_count_values = (steps_got > 0) ? plan->result_value_count : 0;
    result->status_flags       = flags;

    if (timed_out || engine_state == NIOS_SWEEP_STATE_RUNNING ||
        engine_state == NIOS_SWEEP_STATE_FLUSHING) {
        log_error("%s: sweep did not finish within %u ms (%u/%u steps, %u/%u frames)\n",
                  __FUNCTION__, timeout_ms, steps_done, plan->step_count, steps_got,
                  frames_expected);
        return BLADERF_ERR_TIMEOUT;
    }
    if (engine_state != NIOS_SWEEP_STATE_DONE) {
        log_error("%s: sweep engine reported error state %u\n", __FUNCTION__,
                  engine_state);
        return BLADERF_ERR_UNEXPECTED;
    }
    return 0;
}

static int _sweep_stream_start(struct bladerf *dev,
                               struct bladerf2_sweep_state *state)
{
    /* Take over the channel(s) from whatever the application had running.
     * The sync stream is a single-channel stream whatever the RFIC channel
     * layout: in the FFT mux modes only stream 0 carries data (rx.vhd). */
    CHECK_STATUS(dev->board->enable_module(dev, state->ch, false));
    if (state->dual) {
        CHECK_STATUS(dev->board->enable_module(dev, BLADERF_CHANNEL_RX(1), false));
    }
    CHECK_STATUS(dev->board->set_rx_mux(dev, BLADERF_RX_MUX_FFT));
    /* Channels are enabled before the sync interface exists: enabling a
     * channel while an X1 sync configuration is active makes the RFIC
     * layer prime the stream and reset the backend RX path, which breaks
     * the sync worker for RX(1) and for a second channel. The sample FIFO
     * path is then reset so the metadata format applies from the first
     * message. */
    CHECK_STATUS(dev->board->enable_module(dev, state->ch, true));
    if (state->dual) {
        CHECK_STATUS(dev->board->enable_module(dev, BLADERF_CHANNEL_RX(1), true));
    }
    CHECK_STATUS(dev->board->sync_config(
        dev, BLADERF_RX_X1, BLADERF_FORMAT_SC16_Q11_META, SWEEP_STREAM_BUFFERS,
        SWEEP_STREAM_BUFFER_SAMPLES, SWEEP_STREAM_TRANSFERS,
        SWEEP_STREAM_TIMEOUT_MS));
    CHECK_STATUS(dev->backend->enable_module(dev, BLADERF_RX, false));
    CHECK_STATUS(dev->backend->enable_module(dev, BLADERF_RX, true));
    state->stream_active = true;
    state->needs_drain   = false;

    /* Start the stream worker now, before the engine runs, so the USB
     * transfers are in flight when the first frames arrive (frames produced
     * before that would overflow the FPGA sample FIFO). Priming starts the
     * worker without waiting for data: a blocking read here would wait for
     * the idle detector's keepalive words (one per FFT frame, ~30 k words/s
     * at 30.72 MS/s) to fill a whole buffer, about 70 ms. The keepalive
     * words then arrive ahead of the first frame and the parser skips them. */
    {
        struct bladerf2_board_data *board_data = dev->board_data;
        int status = sync_prime_stream(&board_data->sync[BLADERF_RX], 0);
        if (status != 0) {
            _sweep_stream_stop(dev, state);
            return status;
        }
    }
    return 0;
}

/* Disable the RX channel and return the mux to baseband.
 *
 * Disabling the RX direction tears down the sync interface, whose worker
 * only notices the stop request when its next USB transfer completes. With
 * the detector idle that takes until its keepalive words (one per FFT
 * frame) fill a transfer, ~30 ms on average. So the stop is requested first
 * and the detector is then asked to flush (SWEEP_FLUSH_WORDS zero words,
 * enough to complete at least one transfer). The engine must be stopped:
 * the flush is a step trigger, which a running engine's next step would
 * override. */
static int _sweep_stream_stop(struct bladerf *dev,
                              struct bladerf2_sweep_state *state)
{
    struct bladerf2_board_data *board_data = dev->board_data;
    int status = 0, s2;

    if (!state->stream_active) {
        return 0;
    }
    state->stream_active = false;

    if (board_data->sync[BLADERF_RX].initialized) {
        sync_request_stop(&board_data->sync[BLADERF_RX]);
        /* best effort: without the flush the worker still stops on the
         * next keepalive-filled transfer */
        if (_sweep_reg_write(dev, NIOS_SWEEP_REG_CTRL, NIOS_SWEEP_CTRL_FLUSH) != 0) {
            log_debug("%s: stream flush request failed\n", __FUNCTION__);
        }
    }
    /* The second channel goes first: the sync interface is torn down by
     * the call that disables the RX direction, and until then the idle
     * detector's keepalive words (FFT input = the plan channel) must keep
     * the stream moving so that the worker stops promptly. */
    status = 0;
    if (state->dual) {
        status = dev->board->enable_module(dev, BLADERF_CHANNEL_RX(1), false);
    }
    s2 = dev->board->enable_module(dev, state->ch, false);
    if (status == 0) {
        status = s2;
    }
    s2 = dev->board->set_rx_mux(dev, BLADERF_RX_MUX_BASEBAND);
    return (status != 0) ? status : s2;
}

/* Called early in bladerf2_close(), while the RFIC is still usable: leave
 * sweep mode so the device is not left with RX enabled in FFT mux mode */
void bladerf2_sweep_close(struct bladerf *dev)
{
    struct bladerf2_board_data *board_data = dev->board_data;

    if (board_data != NULL && board_data->sweep != NULL &&
        board_data->sweep->stream_active) {
        _sweep_reg_write(dev, NIOS_SWEEP_REG_CTRL, NIOS_SWEEP_CTRL_STOP);
        _sweep_stream_stop(dev, board_data->sweep);
    }
}

int bladerf_sweep_plan_profiles(struct bladerf *dev,
                                bladerf_channel ch,
                                const struct bladerf_sweep_config *config,
                                const uint64_t *lo_hz,
                                const struct bladerf_quick_tune *quick_tunes,
                                uint32_t count,
                                struct bladerf_sweep_plan *plan)
{
    int status;
    uint32_t i;

    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_INITIALIZED);
    NULL_CHECK(config);
    NULL_CHECK(lo_hz);
    NULL_CHECK(quick_tunes);
    NULL_CHECK(plan);

    if (ch != BLADERF_CHANNEL_RX(0) && ch != BLADERF_CHANNEL_RX(1)) {
        log_error("%s: an RX channel is required\n", __FUNCTION__);
        return BLADERF_ERR_INVAL;
    }
    if (config->rx_both && ch != BLADERF_CHANNEL_RX(0)) {
        log_error("%s: rx_both sweeps are planned on RX channel 0\n", __FUNCTION__);
        return BLADERF_ERR_INVAL;
    }
    if (count == 0 || count > NUM_BBP_FASTLOCK_PROFILES) {
        return BLADERF_ERR_INVAL;
    }
    /* The Nios walks the profiles as (first + step) % 256 */
    for (i = 0; i < count; i++) {
        if (quick_tunes[i].nios_profile !=
            (quick_tunes[0].nios_profile + i) % NUM_BBP_FASTLOCK_PROFILES) {
            log_error("%s: profile numbers are not consecutive at step %u\n",
                      __FUNCTION__, i);
            return BLADERF_ERR_INVAL;
        }
    }

    CHECK_STATUS(bladerf2_sweep_validate_config(config));
    if (config->fft_size != SWEEP_FPGA_FFT_SIZE) {
        log_error("%s: the FPGA implements a %u-point FFT only\n", __FUNCTION__,
                  SWEEP_FPGA_FFT_SIZE);
        return BLADERF_ERR_UNSUPPORTED;
    }

    {
        struct bladerf2_board_data *board_data = dev->board_data;
        if (!board_data->spur_cal_loaded &&
            (bladerf2_sweep_spur_filter(config) & BLADERF_SWEEP_SPUR_CAL)) {
            bladerf2_spur_cal_load(dev);
        }
    }

    MUTEX_LOCK(&dev->lock);
    status = _sweep_plan_locked(dev, ch, config, lo_hz, quick_tunes, count, plan);
    MUTEX_UNLOCK(&dev->lock);

    return status;
}

int bladerf_sweep_stop(struct bladerf *dev)
{
    int status = 0;

    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_INITIALIZED);

    struct bladerf2_board_data *board_data = dev->board_data;

    MUTEX_LOCK(&dev->lock);
    if (board_data->sweep != NULL) {
        status = _sweep_reg_write(dev, NIOS_SWEEP_REG_CTRL, NIOS_SWEEP_CTRL_STOP);
        if (status == 0) {
            status = _sweep_stream_stop(dev, board_data->sweep);
        }
    }
    MUTEX_UNLOCK(&dev->lock);

    return status;
}

int bladerf_sweep_run(struct bladerf *dev,
                      bladerf_channel ch,
                      const struct bladerf_sweep_plan *plan,
                      struct bladerf_sweep_result *result,
                      unsigned int timeout_ms)
{
    int status = 0;

    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_INITIALIZED);
    NULL_CHECK(plan);
    NULL_CHECK(result);

    struct bladerf2_board_data *board_data = dev->board_data;

    MUTEX_LOCK(&dev->lock);

    {
        struct bladerf2_sweep_state *state = board_data->sweep;

        if (state == NULL || state->plan_id != plan->plan_id ||
            state->generation != board_data->sweep_generation ||
            state->ch != ch) {
            log_error("%s: sweep plan is stale; call bladerf_sweep_plan()\n",
                      __FUNCTION__);
            status = BLADERF_ERR_INVAL;
        } else if (result->power == NULL ||
                   result->power_capacity_values <
                       state->plan.result_value_count) {
            log_error("%s: result capacity %zu < required %zu\n", __FUNCTION__,
                      result->power_capacity_values,
                      state->plan.result_value_count);
            status = BLADERF_ERR_INVAL;
        } else {
            status = _sweep_run_locked(dev, state, result, timeout_ms);
        }
    }

    MUTEX_UNLOCK(&dev->lock);

    return status;
}

int bladerf_sweep_get_stream_stats(struct bladerf *dev,
                                   struct bladerf_sweep_stream_stats *stats)
{
    int status = 0;

    CHECK_BOARD_IS_BLADERF2(dev);
    NULL_CHECK(stats);

    struct bladerf2_board_data *board_data = dev->board_data;

    MUTEX_LOCK(&dev->lock);
    if (board_data->sweep == NULL) {
        status = BLADERF_ERR_INVAL;
    } else {
        *stats = board_data->sweep->stats;
    }
    MUTEX_UNLOCK(&dev->lock);

    return status;
}

int bladerf_sweep_set_timing_policy(struct bladerf *dev,
                                    uint32_t settle_us,
                                    uint32_t min_step_us)
{
    CHECK_BOARD_IS_BLADERF2(dev);

    struct bladerf2_board_data *board_data = dev->board_data;

    if (settle_us > 10000 || min_step_us > 100000) {
        return BLADERF_ERR_INVAL;
    }
    MUTEX_LOCK(&dev->lock);
    board_data->sweep_settle_us   = settle_us;
    board_data->sweep_min_step_us = min_step_us;
    MUTEX_UNLOCK(&dev->lock);
    return 0;
}

int bladerf_sweep_set_acc_shift(struct bladerf *dev, int acc_shift)
{
    CHECK_BOARD_IS_BLADERF2(dev);

    struct bladerf2_board_data *board_data = dev->board_data;

    if (acc_shift != BLADERF_SWEEP_ACC_SHIFT_AUTO && (acc_shift < -8 || acc_shift > 7)) {
        return BLADERF_ERR_INVAL;
    }
    MUTEX_LOCK(&dev->lock);
    board_data->sweep_acc_shift_forced = (acc_shift != BLADERF_SWEEP_ACC_SHIFT_AUTO);
    board_data->sweep_acc_shift        = (int8_t)acc_shift;
    MUTEX_UNLOCK(&dev->lock);
    return 0;
}

int bladerf_sweep_run_benchmarks(struct bladerf *dev)
{
    int status;

    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);

    MUTEX_LOCK(&dev->lock);
    status = _sweep_reg_write(dev, NIOS_SWEEP_REG_CTRL, NIOS_SWEEP_CTRL_BENCH);
    MUTEX_UNLOCK(&dev->lock);
    return status;
}

int bladerf_sweep_get_timing(struct bladerf *dev,
                             struct bladerf_sweep_timing *timing)
{
    int status;
    uint32_t load = 0, act = 0;

    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    NULL_CHECK(timing);

    MUTEX_LOCK(&dev->lock);
    status = _sweep_reg_read(dev, NIOS_SWEEP_REG_LOAD_TICKS, &load);
    if (status == 0) {
        status = _sweep_reg_read(dev, NIOS_SWEEP_REG_ACT_TICKS, &act);
    }
    for (uint32_t i = 0; status == 0 && i < 5; i++) {
        status = _sweep_reg_write(dev, NIOS_SWEEP_REG_BENCH, i);
        if (status == 0) {
            status = _sweep_reg_read(dev, NIOS_SWEEP_REG_BENCH, &timing->bench_ticks[i]);
        }
    }
    MUTEX_UNLOCK(&dev->lock);

    timing->profile_load_last_ticks = load & 0xffff;
    timing->profile_load_max_ticks  = load >> 16;
    timing->activate_last_ticks     = act & 0xffff;
    timing->activate_max_ticks      = act >> 16;
    return status;
}

int bladerf_sweep_get_step_log(struct bladerf *dev,
                               struct bladerf_sweep_step *steps,
                               size_t max_steps,
                               size_t *count)
{
    int status = 0;
    uint32_t n, i, lo, hi, info;

    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);
    NULL_CHECK(steps);
    NULL_CHECK(count);

    *count = 0;

    MUTEX_LOCK(&dev->lock);

    status = _sweep_reg_read(dev, NIOS_SWEEP_REG_LOG_COUNT, &n);
    for (i = 0; status == 0 && i < n && i < max_steps; i++) {
        status = _sweep_reg_write(dev, NIOS_SWEEP_REG_LOG_INDEX, i);
        if (status == 0) {
            status = _sweep_reg_read(dev, NIOS_SWEEP_REG_LOG_TS_LO, &lo);
        }
        if (status == 0) {
            status = _sweep_reg_read(dev, NIOS_SWEEP_REG_LOG_TS_HI, &hi);
        }
        if (status == 0) {
            status = _sweep_reg_read(dev, NIOS_SWEEP_REG_LOG_INFO, &info);
        }
        if (status == 0) {
            steps[i].timestamp  = ((uint64_t)hi << 32) | lo;
            steps[i].step       = info & 0xffff;
            steps[i].late_ticks = (info >> 16) & 0x7fff;
            steps[i].unlocked   = (info >> 31) & 1;
            *count              = i + 1;
        }
    }

    MUTEX_UNLOCK(&dev->lock);

    return status;
}

static uint32_t _sweep_dsp_word(uint8_t frames,
                                bladerf_sweep_power_mask_t mask,
                                bool window,
                                int8_t acc_shift,
                                bool triggered,
                                uint8_t settle_frames,
                                uint8_t tag,
                                bool chan1,
                                bool dual)
{
    uint32_t w = (uint32_t)frames << NIOS_SWEEP_DSP_FRAMES_SHIFT;

    if (chan1) {
        w |= NIOS_SWEEP_DSP_CHAN1;
    }
    if (dual) {
        w |= NIOS_SWEEP_DSP_DUAL;
    }

    if (window) {
        w |= NIOS_SWEEP_DSP_WINDOW;
    }
    if (mask & BLADERF_SWEEP_POWER_AVG) {
        w |= NIOS_SWEEP_DSP_AVG;
    }
    if (mask & BLADERF_SWEEP_POWER_MAX) {
        w |= NIOS_SWEEP_DSP_MAX;
    }
    if (triggered) {
        w |= NIOS_SWEEP_DSP_TRIGGERED;
    }
    w |= ((uint32_t)acc_shift & 0xf) << NIOS_SWEEP_DSP_SHIFT_SHIFT;
    w |= (uint32_t)settle_frames << NIOS_SWEEP_DSP_SETTLE_SHIFT;
    w |= ((uint32_t)tag & 0xf) << NIOS_SWEEP_DSP_TAG_SHIFT;

    return w;
}

int bladerf_sweep_dsp_config(struct bladerf *dev,
                             uint8_t frames_per_dwell,
                             bladerf_sweep_power_mask_t power_mask,
                             bool window,
                             int8_t acc_shift)
{
    int status;

    CHECK_BOARD_IS_BLADERF2(dev);
    CHECK_BOARD_STATE(STATE_FPGA_LOADED);

    if (acc_shift < -8 || acc_shift > 7 ||
        (power_mask & ~(BLADERF_SWEEP_POWER_AVG | BLADERF_SWEEP_POWER_MAX))) {
        return BLADERF_ERR_INVAL;
    }

    MUTEX_LOCK(&dev->lock);
    status = _sweep_reg_write(
        dev, NIOS_SWEEP_REG_DSP_CTRL,
        _sweep_dsp_word(frames_per_dwell, power_mask, window, acc_shift, false, 0, 0,
                        false, false));
    MUTEX_UNLOCK(&dev->lock);

    return status;
}
