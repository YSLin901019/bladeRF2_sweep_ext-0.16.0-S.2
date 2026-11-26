/*
 * Stage 6/7 hardware test: run complete sweeps through bladerf_sweep_run()
 * and report stream integrity, timing and USB bandwidth.
 *
 *   --start/--stop Hz, --rate Hz, --bw Hz (usable), --dwell-ns, --mask,
 *   --sweeps N, --timeout ms, --abort (first run with a 1 ms timeout to
 *   force an abort, then normal runs), --csv file (first sweep spectrum),
 *   --all-csv file (every sweep, one row per sweep per plane), --rx2 (plan
 *   on RX channel 1), --both (RX1 and RX2 per step), --keep-lo (no LO bin
 *   replacement), --lo-bins N (half-width of the replaced LO region),
 *   --keep-clock / --clock-bins N (sample-clock harmonic lines), --no-cal,
 *   --keep-edges (do not flatten the per-tile response)
 *   (ignore the stored spur calibration), --no-filter (all spur filters off),
 *   --shift N (force the AVG readout shift), --device STR
 *   (e.g. "*:serial=d8a5").
 */
#include <getopt.h>
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/resource.h>
#include <time.h>

#include <libbladeRF.h>

#define CHECK(_x)                                                         \
    do {                                                                  \
        status = (_x);                                                    \
        if (status != 0) {                                                \
            fprintf(stderr, "[ERROR] %s:%d %s: %s\n", __FUNCTION__,       \
                    __LINE__, #_x, bladerf_strerror(status));             \
            goto out;                                                     \
        }                                                                 \
    } while (0)

static double now_s(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

static int cmp_double(const void *a, const void *b)
{
    double x = *(const double *)a, y = *(const double *)b;
    return (x > y) - (x < y);
}

static void print_stats(const struct bladerf_sweep_stream_stats *s)
{
    printf("stream: bytes=%" PRIu64 " frames=%" PRIu64 " corrupt=%" PRIu64
           " resyncs=%" PRIu64 " missing=%" PRIu64 " dup=%" PRIu64
           " foreign=%" PRIu64 " restarted=%" PRIu64 " fft_ovf=%" PRIu64
           " timeouts=%" PRIu64 "\n",
           s->bytes_received, s->frames_received, s->frames_corrupt, s->resyncs,
           s->steps_missing, s->steps_duplicate, s->frames_foreign,
           s->dwells_restarted, s->fft_overflows, s->sync_timeouts);
}

int main(int argc, char *argv[])
{
    static struct option opts[] = {
        { "start", required_argument, NULL, 'a' },
        { "stop", required_argument, NULL, 'b' },
        { "rate", required_argument, NULL, 'r' },
        { "bw", required_argument, NULL, 'w' },
        { "dwell-ns", required_argument, NULL, 'd' },
        { "mask", required_argument, NULL, 'm' },
        { "sweeps", required_argument, NULL, 'n' },
        { "timeout", required_argument, NULL, 't' },
        { "abort", no_argument, NULL, 'A' },
        { "csv", required_argument, NULL, 'c' },
        { "all-csv", required_argument, NULL, 'C' },
        { "gain", required_argument, NULL, 'g' },
        { "verbose", no_argument, NULL, 'v' },
        { "bist", required_argument, NULL, 'B' },
        { "bist-freq", required_argument, NULL, 'F' },
        { "abort-nostop", no_argument, NULL, 'N' },
        { "settle-us", required_argument, NULL, 'S' },
        { "min-step-us", required_argument, NULL, 'M' },
        { "rx2", no_argument, NULL, '2' },
        { "both", no_argument, NULL, 'D' },
        { "keep-lo", no_argument, NULL, 'L' },
        { "lo-bins", required_argument, NULL, 'l' },
        { "keep-clock", no_argument, NULL, 'K' },
        { "clock-bins", required_argument, NULL, 'k' },
        { "no-cal", no_argument, NULL, 'Q' },
        { "keep-edges", no_argument, NULL, 'E' },
        { "no-filter", no_argument, NULL, 'Z' },
        { "shift", required_argument, NULL, 'H' },
        { "device", required_argument, NULL, 'x' },
        { NULL, 0, NULL, 0 },
    };
    struct bladerf_sweep_config cfg = {
        .start_freq_hz       = 400000000ull,
        .stop_freq_hz        = 6000000000ull,
        .sample_rate_hz      = 61440000,
        .usable_bandwidth_hz = 40000000,
        .dwell_time_ns       = 100000,
        .fft_size            = 1024,
        .power_mask          = BLADERF_SWEEP_POWER_AVG | BLADERF_SWEEP_POWER_MAX,
    };
    struct bladerf_sweep_plan plan;
    struct bladerf_sweep_result res = { 0 };
    struct bladerf_sweep_stream_stats st, st0;
    struct bladerf *dev = NULL;
    const char *csv = NULL, *all_csv = NULL;
    FILE *fa = NULL;
    unsigned sweeps = 10, timeout_ms = 2000, i, ok = 0;
    bool do_abort = false, verbose = false, abort_nostop = false;
    int bist_level = -1, bist_freq = 0;
    unsigned settle_us = 0, min_step_us = 0;
    int gain = 40, c, status = 0, shift = BLADERF_SWEEP_ACC_SHIFT_AUTO;
    bladerf_channel ch = BLADERF_CHANNEL_RX(0);
    const char *devstr = NULL;
    uint32_t filt = BLADERF_SWEEP_SPUR_ALL;
    double *lat = NULL, t_total0, t_total1, bytes0;
    struct rusage ru0, ru1;

    while ((c = getopt_long(argc, argv, "", opts, NULL)) != -1) {
        switch (c) {
            case 'a': cfg.start_freq_hz = strtoull(optarg, NULL, 0); break;
            case 'b': cfg.stop_freq_hz = strtoull(optarg, NULL, 0); break;
            case 'r': cfg.sample_rate_hz = strtoul(optarg, NULL, 0); break;
            case 'w': cfg.usable_bandwidth_hz = strtoul(optarg, NULL, 0); break;
            case 'd': cfg.dwell_time_ns = strtoull(optarg, NULL, 0); break;
            case 'm': cfg.power_mask = strtoul(optarg, NULL, 0); break;
            case 'n': sweeps = strtoul(optarg, NULL, 0); break;
            case 't': timeout_ms = strtoul(optarg, NULL, 0); break;
            case 'A': do_abort = true; break;
            case 'c': csv = optarg; break;
            case 'C': all_csv = optarg; break;
            case 'g': gain = atoi(optarg); break;
            case 'v': verbose = true; break;
            case 'B': bist_level = atoi(optarg); break;
            case 'N': do_abort = true; abort_nostop = true; break;
            case 'S': settle_us = strtoul(optarg, NULL, 0); break;
            case 'M': min_step_us = strtoul(optarg, NULL, 0); break;
            case 'F': bist_freq = atoi(optarg); break;
            case '2': ch = BLADERF_CHANNEL_RX(1); break;
            case 'D': cfg.rx_both = true; break;
            case 'L': filt &= ~BLADERF_SWEEP_SPUR_LO; break;
            case 'l': cfg.lo_spur_bins = (uint8_t)atoi(optarg); break;
            case 'K': filt &= ~BLADERF_SWEEP_SPUR_CLOCK; break;
            case 'k': cfg.clock_spur_bins = (uint8_t)atoi(optarg); break;
            case 'Q': filt &= ~BLADERF_SWEEP_SPUR_CAL; break;
            case 'E': cfg.keep_tile_shape = true; break;
            case 'Z': filt = 0; break;
            case 'H': shift = atoi(optarg); break;
            case 'x': devstr = optarg; break;
            default: return 1;
        }
    }

    cfg.spur_filter = filt ? filt : BLADERF_SWEEP_SPUR_NONE;
    bladerf_log_set_verbosity(verbose ? (getenv("SWEEP_LOG_VERBOSE") ? BLADERF_LOG_LEVEL_VERBOSE : BLADERF_LOG_LEVEL_DEBUG) : BLADERF_LOG_LEVEL_WARNING);
    CHECK(bladerf_open(&dev, devstr));
    CHECK(bladerf_set_tuning_mode(dev, BLADERF_TUNING_MODE_HOST));
    CHECK(bladerf_set_gain_mode(dev, ch, BLADERF_GAIN_MGC));
    CHECK(bladerf_set_gain(dev, ch, gain));
    if (cfg.rx_both) {
        CHECK(bladerf_set_gain_mode(dev, BLADERF_CHANNEL_RX(1), BLADERF_GAIN_MGC));
        CHECK(bladerf_set_gain(dev, BLADERF_CHANNEL_RX(1), gain));
    }
    if (shift != BLADERF_SWEEP_ACC_SHIFT_AUTO) {
        CHECK(bladerf_sweep_set_acc_shift(dev, shift));
        printf("AVG readout shift forced to %d\n", shift);
    }

    if (settle_us || min_step_us) {
        CHECK(bladerf_sweep_set_timing_policy(dev, settle_us, min_step_us));
        printf("timing policy: settle %u us, min step %u us (0 = default)\n",
               settle_us, min_step_us);
    }

    if (bist_level >= 0) {
        /* AD9361 BIST tone injected into the RX data path at
         * (bist_freq + 1) * Fs / 32, level 0/-6/-12/-18 dBFS (no-OS
         * ad9361_bist_tone(): REG_BIST_CONFIG 0x3F4) */
        uint8_t reg = 0x01 | 0x02 | (2 << 2) | (((bist_level / 6) & 3) << 4) |
                      ((bist_freq & 3) << 6);   /* enable, tone (not PRBS), RX injection */
        CHECK(bladerf_set_rfic_register(dev, 0x3F6, 0));
        CHECK(bladerf_set_rfic_register(dev, 0x3F4, reg));
        printf("bist: tone at %.3f MHz, -%d dBFS (reg 0x3F4 = 0x%02x)\n",
               (bist_freq + 1) * cfg.sample_rate_hz / 32.0 / 1e6, bist_level, reg);
    }

    {
        double t0 = now_s();
        CHECK(bladerf_sweep_plan(dev, ch, &cfg, &plan));
        printf("plan: %u steps, bin %.1f Hz, usable %u bins, %u frames/step, "
               "%u output bins, %u channel(s), %zu values, dwell %" PRIu64
               " ns, spur filter%s%s%s%s (%.2f s to plan)\n",
               plan.step_count, plan.bin_width_hz, plan.usable_bins,
               plan.fft_frames_per_step, plan.output_bin_count, plan.channel_count,
               plan.result_value_count, plan.actual_dwell_time_ns,
               (filt & BLADERF_SWEEP_SPUR_LO) ? " LO" : "",
               (filt & BLADERF_SWEEP_SPUR_CLOCK) ? " CLOCK" : "",
               (filt & BLADERF_SWEEP_SPUR_CAL) ? " CAL" : "", filt ? "" : " none",
               now_s() - t0);
    }

    memset(&res, 0, sizeof(res));
    res.power                 = malloc(plan.result_buffer_bytes);
    res.power_capacity_values = plan.result_value_count;
    lat                       = calloc(sweeps, sizeof(double));
    if (res.power == NULL || lat == NULL) {
        status = BLADERF_ERR_MEM;
        goto out;
    }

    if (do_abort) {
        /* Force a timeout in the middle of a sweep, then make sure the
         * next sweep is clean */
        status = bladerf_sweep_run(dev, ch, &plan, &res, 1);
        printf("abort test: run(timeout=1ms) -> %d (%s), steps=%u flags=0x%x\n",
               status, bladerf_strerror(status), res.completed_steps, res.status_flags);
        CHECK(bladerf_sweep_get_stream_stats(dev, &st));
        print_stats(&st);
        if (!abort_nostop) {
            double t0 = now_s();
            status = bladerf_sweep_stop(dev);
            printf("abort test: stop -> %d (%s) in %.1f ms\n", status,
                   bladerf_strerror(status), (now_s() - t0) * 1e3);
        }
        status = 0;
    }

    if (all_csv) {
        fa = fopen(all_csv, "w");
    }

    CHECK(bladerf_sweep_get_stream_stats(dev, &st0));
    bytes0   = (double)st0.bytes_received;
    getrusage(RUSAGE_SELF, &ru0);
    t_total0 = now_s();
    for (i = 0; i < sweeps; i++) {
        double t0 = now_s();
        int s = bladerf_sweep_run(dev, ch, &plan, &res, timeout_ms);
        lat[i] = now_s() - t0;
        if (s != 0) {
            printf("sweep %u: error %d (%s) steps=%u flags=0x%x\n", i, s,
                   bladerf_strerror(s), res.completed_steps, res.status_flags);
            continue;
        }
        if ((res.status_flags & ~BLADERF_SWEEP_STATUS_SPUR_CAL_APPLIED) == 0) {
            ok++;
        }
        if (i < 3 || (res.status_flags & ~BLADERF_SWEEP_STATUS_SPUR_CAL_APPLIED) != 0) {
            size_t k, nfin = 0;
            double mn = 1e9, mx = -1e9, sum = 0;
            for (k = 0; k < res.power_count_values; k++) {
                if (isfinite(res.power[k])) {
                    nfin++;
                    sum += res.power[k];
                    if (res.power[k] < mn) mn = res.power[k];
                    if (res.power[k] > mx) mx = res.power[k];
                }
            }
            printf("sweep %u: seq=%" PRIu64 " ts=%" PRIu64 " steps=%u flags=0x%x "
                   "values=%zu finite=%zu min=%.1f mean=%.1f max=%.1f dBFS/bin %.1f ms\n",
                   i, res.sequence, res.timestamp, res.completed_steps, res.status_flags,
                   res.power_count_values, nfin, mn, nfin ? sum / nfin : 0.0, mx,
                   lat[i] * 1e3);
        }
        if (i == 0 && csv) {
            FILE *f = fopen(csv, "w");
            if (f) {
                size_t k;
                unsigned pl, chn;
                unsigned planes = ((cfg.power_mask & 1) ? 1 : 0) + ((cfg.power_mask & 2) ? 1 : 0);
                fprintf(f, "freq_hz");
                for (chn = 0; chn < plan.channel_count; chn++) {
                    const char *sfx = (plan.channel_count > 1) ? (chn ? "_rx2" : "_rx1") : "";
                    if (cfg.power_mask & 1) fprintf(f, ",avg_dbfs%s", sfx);
                    if (cfg.power_mask & 2) fprintf(f, ",max_dbfs%s", sfx);
                }
                fprintf(f, "\n");
                for (k = 0; k < plan.output_bin_count; k++) {
                    fprintf(f, "%.1f", plan.output_start_freq_hz + k * plan.bin_width_hz);
                    for (pl = 0; pl < planes * plan.channel_count; pl++) {
                        fprintf(f, ",%.2f", res.power[pl * plan.output_bin_count + k]);
                    }
                    fprintf(f, "\n");
                }
                fclose(f);
            }
        }
        if (fa) {
            size_t k;
            fprintf(fa, "%u,%u,%u", i, res.status_flags, res.completed_steps);
            for (k = 0; k < res.power_count_values; k++) {
                fprintf(fa, ",%.2f", res.power[k]);
            }
            fprintf(fa, "\n");
        }
    }
    t_total1 = now_s();
    getrusage(RUSAGE_SELF, &ru1);

    {
        double t0 = now_s();
        CHECK(bladerf_sweep_stop(dev));
        printf("stop: %.1f ms\n", (now_s() - t0) * 1e3);
    }
    CHECK(bladerf_sweep_get_stream_stats(dev, &st));
    print_stats(&st);
    {
        double el = t_total1 - t_total0;
        double mb = ((double)st.bytes_received - bytes0) / 1e6;
        double cpu = (ru1.ru_utime.tv_sec - ru0.ru_utime.tv_sec) +
                     (ru1.ru_utime.tv_usec - ru0.ru_utime.tv_usec) * 1e-6 +
                     (ru1.ru_stime.tv_sec - ru0.ru_stime.tv_sec) +
                     (ru1.ru_stime.tv_usec - ru0.ru_stime.tv_usec) * 1e-6;
        unsigned i95 = (sweeps * 95) / 100 >= sweeps ? sweeps - 1 : (sweeps * 95) / 100;
        unsigned i99 = (sweeps * 99) / 100 >= sweeps ? sweeps - 1 : (sweeps * 99) / 100;
        qsort(lat, sweeps, sizeof(double), cmp_double);
        printf("summary: %u/%u sweeps clean, %.2f sweeps/s, latency p50 %.1f ms "
               "p95 %.1f ms p99 %.1f ms max %.1f ms, USB %.2f MB/s (%.1f MB in %.2f s), "
               "raw IQ would be %.1f MB/s, host CPU %.1f%% of one core\n",
               ok, sweeps, sweeps / el, lat[sweeps / 2] * 1e3, lat[i95] * 1e3,
               lat[i99] * 1e3, lat[sweeps - 1] * 1e3, mb / el, mb, el,
               cfg.sample_rate_hz * 4 / 1e6, 100.0 * cpu / el);
        {
            struct bladerf_sweep_timing tm;
            bladerf_sweep_run_benchmarks(dev);
            if (bladerf_sweep_get_timing(dev, &tm) == 0) {
                double k = 1e6 / cfg.sample_rate_hz;
                printf("nios: profile load last/max %.1f/%.1f us, deadline->LO active last/max %.1f/%.1f us\n",
                       tm.profile_load_last_ticks * k, tm.profile_load_max_ticks * k,
                       tm.activate_last_ticks * k, tm.activate_max_ticks * k);
                printf("nios bench (us each): arbiter lock+unlock %.2f, 1-byte write %.2f, "
                       "4-byte write %.2f, timestamp read %.2f, 1-byte read %.2f\n",
                       tm.bench_ticks[0] * k / 100, tm.bench_ticks[1] * k / 100,
                       tm.bench_ticks[2] * k / 100, tm.bench_ticks[3] * k / 100,
                       tm.bench_ticks[4] * k / 100);
            }
        }
    }

out:
    if (dev && bist_level >= 0) {
        bladerf_set_rfic_register(dev, 0x3F4, 0);
    }
    if (fa) {
        fclose(fa);
    }
    free(lat);
    free(res.power);
    if (dev) {
        bladerf_close(dev);
    }
    printf("exit: %d (%s)\n", status, status ? bladerf_strerror(status) : "ok");
    return status ? 1 : 0;
}
