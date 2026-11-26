/*
 * Stage 3 hardware test: autonomous (Nios-driven) fast lock sweep through
 * bladerf_sweep_plan() / bladerf_sweep_run(), with an IQ capture of one
 * sweep for off-line verification of step timing and LO identity.
 */
#include <getopt.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include <pthread.h>

#include <libbladeRF.h>

#define CH BLADERF_CHANNEL_RX(0)
#define BUF_SAMPLES 16384
#define TIMEOUT_MS 5000

#define CHECK(_x)                                                         \
    do {                                                                  \
        status = (_x);                                                    \
        if (status != 0) {                                                \
            fprintf(stderr, "[ERROR] %s:%d %s: %s\n", __FUNCTION__,       \
                    __LINE__, #_x, bladerf_strerror(status));             \
            goto out;                                                     \
        }                                                                 \
    } while (0)

static double now_us(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC_RAW, &t);
    return t.tv_sec * 1e6 + t.tv_nsec / 1e3;
}

static int capture_at(struct bladerf *dev, int16_t *buf, unsigned count,
                      uint64_t ts, unsigned *overruns)
{
    int status;
    unsigned done = 0;
    struct bladerf_metadata meta;

    while (done < count) {
        unsigned chunk = count - done > BUF_SAMPLES ? BUF_SAMPLES : count - done;
        memset(&meta, 0, sizeof(meta));
        meta.timestamp = ts + done;
        status = bladerf_sync_rx(dev, buf + 2 * done, chunk, &meta, TIMEOUT_MS);
        if (status != 0) {
            return status;
        }
        if ((meta.status & BLADERF_META_STATUS_OVERRUN) || meta.actual_count != chunk) {
            (*overruns)++;
        }
        done += chunk;
    }
    return 0;
}


struct capture_job {
    struct bladerf *dev;
    int16_t *buf;
    unsigned count;
    uint64_t ts;
    unsigned overruns;
    int status;
    volatile bool started;
};

/* Read the first chunk at the requested timestamp, flag that the stream is
 * running, then read the rest. */
static void *capture_thread(void *arg)
{
    struct capture_job *j = arg;
    unsigned first = j->count < BUF_SAMPLES ? j->count : BUF_SAMPLES;

    j->status = capture_at(j->dev, j->buf, first, j->ts, &j->overruns);
    j->started = true;
    if (j->status == 0 && j->count > first) {
        j->status = capture_at(j->dev, j->buf + 2 * first, j->count - first,
                               j->ts + first, &j->overruns);
    }
    return NULL;
}

static int write_iq(const char *dir, const char *name, const int16_t *buf,
                    unsigned count)
{
    char path[512];
    FILE *f;
    snprintf(path, sizeof(path), "%s/%s", dir, name);
    f = fopen(path, "wb");
    if (!f) {
        perror(path);
        return BLADERF_ERR_IO;
    }
    fwrite(buf, sizeof(int16_t), 2 * (size_t)count, f);
    fclose(f);
    return 0;
}

int main(int argc, char *argv[])
{
    static struct option opts[] = {
        { "out", required_argument, NULL, 'o' },
        { "sweeps", required_argument, NULL, 'n' },
        { "gain", required_argument, NULL, 'g' },
        { "stop", required_argument, NULL, 'b' },
        { "dwell", required_argument, NULL, 'w' },
        { "capture", no_argument, NULL, 'c' },
        { "help", no_argument, NULL, 'h' },
        { NULL, 0, NULL, 0 },
    };
    const char *out = "results/hop";
    unsigned sweeps = 10, i, overruns = 0;
    int gain = 50, c, status = 0;
    bool capture = false;
    struct bladerf *dev = NULL;
    struct bladerf_sweep_config cfg;
    struct bladerf_sweep_plan plan;
    struct bladerf_sweep_result res;
    float *power = NULL;
    int16_t *iq = NULL;
    FILE *f = NULL;
    double t0, t1, tmin = 1e12, tmax = 0, tsum = 0;
    unsigned fails = 0, late = 0, unlocked = 0;
    bladerf_frequency freq;

    memset(&cfg, 0, sizeof(cfg));
    cfg.start_freq_hz       = 400000000;
    cfg.stop_freq_hz        = 6000000000ULL;
    cfg.sample_rate_hz      = 61440000;
    cfg.usable_bandwidth_hz = 40000000;
    cfg.dwell_time_ns       = 100000;
    cfg.fft_size            = 1024;
    cfg.power_mask          = BLADERF_SWEEP_POWER_AVG | BLADERF_SWEEP_POWER_MAX;

    while ((c = getopt_long(argc, argv, "h", opts, NULL)) != -1) {
        switch (c) {
            case 'o': out = optarg; break;
            case 'n': sweeps = strtoul(optarg, NULL, 0); break;
            case 'g': gain = atoi(optarg); break;
            case 'b': cfg.stop_freq_hz = strtoull(optarg, NULL, 0); break;
            case 'w': cfg.dwell_time_ns = strtoull(optarg, NULL, 0); break;
            case 'c': capture = true; break;
            default:
                printf("Usage: %s [--out dir] [--sweeps n] [--gain dB] "
                       "[--stop Hz] [--dwell ns] [--capture]\n", argv[0]);
                return 1;
        }
    }
    mkdir(out, 0755);

    bladerf_log_set_verbosity(BLADERF_LOG_LEVEL_WARNING);
    CHECK(bladerf_open(&dev, getenv("SWEEP_DEVICE")));
    CHECK(bladerf_set_tuning_mode(dev, BLADERF_TUNING_MODE_HOST));

    CHECK(bladerf_sync_config(dev, BLADERF_RX_X1, BLADERF_FORMAT_SC16_Q11_META,
                              64, BUF_SAMPLES, 32, TIMEOUT_MS));

    t0 = now_us();
    CHECK(bladerf_sweep_plan(dev, CH, &cfg, &plan));
    t1 = now_us();
    printf("plan: %u steps, U=%u, B=%u, interval dwell=%" PRIu64
           " ns, planned in %.0f ms\n",
           plan.step_count, plan.usable_bins, plan.output_bin_count,
           plan.actual_dwell_time_ns, (t1 - t0) / 1e3);

    CHECK(bladerf_enable_module(dev, CH, true));
    CHECK(bladerf_set_gain_mode(dev, CH, BLADERF_GAIN_MGC));
    CHECK(bladerf_set_gain(dev, CH, gain));

    power = malloc(plan.result_buffer_bytes);
    if (power == NULL) {
        status = BLADERF_ERR_MEM;
        goto out;
    }
    memset(&res, 0, sizeof(res));
    res.power                 = power;
    res.power_capacity_values = plan.result_value_count;

    /* Stop/restart: a tiny timeout must stop the engine cleanly */
    status = bladerf_sweep_run(dev, CH, &plan, &res, 1);
    printf("run(timeout=1ms): %s, completed_steps=%u\n",
           bladerf_strerror(status), res.completed_steps);
    if (status != BLADERF_ERR_TIMEOUT && status != 0) {
        goto out;
    }
    CHECK(bladerf_set_frequency(dev, CH, 915000000));
    CHECK(bladerf_get_frequency(dev, CH, &freq));
    printf("normal tune after aborted sweep: %" PRIu64 " Hz\n", freq);

    {
        char path[512];
        snprintf(path, sizeof(path), "%s/sweeps.csv", out);
        f = fopen(path, "w");
        if (f == NULL) {
            status = BLADERF_ERR_IO;
            goto out;
        }
        fprintf(f, "i,status,sequence,timestamp,completed_steps,flags,host_ms\n");
    }

    for (i = 0; i < sweeps; i++) {
        t0     = now_us();
        status = bladerf_sweep_run(dev, CH, &plan, &res, 10000);
        t1     = now_us();
        fprintf(f, "%u,%d,%" PRIu64 ",%" PRIu64 ",%u,0x%x,%.2f\n", i, status,
                res.sequence, res.timestamp, res.completed_steps,
                res.status_flags, (t1 - t0) / 1e3);
        if (status != 0 || res.completed_steps != plan.step_count) {
            fails++;
            fprintf(stderr, "sweep %u: %s, %u steps\n", i,
                    bladerf_strerror(status), res.completed_steps);
            status = 0;
            continue;
        }
        if (res.status_flags & BLADERF_SWEEP_STATUS_LATE) late++;
        if (res.status_flags & BLADERF_SWEEP_STATUS_UNLOCKED) unlocked++;
        tsum += t1 - t0;
        if (t1 - t0 < tmin) tmin = t1 - t0;
        if (t1 - t0 > tmax) tmax = t1 - t0;
        if ((i + 1) % 100 == 0) {
            printf("%u/%u sweeps, fails=%u late=%u unlocked=%u avg %.1f ms\n",
                   i + 1, sweeps, fails, late, unlocked,
                   tsum / (i + 1 - fails) / 1e3);
            fflush(stdout);
        }
    }
    {
        struct bladerf_sweep_timing tm;
        if (bladerf_sweep_get_timing(dev, &tm) == 0) {
            printf("nios timing: profile load last/max %u/%u ticks, "
                   "deadline->active last/max %u/%u ticks (%.1f/%.1f us, %.1f/%.1f us at %.2f MS/s)\n",
                   tm.profile_load_last_ticks, tm.profile_load_max_ticks,
                   tm.activate_last_ticks, tm.activate_max_ticks,
                   tm.profile_load_last_ticks * 1e6 / cfg.sample_rate_hz,
                   tm.profile_load_max_ticks * 1e6 / cfg.sample_rate_hz,
                   tm.activate_last_ticks * 1e6 / cfg.sample_rate_hz,
                   tm.activate_max_ticks * 1e6 / cfg.sample_rate_hz,
                   cfg.sample_rate_hz / 1e6);
        }
    }
    printf("sweeps=%u fails=%u late=%u unlocked=%u host time min/avg/max "
           "%.1f/%.1f/%.1f ms\n",
           sweeps, fails, late, unlocked, tmin / 1e3,
           tsum / (sweeps - fails) / 1e3, tmax / 1e3);

    if (capture) {
        /* Capture one whole sweep: start the sweep, then read samples from
         * just before its first step. The engine starts ~2000 ticks after
         * the START command, so begin the capture at the current time. */
        uint64_t ts_now, interval, total;
        interval = plan.samples_per_step +
                   (uint64_t)plan.actual_sample_rate_hz * 500 / 1000000;
        if (interval < (uint64_t)plan.actual_sample_rate_hz * 12 / 10000) {
            interval = (uint64_t)plan.actual_sample_rate_hz * 12 / 10000;
        }
        total = interval * (plan.step_count + 2) * 13 / 10;
        iq    = malloc(2 * total * sizeof(int16_t));
        if (iq == NULL) {
            status = BLADERF_ERR_MEM;
            goto out;
        }
        {
            struct capture_job job;
            pthread_t thr;

            CHECK(bladerf_get_timestamp(dev, BLADERF_RX, &ts_now));
            ts_now += plan.actual_sample_rate_hz / 100;
            job.started  = false;
            job.dev      = dev;
            job.buf      = iq;
            job.count    = (unsigned)total;
            job.ts       = ts_now;
            job.overruns = 0;
            job.status   = 0;
            if (pthread_create(&thr, NULL, capture_thread, &job) != 0) {
                status = BLADERF_ERR_UNEXPECTED;
                goto out;
            }
            while (!job.started) {
                usleep(200);
            }
            status = bladerf_sweep_run(dev, CH, &plan, &res, 10000);
            pthread_join(thr, NULL);
            overruns = job.overruns;
            printf("capture sweep: %s, first step ts=%" PRIu64
                   " (capture from %" PRIu64 "), steps=%u flags=0x%x, "
                   "capture status=%s\n",
                   bladerf_strerror(status), res.timestamp, ts_now,
                   res.completed_steps, res.status_flags,
                   bladerf_strerror(job.status));
            if (job.status != 0) {
                status = job.status;
                goto out;
            }
        }
        CHECK(write_iq(out, "hop_capture.bin", iq, (unsigned)total));
        {
            char path[512];
            FILE *m;
            snprintf(path, sizeof(path), "%s/hop_capture.txt", out);
            m = fopen(path, "w");
            if (m) {
                fprintf(m, "capture_ts=%" PRIu64 "\nfirst_step_ts=%" PRIu64
                           "\ninterval=%" PRIu64 "\nsteps=%u\nfs=%u\n"
                           "overruns=%u\nstart_hz=%" PRIu64 "\nusable_bins=%u\n"
                           "fft=%u\n",
                        ts_now, res.timestamp, interval, plan.step_count,
                        plan.actual_sample_rate_hz, overruns,
                        cfg.start_freq_hz, plan.usable_bins, cfg.fft_size);
                fclose(m);
            }
        }
        printf("captured %" PRIu64 " samples, overruns=%u\n", total, overruns);
        {
            struct bladerf_sweep_step steps[256];
            size_t n = 0, k;
            char path[512];
            FILE *sf;
            CHECK(bladerf_sweep_get_step_log(dev, steps, 256, &n));
            snprintf(path, sizeof(path), "%s/steps.csv", out);
            sf = fopen(path, "w");
            if (sf) {
                fprintf(sf, "step,timestamp,late_ticks,unlocked\n");
                for (k = 0; k < n; k++) {
                    fprintf(sf, "%u,%" PRIu64 ",%u,%u\n", steps[k].step,
                            steps[k].timestamp, steps[k].late_ticks,
                            steps[k].unlocked);
                }
                fclose(sf);
            }
            printf("step log: %zu entries\n", n);
        }
    }

    /* Transition back to normal tuning */
    CHECK(bladerf_set_frequency(dev, CH, 915000000));
    CHECK(bladerf_get_frequency(dev, CH, &freq));
    printf("normal tune after sweeps: %" PRIu64 " Hz\n", freq);

out:
    if (f) fclose(f);
    free(iq);
    free(power);
    if (dev) {
        bladerf_enable_module(dev, CH, false);
        bladerf_close(dev);
    }
    printf("exit: %d (%s)\n", status, status ? bladerf_strerror(status) : "ok");
    return status ? 1 : (fails ? 2 : 0);
}
