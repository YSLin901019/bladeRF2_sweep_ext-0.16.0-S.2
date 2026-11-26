/*
 * Stage 1 feasibility measurements for bladeRF2 Quick Tune / Fastlock across
 * a ~400 MHz - 6 GHz sweep plan. RX only; no TX is enabled.
 *
 * Output files are written to the directory given by --out.
 */
#include <errno.h>
#include <getopt.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include <libbladeRF.h>
#include <bladeRF2.h>

#define CH BLADERF_CHANNEL_RX(0)

#define REG_RFPLL_DIVIDERS 0x005
#define REG_RX_VCO_LOCK 0x247
#define REG_RX_FAST_LOCK_SETUP 0x25a
#define VCO_LOCK_BIT (1 << 1)

#define SYNC_BUF_SAMPLES 16384
#define SYNC_NUM_BUFS 32
#define SYNC_NUM_XFERS 16
#define SYNC_TIMEOUT_MS 3500

#define SPEC_SAMPLES 16384
#define MAX_RETUNE_QUEUE 16

#define CHECK(_x)                                                         \
    do {                                                                  \
        status = (_x);                                                    \
        if (status != 0) {                                                \
            fprintf(stderr, "[ERROR] %s:%d %s: %s\n", __FUNCTION__,       \
                    __LINE__, #_x, bladerf_strerror(status));             \
            goto out;                                                     \
        }                                                                 \
    } while (0)

struct opts {
    uint64_t start_hz;
    uint64_t stop_hz;
    uint32_t fs_hz;
    uint32_t bw_hz;
    uint32_t fft;
    int gain_db;
    bladerf_tuning_mode tmode;
    const char *out;
    unsigned lat_sweeps;
    unsigned rel_sweeps;
    unsigned nios_sweeps;
    bool spec;
    unsigned sched_batches;
    bool exhaust;
    bool probe;
    bool fix;
    bool fix_lazy;
    unsigned burn;
    uint32_t sched_us[16];
    unsigned n_sched_us;
};

struct lo {
    uint64_t hz;
    struct bladerf_quick_tune qt;
    uint8_t div_normal;
    uint8_t lock_normal;
    uint64_t get_hz;
};


#define REG_ENSM_CONFIG_2 0x015
#define REG_RX_PFD_CONFIG 0x230
#define REG_RX_FORCE_ALC 0x236
#define REG_RX_FORCE_VCO_TUNE_1 0x238
#define RX_SYNTH_READY_MASK (1 << 1)
#define BYPASS_LD_SYNTH (1 << 0)
#define FORCE_ALC_ENABLE (1 << 7)
#define FORCE_VCO_TUNE (1 << 0)
#define RX_FAST_LOCK_MODE_ENABLE (1 << 0)

static int modify_reg(struct bladerf *dev, uint16_t addr, uint8_t mask,
                      bool set)
{
    int status;
    uint8_t v;
    status = bladerf_get_rfic_register(dev, addr, &v);
    if (status != 0) {
        return status;
    }
    v = set ? (v | mask) : (v & ~mask);
    return bladerf_set_rfic_register(dev, addr, v);
}

/* Same sequence as no-OS ad9361_fastlock_prepare(un-prepare), issued over
 * raw SPI because a Nios recall never updates the driver's bookkeeping. */
static int exit_fastlock_rx(struct bladerf *dev, bool *was_in)
{
    int status;
    uint8_t setup;

    status = bladerf_get_rfic_register(dev, REG_RX_FAST_LOCK_SETUP, &setup);
    if (status != 0) {
        return status;
    }
    *was_in = (setup & RX_FAST_LOCK_MODE_ENABLE) != 0;
    if (!*was_in) {
        return 0;
    }
    CHECK(bladerf_set_rfic_register(dev, REG_RX_FAST_LOCK_SETUP, 0));
    CHECK(modify_reg(dev, REG_RX_FORCE_ALC, FORCE_ALC_ENABLE, true));
    CHECK(modify_reg(dev, REG_RX_FORCE_VCO_TUNE_1, FORCE_VCO_TUNE, true));
    CHECK(modify_reg(dev, REG_RX_FORCE_ALC, FORCE_ALC_ENABLE, false));
    CHECK(modify_reg(dev, REG_RX_FORCE_VCO_TUNE_1, FORCE_VCO_TUNE, false));
    CHECK(modify_reg(dev, REG_RX_PFD_CONFIG, BYPASS_LD_SYNTH, false));
    CHECK(modify_reg(dev, REG_ENSM_CONFIG_2, RX_SYNTH_READY_MASK, false));
out:
    return status;
}

static int quick_now(struct bladerf *dev, const struct opts *o,
                     struct bladerf_quick_tune *qt)
{
    int status;
    bool was_in;
    status = bladerf_schedule_retune(dev, CH, BLADERF_RETUNE_NOW, 0, qt);
    if (status != 0 || !o->fix) {
        return status;
    }
    return exit_fastlock_rx(dev, &was_in);
}

static int normal_tune(struct bladerf *dev, const struct opts *o,
                       bladerf_frequency hz)
{
    int status;
    bool was_in = false;
    if (o->fix_lazy) {
        status = exit_fastlock_rx(dev, &was_in);
        if (status != 0) {
            return status;
        }
    }
    return bladerf_set_frequency(dev, CH, hz);
}

static double now_us(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC_RAW, &t);
    return t.tv_sec * 1e6 + t.tv_nsec / 1e3;
}

static FILE *open_out(const struct opts *o, const char *name)
{
    char path[512];
    FILE *f;
    snprintf(path, sizeof(path), "%s/%s", o->out, name);
    f = fopen(path, "w");
    if (f == NULL) {
        perror(path);
    }
    return f;
}

/* Sweep LO plan per bladeRF2_sweep_ext.md sec. 18/19, exact integer math. */
static unsigned make_plan(const struct opts *o, uint64_t **los_out)
{
    uint64_t fs = o->fs_hz, n = o->fft;
    uint64_t u_raw = ((uint64_t)o->bw_hz * n) / fs;
    uint64_t u     = (u_raw % 2) ? u_raw : u_raw - 1;
    uint64_t m     = (u - 1) / 2;
    uint64_t b     = ((o->stop_hz - o->start_hz) * n) / fs + 1;
    uint64_t steps = (b + u - 1) / u;
    uint64_t *los  = calloc(steps, sizeof(*los));
    uint64_t i;

    for (i = 0; i < steps; i++) {
        uint64_t g = (i == steps - 1 && b >= u) ? b - u : i * u;
        los[i] = (o->start_hz * n + (g + m) * fs + n / 2) / n;
    }

    printf("Plan: bin=%.3f Hz U=%" PRIu64 " M=%" PRIu64 " B=%" PRIu64
           " steps=%" PRIu64 " first_lo=%" PRIu64 " last_lo=%" PRIu64 "\n",
           (double)fs / n, u, m, b, steps, los[0], los[steps - 1]);

    *los_out = los;
    return (unsigned)steps;
}

static int read_reg(struct bladerf *dev, uint16_t addr, uint8_t *v)
{
    return bladerf_get_rfic_register(dev, addr, v);
}

/* Read `count` contiguous samples starting at timestamp `ts`. */
static int capture_at(struct bladerf *dev, int16_t *buf, unsigned count,
                      uint64_t ts, unsigned *overruns)
{
    int status = 0;
    unsigned done = 0;
    struct bladerf_metadata meta;

    while (done < count) {
        unsigned chunk = count - done;
        if (chunk > SYNC_BUF_SAMPLES) {
            chunk = SYNC_BUF_SAMPLES;
        }
        memset(&meta, 0, sizeof(meta));
        meta.timestamp = ts + done;
        status = bladerf_sync_rx(dev, buf + 2 * done, chunk, &meta,
                                 SYNC_TIMEOUT_MS);
        if (status != 0) {
            return status;
        }
        if (meta.status & BLADERF_META_STATUS_OVERRUN) {
            (*overruns)++;
        }
        if (meta.actual_count != chunk) {
            (*overruns)++;
        }
        done += chunk;
    }
    return 0;
}

/* Capture at now + delay_samples, retrying if the stream raced past it. */
static int capture_after(struct bladerf *dev, const struct opts *o,
                         int16_t *buf, unsigned count, uint64_t delay_samples,
                         unsigned *overruns)
{
    int status = 0;
    int tries;
    uint64_t ts;

    for (tries = 0; tries < 5; tries++) {
        status = bladerf_get_timestamp(dev, BLADERF_RX, &ts);
        if (status != 0) {
            return status;
        }
        status = capture_at(dev, buf, count, ts + delay_samples, overruns);
        if (status != BLADERF_ERR_TIME_PAST) {
            return status;
        }
        delay_samples += o->fs_hz / 100;
    }
    return status;
}

static int write_iq(const struct opts *o, const char *name, const int16_t *buf,
                    unsigned count)
{
    char path[512];
    FILE *f;
    snprintf(path, sizeof(path), "%s/%s", o->out, name);
    f = fopen(path, "wb");
    if (f == NULL) {
        perror(path);
        return BLADERF_ERR_IO;
    }
    fwrite(buf, sizeof(int16_t), 2 * (size_t)count, f);
    fclose(f);
    return 0;
}

static int phase_profiles(struct bladerf *dev, const struct opts *o,
                          struct lo *los, unsigned n)
{
    int status = 0;
    unsigned i;
    FILE *f = open_out(o, "profiles.csv");
    double t0, t1, t2, total0 = now_us();

    if (f == NULL) {
        return BLADERF_ERR_IO;
    }
    fprintf(f, "idx,lo_hz,set_freq_us,get_qt_us,nios_profile,rffe_profile,"
               "port,spdt,get_freq_hz,reg005,lock247,gain_db\n");

    for (i = 0; i < n; i++) {
        uint8_t div = 0, lock = 0;
        int gain = 0;

        t0 = now_us();
        status = bladerf_set_frequency(dev, CH, los[i].hz);
        t1 = now_us();
        if (status != 0) {
            fprintf(stderr, "set_frequency(%" PRIu64 ") failed: %s\n",
                    los[i].hz, bladerf_strerror(status));
            goto out;
        }
        status = bladerf_get_quick_tune(dev, CH, &los[i].qt);
        t2 = now_us();
        if (status != 0) {
            fprintf(stderr, "get_quick_tune(%" PRIu64 ") failed: %s\n",
                    los[i].hz, bladerf_strerror(status));
            goto out;
        }
        CHECK(bladerf_get_frequency(dev, CH, &los[i].get_hz));
        CHECK(read_reg(dev, REG_RFPLL_DIVIDERS, &div));
        CHECK(read_reg(dev, REG_RX_VCO_LOCK, &lock));
        CHECK(bladerf_get_gain(dev, CH, &gain));
        los[i].div_normal  = div;
        los[i].lock_normal = (lock & VCO_LOCK_BIT) ? 1 : 0;

        fprintf(f,
                "%u,%" PRIu64 ",%.1f,%.1f,%u,%u,0x%02x,0x%02x,%" PRIu64
                ",0x%02x,%u,%d\n",
                i, los[i].hz, t1 - t0, t2 - t1, los[i].qt.nios_profile,
                los[i].qt.rffe_profile, los[i].qt.port, los[i].qt.spdt,
                los[i].get_hz, div, los[i].lock_normal, gain);
    }
    printf("Profiles: created %u in %.1f ms\n", n, (now_us() - total0) / 1e3);

out:
    fclose(f);
    return status;
}

static int phase_latency(struct bladerf *dev, const struct opts *o,
                         struct lo *los, unsigned n)
{
    int status = 0;
    unsigned s, i;
    double t0, t1;
    FILE *f = open_out(o, "latency.csv");

    if (f == NULL) {
        return BLADERF_ERR_IO;
    }
    fprintf(f, "method,sweep,idx,lo_hz,us\n");

    for (s = 0; s < o->lat_sweeps; s++) {
        for (i = 0; i < n; i++) {
            t0 = now_us();
            CHECK(quick_now(dev, o, &los[i].qt));
            t1 = now_us();
            fprintf(f, "quick_now,%u,%u,%" PRIu64 ",%.1f\n", s, i, los[i].hz,
                    t1 - t0);
        }
    }

    for (s = 0; s < o->lat_sweeps; s++) {
        for (i = 0; i < n; i++) {
            t0 = now_us();
            CHECK(normal_tune(dev, o, los[i].hz));
            t1 = now_us();
            fprintf(f, "set_frequency,%u,%u,%" PRIu64 ",%.1f\n", s, i,
                    los[i].hz, t1 - t0);
        }
    }

    /* Reg read round trip, to separate USB control cost from retune cost */
    for (i = 0; i < n; i++) {
        uint8_t v;
        t0 = now_us();
        CHECK(read_reg(dev, REG_RX_VCO_LOCK, &v));
        t1 = now_us();
        fprintf(f, "reg_read,0,%u,0,%.1f\n", i, t1 - t0);
    }

out:
    fclose(f);
    return status;
}

static int phase_nios_duration(struct bladerf *dev, const struct opts *o,
                               struct lo *los, unsigned n)
{
    int status = 0;
    unsigned s, i;

    /* The Nios reports the retune duration in RX timestamp ticks; it is only
     * emitted through the libbladeRF verbose log. */
    bladerf_log_set_verbosity(BLADERF_LOG_LEVEL_VERBOSE);
    for (s = 0; s < o->nios_sweeps; s++) {
        for (i = 0; i < n; i++) {
            fprintf(stderr, "NIOSDUR idx=%u lo=%" PRIu64 "\n", i, los[i].hz);
            status = bladerf_schedule_retune(dev, CH, BLADERF_RETUNE_NOW, 0,
                                             &los[i].qt);
            if (status != 0) {
                break;
            }
        }
    }
    bladerf_log_set_verbosity(BLADERF_LOG_LEVEL_WARNING);
    return status;
}

static int phase_reliability(struct bladerf *dev, const struct opts *o,
                             struct lo *los, unsigned n)
{
    int status = 0;
    unsigned s, i;
    unsigned long retunes = 0, unlocked = 0, late_lock = 0, errors = 0;
    unsigned long div_mismatch = 0;
    unsigned *unlock_per_lo = calloc(n, sizeof(unsigned));
    unsigned *div_mm_per_lo = calloc(n, sizeof(unsigned));
    FILE *f  = open_out(o, "reliability.csv");
    FILE *fd = open_out(o, "reliability_detail.csv");
    double t0 = now_us(), ts;

    if (f == NULL || fd == NULL || unlock_per_lo == NULL ||
        div_mm_per_lo == NULL) {
        status = BLADERF_ERR_MEM;
        goto out;
    }
    fprintf(fd, "sweep,idx,lo_hz,reg005,reg005_normal,lock_first\n");

    for (s = 0; s < o->rel_sweeps; s++) {
        ts = now_us();
        for (i = 0; i < n; i++) {
            uint8_t lock = 0, div = 0;

            status = quick_now(dev, o, &los[i].qt);
            retunes++;
            if (status != 0) {
                errors++;
                fprintf(stderr, "retune error sweep=%u idx=%u: %s\n", s, i,
                        bladerf_strerror(status));
                continue;
            }

            status = read_reg(dev, REG_RX_VCO_LOCK, &lock);
            if (status != 0) {
                errors++;
                continue;
            }
            if (!(lock & VCO_LOCK_BIT)) {
                usleep(1000);
                read_reg(dev, REG_RX_VCO_LOCK, &lock);
                if (lock & VCO_LOCK_BIT) {
                    late_lock++;
                } else {
                    unlocked++;
                    unlock_per_lo[i]++;
                }
            }

            if (s == 0 || s == o->rel_sweeps - 1) {
                read_reg(dev, REG_RFPLL_DIVIDERS, &div);
                if ((div & 0x0f) != (los[i].div_normal & 0x0f)) {
                    div_mismatch++;
                    div_mm_per_lo[i]++;
                }
                fprintf(fd, "%u,%u,%" PRIu64 ",0x%02x,0x%02x,%u\n", s, i,
                        los[i].hz, div, los[i].div_normal,
                        (lock & VCO_LOCK_BIT) ? 1 : 0);
            }
        }
        if ((s + 1) % 100 == 0) {
            printf("Reliability: %u/%u sweeps, last sweep %.1f ms, "
                   "unlocked=%lu late=%lu errors=%lu\n",
                   s + 1, o->rel_sweeps, (now_us() - ts) / 1e3, unlocked,
                   late_lock, errors);
            fflush(stdout);
        }
    }

    fprintf(f, "sweeps,retunes,errors,unlocked,late_lock,div_mismatch,"
               "elapsed_s\n");
    fprintf(f, "%u,%lu,%lu,%lu,%lu,%lu,%.2f\n", o->rel_sweeps, retunes, errors,
            unlocked, late_lock, div_mismatch, (now_us() - t0) / 1e6);
    fprintf(f, "\nidx,lo_hz,unlock_count,div_mismatch_count\n");
    for (i = 0; i < n; i++) {
        fprintf(f, "%u,%" PRIu64 ",%u,%u\n", i, los[i].hz, unlock_per_lo[i],
                div_mm_per_lo[i]);
    }
    printf("Reliability: retunes=%lu errors=%lu unlocked=%lu late_lock=%lu "
           "div_mismatch=%lu\n",
           retunes, errors, unlocked, late_lock, div_mismatch);
    status = (errors == 0) ? 0 : BLADERF_ERR_UNEXPECTED;

out:
    if (f) fclose(f);
    if (fd) fclose(fd);
    free(unlock_per_lo);
    free(div_mm_per_lo);
    return status;
}

/* For each LO capture after a normal tune and after a quick tune arriving
 * from the farthest LO, so the analysis can compare the two spectra. */
static int phase_spectrum(struct bladerf *dev, const struct opts *o,
                          struct lo *los, unsigned n, const char *prefix,
                          bool with_quick, unsigned stride)
{
    int status = 0;
    unsigned i, overruns = 0;
    char name[64];
    int16_t *buf = malloc(2 * SPEC_SAMPLES * sizeof(int16_t));
    uint64_t settle = o->fs_hz / 100;
    FILE *f;

    snprintf(name, sizeof(name), "%s.csv", prefix);
    f = open_out(o, name);
    if (buf == NULL || f == NULL) {
        status = BLADERF_ERR_MEM;
        goto out;
    }
    fprintf(f, "idx,lo_hz,get_freq_hz,lock,reg005,overruns\n");

    for (i = 0; i < n; i += stride) {
        uint8_t lock = 0, div = 0;
        bladerf_frequency gf = 0;

        if (with_quick) {
            unsigned far = (i < n / 2) ? n - 1 : 0;
            CHECK(quick_now(dev, o, &los[far].qt));
            CHECK(quick_now(dev, o, &los[i].qt));
        } else {
            CHECK(normal_tune(dev, o, los[i].hz));
            CHECK(bladerf_get_frequency(dev, CH, &gf));
        }
        CHECK(read_reg(dev, REG_RX_VCO_LOCK, &lock));
        CHECK(read_reg(dev, REG_RFPLL_DIVIDERS, &div));
        CHECK(capture_after(dev, o, buf, SPEC_SAMPLES, settle, &overruns));

        snprintf(name, sizeof(name), "%s_%03u.bin", prefix, i);
        CHECK(write_iq(o, name, buf, SPEC_SAMPLES));
        fprintf(f, "%u,%" PRIu64 ",%" PRIu64 ",%u,0x%02x,%u\n", i, los[i].hz,
                gf, (lock & VCO_LOCK_BIT) ? 1 : 0, div, overruns);
    }

out:
    if (f) fclose(f);
    free(buf);
    return status;
}

/* Timestamp-scheduled retunes, captured contiguously so the analysis can
 * find the actual retune instant and the post-retune transient. */
static int phase_sched(struct bladerf *dev, const struct opts *o,
                       struct lo *los, unsigned n)
{
    int status = 0;
    const uint32_t *intervals_us = o->sched_us;
    unsigned n_intervals = o->n_sched_us;
    unsigned iv, b, k, overruns = 0;
    int16_t *buf = NULL;
    FILE *f = open_out(o, "sched.csv");
    char name[64];

    if (f == NULL) {
        return BLADERF_ERR_IO;
    }
    fprintf(f, "file,pattern,interval_samples,batch,k,sched_ts,capture_ts,"
               "from_idx,to_idx,from_hz,to_hz,sched_status,overruns\n");

    for (iv = 0; iv < n_intervals; iv++) {
        uint64_t d = (uint64_t)o->fs_hz * intervals_us[iv] / 1000000;
        unsigned count = (unsigned)(d * (MAX_RETUNE_QUEUE + 2));
        int pattern;

        free(buf);
        buf = malloc(2 * (size_t)count * sizeof(int16_t));
        if (buf == NULL) {
            status = BLADERF_ERR_MEM;
            goto out;
        }

        /* pattern 0: alternate first/last LO; pattern 1: sweep order;
         * pattern 2: interleave low/high LOs so every hop needs a profile
         * load and produces a detectable DC step. */
        for (pattern = 0; pattern < 3; pattern++) {
            for (b = 0; b < o->sched_batches; b++) {
                uint64_t ts0, cap_ts;
                unsigned seq[MAX_RETUNE_QUEUE + 1];
                int sst[MAX_RETUNE_QUEUE];

                for (k = 0; k <= MAX_RETUNE_QUEUE; k++) {
                    if (pattern == 0) {
                        seq[k] = (k % 2) ? 0 : n - 1;
                    } else if (pattern == 1) {
                        seq[k] = (b * MAX_RETUNE_QUEUE + k) % n;
                    } else {
                        unsigned m = (b * MAX_RETUNE_QUEUE + k) % n;
                        seq[k] = (m % 2) ? n - 1 - m / 2 : m / 2;
                    }
                }

                CHECK(bladerf_cancel_scheduled_retunes(dev, CH));
                CHECK(bladerf_schedule_retune(dev, CH, BLADERF_RETUNE_NOW, 0,
                                              &los[seq[0]].qt));

                CHECK(bladerf_get_timestamp(dev, BLADERF_RX, &ts0));
                ts0 += o->fs_hz / 20;
                for (k = 0; k < MAX_RETUNE_QUEUE; k++) {
                    sst[k] = bladerf_schedule_retune(dev, CH, ts0 + k * d, 0,
                                                     &los[seq[k + 1]].qt);
                }

                cap_ts = ts0 - d;
                overruns = 0;
                status = capture_at(dev, buf, count, cap_ts, &overruns);
                if (status != 0) {
                    fprintf(stderr, "sched capture failed: %s\n",
                            bladerf_strerror(status));
                    goto out;
                }

                snprintf(name, sizeof(name), "sched_p%d_%uus_b%u.bin", pattern,
                         intervals_us[iv], b);
                CHECK(write_iq(o, name, buf, count));

                for (k = 0; k < MAX_RETUNE_QUEUE; k++) {
                    fprintf(f,
                            "%s,%d,%" PRIu64 ",%u,%u,%" PRIu64 ",%" PRIu64
                            ",%u,%u,%" PRIu64 ",%" PRIu64 ",%d,%u\n",
                            name, pattern, d, b, k, ts0 + k * d, cap_ts,
                            seq[k], seq[k + 1], los[seq[k]].hz,
                            los[seq[k + 1]].hz, sst[k], overruns);
                }
            }
        }
        printf("Sched: interval %u us done\n", intervals_us[iv]);
        fflush(stdout);
    }

out:
    fclose(f);
    free(buf);
    return status;
}

static int phase_exhaust(struct bladerf *dev, const struct opts *o)
{
    int status = 0;
    unsigned i;
    struct bladerf_quick_tune qt;
    FILE *f = open_out(o, "exhaust.csv");

    if (f == NULL) {
        return BLADERF_ERR_IO;
    }
    CHECK(bladerf_set_frequency(dev, CH, 1000000000));
    for (i = 0; i < 300; i++) {
        status = bladerf_get_quick_tune(dev, CH, &qt);
        if (status != 0) {
            break;
        }
    }
    fprintf(f, "profiles_created,first_failure_status\n%u,%d (%s)\n", i,
            status, status ? bladerf_strerror(status) : "none");
    printf("Exhaust: %u profiles created before failure: %s\n", i,
           status ? bladerf_strerror(status) : "none");
    status = 0;

out:
    fclose(f);
    return status;
}



static int probe_step(struct bladerf *dev, const struct opts *o, FILE *f,
                      const char *tag, bladerf_frequency f_expect)
{
    int status = 0;
    unsigned overruns = 0;
    uint8_t fl = 0, lock = 0, div = 0;
    bladerf_frequency gf = 0;
    char name[64];
    int16_t *buf = malloc(2 * SPEC_SAMPLES * sizeof(int16_t));

    if (buf == NULL) {
        return BLADERF_ERR_MEM;
    }
    CHECK(read_reg(dev, REG_RX_FAST_LOCK_SETUP, &fl));
    CHECK(read_reg(dev, REG_RX_VCO_LOCK, &lock));
    CHECK(read_reg(dev, REG_RFPLL_DIVIDERS, &div));
    if (bladerf_get_frequency(dev, CH, &gf) != 0) {
        gf = 0;
    }
    CHECK(capture_after(dev, o, buf, SPEC_SAMPLES, o->fs_hz / 100, &overruns));
    snprintf(name, sizeof(name), "probe_%s.bin", tag);
    CHECK(write_iq(o, name, buf, SPEC_SAMPLES));
    fprintf(f, "%s,%" PRIu64 ",%" PRIu64 ",0x%02x,%u,0x%02x,%u\n", tag,
            f_expect, gf, fl, (lock & VCO_LOCK_BIT) ? 1 : 0, div, overruns);
    printf("probe %-22s expect=%" PRIu64 " get=%" PRIu64
           " 0x25a=0x%02x lock=%u 0x005=0x%02x\n",
           tag, f_expect, gf, fl, (lock & VCO_LOCK_BIT) ? 1 : 0, div);

out:
    free(buf);
    return status;
}

/* Normal tuning before/after Fastlock recall, to check whether the RFIC is
 * left in Fastlock mode by a Nios-side recall. */
static int phase_probe(struct bladerf *dev, const struct opts *o)
{
    int status = 0;
    const bladerf_frequency f0 = 499720000, f1 = 3252820000ULL;
    struct bladerf_quick_tune q0, q1;
    FILE *f = open_out(o, "probe.csv");

    if (f == NULL) {
        return BLADERF_ERR_IO;
    }
    fprintf(f, "step,expect_hz,get_freq_hz,reg25a,lock,reg005,overruns\n");

    CHECK(normal_tune(dev, o, f1));
    CHECK(probe_step(dev, o, f, "1_normal_f1", f1));
    CHECK(normal_tune(dev, o, f0));
    CHECK(probe_step(dev, o, f, "2_normal_f0", f0));
    CHECK(bladerf_get_quick_tune(dev, CH, &q0));
    CHECK(normal_tune(dev, o, f1));
    CHECK(bladerf_get_quick_tune(dev, CH, &q1));
    CHECK(normal_tune(dev, o, f0));
    CHECK(probe_step(dev, o, f, "3_normal_f0_after_qt", f0));
    CHECK(quick_now(dev, o, &q1));
    CHECK(probe_step(dev, o, f, "4_quick_f1", f1));
    CHECK(quick_now(dev, o, &q0));
    CHECK(probe_step(dev, o, f, "5_quick_f0", f0));
    CHECK(normal_tune(dev, o, f1));
    CHECK(probe_step(dev, o, f, "6_normal_f1_after_recall", f1));
    CHECK(normal_tune(dev, o, f0));
    CHECK(probe_step(dev, o, f, "7_normal_f0_after_recall", f0));
    CHECK(normal_tune(dev, o, f1));
    CHECK(probe_step(dev, o, f, "8_normal_f1_again", f1));
    CHECK(quick_now(dev, o, &q1));
    CHECK(probe_step(dev, o, f, "9_quick_f1", f1));
    CHECK(normal_tune(dev, o, f0));
    CHECK(probe_step(dev, o, f, "10_normal_f0_after_recall_f1", f0));

out:
    fclose(f);
    return status;
}

static void usage(const char *argv0)
{
    printf("Usage: %s [options]\n"
           "  --out <dir>          Output directory (required)\n"
           "  --tuning <host|fpga> Tuning mode (default fpga)\n"
           "  --start/--stop <Hz>  Sweep range (default 400e6..6e9)\n"
           "  --fs <Hz>            Sample rate (default 61440000)\n"
           "  --bw <Hz>            Usable bandwidth (default 40000000)\n"
           "  --fft <N>            FFT size (default 1024)\n"
           "  --gain <dB>          Manual RX gain (default 30)\n"
           "  --lat <sweeps>       Latency sweeps (default 0)\n"
           "  --nios <sweeps>      Nios-reported retune duration sweeps\n"
           "  --rel <sweeps>       Reliability sweeps (default 0)\n"
           "  --spec               Spectrum normal-vs-quick captures\n"
           "  --sched <batches>    Timestamp-scheduled retune batches\n"
           "  --sched-us <a,b,..>  Scheduled retune intervals in us\n"
           "  --exhaust            Only test Nios profile exhaustion\n"
           "  --probe              Only test normal tuning after recall\n"
           "  --fix                Exit AD9361 fastlock after each RETUNE_NOW\n"
           "  --fix-lazy           Exit AD9361 fastlock only before set_frequency\n"
           "  --burn <n>           Allocate n throwaway profiles before the plan\n",
           argv0);
}

int main(int argc, char *argv[])
{
    static struct option long_opts[] = {
        { "out", required_argument, NULL, 'o' },
        { "tuning", required_argument, NULL, 't' },
        { "start", required_argument, NULL, 'a' },
        { "stop", required_argument, NULL, 'b' },
        { "fs", required_argument, NULL, 's' },
        { "bw", required_argument, NULL, 'w' },
        { "fft", required_argument, NULL, 'n' },
        { "gain", required_argument, NULL, 'g' },
        { "lat", required_argument, NULL, 'l' },
        { "nios", required_argument, NULL, 'N' },
        { "rel", required_argument, NULL, 'r' },
        { "spec", no_argument, NULL, 'S' },
        { "sched", required_argument, NULL, 'c' },
        { "exhaust", no_argument, NULL, 'x' },
        { "probe", no_argument, NULL, 'p' },
        { "fix", no_argument, NULL, 'F' },
        { "fix-lazy", no_argument, NULL, 'L' },
        { "burn", required_argument, NULL, 'B' },
        { "sched-us", required_argument, NULL, 'u' },
        { "help", no_argument, NULL, 'h' },
        { NULL, 0, NULL, 0 },
    };
    struct opts o = {
        .start_hz = 400000000, .stop_hz = 6000000000ULL, .fs_hz = 61440000,
        .bw_hz = 40000000, .fft = 1024, .gain_db = 30,
        .tmode = BLADERF_TUNING_MODE_FPGA,
        .sched_us = { 2000, 1000, 500, 200, 100 }, .n_sched_us = 5,
    };
    struct bladerf *dev = NULL;
    struct lo *los = NULL;
    uint64_t *plan = NULL;
    unsigned n = 0, i;
    int status = 0, c;
    bladerf_sample_rate actual_fs;
    bladerf_bandwidth actual_bw;
    bladerf_tuning_mode tm;

    while ((c = getopt_long(argc, argv, "h", long_opts, NULL)) != -1) {
        switch (c) {
            case 'o': o.out = optarg; break;
            case 't':
                o.tmode = strcmp(optarg, "host") == 0
                              ? BLADERF_TUNING_MODE_HOST
                              : BLADERF_TUNING_MODE_FPGA;
                break;
            case 'a': o.start_hz = strtoull(optarg, NULL, 0); break;
            case 'b': o.stop_hz = strtoull(optarg, NULL, 0); break;
            case 's': o.fs_hz = strtoul(optarg, NULL, 0); break;
            case 'w': o.bw_hz = strtoul(optarg, NULL, 0); break;
            case 'n': o.fft = strtoul(optarg, NULL, 0); break;
            case 'g': o.gain_db = atoi(optarg); break;
            case 'l': o.lat_sweeps = strtoul(optarg, NULL, 0); break;
            case 'N': o.nios_sweeps = strtoul(optarg, NULL, 0); break;
            case 'r': o.rel_sweeps = strtoul(optarg, NULL, 0); break;
            case 'S': o.spec = true; break;
            case 'c': o.sched_batches = strtoul(optarg, NULL, 0); break;
            case 'x': o.exhaust = true; break;
            case 'p': o.probe = true; break;
            case 'F': o.fix = true; break;
            case 'L': o.fix_lazy = true; break;
            case 'B': o.burn = strtoul(optarg, NULL, 0); break;
            case 'u': {
                char *tok = strtok(optarg, ",");
                o.n_sched_us = 0;
                while (tok != NULL && o.n_sched_us < 16) {
                    o.sched_us[o.n_sched_us++] = strtoul(tok, NULL, 0);
                    tok = strtok(NULL, ",");
                }
                break;
            }
            default: usage(argv[0]); return 1;
        }
    }
    if (o.out == NULL) {
        usage(argv[0]);
        return 1;
    }
    mkdir(o.out, 0755);

    bladerf_log_set_verbosity(BLADERF_LOG_LEVEL_WARNING);
    CHECK(bladerf_open(&dev, getenv("SWEEP_DEVICE")));
    /* FPGA v0.16.0 rejects sample-rate changes in FPGA tuning mode with the
     * pinned libbladeRF, so configure in host mode before switching. */
    CHECK(bladerf_set_tuning_mode(dev, BLADERF_TUNING_MODE_HOST));
    CHECK(bladerf_set_sample_rate(dev, CH, o.fs_hz, &actual_fs));
    CHECK(bladerf_set_bandwidth(dev, CH, 56000000, &actual_bw));
    CHECK(bladerf_set_tuning_mode(dev, o.tmode));
    CHECK(bladerf_get_tuning_mode(dev, &tm));
    /* Switching tuning mode re-initializes the RFIC; use what is really set */
    CHECK(bladerf_get_sample_rate(dev, CH, &actual_fs));
    CHECK(bladerf_get_bandwidth(dev, CH, &actual_bw));
    if (actual_fs != o.fs_hz) {
        printf("WARNING: sample rate is %u after tuning mode switch, "
               "requested %u; using actual\n", actual_fs, o.fs_hz);
        o.fs_hz = actual_fs;
    }
    printf("Config: tuning=%s fs=%u bw=%u gain=%d\n",
           tm == BLADERF_TUNING_MODE_FPGA ? "fpga" : "host", actual_fs,
           actual_bw, o.gain_db);

    if (o.exhaust) {
        status = phase_exhaust(dev, &o);
        goto out;
    }

    n   = make_plan(&o, &plan);
    los = calloc(n, sizeof(*los));
    if (los == NULL) {
        status = BLADERF_ERR_MEM;
        goto out;
    }
    for (i = 0; i < n; i++) {
        los[i].hz = plan[i];
    }

    CHECK(bladerf_sync_config(dev, BLADERF_RX_X1, BLADERF_FORMAT_SC16_Q11_META,
                              SYNC_NUM_BUFS, SYNC_BUF_SAMPLES, SYNC_NUM_XFERS,
                              SYNC_TIMEOUT_MS));
    CHECK(bladerf_enable_module(dev, CH, true));

    /* bladerf2 only applies RX gain while the channel is enabled */
    CHECK(bladerf_set_gain_mode(dev, CH, BLADERF_GAIN_MGC));
    CHECK(bladerf_set_gain(dev, CH, o.gain_db));
    {
        int g = 0;
        CHECK(bladerf_get_gain(dev, CH, &g));
        printf("Gain: readback %d dB\n", g);
    }

    if (o.probe) {
        status = phase_probe(dev, &o);
        goto out;
    }

    for (i = 0; i < o.burn; i++) {
        struct bladerf_quick_tune tmp;
        CHECK(bladerf_set_frequency(dev, CH, 1000000000));
        CHECK(bladerf_get_quick_tune(dev, CH, &tmp));
    }
    if (o.burn) {
        printf("Burned %u profiles before plan\n", o.burn);
    }

    CHECK(phase_profiles(dev, &o, los, n));
    if (o.spec) {
        CHECK(phase_spectrum(dev, &o, los, n, "spec_ref", false, 1));
        CHECK(phase_spectrum(dev, &o, los, n, "spec_qt", true, 1));
    }
    if (o.lat_sweeps) {
        CHECK(phase_latency(dev, &o, los, n));
    }
    if (o.nios_sweeps) {
        CHECK(phase_nios_duration(dev, &o, los, n));
    }
    if (o.rel_sweeps) {
        CHECK(phase_reliability(dev, &o, los, n));
    }
    if (o.sched_batches) {
        CHECK(phase_sched(dev, &o, los, n));
    }
    if (o.spec) {
        CHECK(phase_spectrum(dev, &o, los, n, "spec_post", false, 10));
    }

out:
    if (dev) {
        bladerf_enable_module(dev, CH, false);
        bladerf_close(dev);
    }
    free(los);
    free(plan);
    printf("Exit status: %d (%s)\n", status,
           status ? bladerf_strerror(status) : "ok");
    return status ? 1 : 0;
}
