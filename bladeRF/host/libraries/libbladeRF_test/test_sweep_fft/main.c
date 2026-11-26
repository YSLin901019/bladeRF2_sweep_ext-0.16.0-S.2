/*
 * Stage 4 hardware test: capture frames produced by the FPGA streaming FFT
 * (BLADERF_RX_MUX_FFT / BLADERF_RX_MUX_FFT_COUNTER) with metadata
 * timestamps and store them for off-line comparison against a host FFT.
 */
#include <getopt.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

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

static bool plain_mode = false;

/* Plain (non-metadata) streams start filling at module enable, so whatever
 * was produced while the gain was still being programmed sits in the first
 * buffers. Read and drop more than one full set of stream buffers. */
static int discard(struct bladerf *dev, unsigned count)
{
    int status = 0;
    int16_t *buf = malloc(2 * (size_t)BUF_SAMPLES * sizeof(int16_t));
    unsigned done = 0;

    if (buf == NULL) {
        return BLADERF_ERR_MEM;
    }
    while (done < count && status == 0) {
        unsigned chunk = count - done > BUF_SAMPLES ? BUF_SAMPLES : count - done;
        status = bladerf_sync_rx(dev, buf, chunk, NULL, TIMEOUT_MS);
        done += chunk;
    }
    free(buf);
    return status;
}

static int capture(struct bladerf *dev, const char *path, unsigned count,
                   uint64_t *first_ts, unsigned *overruns)
{
    int status = 0;
    int16_t *buf = malloc(2 * (size_t)count * sizeof(int16_t));
    unsigned done = 0;
    struct bladerf_metadata meta;
    FILE *f = NULL;
    uint64_t now;

    if (buf == NULL) {
        return BLADERF_ERR_MEM;
    }
    *overruns = 0;
    /* Start a little in the future so stale buffered samples are skipped.
     * Detector output is sparse, so it is read as a plain stream instead. */
    if (plain_mode) {
        *first_ts = 0;
        while (done < count) {
            unsigned chunk = count - done > BUF_SAMPLES ? BUF_SAMPLES : count - done;
            status = bladerf_sync_rx(dev, buf + 2 * done, chunk, NULL, TIMEOUT_MS);
            if (status != 0) {
                goto out;
            }
            done += chunk;
        }
        goto write;
    }
    status = bladerf_get_timestamp(dev, BLADERF_RX, &now);
    if (status != 0) {
        goto out;
    }
    *first_ts = now + 1000000;
    while (done < count) {
        unsigned chunk = count - done > BUF_SAMPLES ? BUF_SAMPLES : count - done;
        memset(&meta, 0, sizeof(meta));
        meta.timestamp = *first_ts + done;
        status = bladerf_sync_rx(dev, buf + 2 * done, chunk, &meta, TIMEOUT_MS);
        if (status != 0) {
            goto out;
        }
        if ((meta.status & BLADERF_META_STATUS_OVERRUN) || meta.actual_count != chunk) {
            (*overruns)++;
        }
        done += chunk;
    }
write:
    f = fopen(path, "wb");
    if (f == NULL) {
        status = BLADERF_ERR_IO;
        goto out;
    }
    fwrite(buf, sizeof(int16_t), 2 * (size_t)count, f);
    fclose(f);
out:
    free(buf);
    return status;
}

int main(int argc, char *argv[])
{
    static struct option opts[] = {
        { "out", required_argument, NULL, 'o' },
        { "frames", required_argument, NULL, 'n' },
        { "freq", required_argument, NULL, 'f' },
        { "gain", required_argument, NULL, 'g' },
        { "rate", required_argument, NULL, 'r' },
        { "dwell-frames", required_argument, NULL, 'F' },
        { "mask", required_argument, NULL, 'm' },
        { "window", no_argument, NULL, 'w' },
        { "shift", required_argument, NULL, 's' },
        { "plain-all", no_argument, NULL, 'P' },
        { NULL, 0, NULL, 0 },
    };
    bool plain_all = false;
    unsigned dwell_frames = 0, mask = 3, shift = 0;
    bool window = false;
    const char *out = "results/fft";
    unsigned frames = 64, overruns = 0;
    uint64_t freq = 915000000, ts_fft = 0, ts_cnt = 0, ts_iq = 0, ts_cnt_raw = 0;
    int gain = 50, c, status = 0;
    unsigned rate = 61440000;
    struct bladerf *dev = NULL;
    char path[512];
    FILE *m;

    while ((c = getopt_long(argc, argv, "", opts, NULL)) != -1) {
        switch (c) {
            case 'o': out = optarg; break;
            case 'n': frames = strtoul(optarg, NULL, 0); break;
            case 'f': freq = strtoull(optarg, NULL, 0); break;
            case 'g': gain = atoi(optarg); break;
            case 'r': rate = strtoul(optarg, NULL, 0); break;
            case 'F': dwell_frames = strtoul(optarg, NULL, 0); break;
            case 'm': mask = strtoul(optarg, NULL, 0); break;
            case 'w': window = true; break;
            case 's': shift = strtoul(optarg, NULL, 0); break;
            case 'P': plain_all = true; break;
            default: return 1;
        }
    }
    mkdir(out, 0755);

    bladerf_log_set_verbosity(BLADERF_LOG_LEVEL_WARNING);
    CHECK(bladerf_open(&dev, getenv("SWEEP_DEVICE")));
    CHECK(bladerf_set_tuning_mode(dev, BLADERF_TUNING_MODE_HOST));
    CHECK(bladerf_set_sample_rate(dev, CH, rate, NULL));
    CHECK(bladerf_set_bandwidth(dev, CH, 56000000, NULL));
    CHECK(bladerf_set_frequency(dev, CH, freq));
    CHECK(bladerf_sweep_dsp_config(dev, (uint8_t)dwell_frames,
                                   (bladerf_sweep_power_mask_t)mask, window,
                                   (uint8_t)shift));
    printf("dsp: frames=%u mask=%u window=%d shift=%u\n", dwell_frames, mask,
           window, shift);

    /* 1. FFT of the deterministic 12-bit counter */
    plain_mode = dwell_frames > 0 || plain_all;
    CHECK(bladerf_set_rx_mux(dev, BLADERF_RX_MUX_FFT_COUNTER));
    CHECK(bladerf_sync_config(dev, BLADERF_RX_X1,
                              plain_mode ? BLADERF_FORMAT_SC16_Q11
                                         : BLADERF_FORMAT_SC16_Q11_META,
                              64, BUF_SAMPLES, 32, TIMEOUT_MS));
    CHECK(bladerf_enable_module(dev, CH, true));
    snprintf(path, sizeof(path), "%s/fft_counter.bin", out);
    CHECK(capture(dev, path, frames * 1024 * (dwell_frames ? 2 : 1) + 4096, &ts_cnt, &overruns));
    printf("fft_counter: first ts=%" PRIu64 " overruns=%u\n", ts_cnt, overruns);
    CHECK(bladerf_enable_module(dev, CH, false));

    /* 2. Raw counter stream, for the reference sequence/phase */
    plain_mode = false;
    CHECK(bladerf_set_rx_mux(dev, BLADERF_RX_MUX_12BIT_COUNTER));
    CHECK(bladerf_sync_config(dev, BLADERF_RX_X1,
                              plain_mode ? BLADERF_FORMAT_SC16_Q11
                                         : BLADERF_FORMAT_SC16_Q11_META,
                              64, BUF_SAMPLES, 32, TIMEOUT_MS));
    CHECK(bladerf_enable_module(dev, CH, true));
    snprintf(path, sizeof(path), "%s/counter_raw.bin", out);
    CHECK(capture(dev, path, 8192, &ts_cnt_raw, &overruns));
    printf("counter_raw: first ts=%" PRIu64 " overruns=%u\n", ts_cnt_raw, overruns);
    CHECK(bladerf_enable_module(dev, CH, false));

    /* 3. FFT of the ADC at the requested LO */
    plain_mode = dwell_frames > 0 || plain_all;
    CHECK(bladerf_set_rx_mux(dev, BLADERF_RX_MUX_FFT));
    CHECK(bladerf_sync_config(dev, BLADERF_RX_X1,
                              plain_mode ? BLADERF_FORMAT_SC16_Q11
                                         : BLADERF_FORMAT_SC16_Q11_META,
                              64, BUF_SAMPLES, 32, TIMEOUT_MS));
    CHECK(bladerf_enable_module(dev, CH, true));
    CHECK(bladerf_set_gain_mode(dev, CH, BLADERF_GAIN_MGC));
    CHECK(bladerf_set_gain(dev, CH, gain));
    usleep(200000);
    {
        int g = 0;
        CHECK(bladerf_get_gain(dev, CH, &g));
        printf("gain readback %d dB\n", g);
    }
    if (plain_mode) {
        /* 64 buffers x BUF_SAMPLES were queued at enable; drop twice that */
        CHECK(discard(dev, 2 * 64 * BUF_SAMPLES));
    }
    snprintf(path, sizeof(path), "%s/fft_adc.bin", out);
    CHECK(capture(dev, path, frames * 1024 * (dwell_frames ? 2 : 1) + 4096, &ts_fft, &overruns));
    printf("fft_adc: first ts=%" PRIu64 " overruns=%u\n", ts_fft, overruns);
    CHECK(bladerf_enable_module(dev, CH, false));

    /* 4. Raw ADC IQ at the same LO/gain, for a statistical comparison */
    plain_mode = false;
    CHECK(bladerf_set_rx_mux(dev, BLADERF_RX_MUX_BASEBAND));
    CHECK(bladerf_sync_config(dev, BLADERF_RX_X1,
                              plain_mode ? BLADERF_FORMAT_SC16_Q11
                                         : BLADERF_FORMAT_SC16_Q11_META,
                              64, BUF_SAMPLES, 32, TIMEOUT_MS));
    CHECK(bladerf_enable_module(dev, CH, true));
    CHECK(bladerf_set_gain_mode(dev, CH, BLADERF_GAIN_MGC));
    CHECK(bladerf_set_gain(dev, CH, gain));
    usleep(200000);
    {
        int g = 0;
        CHECK(bladerf_get_gain(dev, CH, &g));
        printf("gain readback %d dB\n", g);
    }
    snprintf(path, sizeof(path), "%s/iq_adc.bin", out);
    CHECK(capture(dev, path, frames * 1024 + 4096, &ts_iq, &overruns));
    printf("iq_adc: first ts=%" PRIu64 " overruns=%u\n", ts_iq, overruns);
    CHECK(bladerf_enable_module(dev, CH, false));

    snprintf(path, sizeof(path), "%s/meta.txt", out);
    m = fopen(path, "w");
    if (m) {
        fprintf(m, "dwell_frames=%u\nmask=%u\nwindow=%d\nshift=%u\n"
                   "frames=%u\nrate=%u\nfreq=%" PRIu64 "\ngain=%d\n"
                   "ts_fft_counter=%" PRIu64 "\nts_counter_raw=%" PRIu64
                   "\nts_fft_adc=%" PRIu64 "\nts_iq_adc=%" PRIu64 "\n",
                dwell_frames, mask, window, shift,
                frames, rate, freq, gain, ts_cnt, ts_cnt_raw, ts_fft, ts_iq);
        fclose(m);
    }

out:
    if (dev) {
        bladerf_sweep_dsp_config(dev, 0, BLADERF_SWEEP_POWER_AVG, false, 0);
        bladerf_set_rx_mux(dev, BLADERF_RX_MUX_BASEBAND);
        bladerf_close(dev);
    }
    printf("exit: %d (%s)\n", status, status ? bladerf_strerror(status) : "ok");
    return status ? 1 : 0;
}
