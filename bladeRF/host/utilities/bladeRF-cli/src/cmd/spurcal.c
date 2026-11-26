/*
 * This file is part of the bladeRF project
 *
 * Copyright (C) 2026 Nuand LLC
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License
 * as published by the Free Software Foundation; either version 2
 * of the License, or (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; if not, write to the Free Software
 * Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA  02110-1301, USA.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include <libbladeRF.h>

#include "cmd.h"
#include "conversions.h"

/* spurcal                    show the stored calibration
 * spurcal erase              erase it
 * spurcal run [ch=1|2|both] [rates=61.44M,50M] [gains=30,40,50,60]
 *             [reps=12] [confirm=yes|no]
 * spurcal estimate [same options]   only print the time / size estimate
 */

static void print_info(const struct bladerf_sweep_spur_cal_info *info)
{
    unsigned i;

    if (!info->present) {
        printf("  Spur calibration:         none (flash block 0x%06x, %u bytes free)\n",
               info->flash_address, info->bytes_capacity);
        return;
    }
    {
        time_t t = (time_t)info->timestamp;
        char buf[32];
        struct tm *tm = localtime(&t);
        if (tm == NULL || strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", tm) == 0) {
            snprintf(buf, sizeof(buf), "%llu", (unsigned long long)info->timestamp);
        }
        printf("  Spur calibration:         %s%s\n", buf,
               info->serial_matches ? "" : " (serial mismatch, ignored)");
    }
    printf("  Spur cal channels:        %s%s%s\n", (info->channel_mask & 1) ? "RX1" : "",
           (info->channel_mask == 3) ? " + " : "", (info->channel_mask & 2) ? "RX2" : "");
    printf("  Spur cal sample rates:   ");
    for (i = 0; i < info->rate_count; i++) {
        printf(" %.2f MS/s", info->rates_hz[i] / 1e6);
    }
    printf("\n  Spur cal gains:          ");
    for (i = 0; i < info->gain_count; i++) {
        printf(" %d", info->gains_db[i]);
    }
    printf(" dB\n");
    printf("  Spur cal lines:           %u (%u of %u bytes at 0x%06x, %u sweeps/point, gate %.1f dB)\n",
           info->entries, info->bytes_used, info->bytes_capacity, info->flash_address,
           info->repetitions, info->gate_db);
}

void cmd_spurcal_print_info_lines(struct bladerf *dev)
{
    struct bladerf_sweep_spur_cal_info info;

    if (bladerf_sweep_spur_cal_info(dev, &info) == 0) {
        print_info(&info);
    }
}

static bool parse_list_u32(const char *s, uint32_t *out, unsigned max, unsigned *n)
{
    char buf[256], *tok, *save = NULL;
    bool ok;

    *n = 0;
    strncpy(buf, s, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = '\0';
    for (tok = strtok_r(buf, ",", &save); tok != NULL; tok = strtok_r(NULL, ",", &save)) {
        if (*n >= max) {
            return false;
        }
        out[(*n)++] = str2uint_suffix(tok, 1, UINT32_MAX, freq_suffixes, NUM_FREQ_SUFFIXES, &ok);
        if (!ok) {
            return false;
        }
    }
    return *n > 0;
}

static bool parse_list_int(const char *s, int *out, unsigned max, unsigned *n)
{
    char buf[256], *tok, *save = NULL;
    bool ok;

    *n = 0;
    strncpy(buf, s, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = '\0';
    for (tok = strtok_r(buf, ",", &save); tok != NULL; tok = strtok_r(NULL, ",", &save)) {
        if (*n >= max) {
            return false;
        }
        out[(*n)++] = str2int(tok, -20, 77, &ok);
        if (!ok) {
            return false;
        }
    }
    return *n > 0;
}

static void progress_cb(void *arg, const char *stage, double fraction)
{
    (void)arg;
    printf("\r    %-6s %5.1f %%", stage, fraction * 100.0);
    fflush(stdout);
}

static bool ask(const char *prompt)
{
    char buf[16];

    printf("%s [y/N] ", prompt);
    fflush(stdout);
    if (fgets(buf, sizeof(buf), stdin) == NULL) {
        return false;
    }
    return buf[0] == 'y' || buf[0] == 'Y';
}

int cmd_spurcal(struct cli_state *state, int argc, char **argv)
{
    struct bladerf_sweep_spur_cal_info info;
    uint32_t rates[BLADERF_SWEEP_SPUR_CAL_MAX_RATES] = { 61440000 };
    int gains[BLADERF_SWEEP_SPUR_CAL_MAX_GAINS]      = { 30, 40, 50, 60 };
    unsigned n_rates = 1, n_gains = 4, reps = 12, chmask = 3, c, i;
    bool confirm = true, ok, estimate_only;
    double seconds;
    uint32_t bytes_worst, cap;
    int status;

    if (argc == 1) {
        status = bladerf_sweep_spur_cal_info(state->dev, &info);
        if (status != 0) {
            state->last_lib_error = status;
            return CLI_RET_LIBBLADERF;
        }
        printf("\n");
        print_info(&info);
        printf("\n");
        return 0;
    }

    if (!strcmp(argv[1], "erase")) {
        status = bladerf_sweep_spur_cal_erase(state->dev);
        if (status != 0) {
            state->last_lib_error = status;
            return CLI_RET_LIBBLADERF;
        }
        printf("\n  Spur calibration erased.\n\n");
        return 0;
    }

    estimate_only = strcmp(argv[1], "estimate") == 0;
    if (strcmp(argv[1], "run") != 0 && !estimate_only) {
        cli_err(state, argv[0], "Unknown subcommand: %s\n", argv[1]);
        return CLI_RET_INVPARAM;
    }

    for (i = 2; i < (unsigned)argc; i++) {
        char *eq = strchr(argv[i], '=');
        if (eq == NULL) {
            cli_err(state, argv[0], "Expected key=value: %s\n", argv[i]);
            return CLI_RET_INVPARAM;
        }
        *eq = '\0';
        if (!strcmp(argv[i], "ch")) {
            if (!strcmp(eq + 1, "1")) chmask = 1;
            else if (!strcmp(eq + 1, "2")) chmask = 2;
            else if (!strcmp(eq + 1, "both")) chmask = 3;
            else { cli_err(state, argv[0], "ch must be 1, 2 or both\n"); return CLI_RET_INVPARAM; }
        } else if (!strcmp(argv[i], "rates")) {
            if (!parse_list_u32(eq + 1, rates, BLADERF_SWEEP_SPUR_CAL_MAX_RATES, &n_rates)) {
                cli_err(state, argv[0], "Invalid rates list\n"); return CLI_RET_INVPARAM;
            }
        } else if (!strcmp(argv[i], "gains")) {
            if (!parse_list_int(eq + 1, gains, BLADERF_SWEEP_SPUR_CAL_MAX_GAINS, &n_gains)) {
                cli_err(state, argv[0], "Invalid gains list\n"); return CLI_RET_INVPARAM;
            }
        } else if (!strcmp(argv[i], "reps")) {
            reps = str2uint(eq + 1, 1, 1000, &ok);
            if (!ok) { cli_err(state, argv[0], "Invalid reps\n"); return CLI_RET_INVPARAM; }
        } else if (!strcmp(argv[i], "confirm")) {
            confirm = strcmp(eq + 1, "no") != 0;
        } else {
            cli_err(state, argv[0], "Unknown option: %s\n", argv[i]);
            return CLI_RET_INVPARAM;
        }
    }

    status = bladerf_sweep_spur_cal_estimate(state->dev, rates, n_rates, gains, n_gains,
                                             (chmask == 3) ? 2 : 1, reps, &seconds,
                                             &bytes_worst, &cap);
    printf("\n  Spur calibration plan: %u sample rate(s), %u gain(s), %u sweeps per point,"
           " %s\n", n_rates, n_gains, reps,
           chmask == 3 ? "RX1 and RX2" : (chmask == 1 ? "RX1" : "RX2"));
    printf("  Estimated time:        %.0f s\n", seconds);
    printf("  Worst-case record:     %u of %u bytes\n", bytes_worst, cap);
    if (status == BLADERF_ERR_MEM) {
        cli_err(state, argv[0], "The record would not fit in the flash block; use fewer rates/gains.\n");
        return CLI_RET_INVPARAM;
    } else if (status != 0) {
        state->last_lib_error = status;
        return CLI_RET_LIBBLADERF;
    }
    if (estimate_only) {
        printf("\n");
        return 0;
    }

    for (c = 0; c < 2; c++) {
        bladerf_channel ch = BLADERF_CHANNEL_RX(c);
        if (!(chmask & (1u << c))) {
            continue;
        }
        if (confirm) {
            char prompt[128];
            snprintf(prompt, sizeof(prompt),
                     "\n  Connect a 50 ohm load to RX%u (and nothing else). Ready?", c + 1);
            if (!ask(prompt)) {
                printf("  Aborted; nothing written.\n\n");
                return 0;
            }
        }
        printf("  Calibrating RX%u ...\n", c + 1);
        status = bladerf_sweep_spur_cal_run(state->dev, ch, rates, n_rates, gains, n_gains, reps,
                                            progress_cb, NULL);
        printf("\n");
        bladerf_sweep_stop(state->dev);
        if (status != 0) {
            state->last_lib_error = status;
            return CLI_RET_LIBBLADERF;
        }
    }

    status = bladerf_sweep_spur_cal_store(state->dev);
    if (status != 0) {
        state->last_lib_error = status;
        return CLI_RET_LIBBLADERF;
    }
    status = bladerf_sweep_spur_cal_info(state->dev, &info);
    if (status == 0) {
        printf("\n  Stored:\n");
        print_info(&info);
    }
    printf("\n");
    return 0;
}
