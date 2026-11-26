/*
 * Copyright (c) 2015 Nuand LLC
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 */

#ifndef BLADERF_NIOS_PKT_8x32_H_
#define BLADERF_NIOS_PKT_8x32_H_

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

/*
 * This file defines the Host <-> FPGA (NIOS II) packet formats for accesses
 * to devices/blocks with 8-bit addresses and 32-bit data
 *
 *
 *                              Request
 *                      ----------------------
 *
 * +================+=========================================================+
 * |  Byte offset   |                       Description                       |
 * +================+=========================================================+
 * |        0       | Magic Value                                             |
 * +----------------+---------------------------------------------------------+
 * |        1       | Target ID (Note 1)                                      |
 * +----------------+---------------------------------------------------------+
 * |        2       | Flags (Note 2)                                          |
 * +----------------+---------------------------------------------------------+
 * |        3       | Reserved. Set to 0x00.                                  |
 * +----------------+---------------------------------------------------------+
 * |        4       | 8-bit address                                           |
 * +----------------+---------------------------------------------------------+
 * |       8:5      | 32-bit data, little-endian                              |
 * +----------------+---------------------------------------------------------+
 * |      15:9      | Reserved. Set to 0.                                     |
 * +----------------+---------------------------------------------------------+
 *
 *
 *                              Response
 *                      ----------------------
 *
 * The response packet contains the same information as the request.
 * A status flag will be set if the operation completed successfully.
 *
 * In the case of a read request, the data field will contain the read data, if
 * the read succeeded.
 *
 * (Note 1)
 *  The "Target ID" refers to the peripheral, device, or block to access.
 *  See the NIOS_PKT_8x32_TARGET_* values.
 *
 * (Note 2)
 *  The flags are defined as follows:
 *
 *    +================+========================+
 *    |      Bit(s)    |         Value          |
 *    +================+========================+
 *    |       7:2      | Reserved. Set to 0.    |
 *    +----------------+------------------------+
 *    |                | Status. Only used in   |
 *    |                | response packet.       |
 *    |                | Ignored in request.    |
 *    |        1       |                        |
 *    |                |   1 = Success          |
 *    |                |   0 = Failure          |
 *    +----------------+------------------------+
 *    |        0       |   0 = Read operation   |
 *    |                |   1 = Write operation  |
 *    +----------------+------------------------+
 *
 */

#define NIOS_PKT_8x32_MAGIC           ((uint8_t) 'C')

/* Request packet indices */
#define NIOS_PKT_8x32_IDX_MAGIC       0
#define NIOS_PKT_8x32_IDX_TARGET_ID   1
#define NIOS_PKT_8x32_IDX_FLAGS       2
#define NIOS_PKT_8x32_IDX_RESV1       3
#define NIOS_PKT_8x32_IDX_ADDR        4
#define NIOS_PKT_8x32_IDX_DATA        5
#define NIOS_PKT_8x32_IDX_RESV2       9

/* Target IDs */
#define NIOS_PKT_8x32_TARGET_VERSION  0x00   /* FPGA version (read only) */
#define NIOS_PKT_8x32_TARGET_CONTROL  0x01   /* FPGA control/config register */
#define NIOS_PKT_8x32_TARGET_ADF4351  0x02   /* XB-200 ADF4351 register access
                                              * (write-only) */
#define NIOS_PKT_8x32_TARGET_RFFE_CSR 0x03   /* RFFE control & status GPIO */
#define NIOS_PKT_8x32_TARGET_ADF400X  0x04   /* ADF400x config */
#define NIOS_PKT_8x32_TARGET_FASTLOCK 0x05   /* Save AD9361 fast lock profile
                                              * to Nios */
#define NIOS_PKT_8x32_TARGET_SWEEP    0x06   /* Autonomous fast lock sweep
                                              * engine registers */

/* Sweep engine registers (addr field with NIOS_PKT_8x32_TARGET_SWEEP) */
#define NIOS_SWEEP_REG_CTRL          0x00 /* W: NIOS_SWEEP_CTRL_* bits */
#define NIOS_SWEEP_REG_PROFILES      0x01 /* W: [15:0] first Nios profile,
                                           *    [31:16] profile count */
#define NIOS_SWEEP_REG_INTERVAL      0x02 /* W: step interval, timestamp ticks */
#define NIOS_SWEEP_REG_SWEEPS        0x03 /* W: sweeps to run, 0 = until stop */
#define NIOS_SWEEP_REG_START_LO      0x04 /* W: start timestamp, 0 = soon */
#define NIOS_SWEEP_REG_START_HI      0x05
#define NIOS_SWEEP_REG_STATUS        0x06 /* R: [7:0] NIOS_SWEEP_STATE_*,
                                           *    [31:16] next step index */
#define NIOS_SWEEP_REG_SEQ           0x07 /* R: completed sweeps */
#define NIOS_SWEEP_REG_LATE          0x08 /* R: steps whose deadline passed */
#define NIOS_SWEEP_REG_UNLOCKED      0x09 /* R: steps found unlocked */
#define NIOS_SWEEP_REG_LOG_COUNT     0x0a /* R: valid step log entries */
#define NIOS_SWEEP_REG_LOG_INDEX     0x0b /* W: log entry to read back */
#define NIOS_SWEEP_REG_LOG_TS_LO     0x0c /* R: activation timestamp */
#define NIOS_SWEEP_REG_LOG_TS_HI     0x0d
#define NIOS_SWEEP_REG_LOG_INFO      0x0e /* R: [15:0] step, [30:16] ticks from
                                           *    deadline to LO active (sat.),
                                           *    [31] unlocked */
#define NIOS_SWEEP_REG_MODULE        0x0f /* W: 0 = RX, 1 = TX */
#define NIOS_SWEEP_REG_DSP_CTRL      0x11 /* RW: RX DSP control, see
                                           *    NIOS_SWEEP_DSP_* */
#define NIOS_SWEEP_REG_LOAD_TICKS    0x12 /* R: [15:0] last, [31:16] max ticks
                                           *    spent loading a profile */
#define NIOS_SWEEP_REG_ACT_TICKS     0x13 /* R: [15:0] last, [31:16] max ticks
                                           *    from deadline to LO active */
#define NIOS_SWEEP_REG_BENCH         0x14 /* R: [7:0] selects a micro-benchmark
                                           *    result (ticks per 100 iterations):
                                           *    0 lock/unlock, 1 1-byte write,
                                           *    2 4-byte write, 3 tamer read,
                                           *    4 1-byte read; W: run benchmarks */
#define NIOS_SWEEP_REG_CAPS          0x15 /* R: NIOS_SWEEP_CAP_* of this FPGA image */
#define NIOS_SWEEP_REG_PROFILE_META  0x10 /* W: [31:24] Nios profile,
                                           *    [23:16] RFFE profile,
                                           *    [15:8] port, [7:0] spdt */

/* RX DSP control word (NIOS_SWEEP_REG_DSP_CTRL) */
#define NIOS_SWEEP_DSP_FRAMES_SHIFT  0    /* [7:0] FFT frames per dwell, 0 = raw bins */
#define NIOS_SWEEP_DSP_WINDOW        (1 << 8)
#define NIOS_SWEEP_DSP_AVG           (1 << 9)
#define NIOS_SWEEP_DSP_MAX           (1 << 10)
#define NIOS_SWEEP_DSP_TRIGGERED     (1 << 11) /* dwells start on Nios step
                                                * triggers (sweep_frame.h) */
#define NIOS_SWEEP_DSP_SHIFT_SHIFT   12   /* [15:12] accumulator readout shift */
#define NIOS_SWEEP_DSP_SETTLE_SHIFT  16   /* [23:16] FFT frames dropped after a
                                           *  step trigger before the dwell */
#define NIOS_SWEEP_DSP_TAG_SHIFT     24   /* [27:24] run tag copied into frames */
#define NIOS_SWEEP_DSP_CHAN1         (1 << 28) /* FFT input is RX channel 1 */
#define NIOS_SWEEP_DSP_DUAL          (1 << 29) /* both channels per step, two frames */

/* NIOS_SWEEP_REG_CAPS */
#define NIOS_SWEEP_CAP_DETECTOR      (1 << 0) /* FFT power detector behind the FFT RX mux */
#define NIOS_SWEEP_CAP_RX2           (1 << 1) /* channel select / dual-channel dwells */
#define NIOS_SWEEP_CAP_SIGNED_SHIFT  (1 << 2) /* DSP_CTRL shift field is two's complement */
#define NIOS_SWEEP_CAP_NO_TX         (1 << 8) /* TX sample path removed from this image */
#define NIOS_SWEEP_CAP_FFT_SHIFTS_SHIFT 12   /* [15:12] FFT scaling stages (X = FFT / 2^n),
                                              *  0 = 8 (images before this field) */

#define NIOS_SWEEP_CTRL_START        (1 << 0)
#define NIOS_SWEEP_CTRL_STOP         (1 << 1)
#define NIOS_SWEEP_CTRL_LOCK_CHECK   (1 << 2)
#define NIOS_SWEEP_CTRL_FLUSH        (1 << 3) /* ask the RX detector to pad the
                                               * sample stream (sweep_frame.h) */
#define NIOS_SWEEP_CTRL_BENCH        (1 << 4) /* run the SPI micro-benchmarks */

#define NIOS_SWEEP_STATE_IDLE        0
#define NIOS_SWEEP_STATE_RUNNING     1
#define NIOS_SWEEP_STATE_DONE        2
#define NIOS_SWEEP_STATE_ERROR       3
#define NIOS_SWEEP_STATE_FLUSHING    4   /* last step done, stream flush pending */

#define NIOS_SWEEP_LOG_LEN           256

/* IDs 0x80 through 0xff will not be assigned by Nuand. These are reserved
 * for user customizations */
#define NIOS_PKT_8x32_TARGET_USR1     0x80
#define NIOS_PKT_8x32_TARGET_USR128   0xff

/* Flag bits */
#define NIOS_PKT_8x32_FLAG_WRITE      (1 << 0)
#define NIOS_PKT_8x32_FLAG_SUCCESS    (1 << 1)

/* Function to convert target ID to string */
static inline const char* target2str(uint8_t target_id) {
    switch (target_id) {
        case NIOS_PKT_8x32_TARGET_VERSION:
            return "FPGA Version";
        case NIOS_PKT_8x32_TARGET_CONTROL:
            return "FPGA Control/Config Register";
        case NIOS_PKT_8x32_TARGET_ADF4351:
            return "XB-200 ADF4351 Register (Write-Only)";
        case NIOS_PKT_8x32_TARGET_RFFE_CSR:
            return "RFFE Control & Status GPIO";
        case NIOS_PKT_8x32_TARGET_ADF400X:
            return "ADF400x Config";
        case NIOS_PKT_8x32_TARGET_FASTLOCK:
            return "AD9361 Fast Lock Profile";
        case NIOS_PKT_8x32_TARGET_SWEEP:
            return "Fast Lock Sweep Engine";

        /* Reserved for user customizations */
        case NIOS_PKT_8x32_TARGET_USR1:
            return "User Defined 1";
        case NIOS_PKT_8x32_TARGET_USR128:
            return "User Defined 128";

        default:
            return "Unknown Target ID";
    }
}

/* Pack the request buffer */
static inline void nios_pkt_8x32_pack(uint8_t *buf, uint8_t target, bool write,
                                      uint8_t addr, uint32_t data)
{
    buf[NIOS_PKT_8x32_IDX_MAGIC]     = NIOS_PKT_8x32_MAGIC;
    buf[NIOS_PKT_8x32_IDX_TARGET_ID] = target;

    if (write) {
        buf[NIOS_PKT_8x32_IDX_FLAGS] = NIOS_PKT_8x32_FLAG_WRITE;
    } else {
        buf[NIOS_PKT_8x32_IDX_FLAGS] = 0x00;
    }

    buf[NIOS_PKT_8x32_IDX_RESV1] = 0x00;

    buf[NIOS_PKT_8x32_IDX_ADDR] = addr;

    buf[NIOS_PKT_8x32_IDX_DATA + 0] = data & 0xff;
    buf[NIOS_PKT_8x32_IDX_DATA + 1] = (data >> 8);
    buf[NIOS_PKT_8x32_IDX_DATA + 2] = (data >> 16);
    buf[NIOS_PKT_8x32_IDX_DATA + 3] = (data >> 24);

    buf[NIOS_PKT_8x32_IDX_RESV2 + 0] = 0x00;
    buf[NIOS_PKT_8x32_IDX_RESV2 + 1] = 0x00;
    buf[NIOS_PKT_8x32_IDX_RESV2 + 2] = 0x00;
    buf[NIOS_PKT_8x32_IDX_RESV2 + 3] = 0x00;
    buf[NIOS_PKT_8x32_IDX_RESV2 + 4] = 0x00;
    buf[NIOS_PKT_8x32_IDX_RESV2 + 5] = 0x00;
    buf[NIOS_PKT_8x32_IDX_RESV2 + 6] = 0x00;
}

/* Unpack the request buffer */
static inline void nios_pkt_8x32_unpack(const uint8_t *buf, uint8_t *target,
                                        bool *write, uint8_t *addr,
                                        uint32_t *data)
{
    if (target != NULL) {
        *target = buf[NIOS_PKT_8x32_IDX_TARGET_ID];
    }

    if (write != NULL) {
        *write  = (buf[NIOS_PKT_8x32_IDX_FLAGS] & NIOS_PKT_8x32_FLAG_WRITE) != 0;
    }

    if (addr != NULL) {
        *addr   = buf[NIOS_PKT_8x32_IDX_ADDR];
    }

    if (data != NULL) {
        *data   = (buf[NIOS_PKT_8x32_IDX_DATA + 0] << 0)  |
                  (buf[NIOS_PKT_8x32_IDX_DATA + 1] << 8)  |
                  (buf[NIOS_PKT_8x32_IDX_DATA + 2] << 16) |
                  (buf[NIOS_PKT_8x32_IDX_DATA + 3] << 24);
    }
}

/* Pack the response buffer */
static inline void nios_pkt_8x32_resp_pack(uint8_t *buf, uint8_t target,
                                           bool write, uint8_t addr,
                                           uint32_t data, bool success)
{
    nios_pkt_8x32_pack(buf, target, write, addr, data);

    if (success) {
        buf[NIOS_PKT_8x32_IDX_FLAGS] |= NIOS_PKT_8x32_FLAG_SUCCESS;
    }
}

/* Unpack the response buffer */
static inline void nios_pkt_8x32_resp_unpack(const uint8_t *buf,
                                             uint8_t *target, bool *write,
                                             uint8_t *addr, uint32_t *data,
                                             bool *success)
{
    nios_pkt_8x32_unpack(buf, target, write, addr, data);

    if ((buf[NIOS_PKT_8x32_IDX_FLAGS] & NIOS_PKT_8x32_FLAG_SUCCESS) != 0) {
        *success = true;
    } else {
        *success = false;
    }
}

#endif
