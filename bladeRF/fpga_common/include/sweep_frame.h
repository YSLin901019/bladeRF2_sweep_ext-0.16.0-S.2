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

#ifndef SWEEP_FRAME_H_
#define SWEEP_FRAME_H_

/*
 * Internal wire format of one sweep step frame as emitted by the FPGA
 * power detector (fft_detector.vhd) into the RX sample stream. This is not
 * a public ABI; the host converts it into bladerf_sweep_result.
 *
 * Every word is 32 bits, carried as one SC16 Q11 sample: I = word[15:0],
 * Q = word[31:16]. A frame is
 *
 *   header[SWEEP_FRAME_HDR_WORDS]
 *   AVG plane  (fft_size words, natural bin order)   if AVG enabled
 *   MAX plane  (fft_size words, natural bin order)   if MAX enabled
 *   trailer    (1 word): XOR of every header and payload word
 *
 * Zero words between frames are padding (one keepalive word per FFT frame
 * while the detector is idle, and a burst on a flush request at the end of
 * a sweep) and must be skipped.
 *
 * Header words:
 *   0: [15:0] SWEEP_FRAME_MAGIC, [23:16] SWEEP_FRAME_VERSION,
 *      [31:24] SWEEP_FRAME_FLAG_* status flags
 *   1: [15:0] step index, [27:16] sweep sequence (low 12 bits),
 *      [31:28] run tag (NIOS_SWEEP_REG_DSP_CTRL bits [27:24])
 *   2: detector configuration, same layout as NIOS_SWEEP_REG_DSP_CTRL
 *      bits [15:0] ([7:0] frames, [8] window, [9] AVG, [10] MAX,
 *      [11] step-triggered, [15:12] AVG readout shift, two's complement);
 *      [31:16] valid bin count (fft_size)
 *   3: [15:0] detector dwell counter (free-running, wraps),
 *      [31:16] payload length in words (planes * fft_size)
 *   4: timestamp[31:0]  } RX timestamp of the first FFT bin accepted into
 *   5: timestamp[63:32] } the dwell (FFT output time, see FFT latency)
 *
 * AVG values are (sum of |X|^2 over the dwell) >> shift (a negative shift
 * is a left shift), saturated to 32 bits; MAX values are max |X|^2. |X| is the FPGA FFT output (FFT/64 for
 * the 1024-point schedule), so full scale is documented in sweep.c.
 */

#define SWEEP_FRAME_MAGIC         0x5A5Au
#define SWEEP_FRAME_VERSION       1u
#define SWEEP_FRAME_HDR_WORDS     6u
#define SWEEP_FRAME_TRAILER_WORDS 1u

/* Header word 0 flags, bits [31:24] */
#define SWEEP_FRAME_FLAG_RESTARTED   (1u << 24) /* a step trigger arrived during the
                                                 * previous settle/dwell: that dwell was
                                                 * abandoned and this one started over */
#define SWEEP_FRAME_FLAG_TRIG_LATE   (1u << 25) /* the trigger for this step arrived
                                                 * while the previous frame was still
                                                 * being emitted (settle began late) */
#define SWEEP_FRAME_FLAG_UNLOCKED    (1u << 26) /* Nios found the RF PLL unlocked */
#define SWEEP_FRAME_FLAG_NIOS_LATE   (1u << 27) /* Nios activated this step late */
#define SWEEP_FRAME_FLAG_FFT_OVF     (1u << 28) /* an FFT output saturated in the dwell */
#define SWEEP_FRAME_FLAG_FREE_RUN    (1u << 29) /* dwell was not step-triggered */
#define SWEEP_FRAME_FLAG_CHAN1       (1u << 30) /* bins are from RX channel 1 */

/* Step word written by the Nios to the RX_DSP_STEP PIO at LO activation */
#define SWEEP_STEP_INDEX_MASK     0xffffu       /* [15:0]  step index */
#define SWEEP_STEP_SEQ_SHIFT      16            /* [27:16] sweep sequence */
#define SWEEP_STEP_SEQ_MASK       0xfffu
#define SWEEP_STEP_UNLOCKED       (1u << 28)
#define SWEEP_STEP_LATE           (1u << 29)
#define SWEEP_STEP_FLUSH          (1u << 30)    /* no dwell: emit SWEEP_FLUSH_WORDS
                                                 * zero words to push the preceding
                                                 * frames through the USB path */
#define SWEEP_STEP_TOGGLE         (1u << 31)    /* flips on every write */
#define SWEEP_FLUSH_WORDS         4096u

#endif
