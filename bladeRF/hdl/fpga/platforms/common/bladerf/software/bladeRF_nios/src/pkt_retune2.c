/* This file is part of the bladeRF project:
 *   http://www.github.com/nuand/bladeRF
 *
 * Copyright (c) 2018 Nuand LLC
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
#include <stdint.h>
#include <stdbool.h>
#include "pkt_handler.h"
#include "pkt_retune2.h"
#include "nios_pkt_retune2.h"    /* Packet format definition */
#include "devices.h"
#include "debug.h"
#include "nios_pkt_8x32.h"
#include "sweep_frame.h"

#ifdef BLADERF_NIOS_LIBAD936X
void rfic_invalidate_frequency(bladerf_module module);
#endif  // BLADERF_NIOS_LIBAD936X

#ifdef BLADERF_NIOS_DEBUG
    volatile uint32_t pkt_retune2_error_count = 0;
#   define INCREMENT_ERROR_COUNT() do { pkt_retune2_error_count++; } while (0)
#else
#   define INCREMENT_ERROR_COUNT() do {} while (0)
#endif

static void sweep_init(void);

/* The enqueue/dequeue routines require that this be a power of two */
#define RETUNE2_QUEUE_MAX   16
#define QUEUE_FULL          0xff
#define QUEUE_EMPTY         0xfe

/* State of items in the retune queue */
enum entry_state {
    ENTRY_STATE_INVALID = 0,  /* Marks entry invalid and not in use */
    ENTRY_STATE_NEW,          /* We have a new retune request to satisfy */
    ENTRY_STATE_SCHEDULED,    /* We've scheduled the timer interrupt for
                               * this entry and are awaiting the ISR */
    ENTRY_STATE_READY,        /* The timer interrupt has fired - we should
                               * handle this retune */
    ENTRY_STATE_DONE,         /* Retune is complete */
};

struct queue_entry {
    volatile enum entry_state state;
    fastlock_profile *profile;
    uint64_t timestamp;
};

static struct queue {
    uint8_t count;      /* Total number of items in the queue */
    uint8_t ins_idx;    /* Insertion index */
    uint8_t rem_idx;    /* Removal index */

    struct queue_entry entries[RETUNE2_QUEUE_MAX];
} rx_queue, tx_queue;

/* Returns queue size after enqueue operation, or QUEUE_FULL if we could
 * not enqueue the requested item */
static inline uint8_t enqueue_retune(struct queue *q,
                                     fastlock_profile *p,
                                     uint64_t timestamp)
{
    uint8_t ret;

    if (q->count >= RETUNE2_QUEUE_MAX) {
        return QUEUE_FULL;
    }

    q->entries[q->ins_idx].profile = p;
    q->entries[q->ins_idx].state = ENTRY_STATE_NEW;
    q->entries[q->ins_idx].timestamp = timestamp;

    q->ins_idx = (q->ins_idx + 1) & (RETUNE2_QUEUE_MAX - 1);

    q->count++;
    ret = q->count;

    return ret;
}

/* Retune number of items left in the queue after the dequeue operation,
 * or QUEUE_EMPTY if there was nothing to dequeue */
static inline uint8_t dequeue_retune(struct queue *q, struct queue_entry *e)
{
    uint8_t ret;

    if (q->count == 0) {
        return QUEUE_EMPTY;
    }

    if (e != NULL) {
        memcpy(&e, &q->entries[q->rem_idx], sizeof(e[0]));
    }

    q->entries[q->rem_idx].state = ENTRY_STATE_DONE;
    q->rem_idx = (q->rem_idx + 1) & (RETUNE2_QUEUE_MAX - 1);

    q->count--;
    ret = q->count;

    return ret;
}

/* Get the state of the next item in the retune queue */
static inline struct queue_entry* peek_next_retune(struct queue *q)
{
    if (q == NULL) {
        return NULL;
    } else if (q->count == 0) {
        return NULL;
    } else {
        return &q->entries[q->rem_idx];
    }
}

/* Get the queue element at the given offset relative to the removal index */
static inline struct queue_entry* peek_next_retune_offset(struct queue *q,
                                                           uint8_t offset)
{
    if (q == NULL) {
        return NULL;
    } else if (q->count == 0) {
        return NULL;
    } else {
        return &q->entries[(q->rem_idx + offset) & (RETUNE2_QUEUE_MAX - 1)];
    }
}

/* The retune interrupt may fire while this call is occuring, so we should
 * perform these operations in an order that minimizes the race window, and
 * does not cause the race to be problematic. It's fine if the last retune
 * occurs before we can cancel it. */
static void reset_queue(struct queue *q)
{
    unsigned int i;

    q->count = 0;

    for (i = 0; i < RETUNE2_QUEUE_MAX; i++) {
        q->entries[i].state = ENTRY_STATE_INVALID;
    }

    q->rem_idx = q->ins_idx = 0;
}

static inline void profile_load(bladerf_module module, fastlock_profile *p)
{
    if (p == NULL) {
        return;
    }

    adi_fastlock_load(module, p);
}

static inline void profile_load_scheduled(struct queue *q,
                                          bladerf_module module)
{
    struct queue_entry *e;
    uint32_t i;
    uint8_t  used = 0;

    if ((q == NULL) || (q->count == 0)) {
        return;
    }

    /* Check the contents of the retune queue and load all the profiles we can
     * without causing them to step on each other. This should reduce retune
     * times in most scenarios because the profile will have already been
     * loaded into the RFFE when it becomes time to retune. */
    for (i = 0; i < q->count; i++) {
        e = peek_next_retune_offset(q, i);
        if( e != NULL ) {
            if (e->state == ENTRY_STATE_NEW) {
                if ( !(used & (1 << e->profile->profile_num)) ) {
                    /* Profile slot is available in RFFE, fill it */
                    profile_load(module, e->profile);
                    /* Mark profile slot used */
                    used |= 1 << e->profile->profile_num;
                }
            }
        }
    }
}

static inline void profile_activate(bladerf_module module, fastlock_profile *p)
{
    if (p == NULL) {
        return;
    }

#ifdef BLADERF_NIOS_LIBAD936X
    /* Invalidate current frequency knowledge */
    rfic_invalidate_frequency(module);
#endif  // BLADERF_NIOS_LIBAD936X

    /* Activate the RFFE fast lock profile */
    adi_fastlock_recall(module, p);

    /* Adjust the RFFE port */
    adi_rfport_select(p);

    /* Adjust the RF switches */
    adi_rfspdt_select(module, p);
}

static inline void retune_isr(struct queue *q)
{
    struct queue_entry *e = peek_next_retune(q);
    if (e != NULL) {
        if (e->state == ENTRY_STATE_SCHEDULED) {
            e->state = ENTRY_STATE_READY;
        } else {
            INCREMENT_ERROR_COUNT();
        }
    }
}


#ifndef BLADERF_NIOS_PC_SIMULATION
static void retune_rx(void *context)
{
    /* Handle the ISR */
    retune_isr(&rx_queue);

    /* Clear the interrupt */
    timer_tamer_clear_interrupt(BLADERF_MODULE_RX);
}

static void retune_tx(void *context)
{
    /* Handle the ISR */
    retune_isr(&tx_queue);

    /* Clear the interrupt */
    timer_tamer_clear_interrupt(BLADERF_MODULE_TX);
}
#endif


void pkt_retune2_init()
{
    reset_queue(&rx_queue);
    reset_queue(&tx_queue);
    sweep_init();

#ifndef BLADERF_NIOS_PC_SIMULATION

    /* Register RX Time Tamer ISR */
    alt_ic_isr_register(
        RX_TAMER_IRQ_INTERRUPT_CONTROLLER_ID,
        RX_TAMER_IRQ,
        retune_rx,
        NULL,
        NULL
    ) ;

    /* Register TX Time Tamer ISR */
    alt_ic_isr_register(
        TX_TAMER_IRQ_INTERRUPT_CONTROLLER_ID,
        TX_TAMER_IRQ,
        retune_tx,
        NULL,
        NULL
    ) ;
#endif
}

static inline void perform_work(struct queue *q, bladerf_module module)
{
    struct queue_entry *e = peek_next_retune(q);

    if (e == NULL) {
        return;
    }

    switch (e->state) {
        case ENTRY_STATE_NEW:

            /* Load the fast lock profile into the RFFE */
            profile_load(module, e->profile);

            /* Schedule the retune */
            e->state = ENTRY_STATE_SCHEDULED;
            tamer_schedule(module, e->timestamp);

            break;

        case ENTRY_STATE_SCHEDULED:

            /* Nothing to do.
             * Waiting for this entry to become ready */
            break;

        case ENTRY_STATE_READY:

            /* Activate the fast lock profile for this retune */
            profile_activate(module, e->profile);

            /* Drop the item from the queue */
            dequeue_retune(q, NULL);

            break;

        default:
            INCREMENT_ERROR_COUNT();
            break;
    }
}


/* Autonomous fast lock sweep engine. The host writes the profile sequence
 * and timing once (NIOS_PKT_8x32_TARGET_SWEEP), then the Nios recalls the
 * profiles on its own schedule from the main loop. Each step records its
 * activation timestamp so the host can align captured samples. */
#define SWEEP_START_MARGIN 2000
/* Activation this many ticks after the deadline is reported as late in the
 * step frame (about 270 us at 61.44 MS/s) */
#define SWEEP_STEP_LATE_TICKS 0x4000

struct sweep_log_entry {
    uint64_t ts;
    uint32_t info;
};

static struct {
    volatile uint8_t state;
    bladerf_module module;
    bool lock_check;
    uint16_t first;
    uint16_t count;
    uint32_t interval;
    uint32_t sweeps_target;
    uint64_t start_ts;

    uint16_t cur;
    uint32_t seq;
    uint64_t next_ts;
    uint32_t late;
    uint32_t unlocked;
    uint32_t dsp_ctrl;
    uint32_t step_toggle;
    uint64_t flush_ts;
    uint16_t load_last, load_max;     /* profile load duration, ticks */
    uint16_t act_last, act_max;       /* deadline -> LO active, ticks */
    uint32_t bench[5];                /* micro-benchmark results, ticks/100 */
    uint8_t bench_sel;

    uint16_t log_count;
    uint16_t log_index;
    struct sweep_log_entry log[NIOS_SWEEP_LOG_LEN];
} sweep;

static void sweep_init(void)
{
    memset(&sweep, 0, sizeof(sweep));
    sweep.module = BLADERF_MODULE_RX;
}

static inline fastlock_profile *sweep_profile(uint16_t step)
{
    fastlock_profile *fl =
        (sweep.module == BLADERF_MODULE_TX) ? fastlocks_tx : fastlocks_rx;

    return &fl[(sweep.first + step) % NUM_BBP_FASTLOCK_PROFILES];
}

static inline bool profile_loaded(const fastlock_profile *p)
{
    return (p->state == FASTLOCK_STATE_RFFE) ||
           (p->state == FASTLOCK_STATE_BBP_RFFE);
}

static void sweep_start(void)
{
    uint16_t i;

    if (sweep.count == 0 || sweep.count > NUM_BBP_FASTLOCK_PROFILES ||
        sweep.interval == 0) {
        sweep.state = NIOS_SWEEP_STATE_ERROR;
        return;
    }

    for (i = 0; i < sweep.count; i++) {
        if (sweep_profile(i)->state == FASTLOCK_STATE_INVALID) {
            sweep.state = NIOS_SWEEP_STATE_ERROR;
            return;
        }
    }

    sweep.cur       = 0;
    sweep.seq       = 0;
    sweep.late      = 0;
    sweep.unlocked  = 0;
    sweep.log_count = 0;
    sweep.load_max  = 0;
    sweep.act_max   = 0;

    /* Have the first profile in its RFFE slot before the first deadline */
    profile_load(sweep.module, sweep_profile(0));

    if (sweep.start_ts == 0) {
        sweep.next_ts = time_tamer_read(sweep.module) + SWEEP_START_MARGIN;
    } else {
        sweep.next_ts = sweep.start_ts;
    }

    sweep.state = NIOS_SWEEP_STATE_RUNNING;
}

static inline void sweep_work(void)
{
    fastlock_profile *p, *next;
    uint64_t now, done, late;
    uint32_t info;

    if (sweep.state == NIOS_SWEEP_STATE_FLUSHING) {
        if (time_tamer_read(sweep.module) >= sweep.flush_ts) {
#ifdef RX_DSP_STEP_BASE
            sweep.step_toggle ^= SWEEP_STEP_TOGGLE;
            IOWR_ALTERA_AVALON_PIO_DATA(RX_DSP_STEP_BASE,
                                        sweep.step_toggle | SWEEP_STEP_FLUSH);
#endif
            sweep.state = NIOS_SWEEP_STATE_DONE;
        }
        return;
    }

    if (sweep.state != NIOS_SWEEP_STATE_RUNNING) {
        return;
    }

    now = time_tamer_read(sweep.module);
    if (now < sweep.next_ts) {
        return;
    }

    p    = sweep_profile(sweep.cur);
    info = sweep.cur;

    /* Lock state of the synthesizer as left by the previous step */
    if (sweep.lock_check) {
        uint16_t lock_reg = (sweep.module == BLADERF_MODULE_TX) ? 0x287 : 0x247;
        uint8_t lock = adi_spi_read((0x0 << 15) | (0x0 << 12) | lock_reg) >> 56;
        if (!(lock & 0x02)) {
            sweep.unlocked++;
            info |= 1u << 31;
        }
    }

    if (!profile_loaded(p)) {
        profile_load(sweep.module, p);
    }
    profile_activate(sweep.module, p);

    done = time_tamer_read(sweep.module);
    late = done - sweep.next_ts;
    if (late > 0x7fff) {
        late = 0x7fff;
    }
    info |= (uint32_t)late << 16;
    sweep.act_last = (uint16_t)late;
    if (sweep.act_last > sweep.act_max) {
        sweep.act_max = sweep.act_last;
    }

#ifdef RX_DSP_STEP_BASE
    /* Tell the RX detector that a new LO is active (sweep_frame.h) */
    sweep.step_toggle ^= SWEEP_STEP_TOGGLE;
    IOWR_ALTERA_AVALON_PIO_DATA(
        RX_DSP_STEP_BASE,
        sweep.step_toggle | (sweep.cur & SWEEP_STEP_INDEX_MASK) |
            ((sweep.seq & SWEEP_STEP_SEQ_MASK) << SWEEP_STEP_SEQ_SHIFT) |
            ((info >> 31) ? SWEEP_STEP_UNLOCKED : 0) |
            ((late > SWEEP_STEP_LATE_TICKS) ? SWEEP_STEP_LATE : 0));
#endif

    if (sweep.log_count < NIOS_SWEEP_LOG_LEN) {
        sweep.log[sweep.log_count].ts   = done;
        sweep.log[sweep.log_count].info = info;
        sweep.log_count++;
    }

    /* Preload the next profile into its RFFE slot during this dwell. Slots
     * are nios_profile % 8, so consecutive steps never share one unless the
     * sequence is shorter than the slot count. */
    next = sweep_profile((sweep.cur + 1) % sweep.count);
    if (next != p && next->profile_num != p->profile_num) {
        uint64_t t0 = time_tamer_read(sweep.module), dt;
        profile_load(sweep.module, next);
        dt = time_tamer_read(sweep.module) - t0;
        sweep.load_last = (dt > 0xffff) ? 0xffff : (uint16_t)dt;
        if (sweep.load_last > sweep.load_max) {
            sweep.load_max = sweep.load_last;
        }
    }

    sweep.cur++;
    if (sweep.cur >= sweep.count) {
        sweep.cur = 0;
        sweep.seq++;
        if (sweep.sweeps_target != 0 && sweep.seq >= sweep.sweeps_target) {
            /* Let the last step's dwell and emission finish, then ask the
             * detector to flush the stream (sweep_flush_ts) */
            sweep.flush_ts = done + sweep.interval;
            sweep.state    = NIOS_SWEEP_STATE_FLUSHING;
            return;
        }
    }

    sweep.next_ts += sweep.interval;
    if (time_tamer_read(sweep.module) > sweep.next_ts) {
        sweep.late++;
    }
}

/* Micro-benchmarks of the per-step building blocks (ticks per 100
 * iterations). Writes go to REG_BIST_CONFIG (0x3F4) with value 0, which is
 * its reset value, so the RFIC state is unchanged. */
static void sweep_bench(void)
{
    uint64_t t0;
    uint32_t i;
    uint8_t zero[4] = { 0, 0, 0, 0 };
    uint16_t addr1 = (0x1 << 15) | (0x0 << 12) | 0x3f4;
    uint16_t addr4 = (0x1 << 15) | (0x3 << 12) | 0x3f4;   /* 0x3f4..0x3f1 */

    t0 = time_tamer_read(BLADERF_MODULE_RX);
    for (i = 0; i < 100; i++) {
        spi_arbiter_lock();
        spi_arbiter_unlock();
    }
    sweep.bench[0] = (uint32_t)(time_tamer_read(BLADERF_MODULE_RX) - t0);

    t0 = time_tamer_read(BLADERF_MODULE_RX);
    for (i = 0; i < 100; i++) {
        adi_spi_write_bytes(addr1, zero, 1);
    }
    sweep.bench[1] = (uint32_t)(time_tamer_read(BLADERF_MODULE_RX) - t0);

    t0 = time_tamer_read(BLADERF_MODULE_RX);
    for (i = 0; i < 100; i++) {
        adi_spi_write_bytes(addr4, zero, 4);
    }
    sweep.bench[2] = (uint32_t)(time_tamer_read(BLADERF_MODULE_RX) - t0);

    t0 = time_tamer_read(BLADERF_MODULE_RX);
    for (i = 0; i < 100; i++) {
        (void)time_tamer_read(BLADERF_MODULE_RX);
    }
    sweep.bench[3] = (uint32_t)(time_tamer_read(BLADERF_MODULE_RX) - t0);

    t0 = time_tamer_read(BLADERF_MODULE_RX);
    for (i = 0; i < 100; i++) {
        (void)adi_spi_read((0x0 << 12) | 0x037);        /* product ID */
    }
    sweep.bench[4] = (uint32_t)(time_tamer_read(BLADERF_MODULE_RX) - t0);
}

bool pkt_retune2_sweep_write(uint8_t addr, uint32_t data)
{
    switch (addr) {
        case NIOS_SWEEP_REG_CTRL:
            sweep.lock_check = (data & NIOS_SWEEP_CTRL_LOCK_CHECK) != 0;
            if (data & NIOS_SWEEP_CTRL_STOP) {
                sweep.state = NIOS_SWEEP_STATE_IDLE;
            }
            if (data & NIOS_SWEEP_CTRL_START) {
                sweep_start();
            }
            if (data & NIOS_SWEEP_CTRL_BENCH) {
                sweep_bench();
            }
#ifdef RX_DSP_STEP_BASE
            if (data & NIOS_SWEEP_CTRL_FLUSH) {
                sweep.step_toggle ^= SWEEP_STEP_TOGGLE;
                IOWR_ALTERA_AVALON_PIO_DATA(RX_DSP_STEP_BASE,
                                            sweep.step_toggle | SWEEP_STEP_FLUSH);
            }
#endif
            return true;

        case NIOS_SWEEP_REG_PROFILES:
            if (sweep.state == NIOS_SWEEP_STATE_RUNNING) {
                return false;
            }
            sweep.first = data & 0xffff;
            sweep.count = data >> 16;
            return true;

        case NIOS_SWEEP_REG_INTERVAL:
            sweep.interval = data;
            return true;

        case NIOS_SWEEP_REG_SWEEPS:
            sweep.sweeps_target = data;
            return true;

        case NIOS_SWEEP_REG_START_LO:
            sweep.start_ts = (sweep.start_ts & ~UINT64_C(0xffffffff)) | data;
            return true;

        case NIOS_SWEEP_REG_START_HI:
            sweep.start_ts =
                (sweep.start_ts & UINT64_C(0xffffffff)) | ((uint64_t)data << 32);
            return true;

        case NIOS_SWEEP_REG_LOG_INDEX:
            sweep.log_index = data & (NIOS_SWEEP_LOG_LEN - 1);
            return true;

        case NIOS_SWEEP_REG_BENCH:
            sweep.bench_sel = data & 0xff;
            return true;

        case NIOS_SWEEP_REG_MODULE:
            if (sweep.state == NIOS_SWEEP_STATE_RUNNING) {
                return false;
            }
            sweep.module = data ? BLADERF_MODULE_TX : BLADERF_MODULE_RX;
            return true;

        case NIOS_SWEEP_REG_DSP_CTRL:
#ifdef RX_DSP_CTL_BASE
            IOWR_ALTERA_AVALON_PIO_DATA(RX_DSP_CTL_BASE, data);
            sweep.dsp_ctrl = data;
            return true;
#else
            return false;
#endif

        case NIOS_SWEEP_REG_PROFILE_META: {
            fastlock_profile *fl = (sweep.module == BLADERF_MODULE_TX)
                                       ? fastlocks_tx
                                       : fastlocks_rx;
            uint16_t idx = data >> 24;
            if (idx >= NUM_BBP_FASTLOCK_PROFILES) {
                return false;
            }
            fl[idx].profile_num = (data >> 16) & 0x7;
            fl[idx].port        = (data >> 8) & 0xff;
            fl[idx].spdt        = data & 0xff;
            return true;
        }

        default:
            return false;
    }
}

bool pkt_retune2_sweep_read(uint8_t addr, uint32_t *data)
{
    switch (addr) {
        case NIOS_SWEEP_REG_STATUS:
            *data = sweep.state | ((uint32_t)sweep.cur << 16);
            return true;

        case NIOS_SWEEP_REG_SEQ:
            *data = sweep.seq;
            return true;

        case NIOS_SWEEP_REG_LATE:
            *data = sweep.late;
            return true;

        case NIOS_SWEEP_REG_UNLOCKED:
            *data = sweep.unlocked;
            return true;

        case NIOS_SWEEP_REG_LOG_COUNT:
            *data = sweep.log_count;
            return true;

        case NIOS_SWEEP_REG_LOG_TS_LO:
            *data = (uint32_t)sweep.log[sweep.log_index].ts;
            return true;

        case NIOS_SWEEP_REG_LOG_TS_HI:
            *data = (uint32_t)(sweep.log[sweep.log_index].ts >> 32);
            return true;

        case NIOS_SWEEP_REG_LOG_INFO:
            *data = sweep.log[sweep.log_index].info;
            return true;

        case NIOS_SWEEP_REG_PROFILES:
            *data = sweep.first | ((uint32_t)sweep.count << 16);
            return true;

        case NIOS_SWEEP_REG_INTERVAL:
            *data = sweep.interval;
            return true;

        case NIOS_SWEEP_REG_DSP_CTRL:
            *data = sweep.dsp_ctrl;
            return true;

        case NIOS_SWEEP_REG_CAPS:
#ifdef BLADERF_FPGA_SWEEP
            *data = NIOS_SWEEP_CAP_DETECTOR | NIOS_SWEEP_CAP_RX2 |
                    NIOS_SWEEP_CAP_SIGNED_SHIFT | NIOS_SWEEP_CAP_NO_TX;
#ifdef BLADERF_FPGA_SWEEP_FFT_SHIFTS
            *data |= (uint32_t)BLADERF_FPGA_SWEEP_FFT_SHIFTS << NIOS_SWEEP_CAP_FFT_SHIFTS_SHIFT;
#endif
#else
            *data = 0;
#endif
            return true;

        case NIOS_SWEEP_REG_LOAD_TICKS:
            *data = sweep.load_last | ((uint32_t)sweep.load_max << 16);
            return true;

        case NIOS_SWEEP_REG_ACT_TICKS:
            *data = sweep.act_last | ((uint32_t)sweep.act_max << 16);
            return true;

        case NIOS_SWEEP_REG_BENCH:
            *data = (sweep.bench_sel < 5) ? sweep.bench[sweep.bench_sel] : 0;
            return true;

        default:
            return false;
    }
}

void pkt_retune2_work(void)
{
    perform_work(&rx_queue, BLADERF_MODULE_RX);
    perform_work(&tx_queue, BLADERF_MODULE_TX);
    sweep_work();
}

void pkt_retune2(struct pkt_buf *b)
{
    int status = -1;
    bladerf_module module;
    uint8_t flags;
    uint64_t timestamp;
    uint64_t start_time;
    uint64_t end_time;
    uint64_t duration = 0;
    uint16_t nios_profile;
    uint8_t rffe_profile;
    uint8_t port;
    uint8_t spdt;
    fastlock_profile *profile;

    flags = NIOS_PKT_RETUNE2_RESP_FLAG_SUCCESS;

    nios_pkt_retune2_unpack(b->req, &module, &timestamp,
                            &nios_profile, &rffe_profile, &port, &spdt);

    switch (module) {
        case BLADERF_MODULE_RX:
            profile = &fastlocks_rx[nios_profile];
            break;
        case BLADERF_MODULE_TX:
            profile = &fastlocks_tx[nios_profile];
            break;
        default:
            profile = NULL;
    }

    if (profile == NULL) {
        INCREMENT_ERROR_COUNT();
        status = -1;
    } else {
        /* Update the fastlock profile data */
        profile->profile_num = rffe_profile;
        profile->port = port;
        profile->spdt = spdt;
    }

    start_time = time_tamer_read(module);

    if (timestamp == NIOS_PKT_RETUNE2_NOW) {
        /* Fire off this retune operation now */
        switch (module) {
            case BLADERF_MODULE_RX:
            case BLADERF_MODULE_TX:

                /* Load the profile data into RFFE memory */
                profile_load(module, profile);

                /* Activate the fast lock profile for this retune */
                profile_activate(module, profile);

                flags |= NIOS_PKT_RETUNE2_RESP_FLAG_TSVTUNE_VALID;

                status = 0;
                break;

            default:
                INCREMENT_ERROR_COUNT();
                status = -1;
        }

    } else if (timestamp == NIOS_PKT_RETUNE2_CLEAR_QUEUE) {
        switch (module) {
            case BLADERF_MODULE_RX:
                reset_queue(&rx_queue);
                status = 0;
                break;

            case BLADERF_MODULE_TX:
                reset_queue(&tx_queue);
                status = 0;
                break;

            default:
                INCREMENT_ERROR_COUNT();
                status = -1;
        }
    } else {
        uint8_t queue_size;

        switch (module) {
            case BLADERF_MODULE_RX:
                queue_size = enqueue_retune(&rx_queue, profile, timestamp);
                profile_load_scheduled(&rx_queue, module);
                break;

            case BLADERF_MODULE_TX:
                queue_size = enqueue_retune(&tx_queue, profile, timestamp);
                profile_load_scheduled(&tx_queue, module);
                break;

            default:
                INCREMENT_ERROR_COUNT();
                queue_size = QUEUE_FULL;

        }

        if (queue_size == QUEUE_FULL) {
            status = -1;
        } else {
            status = 0;
        }
    }

    end_time = time_tamer_read(module);
    duration = end_time - start_time;

    if (status != 0) {
        flags &= ~(NIOS_PKT_RETUNE2_RESP_FLAG_SUCCESS);
    }

    nios_pkt_retune2_resp_pack(b->resp, duration, flags);
}
