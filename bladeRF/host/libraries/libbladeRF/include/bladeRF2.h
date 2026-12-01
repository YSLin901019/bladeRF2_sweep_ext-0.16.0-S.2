/**
 * @file bladeRF2.h
 *
 * @brief bladeRF2-specific API
 *
 * Copyright (C) 2013-2017 Nuand LLC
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
 * Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA  02110-1301 USA
 */
#ifndef BLADERF2_H_
#define BLADERF2_H_

/**
 * @defgroup BLADERF2 bladeRF2-specific API
 *
 * These functions are thread-safe.
 *
 * @{
 */

/**
 * @defgroup FN_BLADERF2_BIAS_TEE Bias Tee Control
 *
 * @{
 */

/**
 * Get current bias tee state
 *
 * @param       dev     Device handle
 * @param[in]   ch      Channel
 * @param[out]  enable  True if bias tee active, false otherwise
 *
 * @return 0 on success, value from \ref RETCODES list on failure
 */
API_EXPORT
int CALL_CONV bladerf_get_bias_tee(struct bladerf *dev,
                                   bladerf_channel ch,
                                   bool *enable);

/**
 * Get current bias tee state
 *
 * @param       dev     Device handle
 * @param[in]   ch      Channel
 * @param[in]   enable  True to activate bias tee, false to deactivate
 *
 * @return 0 on success, value from \ref RETCODES list on failure
 */
API_EXPORT
int CALL_CONV bladerf_set_bias_tee(struct bladerf *dev,
                                   bladerf_channel ch,
                                   bool enable);

/** @} (End of FN_BLADERF2_BIAS_TEE) */

/**
 * @defgroup FN_BLADERF2_LOW_LEVEL Low-level accessors
 *
 * In most cases, higher-level routines should be used. These routines are only
 * intended to support development and testing.
 *
 * Use these routines with great care, and be sure to reference the relevant
 * schematics, data sheets, and source code (i.e., firmware and hdl).
 *
 * Be careful when mixing these calls with higher-level routines that manipulate
 * the same registers/settings.
 *
 * These functions are thread-safe.
 *
 * @{
 */

/**
 * @defgroup FN_BLADERF2_LOW_LEVEL_RFIC RF Integrated Circuit
 *
 * @{
 */

/**
 * Read a RFIC register
 *
 * @param       dev         Device handle
 * @param[in]   address     Register address
 * @param[out]  val         Register value
 *
 * @return 0 on success, value from \ref RETCODES list on failure
 */
API_EXPORT
int CALL_CONV bladerf_get_rfic_register(struct bladerf *dev,
                                        uint16_t address,
                                        uint8_t *val);
/**
 * Write a RFIC register
 *
 * @param       dev         Device handle
 * @param[in]   address     Register address
 * @param[in]   val         Value to write to register
 *
 * @return 0 on success, value from \ref RETCODES list on failure
 */
API_EXPORT
int CALL_CONV bladerf_set_rfic_register(struct bladerf *dev,
                                        uint16_t address,
                                        uint8_t val);

/**
 * Read the temperature from the RFIC
 *
 * @param       dev         Device handle
 * @param[out]  val         Temperature in degrees C
 *
 * @return 0 on success, value from \ref RETCODES list on failure
 */
API_EXPORT
int CALL_CONV bladerf_get_rfic_temperature(struct bladerf *dev, float *val);

/**
 * Read the RSSI for the selected channel from the RFIC
 *
 * @note  This is a relative value, not an absolute value. If an absolute
 *        value (e.g. in dBm) is desired, a calibration should be performed
 *        against a reference signal.
 *
 * @note  See `fpga_common/src/ad936x_params.c` for the RSSI control parameters.
 *
 * Reference: AD9361 Reference Manual UG-570
 *
 * @param       dev         Device handle
 * @param       ch          Channel to query
 * @param[out]  pre_rssi    Preamble RSSI in dB (first calculated RSSI result)
 * @param[out]  sym_rssi    Symbol RSSI in dB (most recent RSSI result)
 *
 * @return 0 on success, value from \ref RETCODES list on failure
 */
API_EXPORT
int CALL_CONV bladerf_get_rfic_rssi(struct bladerf *dev,
                                    bladerf_channel ch,
                                    int32_t *pre_rssi,
                                    int32_t *sym_rssi);

/**
 * Read the CTRL_OUT pins from the RFIC
 *
 * @note  See AD9361 Reference Manual UG-570's "Control Output" chapter for
 *        complete information about this feature.
 *
 * @see   bladerf_set_rfic_register()
 *
 * @param      dev       Device handle
 * @param[out] ctrl_out  Pointer for storing the retrieved value
 *
 * @return 0 on success, value from \ref RETCODES list on failure
 */
API_EXPORT
int CALL_CONV bladerf_get_rfic_ctrl_out(struct bladerf *dev, uint8_t *ctrl_out);

/**
 * RFIC RX FIR filter choices
 */
typedef enum {
    BLADERF_RFIC_RXFIR_BYPASS = 0, /**< No filter */
    BLADERF_RFIC_RXFIR_CUSTOM,     /**< Custom FIR filter (currently unused) */
    BLADERF_RFIC_RXFIR_DEC1,       /**< Decimate by 1 (default) */
    BLADERF_RFIC_RXFIR_DEC2,       /**< Decimate by 2 */
    BLADERF_RFIC_RXFIR_DEC4,       /**< Decimate by 4 */
} bladerf_rfic_rxfir;

/** Default RFIC RX FIR filter */
#define BLADERF_RFIC_RXFIR_DEFAULT BLADERF_RFIC_RXFIR_DEC1

/**
 * RFIC TX FIR filter choices
 */
typedef enum {
    BLADERF_RFIC_TXFIR_BYPASS = 0, /**< No filter (default) */
    BLADERF_RFIC_TXFIR_CUSTOM,     /**< Custom FIR filter (currently unused) */
    BLADERF_RFIC_TXFIR_INT1,       /**< Interpolate by 1 */
    BLADERF_RFIC_TXFIR_INT2,       /**< Interpolate by 2 */
    BLADERF_RFIC_TXFIR_INT4,       /**< Interpolate by 4 */
} bladerf_rfic_txfir;

/** Default RFIC TX FIR filter */
#define BLADERF_RFIC_TXFIR_DEFAULT BLADERF_RFIC_TXFIR_BYPASS

/**
 * Get the current status of the RX FIR filter on the RFIC.
 *
 * @param   dev     Device handle
 * @param   rxfir   RX FIR selection
 *
 * @note  See `fpga_common/src/ad936x_params.c` for FIR parameters.
 *
 * @return 0 on success, value from \ref RETCODES list on failure
 */
API_EXPORT
int CALL_CONV bladerf_get_rfic_rx_fir(struct bladerf *dev,
                                      bladerf_rfic_rxfir *rxfir);

/**
 * Set the RX FIR filter on the RFIC.
 *
 * @param   dev     Device handle
 * @param   rxfir   RX FIR selection
 *
 * @note  See `fpga_common/src/ad936x_params.c` for FIR parameters.
 *
 * @return 0 on success, value from \ref RETCODES list on failure
 */
API_EXPORT
int CALL_CONV bladerf_set_rfic_rx_fir(struct bladerf *dev,
                                      bladerf_rfic_rxfir rxfir);

/**
 * Get the current status of the TX FIR filter on the RFIC.
 *
 * @param   dev     Device handle
 * @param   txfir   TX FIR selection
 *
 * @note  See `fpga_common/src/ad936x_params.c` for FIR parameters.
 *
 * @return 0 on success, value from \ref RETCODES list on failure
 */
API_EXPORT
int CALL_CONV bladerf_get_rfic_tx_fir(struct bladerf *dev,
                                      bladerf_rfic_txfir *txfir);

/**
 * Set the TX FIR filter on the RFIC.
 *
 * @param   dev     Device handle
 * @param   txfir   TX FIR selection
 *
 * @note  See `fpga_common/src/ad936x_params.c` for FIR parameters.
 *
 * @return 0 on success, value from \ref RETCODES list on failure
 */
API_EXPORT
int CALL_CONV bladerf_set_rfic_tx_fir(struct bladerf *dev,
                                      bladerf_rfic_txfir txfir);

/** @} (End of FN_BLADERF2_LOW_LEVEL_RFIC) */

/**
 * @defgroup FN_BLADERF2_LOW_LEVEL_PLL Phase Detector/Freq. Synth Control
 *
 * Reference:
 * http://www.analog.com/media/en/technical-documentation/data-sheets/ADF4002.pdf
 *
 * @{
 */

/**
 * Fetch the lock state of the Phase Detector/Frequency Synthesizer
 *
 * @param       dev         Device handle
 * @param[out]  locked      True if locked, False otherwise
 *
 * @return 0 on success, value from \ref RETCODES list on failure
 */
API_EXPORT
int CALL_CONV bladerf_get_pll_lock_state(struct bladerf *dev, bool *locked);

/**
 * Fetch the state of the Phase Detector/Frequency Synthesizer
 *
 * @param       dev         Device handle
 * @param[out]  enabled     True if enabled, False otherwise
 *
 * @return 0 on success, value from \ref RETCODES list on failure
 */
API_EXPORT
int CALL_CONV bladerf_get_pll_enable(struct bladerf *dev, bool *enabled);

/**
 * Enable the Phase Detector/Frequency Synthesizer
 *
 * Enabling this disables the VCTCXO trimmer DAC, and vice versa.
 *
 * @param       dev         Device handle
 * @param[in]   enable      True to enable, False otherwise
 *
 * @return 0 on success, value from \ref RETCODES list on failure
 */
API_EXPORT
int CALL_CONV bladerf_set_pll_enable(struct bladerf *dev, bool enable);

/**
 * Get the valid range of frequencies for the reference clock input
 *
 * @param       dev         Device handle
 * @param[out]  range       Reference clock frequency range
 *
 * @return 0 on success, value from \ref RETCODES list on failure
 */
API_EXPORT
int CALL_CONV bladerf_get_pll_refclk_range(struct bladerf *dev,
                                           const struct bladerf_range **range);

/**
 * Get the currently-configured frequency for the reference clock
 * input.
 *
 * @param       dev         Device handle
 * @param[out]  frequency   Reference clock frequency
 *
 * @return 0 on success, value from \ref RETCODES list on failure
 */
API_EXPORT
int CALL_CONV bladerf_get_pll_refclk(struct bladerf *dev, uint64_t *frequency);

/**
 * Set the expected frequency for the reference clock input.
 *
 * @param       dev         Device handle
 * @param[in]   frequency   Reference clock frequency
 *
 * @return 0 on success, value from \ref RETCODES list on failure
 */
API_EXPORT
int CALL_CONV bladerf_set_pll_refclk(struct bladerf *dev, uint64_t frequency);

/**
 * Read value from Phase Detector/Frequency Synthesizer
 *
 * The `address` is interpreted as the control bits (DB1 and DB0) used to write
 * to a specific latch.
 *
 * @param       dev         Device handle
 * @param[in]   address     Latch address
 * @param[out]  val         Value to read from
 *
 * @return 0 on success, value from \ref RETCODES list on failure
 */
API_EXPORT
int CALL_CONV bladerf_get_pll_register(struct bladerf *dev,
                                       uint8_t address,
                                       uint32_t *val);

/**
 * Write value to Phase Detector/Frequency Synthesizer
 *
 * The `address` is interpreted as the control bits (DB1 and DB0) used to write
 * to a specific latch.  These bits are masked out in `val`
 *
 * @param       dev         Device handle
 * @param[in]   address     Latch address
 * @param[in]   val         Value to write to
 *
 * @return 0 on success, value from \ref RETCODES list on failure
 */
API_EXPORT
int CALL_CONV bladerf_set_pll_register(struct bladerf *dev,
                                       uint8_t address,
                                       uint32_t val);

/** @} (End of FN_BLADERF2_LOW_LEVEL_PLL) */

/**
 * @defgroup FN_BLADERF2_LOW_LEVEL_POWER_SOURCE Power Multiplexer
 *
 * @{
 */

/**
 * Power sources
 */
typedef enum {
    BLADERF_UNKNOWN,    /**< Unknown; manual observation may be required */
    BLADERF_PS_DC,      /**< DC Barrel Plug */
    BLADERF_PS_USB_VBUS /**< USB Bus */
} bladerf_power_sources;

/**
 * Get the active power source reported by the power multiplexer
 *
 * Reference: http://www.ti.com/product/TPS2115A
 *
 * @param       dev     Device handle
 * @param[out]  val     Value read from power multiplexer
 *
 * @return 0 on success, value from \ref RETCODES list on failure
 */
API_EXPORT
int CALL_CONV bladerf_get_power_source(struct bladerf *dev,
                                       bladerf_power_sources *val);

/** @} (End of FN_BLADERF2_LOW_LEVEL_POWER_SOURCE) */

/**
 * @defgroup FN_BLADERF2_LOW_LEVEL_CLOCK_BUFFER Clock Buffer
 *
 * @{
 */

/**
 * @defgroup FN_BLADERF2_LOW_LEVEL_CLOCK_BUFFER_SELECT Clock input selection
 *
 * @{
 */

/**
 * Available clock sources
 */
typedef enum {
    CLOCK_SELECT_ONBOARD, /**< Use onboard VCTCXO */
    CLOCK_SELECT_EXTERNAL /**< Use external clock input */
} bladerf_clock_select;

/**
 * Get the selected clock source
 *
 * Reference: https://www.silabs.com/documents/public/data-sheets/Si53304.pdf
 *
 * @param       dev     Device handle
 * @param[out]  sel     Clock input source currently in use
 *
 * @return 0 on success, value from \ref RETCODES list on failure
 */
API_EXPORT
int CALL_CONV bladerf_get_clock_select(struct bladerf *dev,
                                       bladerf_clock_select *sel);

/**
 * Set the clock source
 *
 * Reference: https://www.silabs.com/documents/public/data-sheets/Si53304.pdf
 *
 * @param       dev     Device handle
 * @param[in]   sel     Clock input source to use
 *
 * @return 0 on success, value from \ref RETCODES list on failure
 */
API_EXPORT
int CALL_CONV bladerf_set_clock_select(struct bladerf *dev,
                                       bladerf_clock_select sel);

/** @} (End of FN_BLADERF2_LOW_LEVEL_CLOCK_BUFFER_SELECT) */

/**
 * @defgroup FN_BLADERF2_LOW_LEVEL_CLOCK_BUFFER_OUTPUT Clock output control
 *
 * @{
 */

/**
 * Get the current state of the clock output
 *
 * @param       dev     Device handle
 * @param[out]  state   Clock output state
 *
 * @return 0 on success, value from \ref RETCODES list on failure
 */
API_EXPORT
int CALL_CONV bladerf_get_clock_output(struct bladerf *dev, bool *state);

/**
 * Set the clock output (enable/disable)
 *
 * @param       dev     Device handle
 * @param[in]   enable  Clock output enable
 *
 * @return 0 on success, value from \ref RETCODES list on failure
 */
API_EXPORT
int CALL_CONV bladerf_set_clock_output(struct bladerf *dev, bool enable);

/** @} (End of FN_BLADERF2_LOW_LEVEL_CLOCK_BUFFER_OUTPUT) */

/** @} (End of FN_BLADERF2_LOW_LEVEL_CLOCK_BUFFER) */

/**
 * @defgroup FN_BLADERF2_LOW_LEVEL_PMIC Power Monitoring
 *
 * @{
 */

/**
 * Register identifiers for PMIC
 */
typedef enum {
    BLADERF_PMIC_CONFIGURATION, /**< Configuration register (uint16_t) */
    BLADERF_PMIC_VOLTAGE_SHUNT, /**< Shunt voltage (float) */
    BLADERF_PMIC_VOLTAGE_BUS,   /**< Bus voltage (float) */
    BLADERF_PMIC_POWER,         /**< Load power (float) */
    BLADERF_PMIC_CURRENT,       /**< Load current (float) */
    BLADERF_PMIC_CALIBRATION,   /**< Calibration (uint16_t) */
} bladerf_pmic_register;

/**
 * Read value from Power Monitor IC
 *
 * Reference: http://www.ti.com/product/INA219
 *
 * @param       dev     Device handle
 * @param[in]   reg     Register to read from
 * @param[out]  val     Value read from PMIC
 *
 * @return 0 on success, value from \ref RETCODES list on failure
 */
API_EXPORT
int CALL_CONV bladerf_get_pmic_register(struct bladerf *dev,
                                        bladerf_pmic_register reg,
                                        void *val);

/** @} (End of FN_BLADERF2_LOW_LEVEL_PMIC) */

/**
 * @defgroup FN_BLADERF2_LOW_LEVEL_RF_SWITCHING RF Switching Control
 *
 * @{
 */

/**
 * RF switch configuration structure
 */
typedef struct {
    uint32_t tx1_rfic_port; /**< Active TX1 output from RFIC */
    uint32_t tx1_spdt_port; /**< RF switch configuration for the TX1 path */
    uint32_t tx2_rfic_port; /**< Active TX2 output from RFIC */
    uint32_t tx2_spdt_port; /**< RF switch configuration for the TX2 path */
    uint32_t rx1_rfic_port; /**< Active RX1 input to RFIC */
    uint32_t rx1_spdt_port; /**< RF switch configuration for the RX1 path */
    uint32_t rx2_rfic_port; /**< Active RX2 input to RFIC */
    uint32_t rx2_spdt_port; /**< RF switch configuration for the RX2 path */
} bladerf_rf_switch_config;

/**
 * Read the current RF switching configuration from the bladeRF hardware.
 *
 * Queries both the RFIC and the RF switch and passes back a
 * bladerf_rf_switch_config stucture.
 *
 * @param       dev     Device handle
 * @param[out]  config  Switch configuration struct
 *
 * @return 0 on success, value from \ref RETCODES list on failure
 */
API_EXPORT
int CALL_CONV bladerf_get_rf_switch_config(struct bladerf *dev,
                                           bladerf_rf_switch_config *config);

/** @} (End of FN_BLADERF2_LOW_LEVEL_RF_SWITCHING) */

/** @} (End of FN_BLADERF2_LOW_LEVEL) */

/**
 * @defgroup FN_BLADERF2_SWEEP Wideband spectrum sweep
 *
 * Fast frequency sweep built on AD9361 Fastlock profiles with device-side
 * FFT and power reduction. A sweep is prepared once with
 * bladerf_sweep_plan(), which resolves requested parameters into the actual
 * hardware/DSP values and caches the Quick Tune profiles, and then executed
 * repeatedly with bladerf_sweep_run().
 *
 * Only bladeRF 2.0 RX channels are supported; other devices return
 * ::BLADERF_ERR_UNSUPPORTED.
 *
 * @{
 */

/**
 * Power detectors computed per bin across the FFT frames of one LO dwell.
 * Values may be OR'd together; zero and unknown bits are invalid.
 */
typedef enum {
    BLADERF_SWEEP_POWER_AVG = 1u << 0, /**< Linear-domain average */
    BLADERF_SWEEP_POWER_MAX = 1u << 1, /**< Linear-domain maximum */
} bladerf_sweep_power_mask_t;

/**
 * Unit of the returned power values
 */
typedef enum {
    /** Uncalibrated dB relative to full scale, per FFT bin */
    BLADERF_SWEEP_POWER_DBFS_PER_BIN = 0,
    /** Reserved until a calibration implementation exists */
    BLADERF_SWEEP_POWER_DBM_PER_BIN = 1,
} bladerf_sweep_power_unit_t;

/**
 * @defgroup BLADERF_SWEEP_SPUR Spur filter selection (bladerf_sweep_config.spur_filter)
 *
 * Three kinds of receiver-generated lines are removed from the stitched
 * spectrum by default; each can be selected individually.
 *
 * - LO: the RX LO leaks into the baseband DC bin of every tile and the
 *   RFIC DC-offset tracking does not settle within a fast dwell, so that
 *   bin and (through the Hann window) its two neighbours read high
 *   (measured on an xA4: median +5 dB, up to +34 dB; the adjacent bins
 *   +4/+28 dB). The bin and `lo_spur_bins` neighbours on each side are
 *   replaced by the dB-linear interpolation of the two bins beyond either
 *   edge; the grid stays contiguous.
 * - CLOCK: the ADC sample clock (and its half) and the 38.4 MHz VCTCXO
 *   reference leak into the RX front end; lines appear at every multiple of
 *   actual_sample_rate_hz / 2 and of 38.4 MHz regardless of the LO
 *   (terminated xA4 input, 61.44 MS/s, 400 MHz–6 GHz: 61 sample-clock
 *   lines up to +30 dB, 78 reference lines up to +25 dB; the same lines
 *   appear in conventional IQ captures). The bin nearest each multiple and
 *   `clock_spur_bins` neighbours are interpolated the same way.
 * - CAL: lines recorded by a terminated-input calibration stored in the
 *   device's SPI flash (bladerf_sweep_spur_cal_run()). For every recorded
 *   line at the current sample rate and (nearest) gain, a bin that does
 *   not exceed the recorded level by more than the gate is interpolated;
 *   a bin that does is kept and the recorded spur power is subtracted, so
 *   real signals on a spur frequency survive. Takes precedence over CLOCK
 *   for the bins it covers. Ignored when no calibration is stored.
 *
 * A zero `spur_filter` selects the default (all three);
 * ::BLADERF_SWEEP_SPUR_NONE disables all filtering.
 * @{
 */
#define BLADERF_SWEEP_SPUR_DEFAULT 0u
#define BLADERF_SWEEP_SPUR_LO (1u << 0)
#define BLADERF_SWEEP_SPUR_CLOCK (1u << 1)
#define BLADERF_SWEEP_SPUR_CAL (1u << 2)
#define BLADERF_SWEEP_SPUR_ALL \
    (BLADERF_SWEEP_SPUR_LO | BLADERF_SWEEP_SPUR_CLOCK | BLADERF_SWEEP_SPUR_CAL)
#define BLADERF_SWEEP_SPUR_NONE (1u << 7)
/** @} */

/**
 * Requested sweep configuration. Every field is a user input; values that
 * can be derived from these are reported in ::bladerf_sweep_plan instead.
 * A zero-initialized structure selects the defaults of the optional fields.
 *
 * RX gain is not part of the configuration: the sweep uses the gain and
 * gain mode set with bladerf_set_gain() / bladerf_set_gain_mode() on the
 * swept channel(s). Manual gain is recommended; AGC does not settle within
 * a dwell.
 */
struct bladerf_sweep_config {
    uint64_t start_freq_hz; /**< Requested center of output bin 0 */
    uint64_t stop_freq_hz;  /**< Inclusive upper bound for bin centers */

    uint32_t sample_rate_hz;      /**< Requested ADC/DSP sample rate */
    uint32_t usable_bandwidth_hz; /**< Digital bandwidth retained per step */

    uint64_t dwell_time_ns; /**< Detector integration time per LO step */

    uint32_t fft_size; /**< FFT length; must be supported by the FPGA */

    bladerf_sweep_power_mask_t power_mask; /**< Detectors to compute */

    /** Sweep both RX channels: every LO step integrates RX1, then RX2
     *  (they share the RX LO), and the result holds one set of detector
     *  planes per channel. The plan channel must be RX(0). Default false:
     *  only the plan channel (RX(0) or RX(1)) is swept. */
    bool rx_both;

    /** Spur filters, see \ref BLADERF_SWEEP_SPUR; 0 = default (all) */
    uint32_t spur_filter;

    /** Half-width of the replaced region at each tile LO for the LO filter,
     *  in bins; 0 selects the default of 1 (the spur itself). Next to it
     *  the zero-IF DC offset leaves a one-sided shoulder of about +3 dB over
     *  bins +2..+10 of each tile; with keep_tile_shape off (the default) the
     *  tile flattening removes it, so a wider value only adds synthetic
     *  bins. Maximum 16. */
    uint8_t lo_spur_bins;

    /** Half-width of the replaced region around each clock harmonic for
     *  the CLOCK filter, in bins; 0 selects the default of 1 (the three
     *  strongest harmonics leave +6..+9 dB skirts, 2 removes them).
     *  Maximum 16. */
    uint8_t clock_spur_bins;

    /** Keep the raw per-tile response. By default (false) the library
     *  flattens each tile: the receiver's noise floor rises by about 1.5 dB
     *  toward the edges of every tile (measured at 61.44 MS/s / 40 MHz
     *  usable), which shows as a seam at each LO step. The tile profile is
     *  estimated from the sweep itself (median over all tiles at each bin
     *  offset, smoothed) and its excess over the tile centre is subtracted
     *  as noise power, so strong signals are not attenuated. Set true to
     *  disable (raw tiles). */
    bool keep_tile_shape;
};

/**
 * Resolved sweep plan. Actual values may differ from the requested ones
 * because of hardware quantization; applications must use these.
 *
 * Output bin `k` is centered at `output_start_freq_hz + k * bin_width_hz`.
 * Detector planes are stored back to back in the result, channel-major:
 * for each swept channel (RX1 first) the AVG plane when requested, then
 * the MAX plane, each `output_bin_count` values long. Value index of bin
 * `k` of plane `p` (0 = first requested) of channel `c` is
 * `(c * planes + p) * output_bin_count + k`.
 */
struct bladerf_sweep_plan {
    uint64_t plan_id; /**< Opaque; identifies the cached device state */

    struct bladerf_sweep_config requested; /**< Copy of the request */

    uint32_t actual_sample_rate_hz;     /**< Sample rate in use */
    uint32_t actual_rx_rf_bandwidth_hz; /**< AD9361 RX RF bandwidth in use */

    uint64_t actual_dwell_time_ns; /**< FFT-frame-aligned integration time */

    double bin_width_hz; /**< actual_sample_rate_hz / fft_size */

    uint32_t usable_bins;              /**< Odd number of bins kept per step */
    double actual_usable_bandwidth_hz; /**< usable_bins * bin_width_hz */

    uint32_t fft_frames_per_step; /**< Complete FFT frames per dwell */
    uint64_t samples_per_step;    /**< fft_frames_per_step * fft_size */

    double sweep_step_hz; /**< Nominal LO step between regular positions */

    uint32_t step_count; /**< Physical LO positions in one sweep */

    double output_start_freq_hz; /**< Center frequency of output bin 0 */
    uint32_t output_bin_count;   /**< Bins returned per detector plane */

    size_t result_value_count;  /**< Floats needed for all detector planes */
    size_t result_buffer_bytes; /**< result_value_count * sizeof(float) */

    bladerf_sweep_power_unit_t power_unit; /**< Unit of returned values */

    uint32_t channel_count; /**< Swept RX channels (1, or 2 with `rx_both`) */
};

/** @defgroup BLADERF_SWEEP_STATUS Sweep result status flags
 * @{ */
/** The device executed the LO sequence but produced no spectrum data
 *  (`power_count_values` is 0) */
#define BLADERF_SWEEP_STATUS_NO_SPECTRUM (1u << 0)
/** At least one step started later than scheduled */
#define BLADERF_SWEEP_STATUS_LATE (1u << 1)
/** At least one step found the RF PLL unlocked */
#define BLADERF_SWEEP_STATUS_UNLOCKED (1u << 2)
/** Spectrum of at least one step was not received; its output bins hold
 *  -INFINITY (dB units). `completed_steps` counts the steps received. */
#define BLADERF_SWEEP_STATUS_MISSING_STEPS (1u << 3)
/** At least one step frame failed validation and was discarded */
#define BLADERF_SWEEP_STATUS_CORRUPT (1u << 4)
/** The FPGA FFT saturated during at least one step */
#define BLADERF_SWEEP_STATUS_FFT_OVERFLOW (1u << 5)
/** The device restarted or delayed at least one dwell because the step
 *  trigger arrived while the previous step was still being processed */
#define BLADERF_SWEEP_STATUS_DWELL_RESTARTED (1u << 6)
/** The stored spur calibration was applied to this sweep (CAL filter) */
#define BLADERF_SWEEP_STATUS_SPUR_CAL_APPLIED (1u << 7)
/** @} */

/**
 * Counters of the internal spectrum stream, accumulated over all
 * bladerf_sweep_run() calls since bladerf_sweep_plan(). Diagnostics only.
 */
struct bladerf_sweep_stream_stats {
    uint64_t bytes_received;     /**< Sample-stream bytes read from the device */
    uint64_t frames_received;    /**< Step frames accepted */
    uint64_t frames_corrupt;     /**< Frames rejected (bad header or checksum) */
    uint64_t resyncs;            /**< Times the parser had to search for a frame start */
    uint64_t steps_missing;      /**< Expected steps for which no frame arrived */
    uint64_t steps_duplicate;    /**< Frames for a step already received in the sweep */
    uint64_t frames_foreign;     /**< Frames belonging to another sweep sequence */
    uint64_t dwells_restarted;   /**< Frames flagged as restarted or late-triggered */
    uint64_t fft_overflows;      /**< Frames flagged with FFT saturation */
    uint64_t sync_timeouts;      /**< Sample-stream reads that timed out */
};

/**
 * One completed sweep. `power` is caller-provided storage of at least
 * `plan.result_value_count` values.
 */
struct bladerf_sweep_result {
    uint64_t sequence; /**< Monotonic completed-sweep counter */

    bladerf_timestamp timestamp; /**< Device timestamp of the first step */

    uint32_t status_flags;    /**< \ref BLADERF_SWEEP_STATUS flags */
    uint32_t completed_steps; /**< Steps completed in this sweep */

    float *power; /**< Caller-provided output storage */

    size_t power_capacity_values; /**< Capacity of `power`, in values */
    size_t power_count_values;    /**< Values written to `power` */
};

/**
 * Validate a sweep request, resolve actual hardware/DSP parameters and
 * prepare the device for repeated sweeps.
 *
 * This call may change device state: the RX sample rate and RX RF bandwidth
 * are set according to the request, one Quick Tune profile is created per
 * LO position (the channel is left tuned to the last one), and any previous
 * sweep plan on the device becomes stale. It does not start an acquisition.
 *
 * A plan becomes stale, and is rejected by bladerf_sweep_run(), when the
 * sample rate, bandwidth, tuning mode or RF port of the device is changed
 * afterwards, or when bladerf_get_quick_tune() is called directly.
 *
 * @param       dev     Device handle
 * @param[in]   ch      RX channel to sweep: ::BLADERF_CHANNEL_RX(0) or
 *                      ::BLADERF_CHANNEL_RX(1); RX(0) when `rx_both` is set
 * @param[in]   config  Requested configuration
 * @param[out]  plan    Resolved plan
 *
 * @return 0 on success, ::BLADERF_ERR_INVAL on an invalid request,
 *         ::BLADERF_ERR_RANGE if an LO position is outside the tuning range,
 *         ::BLADERF_ERR_UNSUPPORTED for an unsupported device, FFT size or
 *         step count, or when the loaded FPGA image has no sweep detector
 *         (the `sweep` FPGA revision is required), or another value from
 *         \ref RETCODES list on failure
 */
API_EXPORT
int CALL_CONV bladerf_sweep_plan(struct bladerf *dev,
                                 bladerf_channel ch,
                                 const struct bladerf_sweep_config *config,
                                 struct bladerf_sweep_plan *plan);

/**
 * Prepare a sweep over caller-supplied LO positions, reusing Quick Tune
 * profiles the application already created with bladerf_get_quick_tune().
 *
 * No tuning is performed and no profile is allocated: the sample rate, RF
 * bandwidth and profiles of the application are left untouched, so the same
 * profiles stay valid for bladerf_schedule_retune().
 *
 * Each LO owns the output bins up to the midpoint to its neighbours.
 * `usable_bandwidth_hz` bounds the LO spacing and may exceed the RF
 * bandwidth. A bin is reported on the grid `start_freq_hz + i * bin_width`,
 * so its frequency is accurate to half a bin.
 *
 * @param       dev         Device handle
 * @param[in]   ch          As for bladerf_sweep_plan()
 * @param[in]   config      Requested configuration; `sample_rate_hz` must
 *                          equal the current sample rate
 * @param[in]   lo_hz       LO of each step, strictly increasing, within
 *                          [start_freq_hz, stop_freq_hz]
 * @param[in]   quick_tunes Profile of each LO, taken at the current sample
 *                          rate. Their `nios_profile` numbers must be
 *                          consecutive (modulo 256).
 * @param[in]   count       Number of steps, 1 to 256
 * @param[out]  plan        Resolved plan
 *
 * @return 0 on success, ::BLADERF_ERR_INVAL on an invalid request, or as for
 *         bladerf_sweep_plan()
 */
API_EXPORT
int CALL_CONV bladerf_sweep_plan_profiles(
    struct bladerf *dev,
    bladerf_channel ch,
    const struct bladerf_sweep_config *config,
    const uint64_t *lo_hz,
    const struct bladerf_quick_tune *quick_tunes,
    uint32_t count,
    struct bladerf_sweep_plan *plan);

/**
 * Execute one complete sweep using a prepared plan and return the stitched
 * spectrum. Repeated calls with the same plan reuse the cached profiles.
 *
 * The LO sequence runs autonomously on the device while the FPGA computes
 * the detectors and streams one compact step frame per LO position over
 * the normal RX sample path. The first call takes over the RX channel: it
 * configures the synchronous RX interface (replacing any previous
 * bladerf_sync_config() for RX), selects the FFT RX mux and enables the
 * channel. The channel stays in this state between sweeps so that
 * repeated sweeps start immediately; call bladerf_sweep_stop() to return
 * the channel to normal use.
 *
 * Output values are in `plan.power_unit` (dBFS per bin, uncalibrated);
 * bins of steps that were not received hold -INFINITY and
 * ::BLADERF_SWEEP_STATUS_MISSING_STEPS is set. 0 dBFS/bin is the power of
 * a bin-centered CW that drives the 12-bit ADC to full scale (amplitude
 * 2047 in SC16 Q11); the linear full-scale ratio is 10^(value/10). With a
 * known RX gain G and the RFIC full-scale input level P_fs(G) in dBm, the
 * input-referred power of a bin is value + P_fs(G); see the sweep API guide
 * for the measured calibration procedure.
 *
 * With `rx_both` each channel's planes follow the channel-major layout
 * documented at ::bladerf_sweep_plan; the two channels are integrated one
 * after the other at every LO position, so the sweep takes longer than a
 * single-channel sweep by one dwell plus one frame emission per step.
 *
 * @param       dev         Device handle
 * @param[in]   ch          RX channel given to bladerf_sweep_plan()
 * @param[in]   plan        Plan returned by bladerf_sweep_plan()
 * @param[out]  result      Result; `power` and `power_capacity_values` must
 *                          be set by the caller
 * @param[in]   timeout_ms  Timeout for the whole sweep, in milliseconds
 *
 * @return 0 on success, ::BLADERF_ERR_INVAL if the plan is stale or the
 *         result capacity is too small, ::BLADERF_ERR_TIMEOUT if the sweep
 *         did not finish in time (it is stopped), ::BLADERF_ERR_UNSUPPORTED
 *         if the FPGA has no sweep engine, or a value from \ref RETCODES
 */
API_EXPORT
int CALL_CONV bladerf_sweep_run(struct bladerf *dev,
                                bladerf_channel ch,
                                const struct bladerf_sweep_plan *plan,
                                struct bladerf_sweep_result *result,
                                unsigned int timeout_ms);

/**
 * Leave sweep mode: stop the device-side sweep engine, disable the RX
 * channel and return the RX mux to baseband. Safe to call when no sweep
 * is active. The plan stays valid for later bladerf_sweep_run() calls.
 *
 * @param       dev     Device handle
 *
 * @return 0 on success, value from \ref RETCODES list on failure
 */
API_EXPORT
int CALL_CONV bladerf_sweep_stop(struct bladerf *dev);

/**
 * Read the spectrum stream counters of the current sweep plan.
 *
 * @param       dev     Device handle
 * @param[out]  stats   Counters
 *
 * @return 0 on success, ::BLADERF_ERR_INVAL if no plan exists, or a value
 *         from \ref RETCODES list on failure
 */
API_EXPORT
int CALL_CONV bladerf_sweep_get_stream_stats(struct bladerf *dev,
                                             struct bladerf_sweep_stream_stats *stats);

/**
 * Device-side timing of the most recent sweep, in RX timestamp ticks
 * (one tick per sample at the RX sample rate). Diagnostics only.
 */
struct bladerf_sweep_timing {
    uint32_t profile_load_last_ticks; /**< Last Fastlock profile load (SPI) */
    uint32_t profile_load_max_ticks;  /**< Longest profile load in the sweep */
    uint32_t activate_last_ticks;     /**< Last step: scheduled time to LO active */
    uint32_t activate_max_ticks;      /**< Longest such delay in the sweep */
    /** Micro-benchmarks run on request (bladerf_sweep_run_benchmarks()),
     *  ticks per 100 iterations: SPI arbiter lock/unlock, 1-byte RFIC
     *  write, 4-byte RFIC write, timestamp read, 1-byte RFIC read */
    uint32_t bench_ticks[5];
};

/**
 * Run the device-side micro-benchmarks reported by bladerf_sweep_get_timing()
 * (about 200 harmless RFIC register accesses; diagnostics only).
 *
 * @param       dev     Device handle
 *
 * @return 0 on success, value from \ref RETCODES list on failure
 */
API_EXPORT
int CALL_CONV bladerf_sweep_run_benchmarks(struct bladerf *dev);

/**
 * Override the device-side step timing policy (diagnostics and
 * characterization only; the defaults are the measured values and
 * applications should not need this). Takes effect at the next
 * bladerf_sweep_run().
 *
 * @param       dev          Device handle
 * @param[in]   settle_us    Time after each LO change before the detector
 *                           starts integrating (rounded up to whole FFT
 *                           frames); 0 restores the default (400 us)
 * @param[in]   min_step_us  Floor on the LO step period; 0 restores the
 *                           default (350 us)
 *
 * @return 0 on success, value from \ref RETCODES list on failure
 */
API_EXPORT
int CALL_CONV bladerf_sweep_set_timing_policy(struct bladerf *dev,
                                              uint32_t settle_us,
                                              uint32_t min_step_us);

/**
 * Read the device-side timing counters of the most recent sweep.
 *
 * @param       dev     Device handle
 * @param[out]  timing  Counters
 *
 * @return 0 on success, value from \ref RETCODES list on failure
 */
API_EXPORT
int CALL_CONV bladerf_sweep_get_timing(struct bladerf *dev,
                                       struct bladerf_sweep_timing *timing);

/** bladerf_sweep_set_acc_shift(): let the library choose the shift */
#define BLADERF_SWEEP_ACC_SHIFT_AUTO 127

/**
 * Override the AVG detector readout shift (diagnostics only). The device
 * sums |X|^2 over the dwell in 41-bit words and returns 32 bits of
 * (sum * 2^-shift), saturated. By default the library picks the most
 * negative shift (left shift) that cannot saturate for 12-bit ADC data,
 * which puts the integer floor of the AVG plane below the ADC noise. A
 * forced shift is only needed for signals outside the 12-bit ADC range
 * (e.g. the digital loopback). Takes effect at the next
 * bladerf_sweep_run().
 *
 * @param       dev        Device handle
 * @param[in]   acc_shift  Shift, -8 to 7, or ::BLADERF_SWEEP_ACC_SHIFT_AUTO
 *
 * @return 0 on success, value from \ref RETCODES list on failure
 */
API_EXPORT
int CALL_CONV bladerf_sweep_set_acc_shift(struct bladerf *dev, int acc_shift);

/**
 * Diagnostic record of one executed sweep step, as logged by the device
 */
struct bladerf_sweep_step {
    bladerf_timestamp timestamp; /**< Time the new LO became active */
    uint32_t step;               /**< Step index within the sweep */
    uint32_t late_ticks;         /**< Ticks from scheduled time to LO active */
    bool unlocked;               /**< RF PLL was unlocked before this step */
};

/**
 * Read back the device's per-step log of the most recent bladerf_sweep_run().
 * Intended for timing diagnostics; the log holds at most 256 steps.
 *
 * @param       dev        Device handle
 * @param[out]  steps      Caller-provided array
 * @param[in]   max_steps  Capacity of `steps`
 * @param[out]  count      Number of entries written
 *
 * @return 0 on success, value from \ref RETCODES list on failure
 */
API_EXPORT
int CALL_CONV bladerf_sweep_get_step_log(struct bladerf *dev,
                                         struct bladerf_sweep_step *steps,
                                         size_t max_steps,
                                         size_t *count);

/** Limits of the spur calibration record */
#define BLADERF_SWEEP_SPUR_CAL_MAX_RATES 8
#define BLADERF_SWEEP_SPUR_CAL_MAX_GAINS 16

/**
 * Summary of the spur calibration stored in the device's SPI flash (last
 * erase block, outside the firmware, calibration-page and FPGA regions)
 */
struct bladerf_sweep_spur_cal_info {
    bool present;        /**< A valid record was found */
    bool serial_matches; /**< Its serial number is this device's */
    char serial[33];     /**< Serial number recorded at calibration */
    uint64_t timestamp;  /**< Calibration time, seconds since the Unix epoch */
    uint32_t rates_hz[BLADERF_SWEEP_SPUR_CAL_MAX_RATES]; /**< Calibrated sample rates */
    unsigned rate_count;
    int gains_db[BLADERF_SWEEP_SPUR_CAL_MAX_GAINS]; /**< Calibrated RX gains */
    unsigned gain_count;
    unsigned channel_mask;  /**< Bit 0: RX1 calibrated, bit 1: RX2 */
    uint16_t repetitions;   /**< Sweeps averaged per point */
    float gate_db;          /**< Gate used by the CAL filter */
    uint32_t entries;       /**< Recorded lines */
    uint32_t bytes_used;    /**< Record size */
    uint32_t bytes_capacity;/**< Flash block size available */
    uint32_t flash_address; /**< Record location */
};

/**
 * Read the spur calibration summary (flash is read; no FPGA required).
 *
 * @return 0 on success (check `info->present`), value from \ref RETCODES
 */
API_EXPORT
int CALL_CONV bladerf_sweep_spur_cal_info(struct bladerf *dev,
                                          struct bladerf_sweep_spur_cal_info *info);

/**
 * Estimate the duration and the worst-case record size of a calibration
 * run over the given sample rates and gains.
 *
 * @param[out]  seconds         Estimated time for `channel_count` channels
 * @param[out]  bytes_worst     Record size if every point yields 300 lines
 * @param[out]  bytes_capacity  Flash capacity for the record
 *
 * @return 0, or ::BLADERF_ERR_INVAL for too many rates/gains, or
 *         ::BLADERF_ERR_MEM if `bytes_worst` exceeds the capacity
 */
API_EXPORT
int CALL_CONV bladerf_sweep_spur_cal_estimate(struct bladerf *dev,
                                              const uint32_t *rates_hz,
                                              unsigned rate_count,
                                              const int *gains_db,
                                              unsigned gain_count,
                                              unsigned channel_count,
                                              unsigned repetitions,
                                              double *seconds,
                                              uint32_t *bytes_worst,
                                              uint32_t *bytes_capacity);

/** Progress callback of bladerf_sweep_spur_cal_run(): `stage` describes the
 *  current step, `fraction` is 0..1 */
typedef void (*bladerf_sweep_spur_cal_progress)(void *arg,
                                                const char *stage,
                                                double fraction);

/**
 * Measure the receiver's own spectral lines on one RX channel, whose input
 * must be terminated (50 ohm). For every sample rate and gain, `repetitions`
 * full 400 MHz–6 GHz sweeps are averaged with all spur filters off; lines
 * more than 6 dB above the local floor whose level is stable (standard
 * deviation over the sweeps <= 3 dB) are recorded; the tile LO bins are
 * skipped (handled by the LO filter). The result replaces this channel's
 * entries in a pending record (which starts from the stored record when
 * its serial matches); call bladerf_sweep_spur_cal_store() to write it.
 * The device is left in sweep mode; call bladerf_sweep_stop().
 *
 * @return 0 on success, ::BLADERF_ERR_MEM if the pending record would not
 *         fit in flash, or a value from \ref RETCODES list
 */
API_EXPORT
int CALL_CONV bladerf_sweep_spur_cal_run(struct bladerf *dev,
                                         bladerf_channel ch,
                                         const uint32_t *rates_hz,
                                         unsigned rate_count,
                                         const int *gains_db,
                                         unsigned gain_count,
                                         unsigned repetitions,
                                         bladerf_sweep_spur_cal_progress progress,
                                         void *arg);

/**
 * Write the pending calibration record to flash (last erase block) and
 * make it the active record.
 *
 * @return 0 on success, ::BLADERF_ERR_INVAL if nothing is pending, or a
 *         value from \ref RETCODES list
 */
API_EXPORT
int CALL_CONV bladerf_sweep_spur_cal_store(struct bladerf *dev);

/**
 * Erase the stored calibration record and drop the pending/active one.
 */
API_EXPORT
int CALL_CONV bladerf_sweep_spur_cal_erase(struct bladerf *dev);

/**
 * Configure the device-side FFT power detector used by the FFT RX mux
 * modes. Intended for bring-up and diagnostics; bladerf_sweep_run()
 * programs it from the plan.
 *
 * @param       dev              Device handle
 * @param[in]   frames_per_dwell FFT frames integrated per dwell (1-255);
 *                               0 streams raw FFT bins instead
 * @param[in]   power_mask       Detector planes to emit
 * @param[in]   window           Apply the Hann window
 * @param[in]   acc_shift        Shift applied to the AVG sum (-8 to 7);
 *                               AVG = sum * 2^-acc_shift, saturated to
 *                               32 bits
 *
 * @return 0 on success, value from \ref RETCODES list on failure
 */
API_EXPORT
int CALL_CONV bladerf_sweep_dsp_config(struct bladerf *dev,
                                       uint8_t frames_per_dwell,
                                       bladerf_sweep_power_mask_t power_mask,
                                       bool window,
                                       int8_t acc_shift);

/** @} (End of FN_BLADERF2_SWEEP) */

/** @} (End of BLADERF2) */

#endif /* BLADERF2_H_ */
