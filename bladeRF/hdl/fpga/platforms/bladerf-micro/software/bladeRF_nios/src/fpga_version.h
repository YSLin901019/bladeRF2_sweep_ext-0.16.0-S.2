/* This file defines the FPGA version number.
 * In the future, this could/should moved to a QSYS port */
#ifndef BLADERF_FPGA_VERSION_H_
#define BLADERF_FPGA_VERSION_H_

#include <stdint.h>

#define FPGA_VERSION_ID         0x7777
#define FPGA_VERSION_MAJOR      0
#define FPGA_VERSION_MINOR      16
/* bladeRF2_sweep_ext project images (sweep and hosted revisions) encode their
 * release "0.16.0-S.<n>" (derived from Nuand FPGA 0.16.0) as patch = 100 + n,
 * so a stock libbladeRF shows 0.16.10n while the project's libbladeRF shows
 * 0.16.0-S.n. Stock Nuand images use patch < 100. */
#define FPGA_VERSION_PATCH      102
#define FPGA_VERSION ((uint32_t)( FPGA_VERSION_MAJOR        | \
                                 (FPGA_VERSION_MINOR << 8)  | \
                                 (FPGA_VERSION_PATCH << 16) ) )
#endif
