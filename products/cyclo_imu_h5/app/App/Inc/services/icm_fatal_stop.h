/* SPDX-License-Identifier: Apache-2.0 */
#ifndef ICM_FATAL_STOP_H
#define ICM_FATAL_STOP_H

#include <stdint.h>

#define ICM_FATAL_SNAPSHOT_MAGIC UINT32_C(0x494d5546)
#define ICM_FATAL_SNAPSHOT_VERSION 1u

typedef enum {
    ICM_FATAL_HARDFAULT = 1,
    ICM_FATAL_NMI = 2,
    ICM_FATAL_MEMMANAGE = 3,
    ICM_FATAL_BUSFAULT = 4,
    ICM_FATAL_USAGEFAULT = 5,
    ICM_FATAL_ERROR_HANDLER = 6
} icm_fatal_reason_t;

/* RAM only, valid until an explicit reset/power loss; read through SWD.
 * SCB address registers are meaningful only when their CFSR valid bits are set.
 * No exception-stack dereference: stacking itself may have failed.
 */
typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t reason;
    uint32_t exception;
    uint32_t cfsr;
    uint32_t hfsr;
    uint32_t mmfar;
    uint32_t bfar;
    uint32_t icsr;
    uint32_t shcsr;
    uint32_t msp;
    uint32_t psp;
} icm_fatal_snapshot_t;

extern volatile icm_fatal_snapshot_t icm_fatal_snapshot;

__attribute__((noreturn)) void icm_fatal_stop(icm_fatal_reason_t reason);

#endif
