/* SPDX-License-Identifier: Apache-2.0 */
#include "icm_fatal_stop.h"
#include "main.h"
#include <assert.h>
#include <setjmp.h>
#include <stdio.h>

test_scb_t test_scb;
static jmp_buf halted;
static unsigned interrupts_disabled, committed;
static uint32_t exception;

void __disable_irq(void) { interrupts_disabled = 1u; }
uint32_t __get_IPSR(void) { assert(interrupts_disabled); return exception; }
uint32_t __get_MSP(void) { return UINT32_C(0x20001200); }
uint32_t __get_PSP(void) { return UINT32_C(0x20002400); }
void __DMB(void) { assert(icm_fatal_snapshot.magic == 0u); }
void __DSB(void)
{
    assert(icm_fatal_snapshot.magic == ICM_FATAL_SNAPSHOT_MAGIC);
    committed = 1u;
}
void __NOP(void)
{
    assert(interrupts_disabled && committed);
    longjmp(halted, 1);
}

int main(void)
{
    _Static_assert(sizeof(icm_fatal_snapshot_t) == 48u,
                   "SWD fault snapshot must stay twelve 32-bit words");
    const icm_fatal_reason_t reasons[] = {
        ICM_FATAL_HARDFAULT, ICM_FATAL_NMI, ICM_FATAL_MEMMANAGE,
        ICM_FATAL_BUSFAULT, ICM_FATAL_USAGEFAULT, ICM_FATAL_ERROR_HANDLER
    };
    test_scb = (test_scb_t){
        .CFSR = UINT32_C(0x8200), .HFSR = UINT32_C(0x40000000),
        .MMFAR = UINT32_C(0x20080000), .BFAR = UINT32_C(0x60000000),
        .ICSR = 3u, .SHCSR = UINT32_C(0x70000)
    };
    for (volatile unsigned i = 0u;
         i < sizeof(reasons) / sizeof(reasons[0]); ++i) {
        interrupts_disabled = committed = 0u;
        exception = i == 5u ? 0u : i + 2u;
        if (setjmp(halted) == 0) {
            icm_fatal_stop(reasons[i]);
        }
        assert(icm_fatal_snapshot.version == ICM_FATAL_SNAPSHOT_VERSION);
        assert(icm_fatal_snapshot.reason == (uint32_t)reasons[i]);
        assert(icm_fatal_snapshot.exception == exception);
        assert(icm_fatal_snapshot.cfsr == test_scb.CFSR);
        assert(icm_fatal_snapshot.hfsr == test_scb.HFSR);
        assert(icm_fatal_snapshot.mmfar == test_scb.MMFAR);
        assert(icm_fatal_snapshot.bfar == test_scb.BFAR);
        assert(icm_fatal_snapshot.icsr == test_scb.ICSR);
        assert(icm_fatal_snapshot.shcsr == test_scb.SHCSR);
        assert(icm_fatal_snapshot.msp == UINT32_C(0x20001200));
        assert(icm_fatal_snapshot.psp == UINT32_C(0x20002400));
    }
    puts("REV07 fatal-stop capture/commit tests passed (six fatal reasons)");
    return 0;
}
