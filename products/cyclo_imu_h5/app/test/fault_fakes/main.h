/* SPDX-License-Identifier: Apache-2.0 */
#ifndef ICM_TEST_FAULT_MAIN_H
#define ICM_TEST_FAULT_MAIN_H
#include <stdint.h>

typedef struct {
    uint32_t CFSR, HFSR, MMFAR, BFAR, ICSR, SHCSR;
} test_scb_t;
extern test_scb_t test_scb;
#define SCB (&test_scb)
void __disable_irq(void);
uint32_t __get_IPSR(void);
uint32_t __get_MSP(void);
uint32_t __get_PSP(void);
void __DMB(void);
void __DSB(void);
void __NOP(void);
#endif
