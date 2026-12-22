/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Internal synchronous port contract. The production implementation maps
 * directly to STM32C5 registers; unit tests provide a stateful fake.
 */

#ifndef STM32C5_CORDIC_MATH_PORT_H
#define STM32C5_CORDIC_MATH_PORT_H

#include <stdbool.h>
#include <stdint.h>

enum {
    STM32C5_CORDIC_CSR_FUNCTION_COSINE = UINT32_C(0x00000000),
    STM32C5_CORDIC_CSR_FUNCTION_PHASE = UINT32_C(0x00000002),
    STM32C5_CORDIC_CSR_PRECISION_6_CYCLES = UINT32_C(0x00000060),
    STM32C5_CORDIC_CSR_TWO_RESULTS = UINT32_C(0x00080000),
    STM32C5_CORDIC_CSR_TWO_ARGUMENTS = UINT32_C(0x00100000),
};

#define STM32C5_CORDIC_CSR_RESULT_READY UINT32_C(0x80000000)
#define STM32C5_CORDIC_CSR_Q31_COS_SIN \
    (STM32C5_CORDIC_CSR_FUNCTION_COSINE | \
     STM32C5_CORDIC_CSR_PRECISION_6_CYCLES | \
     STM32C5_CORDIC_CSR_TWO_ARGUMENTS | \
     STM32C5_CORDIC_CSR_TWO_RESULTS)

#define STM32C5_CORDIC_CSR_Q31_PHASE_MODULUS \
    (STM32C5_CORDIC_CSR_FUNCTION_PHASE | \
     STM32C5_CORDIC_CSR_PRECISION_6_CYCLES | \
     STM32C5_CORDIC_CSR_TWO_ARGUMENTS | \
     STM32C5_CORDIC_CSR_TWO_RESULTS)

#define STM32C5_CORDIC_Q31_POSITIVE_ONE INT32_C(0x7fffffff)

bool stm32_cordic_math_port_init(void);
bool stm32_cordic_math_port_in_isr(void);
void stm32_cordic_math_port_write_csr(uint32_t value);
void stm32_cordic_math_port_write_argument(int32_t value);
uint32_t stm32_cordic_math_port_read_csr(void);
int32_t stm32_cordic_math_port_read_result(void);

#endif
