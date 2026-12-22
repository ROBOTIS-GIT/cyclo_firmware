/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Host-only fatal hook for explicit CORDIC call-site qualification.
 */

#include "stm32_cordic_math.h"

#include <stdlib.h>

__attribute__((noreturn))
void stm32_cordic_math_fatal(stm32_cordic_math_fault_t fault)
{
    (void)fault;
    abort();
}
