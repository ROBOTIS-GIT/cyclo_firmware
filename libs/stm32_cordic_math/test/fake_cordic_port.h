/*
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef FAKE_CORDIC_PORT_H
#define FAKE_CORDIC_PORT_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool init_ok;
    bool in_isr;
    bool never_ready;
    bool corrupt_result;
    bool swap_phase_arguments;
    bool reenter_on_csr_read;
    bool reenter_attempted;
    bool reenter_result;
    uint32_t ready_after_polls;
    uint32_t init_count;
    uint32_t csr_write_count;
    uint32_t argument_write_count;
    uint32_t result_read_count;
    uint32_t transaction_count;
    uint32_t contract_violation_count;
    uint32_t poll_count;
    uint32_t previous_function;
    int32_t last_second_argument;
    bool saw_phase_to_cosine_transition;
} fake_cordic_port_state_t;

void fake_cordic_port_reset(void);
fake_cordic_port_state_t *fake_cordic_port_state(void);

#endif
