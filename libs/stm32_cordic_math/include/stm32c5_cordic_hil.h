/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Non-production STM32C5 CORDIC hardware-in-the-loop mailbox.
 *
 * This header defines a fixed little-endian SRAM ABI shared by the C532-build
 * test image and the SWD host runner. The electronic identity fields can
 * prove only the STM32C53x/C542 envelope; exact part-number provenance comes
 * from the controlled board BOM. The implementation is compiled only
 * into an explicitly noncanonical HIL image.  Production firmware must not
 * contain this mailbox or call stm32c5_cordic_hil_run().
 */

#ifndef STM32C5_CORDIC_HIL_H
#define STM32C5_CORDIC_HIL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define STM32C5_CORDIC_HIL_MAGIC UINT32_C(0x4c484443) /* "CDHL" */
#define STM32C5_CORDIC_HIL_ABI_VERSION UINT32_C(2)
#define STM32C5_CORDIC_HIL_CAPACITY UINT32_C(64)
#define STM32C5_CORDIC_HIL_MAILBOX_BYTES UINT32_C(2432)
#define STM32C5_CORDIC_HIL_HEADER_BYTES UINT32_C(128)
#define STM32C5_CORDIC_HIL_OUTPUT_POISON UINT32_C(0xa5c35a3c)
#define STM32C5_CORDIC_HIL_IDENTITY_MAGIC \
    UINT32_C(0x44494843) /* "CHID" */
#define STM32C5_CORDIC_HIL_IDENTITY_VERSION UINT16_C(1)
#define STM32C5_CORDIC_HIL_IDENTITY_BYTES UINT16_C(160)

typedef enum {
    STM32C5_CORDIC_HIL_STATE_BOOT = 0,
    STM32C5_CORDIC_HIL_STATE_READY = 1,
    STM32C5_CORDIC_HIL_STATE_RUNNING = 2,
    STM32C5_CORDIC_HIL_STATE_DONE = 3,
    STM32C5_CORDIC_HIL_STATE_FAILED = 4,
} stm32c5_cordic_hil_state_t;

typedef enum {
    STM32C5_CORDIC_HIL_COMMAND_NONE = 0,
    STM32C5_CORDIC_HIL_COMMAND_RUN = 1,
    STM32C5_CORDIC_HIL_COMMAND_FINISH = 2,
} stm32c5_cordic_hil_command_t;

typedef enum {
    STM32C5_CORDIC_HIL_OP_NOP = 0,
    STM32C5_CORDIC_HIL_OP_SINCOS = 1,
    STM32C5_CORDIC_HIL_OP_ATAN2 = 2,
    STM32C5_CORDIC_HIL_OP_ACOS = 3,
    STM32C5_CORDIC_HIL_OP_ASIN = 4,
} stm32c5_cordic_hil_operation_t;

typedef enum {
    STM32C5_CORDIC_HIL_ERROR_NONE = 0,
    STM32C5_CORDIC_HIL_ERROR_BACKEND_NOT_READY = 1,
    STM32C5_CORDIC_HIL_ERROR_DWT_NOT_RUNNING = 2,
    STM32C5_CORDIC_HIL_ERROR_BAD_COMMAND = 3,
    STM32C5_CORDIC_HIL_ERROR_BAD_COUNT = 4,
    STM32C5_CORDIC_HIL_ERROR_BAD_OPERATION = 5,
    STM32C5_CORDIC_HIL_ERROR_OPERATION_FAILED = 6,
} stm32c5_cordic_hil_error_t;

typedef struct {
    uint32_t operation;
    uint32_t argument_0_bits;
    uint32_t argument_1_bits;
} stm32c5_cordic_hil_input_t;

typedef struct {
    uint32_t commit_token;
    uint32_t result_0_bits;
    uint32_t result_1_bits;
    uint32_t elapsed_cycles;
    uint32_t hardware_transaction_delta;
    uint32_t backend_fault;
} stm32c5_cordic_hil_output_t;

typedef struct {
    uint32_t magic;
    uint32_t abi_version;
    uint32_t byte_size;
    uint32_t capacity;
    uint32_t state;
    uint32_t command;
    uint32_t host_sequence;
    uint32_t completed_sequence;
    uint32_t input_count;
    uint32_t error;
    uint32_t core_clock_hz;
    uint32_t cycles_per_us;
    uint32_t batch_min_cycles;
    uint32_t batch_max_cycles;
    uint64_t batch_sum_cycles;
    uint32_t backend_state;
    uint32_t backend_first_fault;
    uint32_t backend_fault_count;
    uint32_t backend_request_count;
    uint32_t backend_hardware_transaction_count;
    uint32_t committed_sequence;
    uint32_t committed_count;
    uint32_t committed_token;
    uint32_t reserved[8];
    stm32c5_cordic_hil_input_t inputs[STM32C5_CORDIC_HIL_CAPACITY];
    stm32c5_cordic_hil_output_t outputs[STM32C5_CORDIC_HIL_CAPACITY];
} stm32c5_cordic_hil_mailbox_t;

/*
 * Immutable flash identity for source/config provenance.  The host verifies
 * these bytes against the ELF and independently byte-attests every flash
 * PT_LOAD segment before accepting any numerical result.
 */
typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t byte_size;
    char source_tree_sha256[65];
    char effective_build_config_sha256[65];
    char git_revision[16];
    uint8_t reserved[6];
} stm32c5_cordic_hil_identity_t;

/*
 * Keep the lab-only mailbox below half of the remaining application SRAM
 * budget.  This leaves the production stack reservation untouched even in
 * the HIL image.
 */
#ifdef __cplusplus
static_assert(STM32C5_CORDIC_HIL_MAILBOX_BYTES <= UINT32_C(2560),
              "CORDIC HIL mailbox exceeds its fixed SRAM budget");
#else
_Static_assert(STM32C5_CORDIC_HIL_MAILBOX_BYTES <= UINT32_C(2560),
               "CORDIC HIL mailbox exceeds its fixed SRAM budget");
#endif

/*
 * The symbol is intentionally stable and debugger-visible.  The host runner
 * also validates its ELF address and exact size before touching target SRAM.
 */
extern volatile stm32c5_cordic_hil_mailbox_t
    g_stm32c5_cordic_hil_mailbox;
extern const volatile stm32c5_cordic_hil_identity_t
    g_stm32c5_cordic_hil_identity;

/*
 * Enter the bounded SWD mailbox service.  This function never initializes a
 * sensor, UART, DMA channel, or flash controller, and it never returns.
 */
void stm32c5_cordic_hil_run(void)
    __attribute__((noreturn, used, externally_visible, noinline));

#ifdef __cplusplus
}
#endif

#endif
