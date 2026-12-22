/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * STM32C532-build CORDIC HIL mailbox service.
 *
 * This file is deliberately absent from canonical production builds.  It
 * contains no numerical oracle: the target returns raw float bit patterns and
 * DWT timings over SWD, while an independent host process evaluates accuracy.
 */

#include "stm32c5_cordic_hil.h"

#include <limits.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#include "cyclo_stm32_timebase.h"
#include "stm32_cordic_math.h"
#include "stm32c5xx.h"

#if !defined(STM32C5_CORDIC_HIL) || STM32C5_CORDIC_HIL != 1
#error "stm32c5_cordic_hil.c is only valid in a noncanonical HIL build"
#endif

#if !defined(STM32C5_CORDIC_MATH) || STM32C5_CORDIC_MATH != 1
#error "STM32C5_CORDIC_HIL requires the STM32C5 CORDIC backend"
#endif

#if !defined(ICM_BUILD_SOURCE_TREE_SHA256)
#error "CORDIC HIL requires an immutable source-tree SHA-256"
#endif

#if !defined(ICM_EFFECTIVE_BUILD_CONFIG_SHA256)
#error "CORDIC HIL requires an immutable effective-build-config SHA-256"
#endif

#if !defined(ICM_BUILD_GIT_REVISION)
#error "CORDIC HIL requires an immutable Git revision"
#endif

_Static_assert(sizeof(float) == sizeof(uint32_t),
               "CORDIC HIL requires 32-bit float");
_Static_assert(sizeof(ICM_BUILD_SOURCE_TREE_SHA256) == 65u,
               "CORDIC HIL source-tree SHA-256 must be 64 hex characters");
_Static_assert(sizeof(ICM_EFFECTIVE_BUILD_CONFIG_SHA256) == 65u,
               "CORDIC HIL build-config SHA-256 must be 64 hex characters");
_Static_assert(sizeof(ICM_BUILD_GIT_REVISION) <= 16u,
               "CORDIC HIL Git revision does not fit its immutable identity");
_Static_assert(sizeof(stm32c5_cordic_hil_input_t) == 12u,
               "CORDIC HIL input ABI changed");
_Static_assert(sizeof(stm32c5_cordic_hil_output_t) == 24u,
               "CORDIC HIL output ABI changed");
_Static_assert(offsetof(stm32c5_cordic_hil_mailbox_t, inputs) ==
                   STM32C5_CORDIC_HIL_HEADER_BYTES,
               "CORDIC HIL header ABI changed");
_Static_assert(offsetof(stm32c5_cordic_hil_mailbox_t, outputs) == 896u,
               "CORDIC HIL output offset changed");
_Static_assert(sizeof(stm32c5_cordic_hil_mailbox_t) ==
                   STM32C5_CORDIC_HIL_MAILBOX_BYTES,
               "CORDIC HIL mailbox ABI changed");
_Static_assert(sizeof(stm32c5_cordic_hil_identity_t) ==
                   STM32C5_CORDIC_HIL_IDENTITY_BYTES,
               "CORDIC HIL immutable identity ABI changed");

__attribute__((used, externally_visible, aligned(32)))
volatile stm32c5_cordic_hil_mailbox_t g_stm32c5_cordic_hil_mailbox;

__attribute__((used, externally_visible, aligned(4)))
const volatile stm32c5_cordic_hil_identity_t
    g_stm32c5_cordic_hil_identity = {
        .magic = STM32C5_CORDIC_HIL_IDENTITY_MAGIC,
        .version = STM32C5_CORDIC_HIL_IDENTITY_VERSION,
        .byte_size = STM32C5_CORDIC_HIL_IDENTITY_BYTES,
        .source_tree_sha256 = ICM_BUILD_SOURCE_TREE_SHA256,
        .effective_build_config_sha256 =
            ICM_EFFECTIVE_BUILD_CONFIG_SHA256,
        .git_revision = ICM_BUILD_GIT_REVISION,
        .reserved = {0u},
    };

/*
 * Retained HIL-image marker. Production build reports reject both this symbol
 * and its little-endian "CDHL" bytes, independently of the manifest flag.
 */
__attribute__((used, externally_visible))
const volatile uint32_t g_stm32c5_cordic_hil_image_magic =
    STM32C5_CORDIC_HIL_MAGIC;

static uint32_t mix_token(uint32_t value)
{
    value ^= value >> 16;
    value *= UINT32_C(0x7feb352d);
    value ^= value >> 15;
    value *= UINT32_C(0x846ca68b);
    value ^= value >> 16;
    return value;
}

static uint32_t slot_commit_token(
    uint32_t sequence,
    uint32_t index,
    const stm32c5_cordic_hil_input_t *input)
{
    uint32_t token = mix_token(
        sequence ^ UINT32_C(0x534c4f54) ^
        (index * UINT32_C(0x9e3779b9)));

    token = mix_token(
        token ^ input->operation ^ UINT32_C(0x4f504552));
    token = mix_token(
        token ^ input->argument_0_bits ^ UINT32_C(0x41524730));
    return mix_token(
        token ^ input->argument_1_bits ^ UINT32_C(0x41524731));
}

static uint32_t batch_commit_token(uint32_t sequence, uint32_t count)
{
    uint32_t token = mix_token(
        sequence ^ UINT32_C(0x42415443) ^
        (count * UINT32_C(0x85ebca6b)));
    uint32_t index;

    for (index = 0u; index < count; ++index) {
        stm32c5_cordic_hil_input_t input;

        input.operation =
            g_stm32c5_cordic_hil_mailbox.inputs[index].operation;
        input.argument_0_bits =
            g_stm32c5_cordic_hil_mailbox
                .inputs[index].argument_0_bits;
        input.argument_1_bits =
            g_stm32c5_cordic_hil_mailbox
                .inputs[index].argument_1_bits;
        token = mix_token(
            token ^ slot_commit_token(sequence, index, &input));
    }
    return token;
}

static uint32_t float_to_bits(float value)
{
    uint32_t bits;

    memcpy(&bits, &value, sizeof(bits));
    return bits;
}

static float bits_to_float(uint32_t bits)
{
    float value;

    memcpy(&value, &bits, sizeof(value));
    return value;
}

static void publish_backend_diagnostics(void)
{
    stm32_cordic_math_diagnostics_t diagnostics;

    stm32_cordic_math_get_diagnostics(&diagnostics);
    g_stm32c5_cordic_hil_mailbox.backend_state =
        (uint32_t)diagnostics.state;
    g_stm32c5_cordic_hil_mailbox.backend_first_fault =
        (uint32_t)diagnostics.first_fault;
    g_stm32c5_cordic_hil_mailbox.backend_fault_count =
        diagnostics.fault_count;
    g_stm32c5_cordic_hil_mailbox.backend_request_count =
        diagnostics.request_count;
    g_stm32c5_cordic_hil_mailbox
        .backend_hardware_transaction_count =
        diagnostics.hardware_transaction_count;
}

static void park_forever(void)
{
    for (;;) {
        __NOP();
    }
}

static void publish_terminal(
    uint32_t sequence,
    stm32c5_cordic_hil_state_t state,
    stm32c5_cordic_hil_error_t error)
{
    publish_backend_diagnostics();
    g_stm32c5_cordic_hil_mailbox.committed_sequence = sequence;
    g_stm32c5_cordic_hil_mailbox.committed_count = 0u;
    g_stm32c5_cordic_hil_mailbox.committed_token =
        batch_commit_token(sequence, 0u);
    g_stm32c5_cordic_hil_mailbox.error = (uint32_t)error;
    g_stm32c5_cordic_hil_mailbox.state = (uint32_t)state;
    __DMB();
    g_stm32c5_cordic_hil_mailbox.completed_sequence = sequence;
    __DMB();
}

static bool execute_operation(
    const stm32c5_cordic_hil_input_t *input,
    stm32c5_cordic_hil_output_t *output,
    stm32c5_cordic_hil_error_t *error)
{
    stm32_cordic_math_diagnostics_t before;
    stm32_cordic_math_diagnostics_t after;
    float argument_0;
    float argument_1;
    float result_0 = 0.0f;
    float result_1 = 0.0f;
    uint32_t start_cycles;
    uint32_t end_cycles;
    uint32_t saved_primask;
    bool success = false;

    if (input == NULL || output == NULL || error == NULL) {
        return false;
    }

    argument_0 = bits_to_float(input->argument_0_bits);
    argument_1 = bits_to_float(input->argument_1_bits);
    stm32_cordic_math_get_diagnostics(&before);

    saved_primask = __get_PRIMASK();
    __disable_irq();
    __DSB();
    __ISB();
    start_cycles = cyclo_stm32_timebase_cycles_now();

    switch ((stm32c5_cordic_hil_operation_t)input->operation) {
        case STM32C5_CORDIC_HIL_OP_NOP:
            __NOP();
            success = true;
            break;
        case STM32C5_CORDIC_HIL_OP_SINCOS:
            success = stm32_cordic_math_sincosf(
                argument_0, &result_0, &result_1);
            break;
        case STM32C5_CORDIC_HIL_OP_ATAN2:
            success = stm32_cordic_math_atan2f(
                argument_0, argument_1, &result_0);
            break;
        case STM32C5_CORDIC_HIL_OP_ACOS:
            success = stm32_cordic_math_acosf(
                argument_0, &result_0);
            break;
        case STM32C5_CORDIC_HIL_OP_ASIN:
            success = stm32_cordic_math_asinf(
                argument_0, &result_0);
            break;
        default:
            *error = STM32C5_CORDIC_HIL_ERROR_BAD_OPERATION;
            break;
    }

    __DSB();
    end_cycles = cyclo_stm32_timebase_cycles_now();
    if ((saved_primask & UINT32_C(1)) == 0u) {
        __enable_irq();
    }
    stm32_cordic_math_get_diagnostics(&after);

    output->result_0_bits = float_to_bits(result_0);
    output->result_1_bits = float_to_bits(result_1);
    output->elapsed_cycles = end_cycles - start_cycles;
    if (after.hardware_transaction_count >=
        before.hardware_transaction_count) {
        output->hardware_transaction_delta =
            after.hardware_transaction_count -
            before.hardware_transaction_count;
    } else {
        output->hardware_transaction_delta = UINT32_MAX;
    }
    output->backend_fault = (uint32_t)after.first_fault;

    if (*error != STM32C5_CORDIC_HIL_ERROR_NONE) {
        return false;
    }
    if (!success) {
        *error = STM32C5_CORDIC_HIL_ERROR_OPERATION_FAILED;
        return false;
    }
    return true;
}

static void poison_outputs(void)
{
    stm32c5_cordic_hil_output_t poison = {
        .commit_token = STM32C5_CORDIC_HIL_OUTPUT_POISON,
        .result_0_bits = STM32C5_CORDIC_HIL_OUTPUT_POISON,
        .result_1_bits = STM32C5_CORDIC_HIL_OUTPUT_POISON,
        .elapsed_cycles = STM32C5_CORDIC_HIL_OUTPUT_POISON,
        .hardware_transaction_delta =
            STM32C5_CORDIC_HIL_OUTPUT_POISON,
        .backend_fault = STM32C5_CORDIC_HIL_OUTPUT_POISON,
    };
    uint32_t index;

    for (index = 0u; index < STM32C5_CORDIC_HIL_CAPACITY; ++index) {
        g_stm32c5_cordic_hil_mailbox.outputs[index] = poison;
    }
}

static bool execute_batch(
    uint32_t sequence,
    uint32_t count,
    stm32c5_cordic_hil_error_t *error)
{
    uint64_t cycle_sum = 0u;
    uint32_t minimum = UINT32_MAX;
    uint32_t maximum = 0u;
    uint32_t index;

    for (index = 0u; index < count; ++index) {
        stm32c5_cordic_hil_input_t input;
        stm32c5_cordic_hil_output_t output;

        input.operation =
            g_stm32c5_cordic_hil_mailbox.inputs[index].operation;
        input.argument_0_bits =
            g_stm32c5_cordic_hil_mailbox
                .inputs[index].argument_0_bits;
        input.argument_1_bits =
            g_stm32c5_cordic_hil_mailbox
                .inputs[index].argument_1_bits;
        output.commit_token = STM32C5_CORDIC_HIL_OUTPUT_POISON;
        output.result_0_bits = STM32C5_CORDIC_HIL_OUTPUT_POISON;
        output.result_1_bits = STM32C5_CORDIC_HIL_OUTPUT_POISON;
        output.elapsed_cycles = STM32C5_CORDIC_HIL_OUTPUT_POISON;
        output.hardware_transaction_delta =
            STM32C5_CORDIC_HIL_OUTPUT_POISON;
        output.backend_fault = STM32C5_CORDIC_HIL_OUTPUT_POISON;
        if (!execute_operation(&input, &output, error)) {
            g_stm32c5_cordic_hil_mailbox.outputs[index] = output;
            return false;
        }
        output.commit_token =
            slot_commit_token(sequence, index, &input);
        g_stm32c5_cordic_hil_mailbox.outputs[index] = output;

        if (output.elapsed_cycles < minimum) {
            minimum = output.elapsed_cycles;
        }
        if (output.elapsed_cycles > maximum) {
            maximum = output.elapsed_cycles;
        }
        cycle_sum += output.elapsed_cycles;
    }

    g_stm32c5_cordic_hil_mailbox.batch_min_cycles =
        count == 0u ? 0u : minimum;
    g_stm32c5_cordic_hil_mailbox.batch_max_cycles = maximum;
    g_stm32c5_cordic_hil_mailbox.batch_sum_cycles = cycle_sum;
    return true;
}

void stm32c5_cordic_hil_run(void)
{
    uint32_t completed_sequence = 0u;

    memset((void *)&g_stm32c5_cordic_hil_mailbox, 0,
           sizeof(g_stm32c5_cordic_hil_mailbox));
    if (g_stm32c5_cordic_hil_image_magic !=
            STM32C5_CORDIC_HIL_MAGIC ||
        g_stm32c5_cordic_hil_identity.magic !=
            STM32C5_CORDIC_HIL_IDENTITY_MAGIC ||
        g_stm32c5_cordic_hil_identity.version !=
            STM32C5_CORDIC_HIL_IDENTITY_VERSION ||
        g_stm32c5_cordic_hil_identity.byte_size !=
            STM32C5_CORDIC_HIL_IDENTITY_BYTES) {
        park_forever();
    }
    g_stm32c5_cordic_hil_mailbox.magic = STM32C5_CORDIC_HIL_MAGIC;
    g_stm32c5_cordic_hil_mailbox.abi_version =
        STM32C5_CORDIC_HIL_ABI_VERSION;
    g_stm32c5_cordic_hil_mailbox.byte_size =
        STM32C5_CORDIC_HIL_MAILBOX_BYTES;
    g_stm32c5_cordic_hil_mailbox.capacity =
        STM32C5_CORDIC_HIL_CAPACITY;
    g_stm32c5_cordic_hil_mailbox.core_clock_hz = SystemCoreClock;
    g_stm32c5_cordic_hil_mailbox.cycles_per_us =
        cyclo_stm32_timebase_cycles_per_us();
    publish_backend_diagnostics();

    if (stm32_cordic_math_state() !=
        STM32C5_CORDIC_MATH_READY) {
        publish_terminal(
            0u, STM32C5_CORDIC_HIL_STATE_FAILED,
            STM32C5_CORDIC_HIL_ERROR_BACKEND_NOT_READY);
        park_forever();
    }
    if (!cyclo_stm32_timebase_cycle_counter_running()) {
        publish_terminal(
            0u, STM32C5_CORDIC_HIL_STATE_FAILED,
            STM32C5_CORDIC_HIL_ERROR_DWT_NOT_RUNNING);
        park_forever();
    }

    g_stm32c5_cordic_hil_mailbox.state =
        STM32C5_CORDIC_HIL_STATE_READY;
    __DMB();

    for (;;) {
        uint32_t sequence =
            g_stm32c5_cordic_hil_mailbox.host_sequence;
        uint32_t command;
        uint32_t count;
        stm32c5_cordic_hil_error_t error =
            STM32C5_CORDIC_HIL_ERROR_NONE;

        if (sequence == completed_sequence) {
            __NOP();
            continue;
        }
        __DMB();
        command = g_stm32c5_cordic_hil_mailbox.command;
        count = g_stm32c5_cordic_hil_mailbox.input_count;
        poison_outputs();
        g_stm32c5_cordic_hil_mailbox.committed_sequence =
            STM32C5_CORDIC_HIL_OUTPUT_POISON;
        g_stm32c5_cordic_hil_mailbox.committed_count =
            STM32C5_CORDIC_HIL_OUTPUT_POISON;
        g_stm32c5_cordic_hil_mailbox.committed_token =
            STM32C5_CORDIC_HIL_OUTPUT_POISON;
        g_stm32c5_cordic_hil_mailbox.error =
            STM32C5_CORDIC_HIL_ERROR_NONE;
        g_stm32c5_cordic_hil_mailbox.state =
            STM32C5_CORDIC_HIL_STATE_RUNNING;
        __DMB();

        if (command == STM32C5_CORDIC_HIL_COMMAND_FINISH) {
            publish_terminal(
                sequence, STM32C5_CORDIC_HIL_STATE_DONE,
                STM32C5_CORDIC_HIL_ERROR_NONE);
            park_forever();
        }
        if (command != STM32C5_CORDIC_HIL_COMMAND_RUN) {
            publish_terminal(
                sequence, STM32C5_CORDIC_HIL_STATE_FAILED,
                STM32C5_CORDIC_HIL_ERROR_BAD_COMMAND);
            park_forever();
        }
        if (count > STM32C5_CORDIC_HIL_CAPACITY) {
            publish_terminal(
                sequence, STM32C5_CORDIC_HIL_STATE_FAILED,
                STM32C5_CORDIC_HIL_ERROR_BAD_COUNT);
            park_forever();
        }
        if (!execute_batch(sequence, count, &error)) {
            publish_terminal(
                sequence, STM32C5_CORDIC_HIL_STATE_FAILED,
                error);
            park_forever();
        }

        publish_backend_diagnostics();
        __DMB();
        g_stm32c5_cordic_hil_mailbox.committed_sequence = sequence;
        g_stm32c5_cordic_hil_mailbox.committed_count = count;
        g_stm32c5_cordic_hil_mailbox.committed_token =
            batch_commit_token(sequence, count);
        g_stm32c5_cordic_hil_mailbox.state =
            STM32C5_CORDIC_HIL_STATE_READY;
        __DMB();
        g_stm32c5_cordic_hil_mailbox.completed_sequence =
            sequence;
        __DMB();
        completed_sequence = sequence;
    }
}
