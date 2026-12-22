/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "icm_fast_packet.h"

static void write_u32_le(uint8_t *output, uint32_t value)
{
    output[0] = (uint8_t)(value & UINT32_C(0xff));
    output[1] = (uint8_t)((value >> 8) & UINT32_C(0xff));
    output[2] = (uint8_t)((value >> 16) & UINT32_C(0xff));
    output[3] = (uint8_t)((value >> 24) & UINT32_C(0xff));
}

static void write_u64_le(uint8_t *output, uint64_t value)
{
    write_u32_le(output, (uint32_t)value);
    write_u32_le(output + 4u, (uint32_t)(value >> 32));
}

static uint32_t read_u32_le(const uint8_t *input)
{
    return (uint32_t)input[0] |
           ((uint32_t)input[1] << 8) |
           ((uint32_t)input[2] << 16) |
           ((uint32_t)input[3] << 24);
}

static uint64_t read_u64_le(const uint8_t *input)
{
    return (uint64_t)read_u32_le(input) |
           ((uint64_t)read_u32_le(input + 4u) << 32);
}

bool icm_fast_packet_encode(const icm_fast_packet_t *packet,
                            uint8_t *output,
                            size_t output_length)
{
    size_t axis;

    if (packet == NULL || output == NULL ||
        output_length != ICM_FAST_PACKET_SIZE) {
        return false;
    }

    write_u32_le(output + ICM_FAST_PACKET_SEQUENCE_OFFSET, packet->sequence);
    write_u64_le(output + ICM_FAST_PACKET_END_TIME_US_OFFSET,
                 packet->integration_end_time_us);
    write_u32_le(output + ICM_FAST_PACKET_DT_NS_OFFSET,
                 packet->integration_dt_ns);
    for (axis = 0u; axis < 3u; axis++) {
        write_u32_le(output + ICM_FAST_PACKET_DELTA_ANGLE_OFFSET + axis * 4u,
                     (uint32_t)packet->delta_angle_q30[axis]);
        write_u32_le(output + ICM_FAST_PACKET_DELTA_VELOCITY_OFFSET + axis * 4u,
                     (uint32_t)packet->delta_velocity_q24[axis]);
    }
    for (axis = 0u; axis < 4u; axis++) {
        write_u32_le(output + ICM_FAST_PACKET_QUAT_WB_OFFSET + axis * 4u,
                     (uint32_t)packet->quaternion_wb_q30[axis]);
    }
    write_u32_le(output + ICM_FAST_PACKET_VALIDITY_OFFSET,
                 packet->validity_flags);
    write_u32_le(output + ICM_FAST_PACKET_LATCHED_FAULT_OFFSET,
                 packet->latched_fault_flags);
    return true;
}

bool icm_fast_packet_decode(const uint8_t *input,
                            size_t input_length,
                            icm_fast_packet_t *packet)
{
    size_t axis;

    if (input == NULL || packet == NULL ||
        input_length != ICM_FAST_PACKET_SIZE) {
        return false;
    }

    packet->sequence = read_u32_le(input + ICM_FAST_PACKET_SEQUENCE_OFFSET);
    packet->integration_end_time_us =
        read_u64_le(input + ICM_FAST_PACKET_END_TIME_US_OFFSET);
    packet->integration_dt_ns =
        read_u32_le(input + ICM_FAST_PACKET_DT_NS_OFFSET);
    for (axis = 0u; axis < 3u; axis++) {
        packet->delta_angle_q30[axis] =
            (int32_t)read_u32_le(input + ICM_FAST_PACKET_DELTA_ANGLE_OFFSET +
                                 axis * 4u);
        packet->delta_velocity_q24[axis] =
            (int32_t)read_u32_le(input + ICM_FAST_PACKET_DELTA_VELOCITY_OFFSET +
                                 axis * 4u);
    }
    for (axis = 0u; axis < 4u; axis++) {
        packet->quaternion_wb_q30[axis] =
            (int32_t)read_u32_le(input + ICM_FAST_PACKET_QUAT_WB_OFFSET +
                                 axis * 4u);
    }
    packet->validity_flags =
        read_u32_le(input + ICM_FAST_PACKET_VALIDITY_OFFSET);
    packet->latched_fault_flags =
        read_u32_le(input + ICM_FAST_PACKET_LATCHED_FAULT_OFFSET);
    return true;
}
