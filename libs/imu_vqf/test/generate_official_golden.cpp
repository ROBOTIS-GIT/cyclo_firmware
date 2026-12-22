/*
 * SPDX-License-Identifier: MIT
 *
 * Generates the committed host-test checkpoints with the official VQF C++
 * implementation. Compile only against the pinned revision documented below
 * and with VQF_SINGLE_PRECISION enabled.
 */

#include "vqf.hpp"
#include "official_nominal_trace.h"

#include <cmath>
#include <cinttypes>
#include <cstdio>
#include <cstdint>
#include <cstring>

namespace {

constexpr vqf_real_t kDt = 0.001F;
constexpr vqf_real_t kGravity = 9.80665F;
constexpr vqf_real_t kPi = 3.14159265358979323846F;
constexpr std::uint64_t kFnv1aOffset =
    UINT64_C(0xcbf29ce484222325);
constexpr std::uint64_t kFnv1aPrime =
    UINT64_C(0x100000001b3);

const std::uint32_t kTraceCheckpoints[] = {
    UINT32_C(1),
    UINT32_C(2),
    UINT32_C(499),
    UINT32_C(500),
    UINT32_C(501),
    UINT32_C(2999),
    UINT32_C(3000),
    UINT32_C(3001),
    UINT32_C(3200),
    UINT32_C(5000),
    UINT32_C(5500),
    UINT32_C(5726),
    UINT32_C(6000),
    UINT32_C(6001),
    UINT32_C(6800),
    UINT32_C(6801),
    UINT32_C(8500),
    UINT32_C(9000),
};

std::uint64_t fnv1aByte(std::uint64_t hash, std::uint8_t value)
{
    return (hash ^ static_cast<std::uint64_t>(value)) *
           kFnv1aPrime;
}

std::uint64_t fnv1aU32Le(std::uint64_t hash, std::uint32_t value)
{
    for (std::size_t byteIndex = 0U; byteIndex < 4U;
         byteIndex++) {
        hash = fnv1aByte(
            hash,
            static_cast<std::uint8_t>(
                value >> static_cast<std::uint32_t>(
                    byteIndex * 8U)));
    }
    return hash;
}

std::uint64_t fnv1aU64Le(std::uint64_t hash, std::uint64_t value)
{
    for (std::size_t byteIndex = 0U; byteIndex < 8U;
         byteIndex++) {
        hash = fnv1aByte(
            hash,
            static_cast<std::uint8_t>(
                value >> static_cast<std::uint64_t>(
                    byteIndex * 8U)));
    }
    return hash;
}

std::uint64_t fnv1aFloat(std::uint64_t hash, float value)
{
    std::uint32_t bits;

    if (std::isnan(value)) {
        bits = UINT32_C(0x7fc00000);
    } else {
        std::memcpy(&bits, &value, sizeof(bits));
    }
    return fnv1aU32Le(hash, bits);
}

std::uint64_t fnv1aDouble(std::uint64_t hash, double value)
{
    std::uint64_t bits;

    if (std::isnan(value)) {
        bits = UINT64_C(0x7ff8000000000000);
    } else {
        std::memcpy(&bits, &value, sizeof(bits));
    }
    return fnv1aU64Le(hash, bits);
}

std::uint64_t fnv1aFloatArray(std::uint64_t hash,
                              const vqf_real_t* values,
                              std::size_t length)
{
    for (std::size_t index = 0U; index < length; index++) {
        hash = fnv1aFloat(hash, values[index]);
    }
    return hash;
}

std::uint64_t fnv1aDoubleArray(std::uint64_t hash,
                               const double* values,
                               std::size_t length)
{
    for (std::size_t index = 0U; index < length; index++) {
        hash = fnv1aDouble(hash, values[index]);
    }
    return hash;
}

std::uint64_t traceStateHash(std::uint64_t hash,
                             std::uint32_t sampleIndex,
                             const vqf_real_t gyro[3],
                             const vqf_real_t accel[3],
                             const VQFState& state)
{
    hash = fnv1aU32Le(hash, sampleIndex);
    hash = fnv1aFloatArray(hash, gyro, 3U);
    hash = fnv1aFloatArray(hash, accel, 3U);
    hash = fnv1aFloatArray(hash, state.gyrQuat, 4U);
    hash = fnv1aFloatArray(hash, state.accQuat, 4U);
    hash = fnv1aFloatArray(hash, state.lastAccLp, 3U);
    hash = fnv1aDoubleArray(hash, state.accLpState, 6U);
    hash = fnv1aFloat(hash, state.lastAccCorrAngularRate);
    hash = fnv1aFloatArray(hash, state.bias, 3U);
    hash = fnv1aFloatArray(hash, state.biasP, 9U);
    hash = fnv1aDoubleArray(
        hash, state.motionBiasEstRLpState, 18U);
    hash = fnv1aDoubleArray(
        hash, state.motionBiasEstBiasLpState, 4U);
    hash = fnv1aFloatArray(
        hash, state.restLastSquaredDeviations, 2U);
    hash = fnv1aFloat(hash, state.restT);
    hash = fnv1aFloatArray(hash, state.restLastGyrLp, 3U);
    hash = fnv1aDoubleArray(hash, state.restGyrLpState, 6U);
    hash = fnv1aFloatArray(hash, state.restLastAccLp, 3U);
    hash = fnv1aDoubleArray(hash, state.restAccLpState, 6U);
    return fnv1aByte(
        hash,
        state.restDetected ? static_cast<std::uint8_t>(1U)
                           : static_cast<std::uint8_t>(0U));
}

void print_state(const char* name, const VQF& filter)
{
    vqf_real_t quaternion[4];
    vqf_real_t bias[3];
    const vqf_real_t sigma = filter.getBiasEstimate(bias);

    filter.getQuat6D(quaternion);
    std::printf(
        "%s = {"
        "{%.9eF, %.9eF, %.9eF, %.9eF}, "
        "{%.9eF, %.9eF, %.9eF}, %.9eF, %s};\n",
        name,
        static_cast<double>(quaternion[0]),
        static_cast<double>(quaternion[1]),
        static_cast<double>(quaternion[2]),
        static_cast<double>(quaternion[3]),
        static_cast<double>(bias[0]),
        static_cast<double>(bias[1]),
        static_cast<double>(bias[2]),
        static_cast<double>(sigma),
        filter.getRestDetected() ? "true" : "false");
}

void print_coefficients(const VQF& filter)
{
    const VQFCoefficients& coefficients = filter.getCoeffs();

    std::printf(
        "default_1khz_coefficients = {"
        "{%a, %a, %a}, {%a, %a}, "
        "{%a, %a, %a}, {%a, %a}, "
        "%aF, %aF, %aF, %aF, %aF};\n",
        coefficients.accLpB[0],
        coefficients.accLpB[1],
        coefficients.accLpB[2],
        coefficients.accLpA[0],
        coefficients.accLpA[1],
        coefficients.restGyrLpB[0],
        coefficients.restGyrLpB[1],
        coefficients.restGyrLpB[2],
        coefficients.restGyrLpA[0],
        coefficients.restGyrLpA[1],
        static_cast<double>(coefficients.biasP0),
        static_cast<double>(coefficients.biasV),
        static_cast<double>(coefficients.biasMotionW),
        static_cast<double>(coefficients.biasVerticalW),
        static_cast<double>(coefficients.biasRestW));
}

void run_constant(VQF& filter,
                  const vqf_real_t gyro[3],
                  const vqf_real_t accel[3],
                  unsigned int samples)
{
    for (unsigned int i = 0U; i < samples; ++i) {
        filter.update(gyro, accel);
    }
}

void print_trace_hashes()
{
    VQF filter(kDt);
    std::uint64_t hash = kFnv1aOffset;
    std::size_t checkpointIndex = 0U;

    std::printf("nominal_trace_hashes = {\n");
    for (std::uint32_t sampleIndex = 1U;
         sampleIndex <= IMU_VQF_OFFICIAL_TRACE_SAMPLE_COUNT;
         sampleIndex++) {
        vqf_real_t gyro[3];
        vqf_real_t accel[3];

        imu_vqf_official_trace_sample(
            sampleIndex, gyro, accel);
        filter.update(gyro, accel);
        hash = traceStateHash(
            hash, sampleIndex, gyro, accel, filter.getState());

        if (checkpointIndex <
                sizeof(kTraceCheckpoints) /
                    sizeof(kTraceCheckpoints[0]) &&
            sampleIndex == kTraceCheckpoints[checkpointIndex]) {
            std::printf(
                "    {UINT32_C(%" PRIu32
                "), UINT64_C(0x%016" PRIx64 ")},\n",
                sampleIndex,
                hash);
            checkpointIndex++;
        }
    }
    std::printf("};\n");
}

}  // namespace

int main()
{
    const vqf_real_t zero_gyro[3] = {0.0F, 0.0F, 0.0F};
    const vqf_real_t level_accel[3] = {
        0.0F, 0.0F, kGravity
    };

    {
        const VQF filter(kDt);
        print_coefficients(filter);
    }

    {
        VQF filter(kDt);
        run_constant(filter, zero_gyro, level_accel, 3000U);
        print_state("stationary_3000", filter);
    }

    {
        VQF filter(kDt);
        const vqf_real_t tilted_accel[3] = {
            0.0F, 6.93434858F, 6.93434858F
        };
        run_constant(filter, zero_gyro, tilted_accel, 3000U);
        print_state("tilt_roll_45_3000", filter);
    }

    {
        VQF filter(kDt);
        const vqf_real_t yaw_gyro[3] = {
            0.0F, 0.0F, kPi / 2.0F
        };
        run_constant(filter, yaw_gyro, level_accel, 1000U);
        print_state("yaw_90_deg_1000", filter);
    }

    {
        VQF filter(kDt);
        const vqf_real_t burst_accel[3] = {
            3.0F, 0.0F, kGravity
        };
        run_constant(filter, zero_gyro, level_accel, 4000U);
        run_constant(filter, zero_gyro, burst_accel, 1000U);
        print_state("moving_accel_burst_1000", filter);
        run_constant(filter, zero_gyro, level_accel, 3000U);
        print_state("moving_accel_recovery_3000", filter);
    }

    {
        VQF filter(kDt);
        const vqf_real_t biased_gyro[3] = {
            0.01F, -0.005F, 0.002F
        };
        run_constant(filter, biased_gyro, level_accel, 10000U);
        print_state("stationary_bias_10000", filter);
    }

    print_trace_hashes();
    return 0;
}
