// SPDX-License-Identifier: MIT
// Compare H5 filter options with upstream, using the host CORDIC model.
#include "imu_vqf.h"
#include "official_nominal_trace.h"
#include "stm32_cordic_math.h"
#include "vqf.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace {
constexpr double degrees = 180.0 / 3.14159265358979323846;
constexpr float dt = 0.001f;

void check(bool ok, const char* field, unsigned sample)
{
    if (!ok) {
        std::fprintf(stderr, "M33 differential failed at sample %u (%s)\n", sample, field);
        std::exit(EXIT_FAILURE);
    }
}

struct Attitude {
    double q[4];
    double gravity[3];

    Attitude(const float input[4], unsigned sample)
    {
        double sum = 0;
        for (int j = 0; j < 4; ++j) {
            sum += double(input[j]) * double(input[j]);
        }
        check(std::abs(sum - 1.0) < 1e-5, "non-unit quaternion", sample);
        const double k = 1.0 / std::sqrt(sum);
        for (int j = 0; j < 4; ++j) {
            q[j] = double(input[j]) * k;
        }
        gravity[0] = 2 * (q[1]*q[3] - q[0]*q[2]);
        gravity[1] = 2 * (q[2]*q[3] + q[0]*q[1]);
        gravity[2] = 1 - 2 * (q[1]*q[1] + q[2]*q[2]);
    }
};

void replay(bool tilted)
{
    stm32_cordic_math_diagnostics_t start, end;
    stm32_cordic_math_get_diagnostics(&start);
    VQF reference(dt);
    imu_vqf_t candidate;
    check(imu_vqf_init(&candidate, nullptr, dt, dt) & IMU_VQF_STATUS_CONFIGURED, "init", 0);
    double angle = 0, tilt = 0, bias = 0;
    const unsigned count = IMU_VQF_OFFICIAL_TRACE_SAMPLE_COUNT * (tilted ? 1u : 100u);
    for (unsigned i = 1; i <= count; ++i) {
        float g[3], a[3], q[4], ref[4], b[3], ref_b[3];
        imu_vqf_official_trace_sample((i - 1) % IMU_VQF_OFFICIAL_TRACE_SAMPLE_COUNT + 1, g, a);
        // Force acos outside its near-vertical series after the self-test.
        if (tilted) {
            std::swap(g[0], g[2]);
            g[2] = -g[2];
            std::swap(a[0], a[2]);
            a[2] = -a[2];
        }
        reference.update(g, a);
        const auto gyro = imu_vqf_update_gyro(&candidate, g, dt);
        const auto accel = imu_vqf_update_accel(&candidate, a, dt);
        check((gyro & IMU_VQF_STATUS_GYRO_UPDATED) && (accel & IMU_VQF_STATUS_ACCEL_UPDATED) &&
              !((gyro | accel) & IMU_VQF_STATUS_FAULT_MASK), "update", i);
        check(imu_vqf_get_quaternion(&candidate, q) &&
              imu_vqf_get_gyro_bias(&candidate, b, nullptr), "output", i);
        check(candidate.rest_detected == reference.getRestDetected(), "rest", i);
        reference.getQuat6D(ref);
        reference.getBiasEstimate(ref_b);
        const Attitude x(q, i), y(ref, i);
        // Shorter chord handles both quaternion signs and small rotations.
        double diff = 0, sum = 0, axis = 0;
        for (int j = 0; j < 4; ++j) {
            const double d = x.q[j] - y.q[j];
            const double s = x.q[j] + y.q[j];
            diff += d*d;
            sum += s*s;
        }
        for (int j = 0; j < 3; ++j) {
            const double d = x.gravity[j] - y.gravity[j];
            axis += d*d;
            check(std::isfinite(b[j]) && std::isfinite(ref_b[j]), "bias", i);
            bias = std::max(bias, degrees * std::abs(double(b[j]) - double(ref_b[j])));
        }
        angle = std::max(angle, degrees * 4 * std::asin(std::sqrt(std::min(diff, sum))/2));
        tilt = std::max(tilt, degrees * 2 * std::asin(std::min(1.0, std::sqrt(axis)/2)));
        check(angle < 0.02 && tilt < 0.002 && bias < 0.001, "angular or bias deviation", i);
    }
    stm32_cordic_math_get_diagnostics(&end);
    check(!end.fault_count, "CORDIC faults", count);
    check(!tilted || end.hardware_transaction_count > start.hardware_transaction_count,
          "CORDIC transaction after self-test", count);
    std::printf("%s: %u samples, peak attitude %.8g deg, tilt %.8g deg, bias %.8g deg/s, "
                "%u modeled CORDIC transactions\n", tilted ? "tilted" : "nominal", count,
                angle, tilt, bias, unsigned(end.hardware_transaction_count - start.hardware_transaction_count));
}
} // namespace

int main()
{
    check(stm32_cordic_math_init(), "CORDIC init", 0);
    replay(false);
    replay(true);
}
