/*
 * SPDX-License-Identifier: MIT
 *
 * Differential test against the pinned official VQF C++ implementation.
 * Build both implementations in VQF_SINGLE_PRECISION mode and require exact
 * IEEE equality for every mapped six-axis algorithm field after every update.
 */

#include "imu_vqf.h"
#include "official_nominal_trace.h"
#include "vqf.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace {

constexpr float kGyroDt = 0.001F;
constexpr float kSplitAccelDt = 0.004F;
constexpr float kCustomDt = 0.0025F;

void fail(const char* field,
          std::uint32_t sample_index,
          std::size_t component,
          double local_value,
          double official_value)
{
    std::fprintf(
        stderr,
        "FAIL: sample %u %s[%zu] local=%a official=%a\n",
        static_cast<unsigned int>(sample_index),
        field,
        component,
        local_value,
        official_value);
    std::exit(EXIT_FAILURE);
}

bool same_float(float local_value, float official_value)
{
    std::uint32_t local_bits;
    std::uint32_t official_bits;

    if (std::isnan(local_value) && std::isnan(official_value)) {
        return true;
    }
    std::memcpy(&local_bits, &local_value, sizeof(local_bits));
    std::memcpy(&official_bits, &official_value,
                sizeof(official_bits));
    return local_bits == official_bits;
}

bool same_double(double local_value, double official_value)
{
    std::uint64_t local_bits;
    std::uint64_t official_bits;

    if (std::isnan(local_value) && std::isnan(official_value)) {
        return true;
    }
    std::memcpy(&local_bits, &local_value, sizeof(local_bits));
    std::memcpy(&official_bits, &official_value,
                sizeof(official_bits));
    return local_bits == official_bits;
}

void compare_float(const char* field,
                   std::uint32_t sample_index,
                   float local_value,
                   float official_value)
{
    if (!same_float(local_value, official_value)) {
        fail(field, sample_index, 0U,
             static_cast<double>(local_value),
             static_cast<double>(official_value));
    }
}

void compare_float_array(const char* field,
                         std::uint32_t sample_index,
                         const float* local_values,
                         const float* official_values,
                         std::size_t length)
{
    for (std::size_t component = 0U; component < length;
         component++) {
        if (!same_float(local_values[component],
                        official_values[component])) {
            fail(field, sample_index, component,
                 static_cast<double>(local_values[component]),
                 static_cast<double>(official_values[component]));
        }
    }
}

void compare_double_array(const char* field,
                          std::uint32_t sample_index,
                          const double* local_values,
                          const double* official_values,
                          std::size_t length)
{
    for (std::size_t component = 0U; component < length;
         component++) {
        if (!same_double(local_values[component],
                         official_values[component])) {
            fail(field, sample_index, component,
                 local_values[component],
                 official_values[component]);
        }
    }
}

void compare_coefficients(const imu_vqf_t& local,
                          const VQF& official)
{
    const VQFCoefficients& coefficients = official.getCoeffs();

    compare_float("coeff.gyrTs", 0U, local.nominal_gyro_dt_s,
                  coefficients.gyrTs);
    compare_float("coeff.accTs", 0U, local.nominal_accel_dt_s,
                  coefficients.accTs);
    compare_double_array("coeff.accLpB", 0U, local.accel_lp_b,
                         coefficients.accLpB, 3U);
    compare_double_array("coeff.accLpA", 0U, local.accel_lp_a,
                         coefficients.accLpA, 2U);
    compare_float("coeff.biasP0", 0U, local.bias_p0,
                  coefficients.biasP0);
    compare_float("coeff.biasV", 0U, local.bias_v,
                  coefficients.biasV);
    compare_float("coeff.biasMotionW", 0U, local.bias_motion_w,
                  coefficients.biasMotionW);
    compare_float("coeff.biasVerticalW", 0U,
                  local.bias_vertical_w,
                  coefficients.biasVerticalW);
    compare_float("coeff.biasRestW", 0U, local.bias_rest_w,
                  coefficients.biasRestW);
    compare_double_array("coeff.restGyrLpB", 0U,
                         local.rest_gyro_lp_b,
                         coefficients.restGyrLpB, 3U);
    compare_double_array("coeff.restGyrLpA", 0U,
                         local.rest_gyro_lp_a,
                         coefficients.restGyrLpA, 2U);
    compare_double_array("coeff.restAccLpB", 0U,
                         local.rest_accel_lp_b,
                         coefficients.restAccLpB, 3U);
    compare_double_array("coeff.restAccLpA", 0U,
                         local.rest_accel_lp_a,
                         coefficients.restAccLpA, 2U);
}

void compare_state(const imu_vqf_t& local,
                   const VQF& official,
                   std::uint32_t sample_index)
{
    const VQFState& state = official.getState();
    float local_quaternion[4];
    float official_quaternion[4];
    float local_bias[3];
    float official_bias[3];
    float local_sigma;
    const float official_sigma =
        official.getBiasEstimate(official_bias);

    compare_float_array("gyrQuat", sample_index, local.gyro_quat,
                        state.gyrQuat, 4U);
    compare_float_array("accQuat", sample_index, local.accel_quat,
                        state.accQuat, 4U);
    compare_float_array("lastAccLp", sample_index,
                        local.last_accel_lp, state.lastAccLp, 3U);
    compare_double_array("accLpState", sample_index,
                         local.accel_lp_state, state.accLpState, 6U);
    compare_float("lastAccCorrAngularRate", sample_index,
                  local.last_accel_correction_rate_rad_s,
                  state.lastAccCorrAngularRate);
    compare_float_array("bias", sample_index,
                        local.gyro_bias_rad_s, state.bias, 3U);
    compare_float_array("biasP", sample_index,
                        local.bias_covariance, state.biasP, 9U);
    compare_double_array("motionBiasEstRLpState", sample_index,
                         local.motion_bias_rotation_lp_state,
                         state.motionBiasEstRLpState, 18U);
    compare_double_array("motionBiasEstBiasLpState", sample_index,
                         local.motion_bias_lp_state,
                         state.motionBiasEstBiasLpState, 4U);
    compare_float_array("restLastSquaredDeviations", sample_index,
                        local.rest_last_squared_deviation,
                        state.restLastSquaredDeviations, 2U);
    compare_float("restT", sample_index, local.rest_time_s,
                  state.restT);
    compare_float_array("restLastGyrLp", sample_index,
                        local.rest_last_gyro_lp,
                        state.restLastGyrLp, 3U);
    compare_double_array("restGyrLpState", sample_index,
                         local.rest_gyro_lp_state,
                         state.restGyrLpState, 6U);
    compare_float_array("restLastAccLp", sample_index,
                        local.rest_last_accel_lp,
                        state.restLastAccLp, 3U);
    compare_double_array("restAccLpState", sample_index,
                         local.rest_accel_lp_state,
                         state.restAccLpState, 6U);

    if (local.rest_detected != state.restDetected) {
        std::fprintf(stderr,
                     "FAIL: sample %u restDetected mismatch\n",
                     static_cast<unsigned int>(sample_index));
        std::exit(EXIT_FAILURE);
    }
    if (local.rest_gyro_reprime_pending) {
        std::fprintf(
            stderr,
            "FAIL: sample %u native path unexpectedly reprime-gated\n",
            static_cast<unsigned int>(sample_index));
        std::exit(EXIT_FAILURE);
    }

    if (local.have_accel) {
        if (!imu_vqf_get_quaternion(&local, local_quaternion)) {
            std::fprintf(
                stderr,
                "FAIL: sample %u local quaternion unavailable\n",
                static_cast<unsigned int>(sample_index));
            std::exit(EXIT_FAILURE);
        }
        official.getQuat6D(official_quaternion);
        compare_float_array("getQuat6D", sample_index,
                            local_quaternion,
                            official_quaternion, 4U);
    }

    if (!imu_vqf_get_gyro_propagated_quaternion(
            &local, local_quaternion)) {
        std::fprintf(
            stderr,
            "FAIL: sample %u local gyro quaternion unavailable\n",
            static_cast<unsigned int>(sample_index));
        std::exit(EXIT_FAILURE);
    }
    official.getQuat3D(official_quaternion);
    compare_float_array("getQuat3D", sample_index,
                        local_quaternion, official_quaternion, 4U);

    if (!imu_vqf_get_gyro_bias(&local, local_bias, &local_sigma)) {
        std::fprintf(
            stderr,
            "FAIL: sample %u local bias unavailable\n",
            static_cast<unsigned int>(sample_index));
        std::exit(EXIT_FAILURE);
    }
    compare_float_array("getBiasEstimate", sample_index,
                        local_bias, official_bias, 3U);
    compare_float("getBiasSigma", sample_index, local_sigma,
                  official_sigma);
}

void require_accepted(imu_vqf_status_t status,
                      imu_vqf_status_t expected_update,
                      std::uint32_t sample_index)
{
    if ((status & IMU_VQF_STATUS_FAULT_MASK) != 0U ||
        (status & expected_update) != expected_update) {
        std::fprintf(
            stderr,
            "FAIL: sample %u local status=0x%08x\n",
            static_cast<unsigned int>(sample_index),
            static_cast<unsigned int>(status));
        std::exit(EXIT_FAILURE);
    }
}

void run_combined_trace()
{
    imu_vqf_t local;
    VQF official(kGyroDt);
    const imu_vqf_status_t initial_status =
        imu_vqf_init(&local, nullptr, kGyroDt, kGyroDt);

    require_accepted(initial_status, IMU_VQF_STATUS_CONFIGURED, 0U);
    compare_coefficients(local, official);
    compare_state(local, official, 0U);

    for (std::uint32_t sample_index = 1U;
         sample_index <= IMU_VQF_OFFICIAL_TRACE_SAMPLE_COUNT;
         sample_index++) {
        float gyro[3];
        float accel[3];

        imu_vqf_official_trace_sample(
            sample_index, gyro, accel);
        require_accepted(
            imu_vqf_update(
                &local, gyro, accel, kGyroDt),
            IMU_VQF_STATUS_GYRO_UPDATED |
                IMU_VQF_STATUS_ACCEL_UPDATED,
            sample_index);
        official.update(gyro, accel);
        compare_state(local, official, sample_index);
    }
}

void run_split_trace()
{
    imu_vqf_t local;
    VQF official(kGyroDt, kSplitAccelDt);
    const imu_vqf_status_t initial_status =
        imu_vqf_init(
            &local, nullptr, kGyroDt, kSplitAccelDt);

    require_accepted(initial_status, IMU_VQF_STATUS_CONFIGURED, 0U);
    compare_coefficients(local, official);
    compare_state(local, official, 0U);

    for (std::uint32_t sample_index = 1U;
         sample_index <= IMU_VQF_OFFICIAL_TRACE_SAMPLE_COUNT;
         sample_index++) {
        float gyro[3];
        float accel[3];

        imu_vqf_official_trace_sample(
            sample_index, gyro, accel);
        require_accepted(
            imu_vqf_update_gyro(&local, gyro, kGyroDt),
            IMU_VQF_STATUS_GYRO_UPDATED,
            sample_index);
        official.updateGyr(gyro);
        compare_state(local, official, sample_index);

        if (sample_index % 4U == 0U) {
            require_accepted(
                imu_vqf_update_accel(
                    &local, accel, kSplitAccelDt),
                IMU_VQF_STATUS_ACCEL_UPDATED,
                sample_index);
            official.updateAcc(accel);
            compare_state(local, official, sample_index);
        }
    }
}

void run_custom_parameter_trace()
{
    imu_vqf_params_t local_params;
    imu_vqf_t local;
    VQFParams official_params;

    imu_vqf_default_params(&local_params);
    local_params.tau_acc_s = 0.83F;
    local_params.bias_sigma_init_deg_s = 0.37F;
    local_params.bias_forgetting_time_s = 43.0F;
    local_params.bias_clip_deg_s = 1.7F;
    local_params.bias_sigma_motion_deg_s = 0.07F;
    local_params.bias_vertical_forgetting_factor = 0.0023F;
    local_params.bias_sigma_rest_deg_s = 0.021F;
    local_params.rest_min_time_s = 0.6F;
    local_params.rest_filter_tau_s = 0.17F;
    local_params.rest_gyro_threshold_deg_s = 1.2F;
    local_params.rest_accel_threshold_m_s2 = 0.28F;

    official_params.tauAcc = local_params.tau_acc_s;
    official_params.biasSigmaInit =
        local_params.bias_sigma_init_deg_s;
    official_params.biasForgettingTime =
        local_params.bias_forgetting_time_s;
    official_params.biasClip = local_params.bias_clip_deg_s;
    official_params.biasSigmaMotion =
        local_params.bias_sigma_motion_deg_s;
    official_params.biasVerticalForgettingFactor =
        local_params.bias_vertical_forgetting_factor;
    official_params.biasSigmaRest =
        local_params.bias_sigma_rest_deg_s;
    official_params.restMinT = local_params.rest_min_time_s;
    official_params.restFilterTau =
        local_params.rest_filter_tau_s;
    official_params.restThGyr =
        local_params.rest_gyro_threshold_deg_s;
    official_params.restThAcc =
        local_params.rest_accel_threshold_m_s2;

    VQF official(official_params, kCustomDt);
    const imu_vqf_status_t initial_status =
        imu_vqf_init(
            &local, &local_params, kCustomDt, kCustomDt);

    require_accepted(initial_status, IMU_VQF_STATUS_CONFIGURED, 0U);
    compare_coefficients(local, official);
    compare_state(local, official, 0U);

    for (std::uint32_t sample_index = 1U;
         sample_index <= IMU_VQF_OFFICIAL_TRACE_SAMPLE_COUNT;
         sample_index++) {
        float gyro[3];
        float accel[3];

        imu_vqf_official_trace_sample(
            sample_index, gyro, accel);
        require_accepted(
            imu_vqf_update(
                &local, gyro, accel, kCustomDt),
            IMU_VQF_STATUS_GYRO_UPDATED |
                IMU_VQF_STATUS_ACCEL_UPDATED,
            sample_index);
        official.update(gyro, accel);
        compare_state(local, official, sample_index);
    }
}

void run_feature_toggle_trace(bool motion_bias_enabled,
                              bool rest_bias_enabled)
{
    imu_vqf_params_t local_params;
    imu_vqf_t local;
    VQFParams official_params;

    imu_vqf_default_params(&local_params);
    local_params.motion_bias_enabled = motion_bias_enabled;
    local_params.rest_bias_enabled = rest_bias_enabled;
    official_params.motionBiasEstEnabled = motion_bias_enabled;
    official_params.restBiasEstEnabled = rest_bias_enabled;
    /*
     * The C port intentionally omits magnetometer disturbance handling.
     * Disable its otherwise independent gyro-rest observation in the
     * six-axis reference when rest-bias estimation is disabled.
     */
    official_params.magDistRejectionEnabled = false;

    VQF official(official_params, kGyroDt);
    const imu_vqf_status_t initial_status =
        imu_vqf_init(
            &local, &local_params, kGyroDt, kGyroDt);

    require_accepted(initial_status, IMU_VQF_STATUS_CONFIGURED, 0U);
    compare_coefficients(local, official);
    compare_state(local, official, 0U);

    for (std::uint32_t sample_index = 1U;
         sample_index <= IMU_VQF_OFFICIAL_TRACE_SAMPLE_COUNT;
         sample_index++) {
        float gyro[3];
        float accel[3];

        imu_vqf_official_trace_sample(
            sample_index, gyro, accel);
        require_accepted(
            imu_vqf_update(
                &local, gyro, accel, kGyroDt),
            IMU_VQF_STATUS_GYRO_UPDATED |
                IMU_VQF_STATUS_ACCEL_UPDATED,
            sample_index);
        official.update(gyro, accel);
        compare_state(local, official, sample_index);
    }
}

}  // namespace

int main()
{
    run_combined_trace();
    run_split_trace();
    run_custom_parameter_trace();
    run_feature_toggle_trace(false, true);
    run_feature_toggle_trace(true, false);
    run_feature_toggle_trace(false, false);
    std::printf(
        "imu_vqf: exact pinned VQF_SINGLE_PRECISION parity passed\n");
    return EXIT_SUCCESS;
}
