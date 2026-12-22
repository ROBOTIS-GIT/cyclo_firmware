#include <stddef.h>
#include "imu_vqf.h"
#include "official_nominal_trace.h"

/* The runner loads two independent builds of this test-only adapter. */
static imu_vqf_t filter;

void probe_init(float dt, float tau)
{
    imu_vqf_params_t params;
    imu_vqf_default_params(&params);
    params.tau_acc_s = tau;
    imu_vqf_init(&filter, &params, dt, dt);
}

/* This resets the motion-bias filters but preserves the acceleration LP. */
int probe_rebase(void)
{
    const float zero[3] = {0.0f, 0.0f, 0.0f};
    return (imu_vqf_rebase_external_gyro_bias(&filter, zero, zero) &
            IMU_VQF_STATUS_GYRO_BIAS_REBASED) != 0u;
}

void probe_sample(unsigned int index, float dt, float weight, float out[7],
                  uint32_t status[3])
{
    float gyro[3], accel[3];
    imu_vqf_official_trace_sample(index, gyro, accel);
    status[0] = imu_vqf_update_gyro(&filter, gyro, dt);
    status[1] = imu_vqf_update_accel_reliable(&filter, accel, dt, weight, true);
    status[2] = filter.rest_detected;
    if (!imu_vqf_get_quaternion(&filter, out) ||
        !imu_vqf_get_gyro_bias(&filter, out + 4, NULL)) {
        status[2] |= 2u;
    }
}
