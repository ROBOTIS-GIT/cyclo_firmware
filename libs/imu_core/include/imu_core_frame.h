/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Right-handed FLU/ENU vector and quaternion helpers.
 */

#ifndef IMU_CORE_FRAME_H
#define IMU_CORE_FRAME_H

#include <stdbool.h>

#include "imu_core_types.h"

#ifdef __cplusplus
extern "C" {
#endif

imu_vec3f_t imu_vec3f(float x, float y, float z);
imu_vec3f_t imu_vec3f_add(imu_vec3f_t a, imu_vec3f_t b);
imu_vec3f_t imu_vec3f_subtract(imu_vec3f_t a, imu_vec3f_t b);
imu_vec3f_t imu_vec3f_scale(imu_vec3f_t value, float scale);
float imu_vec3f_dot(imu_vec3f_t a, imu_vec3f_t b);
imu_vec3f_t imu_vec3f_cross(imu_vec3f_t a, imu_vec3f_t b);
float imu_vec3f_norm(imu_vec3f_t value);
bool imu_vec3f_is_finite(imu_vec3f_t value);

imu_quatf_t imu_quatf_identity(void);
imu_quatf_t imu_quatf_conjugate(imu_quatf_t q);
imu_quatf_t imu_quatf_multiply(imu_quatf_t lhs, imu_quatf_t rhs);
bool imu_quatf_is_finite(imu_quatf_t q);
bool imu_quatf_normalize(const imu_quatf_t *input, imu_quatf_t *output);
bool imu_quatf_inverse(const imu_quatf_t *input, imu_quatf_t *output);
bool imu_quatf_rotate(const imu_quatf_t *q_to_from,
                      const imu_vec3f_t *value_from,
                      imu_vec3f_t *value_to);
bool imu_quatf_inverse_rotate(const imu_quatf_t *q_to_from,
                              const imu_vec3f_t *value_to,
                              imu_vec3f_t *value_from);
bool imu_quatf_from_rotation_vector(imu_vec3f_t delta_angle_rad,
                                    imu_quatf_t *output);

/*
 * Apply a body-frame delta angle to q_enu_from_flu.  Hamilton composition is
 * q_next = q_enu_from_flu * q_delta_flu, followed by normalization.
 */
bool imu_quatf_apply_body_delta(const imu_quatf_t *q_enu_from_flu,
                                imu_vec3f_t delta_angle_flu_rad,
                                imu_quatf_t *q_next_enu_from_flu);

/*
 * FLU body axes: +X forward, +Y left, +Z up.
 * ENU world axes: +X east, +Y north, +Z up.
 * RPY uses q_enu_from_flu = Rz(yaw) * Ry(pitch) * Rx(roll).  At zero RPY,
 * FLU axes are aligned with ENU axes; positive yaw turns forward toward north.
 */
bool imu_quatf_enu_from_flu_rpy(float roll_rad,
                                float pitch_rad,
                                float yaw_rad,
                                imu_quatf_t *q_enu_from_flu);
bool imu_quatf_enu_from_flu_to_rpy(const imu_quatf_t *q_enu_from_flu,
                                   float *roll_rad,
                                   float *pitch_rad,
                                   float *yaw_rad);
bool imu_frame_flu_to_enu(const imu_quatf_t *q_enu_from_flu,
                          const imu_vec3f_t *value_flu,
                          imu_vec3f_t *value_enu);
bool imu_frame_enu_to_flu(const imu_quatf_t *q_enu_from_flu,
                          const imu_vec3f_t *value_enu,
                          imu_vec3f_t *value_flu);

#ifdef __cplusplus
}
#endif

#endif
