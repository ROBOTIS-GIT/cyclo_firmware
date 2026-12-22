/*
 * SPDX-FileCopyrightText: 2021 Daniel Laidig <laidig@control.tu-berlin.de>
 *
 * SPDX-License-Identifier: MIT
 *
 * Fixed-allocation C port of the six-axis path of VQF v2.1.2.
 * Upstream revision: 86ba56bdd3158b9b05f9f9fe5596866ba326438c
 */

#include "imu_vqf.h"

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

/* Opt-in numerical backend for single-precision Cortex-M FPUs. */
#ifndef IMU_VQF_FAST_M33
#define IMU_VQF_FAST_M33 0
#endif

#if IMU_VQF_FAST_M33 != 0 && IMU_VQF_FAST_M33 != 1
#error "IMU_VQF_FAST_M33 must be 0 or 1"
#endif

#if IMU_VQF_FAST_M33 && defined(__FAST_MATH__)
#error "The compensated integrator requires floating-point order to be preserved"
#endif

#ifndef STM32C5_CORDIC_MATH
#define STM32C5_CORDIC_MATH 0
#endif

#if STM32C5_CORDIC_MATH != 0 && STM32C5_CORDIC_MATH != 1
#error "STM32C5_CORDIC_MATH must be 0 or 1"
#endif

#if STM32C5_CORDIC_MATH
#include "imu_math_route.h"
#endif

_Static_assert(sizeof(float) == 4u, "imu_vqf requires 32-bit float");
_Static_assert(sizeof(double) == 8u, "imu_vqf requires 64-bit double");
_Static_assert(FLT_RADIX == 2, "imu_vqf requires binary floating point");
_Static_assert(FLT_MANT_DIG >= 24, "imu_vqf requires IEEE-like float");
_Static_assert(DBL_MANT_DIG >= 53, "imu_vqf requires IEEE-like double");
_Static_assert(sizeof(imu_vqf_t) <= 1024u,
               "imu_vqf fixed state unexpectedly exceeds one KiB");

#define IMU_VQF_MAGIC 0x56514636u
#define IMU_VQF_PI_D 3.14159265358979323846264338327950288
#define IMU_VQF_SQRT2_D 1.41421356237309504880168872420969808
#define IMU_VQF_DEG_TO_RAD_F ((float)(IMU_VQF_PI_D / 180.0))
#define IMU_VQF_MIN_SAMPLE_PERIOD_S 1.0e-6f
#define IMU_VQF_MAX_SAMPLE_PERIOD_S 1.0f
#define IMU_VQF_CORDIC_SMALL_HALF_ANGLE_RAD 0.05f

#define IMU_VQF_STICKY_MASK                                                  \
    (IMU_VQF_STATUS_DT_DEVIATION | IMU_VQF_STATUS_ACCEL_ZERO |              \
     IMU_VQF_STATUS_FAULT_MASK)

/*
 * Official VQF v2.1.2, VQF_SINGLE_PRECISION, commit
 * 86ba56bdd3158b9b05f9f9fe5596866ba326438c, default parameters, equal
 * 0.001f gyro/accel periods. These exact bits were independently reproduced
 * with the pinned Linux reference profile and with Arm GNU 14.3.Rel1/newlib
 * 4.5.0 Cortex-M33 code executing both this port and the official source.
 */
static const double fixed_default_1khz_accel_lp_b[3] = {
    0x1.dd0f424723f0ap-25,
    0x1.dd0f424723f0ap-24,
    0x1.dd0f424723f0ap-25,
};
static const double fixed_default_1khz_accel_lp_a[2] = {
    -0x1.ffd44f307077dp+0,
    0x1.ffa8a5d51df8dp-1,
};
static const double fixed_default_1khz_rest_lp_b[3] = {
    0x1.0be645e8a6be8p-19,
    0x1.0be645e8a6be8p-18,
    0x1.0be645e8a6be8p-19,
};
static const double fixed_default_1khz_rest_lp_a[2] = {
    -0x1.fef9db38d680ep+0,
    0x1.fdf4c257f2ea7p-1,
};

static float squaref_local(float value)
{
    return value * value;
}

static bool vqf_sincosf(float angle, float *sine, float *cosine)
{
#if STM32C5_CORDIC_MATH
    /*
     * Production timing/range validation proves all estimator angles remain
     * in the circular CORDIC domain. A violated invariant fails closed; a
     * target build must never silently resume with software trigonometry.
     */
    return imu_math_sincos_pi(angle, sine, cosine);
#else
    *sine = sinf(angle);
    *cosine = cosf(angle);
    return isfinite(*sine) && isfinite(*cosine);
#endif
}

static bool vqf_acosf(float value, float *angle)
{
#if STM32C5_CORDIC_MATH
    return imu_math_acos_unit(value, angle);
#else
    if (angle == NULL) {
        return false;
    }
    *angle = acosf(value);
    return isfinite(*angle);
#endif
}

static bool vqf_atan2f(float y, float x, float *angle)
{
#if STM32C5_CORDIC_MATH
    return imu_math_atan2_finite(y, x, angle);
#else
    if (angle == NULL) {
        return false;
    }
    *angle = atan2f(y, x);
    return isfinite(*angle);
#endif
}

/* At partial weight the angle itself drives the correction. The horizontal
 * components retain small tilts even when normalized z rounds to one. */
static bool fractional_tilt(const float unit[3], float *angle)
{
    const float horizontal = sqrtf(squaref_local(unit[0]) +
                                   squaref_local(unit[1]));

    /* Avoid PHASE quantization near the positive vertical axis. For
     * r <= 0.01 the omitted atan term is at most r^5/5 = 2e-11 rad. */
    if (unit[2] > 0.0f && horizontal <= 0.01f * unit[2]) {
        const float r = horizontal / unit[2];
        *angle = r * (1.0f - r * r / 3.0f);
        return true;
    }
    return vqf_atan2f(horizontal, unit[2], angle);
}

static bool gyro_step_coefficients(float gyro_norm,
                                   float angle,
                                   float dt_s,
                                   float *cosine,
                                   float *scale)
{
#if STM32C5_CORDIC_MATH
    const float half_angle = 0.5f * angle;

    /*
     * STM32 CORDIC circular functions have about 19-bit residual precision.
     * That is excellent for ordinary angles but unsuitable for the tiny
     * half-angles produced by 1 kHz gyro integration: a fixed absolute sine
     * error would be amplified by division by gyro_norm. This bounded series
     * covers even 2000 deg/s at 1 ms (half-angle ~= 0.0175 rad) with ample
     * margin and computes sinc*dt directly.
     */
    if (half_angle <= IMU_VQF_CORDIC_SMALL_HALF_ANGLE_RAD) {
        const float half_squared = half_angle * half_angle;

        *cosine = 1.0f + half_squared *
            (-0.5f + half_squared / 24.0f);
        *scale =
            0.5f * dt_s *
            (1.0f + half_squared *
             (-1.0f / 6.0f + half_squared / 120.0f));
        return true;
    }
#else
    (void)dt_s;
#endif

    {
        float sine;

        if (!vqf_sincosf(0.5f * angle, &sine, cosine)) {
            return false;
        }
        *scale = sine / gyro_norm;
    }
    return true;
}

static float clampf_local(float value, float minimum, float maximum)
{
    if (value < minimum) {
        return minimum;
    }
    if (value > maximum) {
        return maximum;
    }
    return value;
}

static void saturating_increment(uint32_t *value)
{
    if (value != NULL && *value != UINT32_MAX) {
        (*value)++;
    }
}

static bool finite_element(const float *value)
{
#if IMU_VQF_FAST_M33 && defined(__FLT_IS_IEC_60559__) && __FLT_IS_IEC_60559__ && \
    defined(__FLOAT_WORD_ORDER__) && defined(__BYTE_ORDER__) && \
    __FLOAT_WORD_ORDER__ == __BYTE_ORDER__ && \
    FLT_MANT_DIG == 24 && FLT_MAX_EXP == 128
    /* Exponent 255 denotes both infinities and NaNs in binary32. */
    uint32_t bits;
    memcpy(&bits, value, sizeof(bits));
    return (bits & UINT32_C(0x7f800000)) != UINT32_C(0x7f800000);
#else
    return isfinite(*value);
#endif
}

static bool finite_vector3(const float vector[3])
{
    return vector != NULL && finite_element(vector) &&
           finite_element(vector + 1) && finite_element(vector + 2);
}

static bool finite_matrix3(const float matrix[9])
{
    return finite_vector3(matrix) && finite_vector3(matrix + 3) &&
           finite_vector3(matrix + 6);
}

static float vector_norm(const float *vector, size_t length)
{
    float sum = 0.0f;
    size_t i;

    for (i = 0u; i < length; i++) {
        sum += vector[i] * vector[i];
    }
    return sqrtf(sum);
}

static bool normalize_vector(float *vector, size_t length)
{
    const float norm = vector_norm(vector, length);
    size_t i;

    if (!isfinite(norm) || norm < FLT_EPSILON) {
        return false;
    }
    for (i = 0u; i < length; i++) {
        vector[i] /= norm;
    }
    /* A finite sum of squares excludes NaNs, infinities and overflow.
     * With norm >= FLT_EPSILON no component can overflow on division. */
    return true;
}

static void quaternion_identity(float quaternion[4])
{
    if (quaternion == NULL) {
        return;
    }
    quaternion[0] = 1.0f;
    quaternion[1] = 0.0f;
    quaternion[2] = 0.0f;
    quaternion[3] = 0.0f;
}

static bool quaternion_state_is_valid(const float quaternion[4])
{
    float norm_squared = 0.0f;
    size_t i;

    for (i = 0u; i < 4u; i++) {
        const float value = quaternion[i];
        norm_squared += value * value;
    }
    return isfinite(norm_squared) &&
           norm_squared >= 0.9f &&
           norm_squared <= 1.1f;
}

static void quaternion_multiply(const float first[4],
                                const float second[4],
                                float output[4])
{
    const float w = first[0] * second[0] - first[1] * second[1] -
                    first[2] * second[2] - first[3] * second[3];
    const float x = first[0] * second[1] + first[1] * second[0] +
                    first[2] * second[3] - first[3] * second[2];
    const float y = first[0] * second[2] - first[1] * second[3] +
                    first[2] * second[0] + first[3] * second[1];
    const float z = first[0] * second[3] + first[1] * second[2] -
                    first[2] * second[1] + first[3] * second[0];

    output[0] = w;
    output[1] = x;
    output[2] = y;
    output[3] = z;
}

static void quaternion_rotate(const float quaternion[4],
                              const float vector[3],
                              float output[3])
{
    const float w = quaternion[0];
    const float x = quaternion[1];
    const float y = quaternion[2];
    const float z = quaternion[3];
    const float vx = vector[0];
    const float vy = vector[1];
    const float vz = vector[2];

    output[0] = (1.0f - 2.0f * y * y - 2.0f * z * z) * vx +
                2.0f * vy * (y * x - w * z) +
                2.0f * vz * (w * y + z * x);
    output[1] = 2.0f * vx * (w * z + y * x) +
                (1.0f - 2.0f * x * x - 2.0f * z * z) * vy +
                2.0f * vz * (y * z - x * w);
    output[2] = 2.0f * vx * (z * x - w * y) +
                2.0f * vy * (w * x + z * y) +
                (1.0f - 2.0f * x * x - 2.0f * y * y) * vz;
}

static void get_quaternion_internal(const imu_vqf_t *vqf, float output[4])
{
    quaternion_multiply(vqf->accel_quat, vqf->gyro_quat, output);
}

static void fill_double_nan(double *values, size_t length)
{
    size_t i;

    for (i = 0u; i < length; i++) {
        values[i] = nan("");
    }
}

static void filter_coefficients(float tau_s,
                                float sample_period_s,
                                double output_b[3],
                                double output_a[2])
{
    double cutoff_hz;
    double c;
    double d;
    double b0;

    /*
     * Official VQF v2.1.0+ uses passthrough near Nyquist to avoid an
     * unstable/meaningless bilinear-transform result.
     */
    if (tau_s < sample_period_s / 2.0f) {
        output_b[0] = 1.0;
        output_b[1] = 0.0;
        output_b[2] = 0.0;
        output_a[0] = 0.0;
        output_a[1] = 0.0;
        return;
    }

    cutoff_hz = (IMU_VQF_SQRT2_D / (2.0 * IMU_VQF_PI_D)) /
                (double)tau_s;
    /*
     * Keep the coefficient arithmetic identical to official
     * VQF_SINGLE_PRECISION: the sample values are float, but the Butterworth
     * transcendental and coefficients remain double.
     */
    c = tan(IMU_VQF_PI_D * cutoff_hz * (double)sample_period_s);
    d = c * c + IMU_VQF_SQRT2_D * c + 1.0;
    b0 = c * c / d;

    output_b[0] = b0;
    output_b[1] = 2.0 * b0;
    output_b[2] = b0;
    output_a[0] = 2.0 * (c * c - 1.0) / d;
    output_a[1] = (1.0 - IMU_VQF_SQRT2_D * c + c * c) / d;
}

static void filter_initial_state(float initial_value,
                                 const double b[3],
                                 const double a[2],
                                 double output[2])
{
    output[0] = (double)initial_value * (1.0 - b[0]);
    output[1] = (double)initial_value * (b[2] - a[1]);
}

static float filter_step(float input,
                         const double b[3],
                         const double a[2],
                         double state[2])
{
    const double output = b[0] * (double)input + state[0];

    state[0] = b[1] * (double)input - a[0] * output + state[1];
    state[1] = b[2] * (double)input - a[1] * output;
    return (float)output;
}

#if IMU_VQF_FAST_M33
typedef struct {
    float band;
    float level;
    float level_roundoff;
} butterworth_integrator_t;

/* Warm-up uses the reference double accumulators. Once settled, keep
 * state[0] as the phase marker and reuse the remaining storage for the
 * integrators. memcpy permits both representations without aliasing casts.
 * The smallest vector is two channels: 8 + 2*12 fits its 32 bytes. */
_Static_assert(sizeof(butterworth_integrator_t) == 3u * sizeof(float),
               "unexpected integrator padding");

static void filter_integrators(const float *input, size_t length,
                               float cross, float feed, double *state,
                               float *output)
{
    const float loss = 1.41421356237f * cross + feed;
    unsigned char *storage = (unsigned char *)(state + 1);
    for (size_t i = 0; i < length; i++) {
        butterworth_integrator_t v;
        memcpy(&v, storage, sizeof(v));
        const float residual = (input[i] - v.level) + v.level_roundoff;
        const float band_delta = cross * residual - loss * v.band;
        const float level_delta = cross * v.band + feed * residual;
        output[i] = v.level + (level_delta - v.level_roundoff);
        v.band += 2.0f * band_delta;
        /* Carry the sub-ulp part of the level increment across samples. */
        const float increment = 2.0f * level_delta - v.level_roundoff;
        const float next = v.level + increment;
        v.level_roundoff = (next - v.level) - increment;
        v.level = next;
        memcpy(storage, &v, sizeof(v));
        storage += sizeof(v);
    }
}
#endif

/* Filters in a batch share an averaging scale for this sample only. Their
 * independent sums, counters and integrator states stay in the VQF instance. */
typedef struct {
    float tau_s;
    float sample_period_s;
    const double *b;
    const double *a;
#if IMU_VQF_FAST_M33
    double count;
    double inverse_count;
#endif
    const imu_vqf_integrator_t *integrator;
} filter_batch_t;

static void filter_batch_init(filter_batch_t *batch,
                              float tau_s, float sample_period_s,
                              const double b[3], const double a[2],
                              const imu_vqf_integrator_t *integrator)
{
    batch->tau_s = tau_s;
    batch->sample_period_s = sample_period_s;
    batch->b = b;
    batch->a = a;
#if IMU_VQF_FAST_M33
    batch->count = NAN;
#endif
    batch->integrator = integrator;
}

#if IMU_VQF_FAST_M33
static imu_vqf_integrator_t integrator_for(double b0, double a1)
{
    /* Use the reference delay line for passthrough or very narrow bandwidth. */
    if (b0 >= 1.0e-12 && b0 < 1.0) {
        /* With g=tan(pi*fc*dt), D=1+sqrt(2)*g+g*g, these are g/D and g*g/D. */
        return (imu_vqf_integrator_t){
            (float)((1.0 - a1) * (0.25 * IMU_VQF_SQRT2_D)), (float)b0
        };
    }
    return (imu_vqf_integrator_t){0};
}
#endif

static void filter_vector(const float *input,
                          size_t length,
                          filter_batch_t *batch,
                          double *state,
                          float *output)
{
    const double *b = batch->b;
    const double *a = batch->a;
    size_t i;

    /*
     * During initialization, VQF averages tau seconds of samples. The storage
     * layout exactly follows the pinned implementation: state[1] is the count
     * and state[2+i] is each accumulated channel.
     */
    if (isnan(state[0])) {
        if (isnan(state[1])) {
            state[1] = 0.0;
            for (i = 0u; i < length; i++) {
                state[2u + i] = 0.0;
            }
        }
        state[1] += 1.0;
#if IMU_VQF_FAST_M33
        /* A bias reset may restart only some of the filters. */
        if (batch->count != state[1]) {
            batch->count = state[1];
            batch->inverse_count = 1.0 / state[1];
        }
        const double inverse_count = batch->inverse_count;
#endif
        for (i = 0u; i < length; i++) {
            state[2u + i] += (double)input[i];
#if IMU_VQF_FAST_M33
            output[i] = (float)(state[2u + i] * inverse_count);
#else
            output[i] = (float)(state[2u + i] / state[1]);
#endif
        }
        if ((float)state[1] * batch->sample_period_s >= batch->tau_s) {
#if IMU_VQF_FAST_M33
            if (length >= 2u && batch->integrator->feed != 0.0f) {
                unsigned char *storage = (unsigned char *)(state + 1);
                state[0] = 0.0;
                for (i = 0u; i < length; i++) {
                    const butterworth_integrator_t initial = {
                        0.0f, output[i], 0.0f
                    };
                    memcpy(storage + i * sizeof(initial), &initial, sizeof(initial));
                }
                return;
            }
#endif
            for (i = 0u; i < length; i++) {
                filter_initial_state(output[i], b, a, state + 2u * i);
            }
        }
        return;
    }

#if IMU_VQF_FAST_M33
    if (length >= 2u && batch->integrator->feed != 0.0f) {
        filter_integrators(input, length, batch->integrator->cross,
                           batch->integrator->feed, state, output);
        return;
    }
#endif
    for (i = 0u; i < length; i++) {
        output[i] = filter_step(input[i], b, a, state + 2u * i);
    }
}

static void matrix_scaled_identity(float scale, float output[9])
{
    size_t i;

    for (i = 0u; i < 9u; i++) {
        output[i] = 0.0f;
    }
    output[0] = scale;
    output[4] = scale;
    output[8] = scale;
}

static void matrix_multiply(const float first[9],
                            const float second[9],
                            float output[9])
{
    float temporary[9];

    temporary[0] = first[0] * second[0] + first[1] * second[3] +
                   first[2] * second[6];
    temporary[1] = first[0] * second[1] + first[1] * second[4] +
                   first[2] * second[7];
    temporary[2] = first[0] * second[2] + first[1] * second[5] +
                   first[2] * second[8];
    temporary[3] = first[3] * second[0] + first[4] * second[3] +
                   first[5] * second[6];
    temporary[4] = first[3] * second[1] + first[4] * second[4] +
                   first[5] * second[7];
    temporary[5] = first[3] * second[2] + first[4] * second[5] +
                   first[5] * second[8];
    temporary[6] = first[6] * second[0] + first[7] * second[3] +
                   first[8] * second[6];
    temporary[7] = first[6] * second[1] + first[7] * second[4] +
                   first[8] * second[7];
    temporary[8] = first[6] * second[2] + first[7] * second[5] +
                   first[8] * second[8];
    memcpy(output, temporary, sizeof(temporary));
}

static void matrix_multiply_transpose_first(const float first[9],
                                            const float second[9],
                                            float output[9])
{
    float temporary[9];

    temporary[0] = first[0] * second[0] + first[3] * second[3] +
                   first[6] * second[6];
    temporary[1] = first[0] * second[1] + first[3] * second[4] +
                   first[6] * second[7];
    temporary[2] = first[0] * second[2] + first[3] * second[5] +
                   first[6] * second[8];
    temporary[3] = first[1] * second[0] + first[4] * second[3] +
                   first[7] * second[6];
    temporary[4] = first[1] * second[1] + first[4] * second[4] +
                   first[7] * second[7];
    temporary[5] = first[1] * second[2] + first[4] * second[5] +
                   first[7] * second[8];
    temporary[6] = first[2] * second[0] + first[5] * second[3] +
                   first[8] * second[6];
    temporary[7] = first[2] * second[1] + first[5] * second[4] +
                   first[8] * second[7];
    temporary[8] = first[2] * second[2] + first[5] * second[5] +
                   first[8] * second[8];
    memcpy(output, temporary, sizeof(temporary));
}

static void matrix_multiply_transpose_second(const float first[9],
                                             const float second[9],
                                             float output[9])
{
    float temporary[9];

    temporary[0] = first[0] * second[0] + first[1] * second[1] +
                   first[2] * second[2];
    temporary[1] = first[0] * second[3] + first[1] * second[4] +
                   first[2] * second[5];
    temporary[2] = first[0] * second[6] + first[1] * second[7] +
                   first[2] * second[8];
    temporary[3] = first[3] * second[0] + first[4] * second[1] +
                   first[5] * second[2];
    temporary[4] = first[3] * second[3] + first[4] * second[4] +
                   first[5] * second[5];
    temporary[5] = first[3] * second[6] + first[4] * second[7] +
                   first[5] * second[8];
    temporary[6] = first[6] * second[0] + first[7] * second[1] +
                   first[8] * second[2];
    temporary[7] = first[6] * second[3] + first[7] * second[4] +
                   first[8] * second[5];
    temporary[8] = first[6] * second[6] + first[7] * second[7] +
                   first[8] * second[8];
    memcpy(output, temporary, sizeof(temporary));
}

/* Keep the double-precision temporaries out of every scheduler stage when
 * whole-program optimization inlines the estimator into the dispatch loop. */
#if IMU_VQF_FAST_M33 && defined(__GNUC__)
__attribute__((noinline))
#endif
static bool matrix_inverse(const float input[9], float output[9])
{
    /*
     * Preserve the expression precision of official VQF_SINGLE_PRECISION:
     * each cofactor product/subtraction is evaluated in float and the result
     * is widened only for the determinant and division.
     */
    const double a =
        (double)(input[4] * input[8] - input[5] * input[7]);
    const double d =
        (double)(input[2] * input[7] - input[1] * input[8]);
    const double g =
        (double)(input[1] * input[5] - input[2] * input[4]);
    const double b =
        (double)(input[5] * input[6] - input[3] * input[8]);
    const double e =
        (double)(input[0] * input[8] - input[2] * input[6]);
    const double h =
        (double)(input[2] * input[3] - input[0] * input[5]);
    const double c =
        (double)(input[3] * input[7] - input[4] * input[6]);
    const double f =
        (double)(input[1] * input[6] - input[0] * input[7]);
    const double i =
        (double)(input[0] * input[4] - input[1] * input[3]);
    const double determinant = (double)input[0] * a +
                               (double)input[1] * b +
                               (double)input[2] * c;

    if (!isfinite(determinant) ||
        (determinant >= -(double)FLT_EPSILON &&
         determinant <= (double)FLT_EPSILON)) {
        memset(output, 0, sizeof(float) * 9u);
        return false;
    }

#if IMU_VQF_FAST_M33
    const double reciprocal = 1.0 / determinant;
    const float scale = (float)reciprocal;
    if (isnormal(scale)) {
        /* Cofactors were computed in float. Only the determinant needs
         * the wider range; retain double scaling for tiny reciprocals. */
        output[0] = (float)a * scale;
        output[1] = (float)d * scale;
        output[2] = (float)g * scale;
        output[3] = (float)b * scale;
        output[4] = (float)e * scale;
        output[5] = (float)h * scale;
        output[6] = (float)c * scale;
        output[7] = (float)f * scale;
        output[8] = (float)i * scale;
        return finite_matrix3(output);
    }
    output[0] = (float)(a * reciprocal);
    output[1] = (float)(d * reciprocal);
    output[2] = (float)(g * reciprocal);
    output[3] = (float)(b * reciprocal);
    output[4] = (float)(e * reciprocal);
    output[5] = (float)(h * reciprocal);
    output[6] = (float)(c * reciprocal);
    output[7] = (float)(f * reciprocal);
    output[8] = (float)(i * reciprocal);
#else
    output[0] = (float)(a / determinant);
    output[1] = (float)(d / determinant);
    output[2] = (float)(g / determinant);
    output[3] = (float)(b / determinant);
    output[4] = (float)(e / determinant);
    output[5] = (float)(h / determinant);
    output[6] = (float)(c / determinant);
    output[7] = (float)(f / determinant);
    output[8] = (float)(i / determinant);
#endif
    return finite_matrix3(output);
}

static void clip_vector(float *vector,
                        size_t length,
                        float minimum,
                        float maximum)
{
    size_t i;

    for (i = 0u; i < length; i++) {
        vector[i] = clampf_local(vector[i], minimum, maximum);
    }
}

static bool sample_period_is_valid(float sample_period_s)
{
    return isfinite(sample_period_s) &&
           sample_period_s >= IMU_VQF_MIN_SAMPLE_PERIOD_S &&
           sample_period_s <= IMU_VQF_MAX_SAMPLE_PERIOD_S;
}

static bool params_are_valid(const imu_vqf_params_t *params)
{
    if (params == NULL) {
        return false;
    }

    return isfinite(params->tau_acc_s) && params->tau_acc_s > 0.0f &&
           isfinite(params->bias_sigma_init_deg_s) &&
           params->bias_sigma_init_deg_s > 0.0f &&
           isfinite(params->bias_forgetting_time_s) &&
           params->bias_forgetting_time_s > 0.0f &&
           isfinite(params->bias_clip_deg_s) &&
           params->bias_clip_deg_s > 0.0f &&
           isfinite(params->bias_sigma_motion_deg_s) &&
           params->bias_sigma_motion_deg_s > 0.0f &&
           isfinite(params->bias_vertical_forgetting_factor) &&
           params->bias_vertical_forgetting_factor >= 0.0f &&
           isfinite(params->bias_sigma_rest_deg_s) &&
           params->bias_sigma_rest_deg_s > 0.0f &&
           isfinite(params->rest_min_time_s) &&
           params->rest_min_time_s >= 0.0f &&
           isfinite(params->rest_filter_tau_s) &&
           params->rest_filter_tau_s > 0.0f &&
           isfinite(params->rest_gyro_threshold_deg_s) &&
           params->rest_gyro_threshold_deg_s > 0.0f &&
           isfinite(params->rest_accel_threshold_m_s2) &&
           params->rest_accel_threshold_m_s2 > 0.0f;
}

static bool instance_is_initialized(const imu_vqf_t *vqf)
{
    return vqf != NULL && vqf->magic == IMU_VQF_MAGIC &&
           (vqf->status & IMU_VQF_STATUS_CONFIGURED) != 0u;
}

static imu_vqf_status_t base_status(const imu_vqf_t *vqf)
{
    imu_vqf_status_t status =
        IMU_VQF_STATUS_CONFIGURED | IMU_VQF_STATUS_YAW_RELATIVE;

    if (vqf->have_accel) {
        status |= IMU_VQF_STATUS_ORIENTATION_VALID;
    }
    if (vqf->rest_detected) {
        status |= IMU_VQF_STATUS_REST_DETECTED;
    }
    return status;
}

static imu_vqf_status_t finalize_status(imu_vqf_t *vqf,
                                        imu_vqf_status_t event_status)
{
    vqf->status = base_status(vqf) | event_status;
    vqf->sticky_status |= event_status & IMU_VQF_STICKY_MASK;
    return vqf->status;
}

static imu_vqf_status_t reject_bias_rebase(
    imu_vqf_t *vqf,
    imu_vqf_status_t additional_status)
{
    saturating_increment(&vqf->rejected_gyro_bias_rebase_count);
    return finalize_status(
        vqf, additional_status |
                 IMU_VQF_STATUS_BIAS_REBASE_REJECTED);
}

static bool checked_dt(float dt_s,
                       float nominal_dt_s,
                       bool *deviation)
{
    const float minimum = nominal_dt_s * IMU_VQF_DT_MIN_FACTOR;
    const float maximum = nominal_dt_s * IMU_VQF_DT_MAX_FACTOR;
    float relative_error;

    if (!isfinite(dt_s) || dt_s <= 0.0f ||
        dt_s < minimum || dt_s > maximum) {
        return false;
    }

    relative_error = fabsf(dt_s - nominal_dt_s) / nominal_dt_s;
    if (deviation != NULL) {
        *deviation = relative_error > IMU_VQF_DT_WARNING_FRACTION;
    }
    return true;
}

static void reset_runtime_state(imu_vqf_t *vqf)
{
    quaternion_identity(vqf->gyro_quat);
    quaternion_identity(vqf->accel_quat);

    memset(vqf->last_accel_lp, 0, sizeof(vqf->last_accel_lp));
    fill_double_nan(vqf->accel_lp_state, 3u * 2u);
    vqf->last_accel_correction_rate_rad_s = 0.0f;

    memset(vqf->gyro_bias_rad_s, 0, sizeof(vqf->gyro_bias_rad_s));
    matrix_scaled_identity(vqf->bias_p0, vqf->bias_covariance);
    fill_double_nan(vqf->motion_bias_rotation_lp_state, 9u * 2u);
    fill_double_nan(vqf->motion_bias_lp_state, 2u * 2u);

    memset(vqf->rest_last_squared_deviation, 0,
           sizeof(vqf->rest_last_squared_deviation));
    vqf->rest_time_s = 0.0f;
    memset(vqf->rest_last_gyro_lp, 0, sizeof(vqf->rest_last_gyro_lp));
    fill_double_nan(vqf->rest_gyro_lp_state, 3u * 2u);
    memset(vqf->rest_last_accel_lp, 0, sizeof(vqf->rest_last_accel_lp));
    fill_double_nan(vqf->rest_accel_lp_state, 3u * 2u);

    vqf->sticky_status = 0u;
    vqf->gyro_update_count = 0u;
    vqf->accel_update_count = 0u;
    vqf->rejected_gyro_count = 0u;
    vqf->rejected_accel_count = 0u;
    vqf->invalid_dt_count = 0u;
    vqf->numeric_recovery_count = 0u;
    vqf->covariance_singular_count = 0u;
    vqf->gyro_bias_rebase_count = 0u;
    vqf->rejected_gyro_bias_rebase_count = 0u;
    vqf->last_gyro_dt_s = 0.0f;
    vqf->last_accel_dt_s = 0.0f;
    vqf->last_accel_norm_m_s2 = 0.0f;
    vqf->rest_gyro_reprime_pending = false;
    vqf->rest_detected = false;
    vqf->have_accel = false;
    vqf->status = IMU_VQF_STATUS_CONFIGURED |
                  IMU_VQF_STATUS_YAW_RELATIVE;
}

static void recover_orientation(imu_vqf_t *vqf)
{
    quaternion_identity(vqf->gyro_quat);
    quaternion_identity(vqf->accel_quat);
    vqf->have_accel = false;
    saturating_increment(&vqf->numeric_recovery_count);
}

static bool bias_state_is_finite(const imu_vqf_t *vqf)
{
    return finite_vector3(vqf->gyro_bias_rad_s) &&
           finite_matrix3(vqf->bias_covariance);
}

static void recover_bias_state(imu_vqf_t *vqf)
{
    memset(vqf->gyro_bias_rad_s, 0, sizeof(vqf->gyro_bias_rad_s));
    matrix_scaled_identity(vqf->bias_p0, vqf->bias_covariance);
    fill_double_nan(vqf->motion_bias_rotation_lp_state, 9u * 2u);
    fill_double_nan(vqf->motion_bias_lp_state, 2u * 2u);
    saturating_increment(&vqf->numeric_recovery_count);
}

static float get_bias_sigma_internal(const imu_vqf_t *vqf)
{
    const float row_0 = fabsf(vqf->bias_covariance[0]) +
                        fabsf(vqf->bias_covariance[1]) +
                        fabsf(vqf->bias_covariance[2]);
    const float row_1 = fabsf(vqf->bias_covariance[3]) +
                        fabsf(vqf->bias_covariance[4]) +
                        fabsf(vqf->bias_covariance[5]);
    const float row_2 = fabsf(vqf->bias_covariance[6]) +
                        fabsf(vqf->bias_covariance[7]) +
                        fabsf(vqf->bias_covariance[8]);
    const float largest = fmaxf(fmaxf(row_0, row_1), row_2);
    const float bounded = fminf(largest, vqf->bias_p0);

    return sqrtf(fmaxf(bounded, 0.0f)) *
           (float)(IMU_VQF_PI_D / 100.0 / 180.0);
}

static imu_vqf_status_t process_gyro(imu_vqf_t *vqf,
                                     const float gyro_rad_s[3],
                                     float dt_s,
                                     bool dt_deviation)
{
    imu_vqf_status_t event_status = 0u;
    float gyro_without_bias[3];
    float gyro_norm;
    float angle;
    size_t i;

    if (!quaternion_state_is_valid(vqf->gyro_quat) ||
        !quaternion_state_is_valid(vqf->accel_quat)) {
        recover_orientation(vqf);
        event_status |= IMU_VQF_STATUS_NUMERIC_RECOVERY;
    }
    if (!bias_state_is_finite(vqf)) {
        recover_bias_state(vqf);
        event_status |= IMU_VQF_STATUS_NUMERIC_RECOVERY;
    }

    for (i = 0u; i < 3u; i++) {
        gyro_without_bias[i] =
            gyro_rad_s[i] - vqf->gyro_bias_rad_s[i];
    }
    gyro_norm = vector_norm(gyro_without_bias, 3u);
    angle = gyro_norm * dt_s;
    if (!isfinite(gyro_norm) || !isfinite(angle)) {
        saturating_increment(&vqf->rejected_gyro_count);
        return event_status | IMU_VQF_STATUS_GYRO_NONFINITE;
    }

    if (vqf->params.rest_bias_enabled) {
        const float bias_clip = vqf->params.bias_clip_deg_s *
                                IMU_VQF_DEG_TO_RAD_F;

        filter_batch_t rest;
        filter_batch_init(&rest,
            vqf->params.rest_filter_tau_s, vqf->nominal_gyro_dt_s,
            vqf->rest_gyro_lp_b, vqf->rest_gyro_lp_a,
            &vqf->rest_gyro_integrator);
        filter_vector(gyro_rad_s, 3u, &rest,
                      vqf->rest_gyro_lp_state,
                      vqf->rest_last_gyro_lp);

        vqf->rest_last_squared_deviation[0] =
            squaref_local(gyro_rad_s[0] - vqf->rest_last_gyro_lp[0]) +
            squaref_local(gyro_rad_s[1] - vqf->rest_last_gyro_lp[1]) +
            squaref_local(gyro_rad_s[2] - vqf->rest_last_gyro_lp[2]);

        if (!isfinite(vqf->rest_last_squared_deviation[0]) ||
            !finite_vector3(vqf->rest_last_gyro_lp) ||
            vqf->rest_last_squared_deviation[0] >=
                squaref_local(vqf->params.rest_gyro_threshold_deg_s *
                              IMU_VQF_DEG_TO_RAD_F) ||
            fabsf(vqf->rest_last_gyro_lp[0]) > bias_clip ||
            fabsf(vqf->rest_last_gyro_lp[1]) > bias_clip ||
            fabsf(vqf->rest_last_gyro_lp[2]) > bias_clip) {
            vqf->rest_time_s = 0.0f;
            vqf->rest_detected = false;
        } else {
            vqf->rest_gyro_reprime_pending = false;
        }
    }

    if (gyro_norm > FLT_EPSILON) {
        float cosine;
        float scale;

        if (!gyro_step_coefficients(
                gyro_norm, angle, dt_s, &cosine, &scale)) {
            saturating_increment(&vqf->rejected_gyro_count);
            return event_status |
                IMU_VQF_STATUS_MATH_BACKEND_FAILED;
        }
        const float step_quaternion[4] = {
            cosine,
            scale * gyro_without_bias[0],
            scale * gyro_without_bias[1],
            scale * gyro_without_bias[2],
        };
        quaternion_multiply(vqf->gyro_quat, step_quaternion,
                            vqf->gyro_quat);
        if (!normalize_vector(vqf->gyro_quat, 4u)) {
            recover_orientation(vqf);
            event_status |= IMU_VQF_STATUS_NUMERIC_RECOVERY;
        }
    }

    vqf->last_gyro_dt_s = dt_s;
    saturating_increment(&vqf->gyro_update_count);
    event_status |= IMU_VQF_STATUS_GYRO_UPDATED;
    if (dt_deviation) {
        event_status |= IMU_VQF_STATUS_DT_DEVIATION;
    }
    return event_status;
}

static void fill_rotation_matrix(const float quaternion[4],
                                 float rotation[9])
{
    const float w = quaternion[0];
    const float x = quaternion[1];
    const float y = quaternion[2];
    const float z = quaternion[3];

    rotation[0] = 1.0f - 2.0f * squaref_local(y) -
                  2.0f * squaref_local(z);
    rotation[1] = 2.0f * (y * x - w * z);
    rotation[2] = 2.0f * (w * y + z * x);
    rotation[3] = 2.0f * (w * z + y * x);
    rotation[4] = 1.0f - 2.0f * squaref_local(x) -
                  2.0f * squaref_local(z);
    rotation[5] = 2.0f * (y * z - x * w);
    rotation[6] = 2.0f * (z * x - w * y);
    rotation[7] = 2.0f * (w * x + z * y);
    rotation[8] = 1.0f - 2.0f * squaref_local(x) -
                  2.0f * squaref_local(y);
}

static imu_vqf_status_t update_bias(imu_vqf_t *vqf,
                                    filter_batch_t *accel_filter,
                                    const float accel_earth[3],
                                    float dt_s,
                                    float correction_reliability,
                                    bool rest_bias_eligible)
{
    imu_vqf_status_t event_status = 0u;
    float orientation[4];
    float rotation[9];
    float filtered_bias[2];
    float measurement_variance[3];
    float error[3];
    float gain[9];
    float bias_clip;
    float noise_scale;
    bool have_measurement = false;
    size_t i;

    if (!vqf->params.motion_bias_enabled &&
        !vqf->params.rest_bias_enabled) {
        return 0u;
    }
    if (!bias_state_is_finite(vqf)) {
        recover_bias_state(vqf);
        return IMU_VQF_STATUS_NUMERIC_RECOVERY;
    }

    get_quaternion_internal(vqf, orientation);
    fill_rotation_matrix(orientation, rotation);
    filtered_bias[0] =
        rotation[0] * vqf->gyro_bias_rad_s[0] +
        rotation[1] * vqf->gyro_bias_rad_s[1] +
        rotation[2] * vqf->gyro_bias_rad_s[2];
    filtered_bias[1] =
        rotation[3] * vqf->gyro_bias_rad_s[0] +
        rotation[4] * vqf->gyro_bias_rad_s[1] +
        rotation[5] * vqf->gyro_bias_rad_s[2];

    filter_vector(rotation, 9u, accel_filter,
                  vqf->motion_bias_rotation_lp_state,
                  rotation);
    filter_vector(filtered_bias, 2u, accel_filter,
                  vqf->motion_bias_lp_state,
                  filtered_bias);

    const bool rest_measurement = vqf->rest_detected &&
        !vqf->rest_gyro_reprime_pending && rest_bias_eligible &&
        vqf->params.rest_bias_enabled;
    if (rest_measurement) {
        for (i = 0u; i < 3u; i++) {
            error[i] =
                vqf->rest_last_gyro_lp[i] - vqf->gyro_bias_rad_s[i];
            measurement_variance[i] = vqf->bias_rest_w;
        }
        if (!IMU_VQF_FAST_M33) {
            matrix_scaled_identity(1.0f, rotation);
        }
        have_measurement = true;
    } else if (vqf->params.motion_bias_enabled &&
               correction_reliability > 0.0f) {
        error[0] = -accel_earth[1] / dt_s + filtered_bias[0] -
                   rotation[0] * vqf->gyro_bias_rad_s[0] -
                   rotation[1] * vqf->gyro_bias_rad_s[1] -
                   rotation[2] * vqf->gyro_bias_rad_s[2];
        error[1] = accel_earth[0] / dt_s + filtered_bias[1] -
                   rotation[3] * vqf->gyro_bias_rad_s[0] -
                   rotation[4] * vqf->gyro_bias_rad_s[1] -
                   rotation[5] * vqf->gyro_bias_rad_s[2];
        error[2] = -rotation[6] * vqf->gyro_bias_rad_s[0] -
                   rotation[7] * vqf->gyro_bias_rad_s[1] -
                   rotation[8] * vqf->gyro_bias_rad_s[2];
        /*
         * Reliability scales measurement information, not the innovation.
         * R_eff = R / reliability gives the reference update at one, a
         * progressively weaker Kalman update below one, and no measurement
         * update at zero. Extremely small positive values whose effective
         * variance cannot be represented are treated as zero information.
         */
        if (correction_reliability == 1.0f) {
            measurement_variance[0] = vqf->bias_motion_w;
            measurement_variance[1] = vqf->bias_motion_w;
            measurement_variance[2] = vqf->bias_vertical_w;
            have_measurement = true;
        } else {
            const double scaled_motion_variance =
                (double)vqf->bias_motion_w /
                (double)correction_reliability;
            const double scaled_vertical_variance =
                (double)vqf->bias_vertical_w /
                (double)correction_reliability;

            if (scaled_motion_variance <= (double)FLT_MAX &&
                scaled_vertical_variance <= (double)FLT_MAX) {
                measurement_variance[0] =
                    (float)scaled_motion_variance;
                measurement_variance[1] =
                    (float)scaled_motion_variance;
                measurement_variance[2] =
                    (float)scaled_vertical_variance;
                have_measurement = true;
            }
        }
    }

    /*
     * Scale the covariance random walk by elapsed time. This is identical to
     * upstream at nominal dt and is the only intentional variable-dt extension
     * inside the bias estimator.
     */
    noise_scale = dt_s / vqf->nominal_accel_dt_s;
    if (vqf->bias_covariance[0] < vqf->bias_p0) {
        vqf->bias_covariance[0] += vqf->bias_v * noise_scale;
    }
    if (vqf->bias_covariance[4] < vqf->bias_p0) {
        vqf->bias_covariance[4] += vqf->bias_v * noise_scale;
    }
    if (vqf->bias_covariance[8] < vqf->bias_p0) {
        vqf->bias_covariance[8] += vqf->bias_v * noise_scale;
    }

    if (!have_measurement) {
        return 0u;
    }

    bias_clip = vqf->params.bias_clip_deg_s *
                IMU_VQF_DEG_TO_RAD_F;
    clip_vector(error, 3u, -bias_clip, bias_clip);

    if (IMU_VQF_FAST_M33 && rest_measurement) {
        memcpy(gain, vqf->bias_covariance, sizeof(gain));
    } else {
        matrix_multiply_transpose_second(vqf->bias_covariance, rotation,
                                         gain);
        matrix_multiply(rotation, gain, gain);
    }
    gain[0] += measurement_variance[0];
    gain[4] += measurement_variance[1];
    gain[8] += measurement_variance[2];

    if (!matrix_inverse(gain, gain)) {
        saturating_increment(&vqf->covariance_singular_count);
        return IMU_VQF_STATUS_COVARIANCE_SINGULAR;
    }

    if (!IMU_VQF_FAST_M33 || !rest_measurement) {
        matrix_multiply_transpose_first(rotation, gain, gain);
    }
    matrix_multiply(vqf->bias_covariance, gain, gain);

    vqf->gyro_bias_rad_s[0] +=
        gain[0] * error[0] + gain[1] * error[1] +
        gain[2] * error[2];
    vqf->gyro_bias_rad_s[1] +=
        gain[3] * error[0] + gain[4] * error[1] +
        gain[5] * error[2];
    vqf->gyro_bias_rad_s[2] +=
        gain[6] * error[0] + gain[7] * error[1] +
        gain[8] * error[2];

    if (!IMU_VQF_FAST_M33 || !rest_measurement) {
        matrix_multiply(gain, rotation, gain);
    }
    matrix_multiply(gain, vqf->bias_covariance, gain);
    for (i = 0u; i < 9u; i++) {
        vqf->bias_covariance[i] -= gain[i];
    }
    clip_vector(vqf->gyro_bias_rad_s, 3u, -bias_clip, bias_clip);

    if (!bias_state_is_finite(vqf)) {
        recover_bias_state(vqf);
        event_status |= IMU_VQF_STATUS_NUMERIC_RECOVERY;
    }
    return event_status;
}

static imu_vqf_status_t process_accel(imu_vqf_t *vqf,
                                      const float accel_m_s2[3],
                                      float dt_s,
                                      bool dt_deviation,
                                      float correction_reliability,
                                      bool rest_bias_eligible)
{
    imu_vqf_status_t event_status = 0u;
    float accel_earth[3];
    float correction[4];
    float correction_w;
    float inclination_angle;

    if (!quaternion_state_is_valid(vqf->gyro_quat) ||
        !quaternion_state_is_valid(vqf->accel_quat)) {
        recover_orientation(vqf);
        event_status |= IMU_VQF_STATUS_NUMERIC_RECOVERY;
    }

    vqf->last_accel_norm_m_s2 = vector_norm(accel_m_s2, 3u);
    if (!isfinite(vqf->last_accel_norm_m_s2)) {
        saturating_increment(&vqf->rejected_accel_count);
        return event_status | IMU_VQF_STATUS_ACCEL_NONFINITE;
    }
    if (accel_m_s2[0] == 0.0f &&
        accel_m_s2[1] == 0.0f &&
        accel_m_s2[2] == 0.0f) {
        saturating_increment(&vqf->rejected_accel_count);
        return event_status | IMU_VQF_STATUS_ACCEL_ZERO;
    }

    if (vqf->params.rest_bias_enabled) {
        filter_batch_t rest;
        filter_batch_init(&rest,
            vqf->params.rest_filter_tau_s, vqf->nominal_accel_dt_s,
            vqf->rest_accel_lp_b, vqf->rest_accel_lp_a,
            &vqf->rest_accel_integrator);
        filter_vector(accel_m_s2, 3u, &rest,
                      vqf->rest_accel_lp_state,
                      vqf->rest_last_accel_lp);

        vqf->rest_last_squared_deviation[1] =
            squaref_local(accel_m_s2[0] -
                          vqf->rest_last_accel_lp[0]) +
            squaref_local(accel_m_s2[1] -
                          vqf->rest_last_accel_lp[1]) +
            squaref_local(accel_m_s2[2] -
                          vqf->rest_last_accel_lp[2]);

        if (vqf->rest_gyro_reprime_pending ||
            vqf->rest_last_squared_deviation[1] >=
            squaref_local(vqf->params.rest_accel_threshold_m_s2)) {
            vqf->rest_time_s = 0.0f;
            vqf->rest_detected = false;
        } else {
            vqf->rest_time_s += dt_s;
            if (vqf->rest_time_s >= vqf->params.rest_min_time_s) {
                vqf->rest_detected = true;
            }
        }
    }

    quaternion_rotate(vqf->gyro_quat, accel_m_s2, accel_earth);
    if (!finite_vector3(accel_earth)) {
        saturating_increment(&vqf->rejected_accel_count);
        return event_status | IMU_VQF_STATUS_ACCEL_NONFINITE;
    }

    filter_batch_t accel_filter;
    filter_batch_init(&accel_filter,
        vqf->params.tau_acc_s, vqf->nominal_accel_dt_s,
        vqf->accel_lp_b, vqf->accel_lp_a, &vqf->accel_integrator);
    filter_vector(accel_earth, 3u, &accel_filter,
                  vqf->accel_lp_state,
                  vqf->last_accel_lp);

    quaternion_rotate(vqf->accel_quat, vqf->last_accel_lp,
                      accel_earth);
    if (!normalize_vector(accel_earth, 3u)) {
        saturating_increment(&vqf->rejected_accel_count);
        return event_status | IMU_VQF_STATUS_ACCEL_NONFINITE;
    }

    /*
     * The official correction assumes normalization leaves z in [-1, 1].
     * Reject an impossible rounded state instead of silently changing the
     * native correction arithmetic.
     */
    if (accel_earth[2] < -1.0f || accel_earth[2] > 1.0f) {
        saturating_increment(&vqf->rejected_accel_count);
        return event_status | IMU_VQF_STATUS_ACCEL_NONFINITE;
    }
    const bool fractional = correction_reliability > 0.0f &&
                            correction_reliability < 1.0f;
    const bool angle_valid = fractional ?
        fractional_tilt(accel_earth, &inclination_angle) :
        vqf_acosf(accel_earth[2], &inclination_angle);
    if (!angle_valid) {
        saturating_increment(&vqf->rejected_accel_count);
        return event_status |
            IMU_VQF_STATUS_MATH_BACKEND_FAILED;
    }
    correction_w = sqrtf((accel_earth[2] + 1.0f) / 2.0f);
    if (correction_w > 1.0e-6f) {
        correction[0] = correction_w;
        correction[1] = 0.5f * accel_earth[1] / correction_w;
        correction[2] = -0.5f * accel_earth[0] / correction_w;
        correction[3] = 0.0f;
    } else {
        correction[0] = 0.0f;
        correction[1] = 1.0f;
        correction[2] = 0.0f;
        correction[3] = 0.0f;
    }

    if (correction_reliability > 0.0f) {
        if (fractional) {
            const float correction_vector_norm =
                sqrtf(correction[1] * correction[1] +
                      correction[2] * correction[2]);
            const float weighted_half_angle =
                0.5f * correction_reliability *
                inclination_angle;

            float sine;
            float cosine;
            /* Always exercise the math backend, including at zero tilt. */
            if (!vqf_sincosf(weighted_half_angle, &sine, &cosine)) {
                saturating_increment(&vqf->rejected_accel_count);
                return event_status | IMU_VQF_STATUS_MATH_BACKEND_FAILED;
            }
            if (correction_vector_norm > FLT_EPSILON) {
                const float correction_scale = sine / correction_vector_norm;
                correction[0] = cosine;
                correction[1] *= correction_scale;
                correction[2] *= correction_scale;
            } else {
                quaternion_identity(correction);
            }
        }

        quaternion_multiply(correction, vqf->accel_quat,
                            vqf->accel_quat);
        if (!normalize_vector(vqf->accel_quat, 4u)) {
            recover_orientation(vqf);
            event_status |= IMU_VQF_STATUS_NUMERIC_RECOVERY;
        } else {
            vqf->have_accel = true;
        }
    }

    if (correction_reliability == 1.0f) {
        vqf->last_accel_correction_rate_rad_s =
            inclination_angle / dt_s;
    } else {
        vqf->last_accel_correction_rate_rad_s =
            correction_reliability *
            (inclination_angle / dt_s);
    }
    event_status |=
        update_bias(vqf, &accel_filter, accel_earth, dt_s,
                    correction_reliability, rest_bias_eligible);

    vqf->last_accel_dt_s = dt_s;
    saturating_increment(&vqf->accel_update_count);
    event_status |= IMU_VQF_STATUS_ACCEL_UPDATED;
    if (dt_deviation) {
        event_status |= IMU_VQF_STATUS_DT_DEVIATION;
    }
    return event_status;
}

void imu_vqf_default_params(imu_vqf_params_t *params)
{
    if (params == NULL) {
        return;
    }

    /*
     * Keep the complete object representation deterministic as well as its
     * member values. imu_vqf_params_t contains implementation padding after
     * the bool members on the supported ABI.
     */
    memset(params, 0, sizeof(*params));
    params->tau_acc_s = 3.0f;
    params->motion_bias_enabled = true;
    params->rest_bias_enabled = true;
    params->bias_sigma_init_deg_s = 0.5f;
    params->bias_forgetting_time_s = 100.0f;
    params->bias_clip_deg_s = 2.0f;
    params->bias_sigma_motion_deg_s = 0.1f;
    params->bias_vertical_forgetting_factor = 0.0001f;
    params->bias_sigma_rest_deg_s = 0.03f;
    params->rest_min_time_s = 1.5f;
    params->rest_filter_tau_s = 0.5f;
    params->rest_gyro_threshold_deg_s = 2.0f;
    params->rest_accel_threshold_m_s2 = 0.5f;
}

static void params_copy_canonical(imu_vqf_params_t *destination,
                                  const imu_vqf_params_t *source)
{
    memset(destination, 0, sizeof(*destination));
    destination->tau_acc_s = source->tau_acc_s;
    destination->motion_bias_enabled = source->motion_bias_enabled;
    destination->rest_bias_enabled = source->rest_bias_enabled;
    destination->bias_sigma_init_deg_s =
        source->bias_sigma_init_deg_s;
    destination->bias_forgetting_time_s =
        source->bias_forgetting_time_s;
    destination->bias_clip_deg_s = source->bias_clip_deg_s;
    destination->bias_sigma_motion_deg_s =
        source->bias_sigma_motion_deg_s;
    destination->bias_vertical_forgetting_factor =
        source->bias_vertical_forgetting_factor;
    destination->bias_sigma_rest_deg_s =
        source->bias_sigma_rest_deg_s;
    destination->rest_min_time_s = source->rest_min_time_s;
    destination->rest_filter_tau_s = source->rest_filter_tau_s;
    destination->rest_gyro_threshold_deg_s =
        source->rest_gyro_threshold_deg_s;
    destination->rest_accel_threshold_m_s2 =
        source->rest_accel_threshold_m_s2;
}

static bool params_are_exact_default(
    const imu_vqf_params_t *params)
{
    return params != NULL &&
           params->tau_acc_s == 3.0f &&
           params->motion_bias_enabled &&
           params->rest_bias_enabled &&
           params->bias_sigma_init_deg_s == 0.5f &&
           params->bias_forgetting_time_s == 100.0f &&
           params->bias_clip_deg_s == 2.0f &&
           params->bias_sigma_motion_deg_s == 0.1f &&
           params->bias_vertical_forgetting_factor == 0.0001f &&
           params->bias_sigma_rest_deg_s == 0.03f &&
           params->rest_min_time_s == 1.5f &&
           params->rest_filter_tau_s == 0.5f &&
           params->rest_gyro_threshold_deg_s == 2.0f &&
           params->rest_accel_threshold_m_s2 == 0.5f;
}

static imu_vqf_status_t finish_initialization(imu_vqf_t *vqf)
{
#if IMU_VQF_FAST_M33
    /* These are functions of the filter design, independent of sample data. */
    vqf->accel_integrator =
        integrator_for(vqf->accel_lp_b[0], vqf->accel_lp_a[1]);
    vqf->rest_gyro_integrator =
        integrator_for(vqf->rest_gyro_lp_b[0], vqf->rest_gyro_lp_a[1]);
    vqf->rest_accel_integrator =
        integrator_for(vqf->rest_accel_lp_b[0], vqf->rest_accel_lp_a[1]);
#endif
    vqf->magic = IMU_VQF_MAGIC;
    reset_runtime_state(vqf);
    return vqf->status;
}

imu_vqf_status_t imu_vqf_init_default_1khz_fixed(
    imu_vqf_t *vqf,
    const imu_vqf_params_t *params,
    float gyro_dt_s,
    float accel_dt_s)
{
    imu_vqf_params_t selected_params;

    if (vqf == NULL) {
        return IMU_VQF_STATUS_NULL_ARGUMENT;
    }

    /*
     * Copy before clearing the instance so reinitialization remains safe when
     * the caller passes &vqf->params, matching imu_vqf_init().
     */
    if (params == NULL) {
        imu_vqf_default_params(&selected_params);
    } else {
        params_copy_canonical(&selected_params, params);
    }
    memset(vqf, 0, sizeof(*vqf));

    if (gyro_dt_s != 0.001f || accel_dt_s != 0.001f ||
        !params_are_exact_default(&selected_params)) {
        vqf->status = IMU_VQF_STATUS_CONFIG_INVALID;
        vqf->sticky_status = IMU_VQF_STATUS_CONFIG_INVALID;
        return vqf->status;
    }

    vqf->params = selected_params;
    vqf->nominal_gyro_dt_s = gyro_dt_s;
    vqf->nominal_accel_dt_s = accel_dt_s;
    memcpy(vqf->accel_lp_b, fixed_default_1khz_accel_lp_b,
           sizeof(vqf->accel_lp_b));
    memcpy(vqf->accel_lp_a, fixed_default_1khz_accel_lp_a,
           sizeof(vqf->accel_lp_a));
    memcpy(vqf->rest_gyro_lp_b, fixed_default_1khz_rest_lp_b,
           sizeof(vqf->rest_gyro_lp_b));
    memcpy(vqf->rest_gyro_lp_a, fixed_default_1khz_rest_lp_a,
           sizeof(vqf->rest_gyro_lp_a));
    memcpy(vqf->rest_accel_lp_b, fixed_default_1khz_rest_lp_b,
           sizeof(vqf->rest_accel_lp_b));
    memcpy(vqf->rest_accel_lp_a, fixed_default_1khz_rest_lp_a,
           sizeof(vqf->rest_accel_lp_a));
    vqf->bias_p0 = 0x1.388p+11f;
    vqf->bias_v = 0x1.0624dep-10f;
    vqf->bias_motion_w = 0x1.312dc8p+23f;
    vqf->bias_vertical_w = 0x1.748864p+36f;
    vqf->bias_rest_w = 0x1.3c71p+16f;

    return finish_initialization(vqf);
}

imu_vqf_status_t imu_vqf_init(imu_vqf_t *vqf,
                              const imu_vqf_params_t *params,
                              float gyro_dt_s,
                              float accel_dt_s)
{
    imu_vqf_params_t selected_params;
    float motion_variance;
    float rest_variance;

    if (vqf == NULL) {
        return IMU_VQF_STATUS_NULL_ARGUMENT;
    }

    /*
     * Copy before clearing the instance so reinitialization is safe even if
     * the caller passes &vqf->params.
     */
    if (params == NULL) {
        imu_vqf_default_params(&selected_params);
    } else {
        params_copy_canonical(&selected_params, params);
    }
    memset(vqf, 0, sizeof(*vqf));

    if (!sample_period_is_valid(gyro_dt_s) ||
        !sample_period_is_valid(accel_dt_s) ||
        !params_are_valid(&selected_params)) {
        vqf->status = IMU_VQF_STATUS_CONFIG_INVALID;
        vqf->sticky_status = IMU_VQF_STATUS_CONFIG_INVALID;
        return vqf->status;
    }

    vqf->params = selected_params;
    vqf->nominal_gyro_dt_s = gyro_dt_s;
    vqf->nominal_accel_dt_s = accel_dt_s;

    filter_coefficients(vqf->params.tau_acc_s,
                        vqf->nominal_accel_dt_s,
                        vqf->accel_lp_b,
                        vqf->accel_lp_a);
    filter_coefficients(vqf->params.rest_filter_tau_s,
                        vqf->nominal_gyro_dt_s,
                        vqf->rest_gyro_lp_b,
                        vqf->rest_gyro_lp_a);
    filter_coefficients(vqf->params.rest_filter_tau_s,
                        vqf->nominal_accel_dt_s,
                        vqf->rest_accel_lp_b,
                        vqf->rest_accel_lp_a);

    /*
     * Match the expression order and float intermediates of official
     * VQF_SINGLE_PRECISION. Derived-value validation below remains a wrapper.
     */
    vqf->bias_p0 =
        squaref_local(vqf->params.bias_sigma_init_deg_s * 100.0f);
    vqf->bias_v =
        squaref_local(0.1f * 100.0f) *
        vqf->nominal_accel_dt_s /
        vqf->params.bias_forgetting_time_s;

    motion_variance =
        squaref_local(vqf->params.bias_sigma_motion_deg_s * 100.0f);
    vqf->bias_motion_w =
        squaref_local(motion_variance) / vqf->bias_v +
        motion_variance;
    vqf->bias_vertical_w =
        vqf->bias_motion_w /
        fmaxf(vqf->params.bias_vertical_forgetting_factor, 1.0e-10f);

    rest_variance =
        squaref_local(vqf->params.bias_sigma_rest_deg_s * 100.0f);
    vqf->bias_rest_w =
        squaref_local(rest_variance) / vqf->bias_v + rest_variance;

    if (!isfinite(vqf->bias_p0) || !isfinite(vqf->bias_v) ||
        vqf->bias_v <= 0.0f || !isfinite(vqf->bias_motion_w) ||
        !isfinite(vqf->bias_vertical_w) ||
        !isfinite(vqf->bias_rest_w)) {
        memset(vqf, 0, sizeof(*vqf));
        vqf->status = IMU_VQF_STATUS_CONFIG_INVALID;
        vqf->sticky_status = IMU_VQF_STATUS_CONFIG_INVALID;
        return vqf->status;
    }

    return finish_initialization(vqf);
}

imu_vqf_status_t imu_vqf_reset(imu_vqf_t *vqf)
{
    if (vqf == NULL) {
        return IMU_VQF_STATUS_NULL_ARGUMENT;
    }
    if (!instance_is_initialized(vqf)) {
        vqf->status = IMU_VQF_STATUS_NOT_INITIALIZED;
        vqf->sticky_status |= IMU_VQF_STATUS_NOT_INITIALIZED;
        return vqf->status;
    }

    reset_runtime_state(vqf);
    return vqf->status;
}

imu_vqf_status_t imu_vqf_update_gyro(imu_vqf_t *vqf,
                                     const float gyro_rad_s[3],
                                     float dt_s)
{
    imu_vqf_status_t event_status;
    bool dt_deviation = false;

    if (vqf == NULL) {
        return IMU_VQF_STATUS_NULL_ARGUMENT;
    }
    if (!instance_is_initialized(vqf)) {
        vqf->status = IMU_VQF_STATUS_NOT_INITIALIZED;
        vqf->sticky_status |= IMU_VQF_STATUS_NOT_INITIALIZED;
        return vqf->status;
    }
    if (gyro_rad_s == NULL) {
        saturating_increment(&vqf->rejected_gyro_count);
        return finalize_status(vqf, IMU_VQF_STATUS_NULL_ARGUMENT);
    }
    if (!checked_dt(dt_s, vqf->nominal_gyro_dt_s,
                    &dt_deviation)) {
        saturating_increment(&vqf->invalid_dt_count);
        saturating_increment(&vqf->rejected_gyro_count);
        return finalize_status(vqf, IMU_VQF_STATUS_DT_INVALID);
    }
    if (!finite_vector3(gyro_rad_s)) {
        saturating_increment(&vqf->rejected_gyro_count);
        return finalize_status(vqf,
                               IMU_VQF_STATUS_GYRO_NONFINITE);
    }

    event_status =
        process_gyro(vqf, gyro_rad_s, dt_s, dt_deviation);
    return finalize_status(vqf, event_status);
}

imu_vqf_status_t imu_vqf_update_accel(imu_vqf_t *vqf,
                                      const float accel_m_s2[3],
                                      float dt_s)
{
    return imu_vqf_update_accel_reliable(
        vqf, accel_m_s2, dt_s, 1.0f, true);
}

imu_vqf_status_t imu_vqf_invalidate_rest_evidence(imu_vqf_t *vqf)
{
    if (vqf == NULL) {
        return IMU_VQF_STATUS_NULL_ARGUMENT;
    }
    if (!instance_is_initialized(vqf)) {
        vqf->status = IMU_VQF_STATUS_NOT_INITIALIZED;
        vqf->sticky_status |= IMU_VQF_STATUS_NOT_INITIALIZED;
        return vqf->status;
    }

    /*
     * A missing external accelerometer observation breaks the continuous
     * gyro/accel dwell required for rest, but it does not invalidate the
     * continuously running rest-filter estimates. Preserve every LP state so
     * an isolated rejected sample does not manufacture a new 0.5 s filter
     * initialization transient; only the qualification dwell restarts.
     */
    vqf->rest_time_s = 0.0f;
    vqf->rest_detected = false;
    return finalize_status(vqf, 0u);
}

imu_vqf_status_t imu_vqf_update_accel_reliable(
    imu_vqf_t *vqf,
    const float accel_m_s2[3],
    float dt_s,
    float correction_reliability,
    bool rest_eligible)
{
    imu_vqf_status_t event_status;
    bool dt_deviation = false;

    if (vqf == NULL) {
        return IMU_VQF_STATUS_NULL_ARGUMENT;
    }
    if (!instance_is_initialized(vqf)) {
        vqf->status = IMU_VQF_STATUS_NOT_INITIALIZED;
        vqf->sticky_status |= IMU_VQF_STATUS_NOT_INITIALIZED;
        return vqf->status;
    }
    if (accel_m_s2 == NULL) {
        saturating_increment(&vqf->rejected_accel_count);
        return finalize_status(vqf,
                               IMU_VQF_STATUS_NULL_ARGUMENT);
    }
    if (!checked_dt(dt_s, vqf->nominal_accel_dt_s,
                    &dt_deviation)) {
        saturating_increment(&vqf->invalid_dt_count);
        saturating_increment(&vqf->rejected_accel_count);
        return finalize_status(vqf, IMU_VQF_STATUS_DT_INVALID);
    }
    if (!finite_vector3(accel_m_s2)) {
        saturating_increment(&vqf->rejected_accel_count);
        return finalize_status(vqf,
                               IMU_VQF_STATUS_ACCEL_NONFINITE);
    }
    if (!isfinite(correction_reliability) ||
        correction_reliability < 0.0f ||
        correction_reliability > 1.0f) {
        saturating_increment(&vqf->rejected_accel_count);
        return finalize_status(
            vqf, IMU_VQF_STATUS_RELIABILITY_INVALID);
    }

    event_status =
        process_accel(vqf, accel_m_s2, dt_s, dt_deviation,
                      correction_reliability, rest_eligible);
    return finalize_status(vqf, event_status);
}

imu_vqf_status_t imu_vqf_update(imu_vqf_t *vqf,
                                const float gyro_rad_s[3],
                                const float accel_m_s2[3],
                                float dt_s)
{
    imu_vqf_status_t event_status = 0u;
    bool gyro_dt_deviation = false;
    bool accel_dt_deviation = false;

    if (vqf == NULL) {
        return IMU_VQF_STATUS_NULL_ARGUMENT;
    }
    if (!instance_is_initialized(vqf)) {
        vqf->status = IMU_VQF_STATUS_NOT_INITIALIZED;
        vqf->sticky_status |= IMU_VQF_STATUS_NOT_INITIALIZED;
        return vqf->status;
    }

    /*
     * A combined call has one timestamp and is atomic with respect to timing:
     * if it is invalid for either configured stream, neither stream advances.
     */
    if (!checked_dt(dt_s, vqf->nominal_gyro_dt_s,
                    &gyro_dt_deviation) ||
        !checked_dt(dt_s, vqf->nominal_accel_dt_s,
                    &accel_dt_deviation)) {
        saturating_increment(&vqf->invalid_dt_count);
        saturating_increment(&vqf->rejected_gyro_count);
        saturating_increment(&vqf->rejected_accel_count);
        return finalize_status(vqf, IMU_VQF_STATUS_DT_INVALID);
    }

    if (gyro_rad_s == NULL) {
        saturating_increment(&vqf->rejected_gyro_count);
        event_status |= IMU_VQF_STATUS_NULL_ARGUMENT;
    } else if (!finite_vector3(gyro_rad_s)) {
        saturating_increment(&vqf->rejected_gyro_count);
        event_status |= IMU_VQF_STATUS_GYRO_NONFINITE;
    } else {
        event_status |=
            process_gyro(vqf, gyro_rad_s, dt_s,
                         gyro_dt_deviation);
    }

    if (accel_m_s2 == NULL) {
        saturating_increment(&vqf->rejected_accel_count);
        event_status |= IMU_VQF_STATUS_NULL_ARGUMENT;
    } else if (!finite_vector3(accel_m_s2)) {
        saturating_increment(&vqf->rejected_accel_count);
        event_status |= IMU_VQF_STATUS_ACCEL_NONFINITE;
    } else {
        event_status |=
            process_accel(vqf, accel_m_s2, dt_s,
                          accel_dt_deviation, 1.0f, true);
    }

    return finalize_status(vqf, event_status);
}

imu_vqf_status_t imu_vqf_rebase_external_gyro_bias(
    imu_vqf_t *vqf,
    const float old_external_bias_rad_s[3],
    const float new_external_bias_rad_s[3])
{
    float residual_new[3];
    float bias_clip_rad_s;
    size_t i;

    if (vqf == NULL) {
        return IMU_VQF_STATUS_NULL_ARGUMENT;
    }
    if (!instance_is_initialized(vqf)) {
        vqf->status = IMU_VQF_STATUS_NOT_INITIALIZED;
        vqf->sticky_status |= IMU_VQF_STATUS_NOT_INITIALIZED;
        return vqf->status;
    }
    if (old_external_bias_rad_s == NULL ||
        new_external_bias_rad_s == NULL) {
        return reject_bias_rebase(
            vqf, IMU_VQF_STATUS_NULL_ARGUMENT);
    }

    bias_clip_rad_s =
        vqf->params.bias_clip_deg_s * IMU_VQF_DEG_TO_RAD_F;
    if (!finite_vector3(old_external_bias_rad_s) ||
        !finite_vector3(new_external_bias_rad_s) ||
        !finite_vector3(vqf->gyro_bias_rad_s) ||
        !isfinite(bias_clip_rad_s) || bias_clip_rad_s <= 0.0f ||
        !isfinite(vqf->bias_p0) || vqf->bias_p0 <= 0.0f) {
        return reject_bias_rebase(vqf, 0u);
    }

    /*
     * Evaluate the full three-axis transition before touching estimator state.
     * Double intermediates avoid a false overflow when two large finite
     * external values cancel. The committed state remains float, as required
     * by the VQF single-precision contract.
     */
    for (i = 0u; i < 3u; i++) {
        const double exact_residual =
            (double)vqf->gyro_bias_rad_s[i] +
            (double)old_external_bias_rad_s[i] -
            (double)new_external_bias_rad_s[i];

        if (fabsf(vqf->gyro_bias_rad_s[i]) > bias_clip_rad_s ||
            !isfinite(exact_residual) ||
            exact_residual < -(double)bias_clip_rad_s ||
            exact_residual > (double)bias_clip_rad_s) {
            return reject_bias_rebase(vqf, 0u);
        }
        residual_new[i] = (float)exact_residual;
        if (!isfinite(residual_new[i]) ||
            fabsf(residual_new[i]) > bias_clip_rad_s) {
            return reject_bias_rebase(vqf, 0u);
        }
    }

    memcpy(vqf->gyro_bias_rad_s, residual_new,
           sizeof(vqf->gyro_bias_rad_s));
    matrix_scaled_identity(vqf->bias_p0, vqf->bias_covariance);
    fill_double_nan(vqf->motion_bias_rotation_lp_state, 9u * 2u);
    fill_double_nan(vqf->motion_bias_lp_state, 2u * 2u);

    memset(vqf->rest_last_squared_deviation, 0,
           sizeof(vqf->rest_last_squared_deviation));
    vqf->rest_time_s = 0.0f;
    memset(vqf->rest_last_gyro_lp, 0,
           sizeof(vqf->rest_last_gyro_lp));
    fill_double_nan(vqf->rest_gyro_lp_state, 3u * 2u);
    vqf->rest_gyro_reprime_pending =
        vqf->params.rest_bias_enabled;
    vqf->rest_detected = false;

    saturating_increment(&vqf->gyro_bias_rebase_count);
    return finalize_status(vqf,
                           IMU_VQF_STATUS_GYRO_BIAS_REBASED);
}

bool imu_vqf_get_quaternion(const imu_vqf_t *vqf, float q_wb[4])
{
    if (!instance_is_initialized(vqf) || q_wb == NULL ||
        !vqf->have_accel) {
        return false;
    }

    get_quaternion_internal(vqf, q_wb);
    return quaternion_state_is_valid(q_wb);
}

bool imu_vqf_get_gyro_propagated_quaternion(const imu_vqf_t *vqf,
                                            float q_wb[4])
{
    if (!instance_is_initialized(vqf) || q_wb == NULL) {
        return false;
    }
    memcpy(q_wb, vqf->gyro_quat, sizeof(vqf->gyro_quat));
    return quaternion_state_is_valid(q_wb);
}

bool imu_vqf_get_relative_yaw(const imu_vqf_t *vqf, float *yaw_rad)
{
    float quaternion[4];
    float numerator;
    float denominator;

    if (yaw_rad == NULL ||
        !imu_vqf_get_quaternion(vqf, quaternion)) {
        return false;
    }

    numerator = 2.0f *
                (quaternion[0] * quaternion[3] +
                 quaternion[1] * quaternion[2]);
    denominator = 1.0f -
                  2.0f *
                      (quaternion[2] * quaternion[2] +
                       quaternion[3] * quaternion[3]);
    return vqf_atan2f(numerator, denominator, yaw_rad) &&
           isfinite(*yaw_rad);
}

bool imu_vqf_get_gyro_bias(const imu_vqf_t *vqf,
                           float bias_rad_s[3],
                           float *sigma_rad_s)
{
    if (!instance_is_initialized(vqf) || bias_rad_s == NULL) {
        return false;
    }

    memcpy(bias_rad_s, vqf->gyro_bias_rad_s,
           sizeof(vqf->gyro_bias_rad_s));
    if (sigma_rad_s != NULL) {
        *sigma_rad_s = get_bias_sigma_internal(vqf);
    }
    return true;
}

imu_vqf_status_t imu_vqf_get_status(const imu_vqf_t *vqf)
{
    if (!instance_is_initialized(vqf)) {
        return IMU_VQF_STATUS_NOT_INITIALIZED;
    }
    return vqf->status;
}

bool imu_vqf_get_diagnostics(const imu_vqf_t *vqf,
                             imu_vqf_diagnostics_t *diagnostics)
{
    if (!instance_is_initialized(vqf) || diagnostics == NULL) {
        return false;
    }

    diagnostics->status = vqf->status;
    diagnostics->sticky_status = vqf->sticky_status;
    diagnostics->gyro_update_count = vqf->gyro_update_count;
    diagnostics->accel_update_count = vqf->accel_update_count;
    diagnostics->rejected_gyro_count = vqf->rejected_gyro_count;
    diagnostics->rejected_accel_count = vqf->rejected_accel_count;
    diagnostics->invalid_dt_count = vqf->invalid_dt_count;
    diagnostics->numeric_recovery_count =
        vqf->numeric_recovery_count;
    diagnostics->covariance_singular_count =
        vqf->covariance_singular_count;
    diagnostics->gyro_bias_rebase_count =
        vqf->gyro_bias_rebase_count;
    diagnostics->rejected_gyro_bias_rebase_count =
        vqf->rejected_gyro_bias_rebase_count;
    diagnostics->last_gyro_dt_s = vqf->last_gyro_dt_s;
    diagnostics->last_accel_dt_s = vqf->last_accel_dt_s;
    diagnostics->last_accel_norm_m_s2 =
        vqf->last_accel_norm_m_s2;
    diagnostics->last_accel_correction_rate_rad_s =
        vqf->last_accel_correction_rate_rad_s;
    diagnostics->rest_time_s = vqf->rest_time_s;
    diagnostics->relative_rest_gyro_deviation =
        sqrtf(fmaxf(vqf->rest_last_squared_deviation[0], 0.0f)) /
        (vqf->params.rest_gyro_threshold_deg_s *
         IMU_VQF_DEG_TO_RAD_F);
    diagnostics->relative_rest_accel_deviation =
        sqrtf(fmaxf(vqf->rest_last_squared_deviation[1], 0.0f)) /
        vqf->params.rest_accel_threshold_m_s2;
    memcpy(diagnostics->gyro_bias_rad_s, vqf->gyro_bias_rad_s,
           sizeof(vqf->gyro_bias_rad_s));
    diagnostics->gyro_bias_sigma_rad_s =
        get_bias_sigma_internal(vqf);
    diagnostics->rest_gyro_reprime_pending =
        vqf->rest_gyro_reprime_pending;
    return true;
}

bool imu_vqf_is_ready(const imu_vqf_t *vqf)
{
    return instance_is_initialized(vqf) && vqf->have_accel &&
           (vqf->status & IMU_VQF_STATUS_ORIENTATION_VALID) != 0u;
}

void imu_vqf_clear_sticky_status(imu_vqf_t *vqf)
{
    if (instance_is_initialized(vqf)) {
        vqf->sticky_status = 0u;
    }
}
