/*
 * SPDX-License-Identifier: MIT
 *
 * Generated with official VQF v2.1.2, single-precision mode, commit:
 * 86ba56bdd3158b9b05f9f9fe5596866ba326438c
 * Floating-point profile: -fno-fast-math -ffp-contract=off
 *
 * Transcendental functions used by upstream coefficient initialization are
 * supplied by the host libm. Apple libSystem and the pinned Debian glibc
 * produce a two-ULP difference in accLpB at 1 kHz, which later changes exact
 * state hashes while each remains bit-identical to upstream on that host.
 * Keep those provenance profiles explicit; do not weaken the exact dynamic
 * upstream comparator to conceal a different libm.
 *
 * Reproduce with:
 *   make official-golden VQF_REF_DIR=/path/to/pinned/dlaidig/vqf
 */

#ifndef IMU_VQF_GOLDEN_VECTORS_H
#define IMU_VQF_GOLDEN_VECTORS_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float quaternion[4];
    float bias_rad_s[3];
    float bias_sigma_rad_s;
    bool rest_detected;
} imu_vqf_golden_state_t;

typedef struct {
    double accel_lp_b[3];
    double accel_lp_a[2];
    double rest_lp_b[3];
    double rest_lp_a[2];
    float bias_p0;
    float bias_v;
    float bias_motion_w;
    float bias_vertical_w;
    float bias_rest_w;
} imu_vqf_golden_coefficients_t;

#if defined(__APPLE__)
#define IMU_VQF_GOLDEN_ACCEL_LP_B0 0x1.dd0f424723f0cp-25
#define IMU_VQF_GOLDEN_ACCEL_LP_B1 0x1.dd0f424723f0cp-24
#define IMU_VQF_GOLDEN_ACCEL_LP_B2 0x1.dd0f424723f0cp-25
#define IMU_VQF_GOLDEN_TRACE_6000 UINT64_C(0x05efe46b4d45c7f8)
#define IMU_VQF_GOLDEN_TRACE_6001 UINT64_C(0xe38d3893d90f35bd)
#define IMU_VQF_GOLDEN_TRACE_6800 UINT64_C(0xf0825807415c14e1)
#define IMU_VQF_GOLDEN_TRACE_6801 UINT64_C(0xab694b3bea825efd)
#define IMU_VQF_GOLDEN_TRACE_8500 UINT64_C(0x88ffd218582dde5f)
#define IMU_VQF_GOLDEN_TRACE_9000 UINT64_C(0x3193b2412de0835a)
#elif defined(__linux__)
/*
 * Pinned qualification profile:
 * Debian glibc 2.36-9+deb12u10 x86_64, libm.so.6 SHA-256
 * 067650d84b8f554cedf0b9ff26137bdd10cd03d4bbcdba1029a543c59d1798e5.
 */
#define IMU_VQF_GOLDEN_ACCEL_LP_B0 0x1.dd0f424723f0ap-25
#define IMU_VQF_GOLDEN_ACCEL_LP_B1 0x1.dd0f424723f0ap-24
#define IMU_VQF_GOLDEN_ACCEL_LP_B2 0x1.dd0f424723f0ap-25
#define IMU_VQF_GOLDEN_TRACE_6000 UINT64_C(0xe8fbf3deea67b614)
#define IMU_VQF_GOLDEN_TRACE_6001 UINT64_C(0xc5aa70aee0269a1a)
#define IMU_VQF_GOLDEN_TRACE_6800 UINT64_C(0x55b5d193fd2c345c)
#define IMU_VQF_GOLDEN_TRACE_6801 UINT64_C(0x714607e654d20829)
#define IMU_VQF_GOLDEN_TRACE_8500 UINT64_C(0xbc44bc4a0054b3d9)
#define IMU_VQF_GOLDEN_TRACE_9000 UINT64_C(0x5959caac6568b5e2)
#else
#error "No exact official VQF golden profile for this host libm"
#endif

static const imu_vqf_golden_coefficients_t
    IMU_VQF_GOLDEN_DEFAULT_1KHZ_COEFFICIENTS = {
        {
            IMU_VQF_GOLDEN_ACCEL_LP_B0,
            IMU_VQF_GOLDEN_ACCEL_LP_B1,
            IMU_VQF_GOLDEN_ACCEL_LP_B2,
        },
        {
            -0x1.ffd44f307077dp+0,
            0x1.ffa8a5d51df8dp-1,
        },
        {
            0x1.0be645e8a6be8p-19,
            0x1.0be645e8a6be8p-18,
            0x1.0be645e8a6be8p-19,
        },
        {
            -0x1.fef9db38d680ep+0,
            0x1.fdf4c257f2ea7p-1,
        },
        0x1.388p+11f,
        0x1.0624dep-10f,
        0x1.312dc8p+23f,
        0x1.748864p+36f,
        0x1.3c71p+16f,
};

static const imu_vqf_golden_state_t IMU_VQF_GOLDEN_STATIONARY_3000 = {
    {1.0f, 0.0f, 0.0f, 0.0f},
    {0.0f, 0.0f, 0.0f},
    0.00127467816f,
    true,
};

static const imu_vqf_golden_state_t IMU_VQF_GOLDEN_TILT_ROLL_45_3000 = {
    {0.923878849f, 0.382685184f, 0.0f, 0.0f},
    {-2.16598906e-07f, 0.0f, 0.0f},
    0.00127468538f,
    true,
};

static const imu_vqf_golden_state_t IMU_VQF_GOLDEN_YAW_90_DEG_1000 = {
    {0.707104623f, 0.0f, 0.0f, 0.707108915f},
    {0.0f, 0.0f, 0.0f},
    0.00872664619f,
    false,
};

static const imu_vqf_golden_state_t IMU_VQF_GOLDEN_MOVING_ACCEL_BURST_1000 = {
    {0.999908507f, 0.0f, -0.0135306101f, 0.0f},
    {0.0f, 8.16866086e-05f, 0.0f},
    0.00101492065f,
    false,
};

static const imu_vqf_golden_state_t IMU_VQF_GOLDEN_MOVING_ACCEL_RECOVERY_3000 = {
    {0.9995718f, 0.0f, -0.0292650554f, 0.0f},
    {0.0f, 0.000154192851f, 0.0f},
    0.000937584671f,
    true,
};

static const imu_vqf_golden_state_t IMU_VQF_GOLDEN_STATIONARY_BIAS_10000 = {
    {0.999998689f, 0.000100454839f, -5.01968825e-05f,
     0.00167779264f},
    {0.00996126607f, -0.00498062745f, 0.00199342403f},
    0.000609128911f,
    true,
};

/*
 * Cumulative FNV-1a hashes generated from the pinned official
 * VQF_SINGLE_PRECISION implementation over the complete mapped algorithm
 * state after every sample in official_nominal_trace.h. The checkpoints
 * straddle both Butterworth initialization boundaries and rest transitions.
 */
typedef struct {
    uint32_t sample_index;
    uint64_t cumulative_hash;
} imu_vqf_golden_trace_hash_t;

static const imu_vqf_golden_trace_hash_t
    IMU_VQF_GOLDEN_NOMINAL_TRACE_HASHES[] = {
        {UINT32_C(1), UINT64_C(0xa7d13c5fabceb3ae)},
        {UINT32_C(2), UINT64_C(0xea596522f9be9260)},
        {UINT32_C(499), UINT64_C(0x018de0e655bdad87)},
        {UINT32_C(500), UINT64_C(0xddda2dbd132ccdf0)},
        {UINT32_C(501), UINT64_C(0xff2eafa4b987d5ac)},
        {UINT32_C(2999), UINT64_C(0xc0a3ea29fe87b586)},
        {UINT32_C(3000), UINT64_C(0x0cf6048fd5926810)},
        {UINT32_C(3001), UINT64_C(0xe4acab068eaba6dc)},
        {UINT32_C(3200), UINT64_C(0xb65a23a2a201d411)},
        {UINT32_C(5000), UINT64_C(0x95a3630fee16f20e)},
        {UINT32_C(5500), UINT64_C(0x3063f5801896c395)},
        {UINT32_C(5726), UINT64_C(0x6b71f5710de753c7)},
        {UINT32_C(6000), IMU_VQF_GOLDEN_TRACE_6000},
        {UINT32_C(6001), IMU_VQF_GOLDEN_TRACE_6001},
        {UINT32_C(6800), IMU_VQF_GOLDEN_TRACE_6800},
        {UINT32_C(6801), IMU_VQF_GOLDEN_TRACE_6801},
        {UINT32_C(8500), IMU_VQF_GOLDEN_TRACE_8500},
        {UINT32_C(9000), IMU_VQF_GOLDEN_TRACE_9000},
};

#undef IMU_VQF_GOLDEN_ACCEL_LP_B0
#undef IMU_VQF_GOLDEN_ACCEL_LP_B1
#undef IMU_VQF_GOLDEN_ACCEL_LP_B2
#undef IMU_VQF_GOLDEN_TRACE_6000
#undef IMU_VQF_GOLDEN_TRACE_6001
#undef IMU_VQF_GOLDEN_TRACE_6800
#undef IMU_VQF_GOLDEN_TRACE_6801
#undef IMU_VQF_GOLDEN_TRACE_8500
#undef IMU_VQF_GOLDEN_TRACE_9000

#endif
