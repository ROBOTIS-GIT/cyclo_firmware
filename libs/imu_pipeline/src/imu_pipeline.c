/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_pipeline.h"

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

#include "imu_math_route.h"

#ifndef IMU_PIPELINE_USE_FIXED_DEFAULT_VQF_1KHZ
#define IMU_PIPELINE_USE_FIXED_DEFAULT_VQF_1KHZ 0
#endif

#ifndef IMU_PIPELINE_PROFILE_DETAIL
#define IMU_PIPELINE_PROFILE_DETAIL 0
#endif

#if IMU_PIPELINE_USE_FIXED_DEFAULT_VQF_1KHZ != 0 && \
    IMU_PIPELINE_USE_FIXED_DEFAULT_VQF_1KHZ != 1
#error "IMU_PIPELINE_USE_FIXED_DEFAULT_VQF_1KHZ must be 0 or 1"
#endif

#if IMU_PIPELINE_PROFILE_DETAIL
/*
 * Lab-only platform hooks. The production build removes every call at
 * preprocessing time; the portable pipeline library does not depend on a
 * particular cycle counter.
 */
extern uint32_t imu_pipeline_profile_cycles_now(void);
extern void imu_pipeline_profile_observe(uint32_t phase, uint32_t cycles);

enum {
    IMU_PIPELINE_PROFILE_INGEST_VALIDATE_FIFO = 0,
    IMU_PIPELINE_PROFILE_INGEST_FILTER,
    IMU_PIPELINE_PROFILE_INGEST_CLOCK_PREPARE,
    IMU_PIPELINE_PROFILE_INGEST_CLOCK_UPDATE,
    IMU_PIPELINE_PROFILE_INGEST_SAMPLE,
    IMU_PIPELINE_PROFILE_INGEST_PREINTEGRATE,
    IMU_PIPELINE_PROFILE_INGEST_PUBLICATION,
    IMU_PIPELINE_PROFILE_TRANSACTION_CACHE_HIT,
    IMU_PIPELINE_PROFILE_TRANSACTION_CACHE_MISS,
};

#define IMU_PIPELINE_PROFILE_BEGIN(cycles_) \
    do { (cycles_) = imu_pipeline_profile_cycles_now(); } while (0)
#define IMU_PIPELINE_PROFILE_NEXT(cycles_, phase_)                    \
    do {                                                              \
        const uint32_t profile_now_ =                                 \
            imu_pipeline_profile_cycles_now();                        \
        imu_pipeline_profile_observe(                                 \
            (phase_), profile_now_ - (cycles_));                      \
        (cycles_) = profile_now_;                                     \
    } while (0)
#define IMU_PIPELINE_PROFILE_EVENT(phase_) \
    imu_pipeline_profile_observe((phase_), 1u)
#else
#define IMU_PIPELINE_PROFILE_BEGIN(cycles_) ((void)0)
#define IMU_PIPELINE_PROFILE_NEXT(cycles_, phase_) ((void)0)
#define IMU_PIPELINE_PROFILE_EVENT(phase_) ((void)0)
#endif

#define IMU_PIPELINE_PI_F 3.14159265358979323846f
#define IMU_PIPELINE_MAX_ACQUISITION_HZ UINT32_C(8000)
#define IMU_PIPELINE_MIN_ACQUISITION_HZ UINT32_C(1000)
#define IMU_PIPELINE_OUTPUT_HZ UINT32_C(1000)
#define IMU_PIPELINE_DEFAULT_GRAVITY_AGE_US UINT32_C(50000)
#define IMU_PIPELINE_DEFAULT_COAST_AGE_US UINT32_C(500000)
#define IMU_PIPELINE_TRANSACTION_CACHE_MAGIC UINT32_C(0x49505443)

#define IMU_PIPELINE_SOURCE_INVALIDATING_FAULTS                         \
    (IMU_FAULT_COMMUNICATION | IMU_FAULT_FIFO_OVERFLOW |                \
     IMU_FAULT_FIFO_GAP | IMU_FAULT_TIMESTAMP | IMU_FAULT_DATA_INVALID | \
     IMU_FAULT_GYRO_SATURATED | IMU_FAULT_ACCEL_SATURATED |             \
     IMU_FAULT_SELF_TEST | IMU_FAULT_RECOVERY_TIMEOUT |                  \
     IMU_FAULT_INTERNAL | IMU_FAULT_CONFIGURATION)
#define IMU_PIPELINE_GYRO_INVALIDATING_FAULTS                           \
    (IMU_FAULT_COMMUNICATION | IMU_FAULT_FIFO_OVERFLOW |                \
     IMU_FAULT_FIFO_GAP | IMU_FAULT_TIMESTAMP |                         \
     IMU_FAULT_GYRO_SATURATED | IMU_FAULT_SELF_TEST |                   \
     IMU_FAULT_RECOVERY_TIMEOUT | IMU_FAULT_INTERNAL |                  \
     IMU_FAULT_CONFIGURATION)
#define IMU_PIPELINE_ACCEL_INVALIDATING_FAULTS                          \
    (IMU_FAULT_COMMUNICATION | IMU_FAULT_FIFO_OVERFLOW |                \
     IMU_FAULT_FIFO_GAP | IMU_FAULT_TIMESTAMP |                         \
     IMU_FAULT_ACCEL_SATURATED | IMU_FAULT_SELF_TEST |                  \
     IMU_FAULT_RECOVERY_TIMEOUT | IMU_FAULT_INTERNAL |                  \
     IMU_FAULT_CONFIGURATION)
#define IMU_PIPELINE_TIME_INVALIDATING_FAULTS                           \
    (IMU_FAULT_COMMUNICATION | IMU_FAULT_FIFO_OVERFLOW |                \
     IMU_FAULT_FIFO_GAP | IMU_FAULT_TIMESTAMP |                         \
     IMU_FAULT_RECOVERY_TIMEOUT | IMU_FAULT_INTERNAL |                  \
     IMU_FAULT_CONFIGURATION)

/*
 * Keep each move small enough for inline M33 load/store multiples, even
 * when the application links the byte-oriented newlib-nano memcpy.
 * The caller checks every start offset at compile time.
 */
#if defined(__GNUC__) && !defined(__clang__)
#define IMU_PIPELINE_COPY_ATTRIBUTES \
    __attribute__((noinline, optimize("O3")))
#else
#define IMU_PIPELINE_COPY_ATTRIBUTES
#endif

static inline void copy_range(imu_pipeline_t *destination,
                              const imu_pipeline_t *source,
                              size_t begin, size_t end)
{
    unsigned char *out = (unsigned char *)destination + begin;
    const unsigned char *in = (const unsigned char *)source + begin;
    size_t remaining = end - begin;
    enum { BLOCK = 64 };

#if defined(__GNUC__)
    out = __builtin_assume_aligned(out, 4);
    in = __builtin_assume_aligned(in, 4);
#endif

    while (remaining >= BLOCK) {
        memcpy(out, in, BLOCK);
        out += BLOCK;
        in += BLOCK;
        remaining -= BLOCK;
    }
    if (remaining != 0u) {
        memcpy(out, in, remaining);
    }
}

static IMU_PIPELINE_COPY_ATTRIBUTES void copy_pipeline_state(
    imu_pipeline_t *destination,
    const imu_pipeline_t *source,
    bool same_settings)
{
    /*
     * The retained candidate and committed instance started out identical.
     * Only skip configuration and filter coefficients. Every other byte,
     * including newly added runtime fields, remains part of the commit.
     * A writable candidate or a VQF reinitialization forces a full copy.
     */
#define BEFORE(field) offsetof(imu_pipeline_t, field)
#define AFTER(field) (BEFORE(field) + sizeof(source->field))
#define COPY(first, end)                                                   \
    do {                                                                   \
        _Static_assert((first) <= (end), "pipeline field order");          \
        _Static_assert((first) % 4u == 0u, "pipeline copy alignment");     \
        copy_range(destination, source, first, end);                       \
    } while (0)

    _Static_assert(_Alignof(imu_pipeline_t) >= 4u, "pipeline alignment");
    _Static_assert(BEFORE(config) == 0u, "configuration must be first");
    _Static_assert(AFTER(vqf.rest_accel_integrator) == BEFORE(vqf.gyro_quat),
                   "VQF settings must end where the runtime state starts");
    if (same_settings) {
        COPY(AFTER(config), BEFORE(clock.config));
        /* Clock tracking updates preintegrator.config on each sample. */
        COPY(AFTER(clock.config), BEFORE(gyro_antialias.coefficients));
        COPY(AFTER(gyro_antialias.coefficients),
             BEFORE(accel_antialias.coefficients));
        COPY(AFTER(accel_antialias.coefficients),
             BEFORE(confidence.config));
        COPY(AFTER(confidence.config), BEFORE(stationary_detector.config));
        COPY(AFTER(stationary_detector.config), BEFORE(health.config));
        COPY(AFTER(health.config), BEFORE(vqf));
        COPY(BEFORE(vqf.gyro_quat), sizeof(*destination));
    } else {
        COPY(0u, sizeof(*destination));
    }
#undef COPY
#undef AFTER
#undef BEFORE
}

static imu_vqf_status_t pipeline_vqf_init(
    imu_vqf_t *vqf,
    const imu_vqf_params_t *params,
    float gyro_dt_s,
    float accel_dt_s)
{
#if IMU_PIPELINE_USE_FIXED_DEFAULT_VQF_1KHZ
    return imu_vqf_init_default_1khz_fixed(
        vqf, params, gyro_dt_s, accel_dt_s);
#else
    return imu_vqf_init(vqf, params, gyro_dt_s, accel_dt_s);
#endif
}

static uint32_t seconds_to_nanoseconds(float seconds)
{
    double value = (double)seconds * 1.0e9;

    if (!isfinite(value) || value <= 0.0) {
        return 0u;
    }
    if (value >= (double)UINT32_MAX - 0.5) {
        return UINT32_MAX;
    }
    /* value is finite and nonnegative, so truncation equals floor(). */
    return (uint32_t)(value + 0.5);
}

static uint32_t seconds_to_microseconds(float seconds)
{
    double value = (double)seconds * 1.0e6;

    if (!isfinite(value) || value <= 0.0) {
        return 0u;
    }
    if (value >= (double)UINT32_MAX - 0.5) {
        return UINT32_MAX;
    }
    /* value is finite and nonnegative, so truncation equals floor(). */
    return (uint32_t)(value + 0.5);
}

static bool refresh_preintegration_clock_rate(imu_pipeline_t *pipeline)
{
    double us_per_sensor_tick;

    if (pipeline == NULL) {
        return false;
    }

    /*
     * Before a rate observation, integrate with the declared nominal sensor
     * scale. Once synchronized, use only the mapper's bounded, filtered rate.
     * Its separately corrected affine phase is intentionally not involved in
     * integration dt.
     */
    us_per_sensor_tick = pipeline->config.clock.nominal_us_per_tick;
    if (imu_clock_mapper_has_trusted_rate(&pipeline->clock)) {
        us_per_sensor_tick = pipeline->clock.us_per_tick;
    }
    if (!imu_clock_mapper_rate_in_range(&pipeline->clock,
                                        &pipeline->config.clock,
                                        us_per_sensor_tick)) {
        return false;
    }
    /* The setter validates the actual float consumed by the integrator,
     * including underflow to zero when converting from microseconds. */
    return imu_preintegrator_set_seconds_per_sensor_tick(
        &pipeline->preintegrator, (float)(us_per_sensor_tick * 1.0e-6));
}

static imu_quatf_t quaternion_from_vqf(const imu_vqf_t *vqf)
{
    float values[4];
    imu_quatf_t result = imu_quatf_identity();

    if (imu_vqf_get_quaternion(vqf, values) ||
        imu_vqf_get_gyro_propagated_quaternion(vqf, values)) {
        result.w = values[0];
        result.x = values[1];
        result.y = values[2];
        result.z = values[3];
    }
    return result;
}

static uint32_t saturating_increment_u32(uint32_t value)
{
    return value == UINT32_MAX ? UINT32_MAX : value + 1u;
}

static uint32_t saturating_add_u32(uint32_t value, uint32_t increment)
{
    if (value == UINT32_MAX || increment > UINT32_MAX - value) {
        return UINT32_MAX;
    }
    return value + increment;
}

/*
 * This is an observation token, not a counter. Defined unsigned wrap keeps
 * every discontinuity distinguishable; saturation would become permanently
 * blind after UINT32_MAX hard rejections.
 */
static uint32_t next_stationary_evidence_epoch(uint32_t value)
{
    return value + 1u;
}

static uint64_t next_state_generation(uint64_t value)
{
    value++;
    return value == 0u ? UINT64_C(1) : value;
}

static void refresh_estimator_snapshot(imu_pipeline_t *pipeline)
{
    pipeline->output.q_wb = quaternion_from_vqf(&pipeline->vqf);
    pipeline->output.estimator_state = pipeline->estimator_state;
    pipeline->output.estimator_generation =
        pipeline->estimator_generation;
    pipeline->output.correction_age_us = pipeline->correction_age_us;
    pipeline->output.estimator_status =
        imu_vqf_get_status(&pipeline->vqf);
}

static void reset_stationary_evidence(imu_pipeline_t *pipeline)
{
    pipeline->stationary_bootstrap_elapsed_us = 0u;
    pipeline->stationary_detected = false;
    pipeline->stationary_evidence_epoch =
        next_stationary_evidence_epoch(
            pipeline->stationary_evidence_epoch);
    imu_stationary_detector_reset(&pipeline->stationary_detector);
}

static void reject_stationary_evidence(imu_pipeline_t *pipeline)
{
    pipeline->stationary_bootstrap_elapsed_us = 0u;
    pipeline->stationary_detected = false;
    pipeline->stationary_evidence_epoch =
        next_stationary_evidence_epoch(
            pipeline->stationary_evidence_epoch);
    imu_stationary_detector_reject(&pipeline->stationary_detector);
    (void)imu_vqf_invalidate_rest_evidence(&pipeline->vqf);
}

static void enter_reacquire(imu_pipeline_t *pipeline,
                            bool gyro_continuity_broken)
{
    if (gyro_continuity_broken &&
        pipeline->gyro_continuity_intact) {
        pipeline->estimator_generation =
            saturating_increment_u32(
                pipeline->estimator_generation);
    }
    if (gyro_continuity_broken) {
        pipeline->gyro_continuity_intact = false;
        pipeline->have_trusted_gravity = false;
        pipeline->correction_age_us = UINT32_MAX;
    }
    if (pipeline->estimator_state !=
        IMU_PIPELINE_ESTIMATOR_REACQUIRE) {
        reset_stationary_evidence(pipeline);
    }
    pipeline->estimator_state =
        IMU_PIPELINE_ESTIMATOR_REACQUIRE;
    pipeline->stationary_bootstrap_active = true;
    refresh_estimator_snapshot(pipeline);
}

static void advance_correction_age(imu_pipeline_t *pipeline,
                                   float dt_s)
{
    uint32_t dt_us;

    if (!pipeline->have_trusted_gravity) {
        pipeline->correction_age_us = UINT32_MAX;
        return;
    }
    dt_us = seconds_to_microseconds(dt_s);
    if (dt_us == 0u) {
        pipeline->correction_age_us = UINT32_MAX;
        pipeline->have_trusted_gravity = false;
        return;
    }
    pipeline->correction_age_us = saturating_add_u32(
        pipeline->correction_age_us, dt_us);
}

static void update_untrusted_estimator_state(
    imu_pipeline_t *pipeline)
{
    if (pipeline->estimator_state ==
        IMU_PIPELINE_ESTIMATOR_TRACKING) {
        pipeline->estimator_state =
            IMU_PIPELINE_ESTIMATOR_COASTING;
    }
    if ((pipeline->estimator_state ==
         IMU_PIPELINE_ESTIMATOR_COASTING) &&
        (pipeline->correction_age_us >
         pipeline->config.estimator.max_coast_age_us)) {
        enter_reacquire(pipeline, false);
    }
}

static void accept_trusted_gravity(imu_pipeline_t *pipeline,
                                   bool stationary_dwell_complete)
{
    const bool alignment_required =
        pipeline->estimator_state ==
            IMU_PIPELINE_ESTIMATOR_ALIGNING ||
        pipeline->estimator_state ==
            IMU_PIPELINE_ESTIMATOR_REACQUIRE;

    if (alignment_required && !stationary_dwell_complete) {
        update_untrusted_estimator_state(pipeline);
        return;
    }
    pipeline->have_trusted_gravity = true;
    pipeline->correction_age_us = 0u;
    pipeline->gyro_continuity_intact = true;
    pipeline->estimator_state =
        IMU_PIPELINE_ESTIMATOR_TRACKING;
    pipeline->stationary_bootstrap_active = false;
}

static bool gravity_innovation(const imu_quatf_t *q_wb,
                               imu_vec3f_t specific_force,
                               float *innovation_rad)
{
    const imu_vec3f_t world_up = {0.0f, 0.0f, 1.0f};
    imu_vec3f_t predicted_up_body;
    float accel_norm = imu_vec3f_norm(specific_force);
    float dot;

    if (innovation_rad == NULL || q_wb == NULL ||
        !isfinite(accel_norm) ||
        !imu_frame_enu_to_flu(q_wb, &world_up, &predicted_up_body)) {
        return false;
    }
    if (accel_norm <= FLT_EPSILON) {
        /*
         * Zero specific force is valid freefall evidence, not a numerical
         * backend fault.  Pi is the conservative innovation already consumed
         * by the confidence/freefall rejection path below.
         */
        *innovation_rad = IMU_PIPELINE_PI_F;
        return true;
    }

    specific_force = imu_vec3f_scale(specific_force, 1.0f / accel_norm);
    dot = imu_vec3f_dot(predicted_up_body, specific_force);
    if (dot < -1.0f) {
        dot = -1.0f;
    } else if (dot > 1.0f) {
        dot = 1.0f;
    }
    return imu_math_acos_unit(dot, innovation_rad);
}

static bool stationary_config_valid(
    const imu_stationary_config_t *config)
{
    imu_stationary_detector_t detector;

    return imu_stationary_detector_init(&detector, config);
}

static bool config_valid(const imu_pipeline_config_t *config)
{
    return config != NULL &&
           config->schema_version == IMU_PIPELINE_SCHEMA_VERSION &&
           (config->acquisition_hz == 1000u ||
            config->acquisition_hz == 2000u ||
            config->acquisition_hz == 4000u ||
            config->acquisition_hz == 8000u ||
            config->acquisition_hz == 1024u) &&
           ((config->output_hz == IMU_PIPELINE_OUTPUT_HZ &&
             config->acquisition_hz != 1024u) ||
            (config->output_hz == 1024u && config->acquisition_hz == 1024u)) &&
           config->estimator.max_gravity_correction_age_us > 0u &&
           config->estimator.max_coast_age_us >=
               config->estimator.max_gravity_correction_age_us &&
           stationary_config_valid(&config->stationary);
}

void imu_pipeline_default_config(imu_pipeline_config_t *config,
                                 uint32_t acquisition_hz,
                                 uint16_t public_profile_id)
{
    if (config == NULL) {
        return;
    }

    memset(config, 0, sizeof(*config));
    config->schema_version = IMU_PIPELINE_SCHEMA_VERSION;
    config->public_profile_id = public_profile_id;
    config->acquisition_hz = acquisition_hz;
    config->output_hz = acquisition_hz == 1024u ? 1024u : IMU_PIPELINE_OUTPUT_HZ;

    config->clock.nominal_us_per_tick = 1.0;
    config->clock.max_rate_error_ppm = 20000.0;
    config->clock.offset_gain = 0.10;
    config->clock.rate_gain = 0.02;
    config->clock.max_offset_step_us = 50.0;
    config->clock.max_anchor_residual_us = 5000.0;
    config->clock.min_rate_update_ticks = 1000u;
    config->clock.max_extrapolation_ticks = 1000000u;

    config->confidence.gravity_m_s2 = IMU_CORE_STANDARD_GRAVITY_M_S2;
    config->confidence.freefall_threshold_m_s2 = 2.0f;
    config->confidence.norm_full_trust_error_m_s2 = 0.20f;
    config->confidence.norm_zero_trust_error_m_s2 = 2.0f;
    config->confidence.innovation_full_trust_rad =
        5.0f * IMU_PIPELINE_PI_F / 180.0f;
    config->confidence.innovation_zero_trust_rad =
        30.0f * IMU_PIPELINE_PI_F / 180.0f;
    config->confidence.moving_rise_rate_per_s = 0.25f;
    config->confidence.stationary_rise_rate_per_s = 2.0f;
    config->confidence.fall_rate_per_s = 10.0f;
    config->confidence.enable_threshold = 0.80f;
    config->confidence.disable_threshold = 0.40f;
    config->confidence.max_dt_s = 0.010f;

    /*
     * Conservative, hardware-unqualified bootstrap defaults. The detector
     * evaluates 32 ms windows at the fixed 1 kHz estimator rate and requires
     * 512 ms of consecutive qualified windows before declaring stationary.
     * Final thresholds remain subject to the declared hardware campaigns.
     */
    config->stationary.window_sample_count = 32u;
    config->stationary.maximum_dt_us = 10000u;
    config->stationary.enter_dwell_us = 512000u;
    config->stationary.exit_dwell_us = 64000u;
    config->stationary.gravity_m_s2 = IMU_CORE_STANDARD_GRAVITY_M_S2;
    config->stationary.maximum_gyro_norm_rad_s = 100.0f;
    config->stationary.maximum_accel_norm_m_s2 = 400.0f;
    config->stationary.gyro_mean_enter_rad_s = 0.05f;
    config->stationary.gyro_mean_exit_rad_s = 0.08f;
    config->stationary.gyro_vibration_enter_rad_s = 0.01f;
    config->stationary.gyro_vibration_exit_rad_s = 0.03f;
    config->stationary.accel_norm_error_enter_m_s2 = 0.15f;
    config->stationary.accel_norm_error_exit_m_s2 = 0.30f;
    config->stationary.accel_vibration_enter_m_s2 = 0.10f;
    config->stationary.accel_vibration_exit_m_s2 = 0.25f;

    config->estimator.max_gravity_correction_age_us =
        IMU_PIPELINE_DEFAULT_GRAVITY_AGE_US;
    config->estimator.max_coast_age_us =
        IMU_PIPELINE_DEFAULT_COAST_AGE_US;

    config->health.required_validity =
        IMU_VALID_GYRO | IMU_VALID_ACCEL | IMU_VALID_SENSOR_TIME;
    config->health.degrading_fault_mask =
        IMU_FAULT_COMMUNICATION | IMU_FAULT_FIFO_OVERFLOW |
        IMU_FAULT_FIFO_GAP |
        IMU_FAULT_TIMESTAMP | IMU_FAULT_DATA_INVALID |
        IMU_FAULT_GYRO_SATURATED | IMU_FAULT_ACCEL_SATURATED |
        IMU_FAULT_CALIBRATION | IMU_FAULT_ESTIMATOR |
        IMU_FAULT_CONFIGURATION;
    config->health.latched_fault_mask = UINT32_MAX;
    config->health.fatal_fault_mask =
        IMU_FAULT_SELF_TEST | IMU_FAULT_INTERNAL |
        IMU_FAULT_RECOVERY_TIMEOUT;
    config->health.bad_updates_to_degraded = 2u;
    config->health.good_updates_to_recovering = 10u;
    config->health.good_updates_to_running = 10u;
    config->health.max_recovery_attempts = 3u;
    /*
     * Physical ICM-42688 self-test includes four 200-sample windows and
     * mandatory settling.  This is a startup-only limit; runtime sample
     * deadlines are configured independently.
     */
    config->health.self_test_timeout_us = 4000000u;
    config->health.alignment_timeout_us = 30000000u;
    config->health.degraded_timeout_us = 0u;
    config->health.recovering_timeout_us = 5000000u;
    config->health.skip_self_test = false;

    imu_vqf_default_params(&config->vqf);
}

bool imu_pipeline_init(imu_pipeline_t *pipeline,
                       const imu_pipeline_config_t *config)
{
    imu_preintegrator_config_t preintegrator_config;
    float sample_dt;

    if (pipeline == NULL || !config_valid(config)) {
        return false;
    }

    memset(pipeline, 0, sizeof(*pipeline));
    pipeline->config = *config;
    sample_dt = 1.0f / (float)config->acquisition_hz;
    preintegrator_config.seconds_per_sensor_tick =
        (float)(config->clock.nominal_us_per_tick * 1.0e-6);
    preintegrator_config.min_dt_s = sample_dt * 0.25f;
    preintegrator_config.max_dt_s = sample_dt * 4.0f;
    preintegrator_config.max_window_dt_s = 0.010f;
    preintegrator_config.max_intervals =
        (uint32_t)(config->acquisition_hz / config->output_hz);
    if (!imu_preintegrator_init(&pipeline->preintegrator,
                                &preintegrator_config) ||
        !imu_fifo_batch_tracker_init(
            &pipeline->fifo_batch,
            IMU_FIFO_BATCH_HARD_MAX_SAMPLE_COUNT) ||
        !imu_antialias_filter_init(&pipeline->gyro_antialias,
                                   config->acquisition_hz) ||
        !imu_antialias_filter_init(&pipeline->accel_antialias,
                                   config->acquisition_hz) ||
        !imu_clock_mapper_init(&pipeline->clock, &config->clock) ||
        !imu_accel_confidence_init(&pipeline->confidence,
                                   &config->confidence) ||
        !imu_stationary_detector_init(
            &pipeline->stationary_detector, &config->stationary) ||
        !imu_health_init(&pipeline->health, &config->health, 0u) ||
        (pipeline_vqf_init(&pipeline->vqf, &config->vqf,
                           1.0f / (float)config->output_hz,
                           1.0f / (float)config->output_hz) &
         IMU_VQF_STATUS_FAULT_MASK) != 0u) {
        memset(pipeline, 0, sizeof(*pipeline));
        return false;
    }

    imu_tick_unwrapper_init(&pipeline->sensor_time,
                            (uint32_t)(8u * 1000000u /
                                       config->acquisition_hz));
    imu_tick_unwrapper_init(&pipeline->irq_time, 1000000u);
    imu_tick_unwrapper_init(&pipeline->dma_time, 1000000u);
    pipeline->nominal_fifo_watermark =
        config->acquisition_hz / config->output_hz;
    pipeline->last_fifo_result = IMU_FIFO_BATCH_NONE;
    pipeline->last_clock_anchor_result = IMU_CLOCK_ANCHOR_INVALID;
    pipeline->output.q_wb = imu_quatf_identity();
    pipeline->output.profile_id = config->public_profile_id;
    pipeline->output.estimator_state =
        IMU_PIPELINE_ESTIMATOR_ALIGNING;
    pipeline->output.correction_age_us = UINT32_MAX;
    pipeline->stationary_bootstrap_active = true;
    pipeline->gyro_continuity_intact = true;
    pipeline->accel_elapsed_known = true;
    pipeline->correction_age_us = UINT32_MAX;
    pipeline->estimator_state = IMU_PIPELINE_ESTIMATOR_ALIGNING;
    refresh_estimator_snapshot(pipeline);
    pipeline->state_generation = UINT64_C(1);
    pipeline->initialized = true;
    return true;
}

static void reset_processing_window(imu_pipeline_t *pipeline)
{
    imu_preintegrator_reset(&pipeline->preintegrator);
    imu_antialias_filter_reset(&pipeline->gyro_antialias);
    imu_antialias_filter_reset(&pipeline->accel_antialias);
    pipeline->pending_gyro_uncalibrated = false;
    pipeline->pending_accel_uncalibrated = false;
}

void imu_pipeline_reset(imu_pipeline_t *pipeline,
                        bool clear_latched_faults)
{
    imu_faults_t retained;
    imu_pipeline_config_t config;
    uint32_t output_sequence;
    uint32_t stationary_evidence_epoch;
    uint64_t state_generation;

    if (pipeline == NULL || !pipeline->initialized) {
        return;
    }
    retained = clear_latched_faults ? 0u : pipeline->health.latched_faults;
    output_sequence = pipeline->output_sequence;
    stationary_evidence_epoch =
        pipeline->stationary_evidence_epoch;
    state_generation = pipeline->state_generation;
    config = pipeline->config;
    if (imu_pipeline_init(pipeline, &config)) {
        pipeline->health.latched_faults = retained;
        pipeline->output_sequence = output_sequence;
        pipeline->stationary_evidence_epoch =
            next_stationary_evidence_epoch(
                stationary_evidence_epoch);
        pipeline->state_generation =
            next_state_generation(state_generation);
    }
}

static bool finite_bias_vector(const float bias_rad_s[3])
{
    size_t axis;

    if (bias_rad_s == NULL) {
        return false;
    }
    for (axis = 0u; axis < 3u; axis++) {
        if (!isfinite(bias_rad_s[axis])) {
            return false;
        }
    }
    return true;
}

static bool reset_vqf_for_calibration(imu_pipeline_t *pipeline)
{
    imu_vqf_status_t status;
    const float estimator_dt =
        1.0f / (float)pipeline->config.output_hz;

    status = imu_vqf_reset(&pipeline->vqf);
    if ((status & IMU_VQF_STATUS_FAULT_MASK) != 0u) {
        status = pipeline_vqf_init(
            &pipeline->vqf, &pipeline->config.vqf,
            estimator_dt, estimator_dt);
    }
    return (status & IMU_VQF_STATUS_FAULT_MASK) == 0u;
}

static void establish_calibration_reset_epoch(
    imu_pipeline_t *pipeline)
{
    const uint64_t now_us = pipeline->have_health_time ?
        pipeline->last_health_time_us : pipeline->health.last_update_us;

    reset_processing_window(pipeline);
    imu_accel_confidence_reset(&pipeline->confidence);
    pipeline->accel_elapsed_known = true;
    pipeline->have_trusted_gravity = false;
    pipeline->correction_age_us = UINT32_MAX;
    reset_stationary_evidence(pipeline);
    pipeline->estimator_generation =
        saturating_increment_u32(pipeline->estimator_generation);
    pipeline->gyro_continuity_intact = false;
    pipeline->estimator_state =
        IMU_PIPELINE_ESTIMATOR_REACQUIRE;
    pipeline->stationary_bootstrap_active = true;
    (void)imu_health_begin_alignment(&pipeline->health, now_us);
    refresh_estimator_snapshot(pipeline);
}

static void publish_calibration_boundary(imu_pipeline_t *pipeline)
{
    const imu_quatf_t q_wb = quaternion_from_vqf(&pipeline->vqf);

    memset(&pipeline->output, 0, sizeof(pipeline->output));
    pipeline->output.sequence = pipeline->output_sequence++;
    pipeline->output.interval_end_time_us =
        pipeline->have_health_time ?
            pipeline->last_health_time_us :
            pipeline->health.last_update_us;
    pipeline->output.irq_time_us =
        pipeline->last_sample_irq_time_us;
    pipeline->output.dma_complete_time_us =
        pipeline->last_sample_dma_time_us;
    pipeline->output.q_wb = q_wb;
    pipeline->output.active_faults =
        pipeline->health.active_faults |
        pipeline->pending_faults;
    pipeline->output.latched_faults =
        pipeline->health.latched_faults;
    pipeline->output.calibration_generation =
        pipeline->calibration_generation;
    pipeline->output.reset_generation =
        pipeline->reset_generation;
    pipeline->output.profile_id =
        pipeline->config.public_profile_id;
    pipeline->output.health_state = pipeline->health.state;
    pipeline->output.accel_confidence =
        pipeline->confidence.confidence;
    pipeline->output.accel_reject_flags =
        pipeline->confidence.active_reject_flags;
    refresh_estimator_snapshot(pipeline);
    pipeline->output.q_wb = q_wb;
    pipeline->output_ready = true;
}

static void complete_pending_calibration_boundary(
    imu_pipeline_t *pipeline)
{
    if (pipeline->calibration_boundary_pending &&
        pipeline->output_ready &&
        (pipeline->calibration_reset_pending ||
         (pipeline->output.validity &
          IMU_PIPELINE_VALID_INCREMENTS) == 0u)) {
        /*
         * A continuity-breaking transition may coincide with a gap or other
         * event that independently produced an output. Coalesce both into
         * that one sequence number, but never expose an increment spanning
         * the reset as valid.
         */
        pipeline->output.sensor_end_time_us = 0u;
        pipeline->output.integration_dt_ns = 0u;
        pipeline->output.delta_angle_flu_rad =
            imu_vec3f(0.0f, 0.0f, 0.0f);
        pipeline->output.delta_velocity_flu_m_s =
            imu_vec3f(0.0f, 0.0f, 0.0f);
        pipeline->output.source_interval_count = 0u;
        pipeline->output.validity = 0u;
    }
    pipeline->calibration_boundary_pending = false;
    pipeline->calibration_reset_pending = false;
}

static bool publish_internal_processing_failure(
    imu_pipeline_t *pipeline,
    imu_faults_t observed_faults)
{
    imu_health_input_t health_input;
    const imu_quatf_t preserved_q = quaternion_from_vqf(&pipeline->vqf);
    const uint64_t health_time_us = pipeline->have_health_time ?
        pipeline->last_health_time_us : pipeline->health.last_update_us;
    const imu_faults_t faults =
        pipeline->pending_faults | observed_faults |
        IMU_FAULT_INTERNAL | IMU_FAULT_DATA_INVALID;

    /*
     * The FIFO item and its timestamps have already been consumed here.
     * Re-observing the IRQ through the out-of-band fault API would manufacture
     * a duplicate-timestamp fault, while returning false would leave a stale
     * valid public sample. Drop the unprovable processing window and publish
     * one explicit fail-closed result instead.
     */
    reset_processing_window(pipeline);
    pipeline->pending_faults = 0u;
    pipeline->pending_time_sync_invalid = false;
    pipeline->accel_elapsed_known = false;
    (void)imu_accel_confidence_reject(
        &pipeline->confidence, 0.0f, IMU_ACCEL_REJECT_GAP);
    reject_stationary_evidence(pipeline);
    enter_reacquire(pipeline, true);

    memset(&pipeline->output, 0, sizeof(pipeline->output));
    pipeline->output.sequence = pipeline->output_sequence++;
    pipeline->output.interval_end_time_us = health_time_us;
    pipeline->output.irq_time_us = pipeline->last_sample_irq_time_us;
    pipeline->output.dma_complete_time_us =
        pipeline->last_sample_dma_time_us;
    pipeline->output.q_wb = preserved_q;
    pipeline->output.calibration_generation =
        pipeline->calibration_generation;
    pipeline->output.reset_generation = pipeline->reset_generation;
    pipeline->output.profile_id = pipeline->config.public_profile_id;
    pipeline->output.accel_confidence =
        pipeline->confidence.confidence;
    pipeline->output.accel_reject_flags =
        pipeline->confidence.active_reject_flags;
    refresh_estimator_snapshot(pipeline);
    pipeline->output.q_wb = preserved_q;

    memset(&health_input, 0, sizeof(health_input));
    health_input.now_us = health_time_us;
    health_input.active_faults = faults;
    health_input.start_requested = true;
    pipeline->output.health_state =
        imu_health_update(&pipeline->health, &health_input);
    pipeline->output.active_faults = pipeline->health.active_faults;
    pipeline->output.latched_faults = pipeline->health.latched_faults;
    pipeline->output_ready = true;
    complete_pending_calibration_boundary(pipeline);
    return true;
}

imu_pipeline_calibration_transition_t
imu_pipeline_transition_calibration(
    imu_pipeline_t *pipeline,
    const float old_external_gyro_bias_body_rad_s[3],
    const float new_external_gyro_bias_body_rad_s[3],
    bool gyro_changed,
    bool accel_changed,
    uint32_t new_calibration_generation)
{
    imu_antialias_filter_t gyro_antialias_candidate;
    imu_preintegrator_t preintegrator_candidate;
    imu_vqf_t vqf_candidate;
    imu_vec3f_t input_offset;
    imu_vec3f_t filtered_offset;
    float effective_new_external_bias[3];
    imu_vqf_status_t rebase_status = 0u;
    bool continuous_rebase_ready;
    bool processing_rebase_valid = false;
    bool rebase_failed = false;
    bool rebase_transfer_failed;

    if (pipeline == NULL || !pipeline->initialized ||
        pipeline->output_ready ||
        pipeline->calibration_boundary_pending) {
        return IMU_PIPELINE_CALIBRATION_TRANSITION_INVALID;
    }
    if (!gyro_changed && !accel_changed) {
        return (!pipeline->have_calibration_generation ||
                new_calibration_generation ==
                    pipeline->calibration_generation) ?
            IMU_PIPELINE_CALIBRATION_TRANSITION_NO_CHANGE :
            IMU_PIPELINE_CALIBRATION_TRANSITION_INVALID;
    }
    if ((pipeline->have_calibration_generation &&
         (pipeline->calibration_generation == UINT32_MAX ||
          new_calibration_generation !=
              pipeline->calibration_generation + 1u)) ||
        (gyro_changed &&
         (!finite_bias_vector(
              old_external_gyro_bias_body_rad_s) ||
          !finite_bias_vector(
              new_external_gyro_bias_body_rad_s)))) {
        return IMU_PIPELINE_CALIBRATION_TRANSITION_INVALID;
    }

    continuous_rebase_ready =
        gyro_changed && !accel_changed &&
        pipeline->gyro_continuity_intact &&
        !pipeline->preintegrator.window_has_event &&
        pipeline->preintegrator.interval_count == 0u;
    if (continuous_rebase_ready) {
        input_offset = imu_vec3f(
            old_external_gyro_bias_body_rad_s[0] -
                new_external_gyro_bias_body_rad_s[0],
            old_external_gyro_bias_body_rad_s[1] -
                new_external_gyro_bias_body_rad_s[1],
            old_external_gyro_bias_body_rad_s[2] -
                new_external_gyro_bias_body_rad_s[2]);
        gyro_antialias_candidate = pipeline->gyro_antialias;
        preintegrator_candidate = pipeline->preintegrator;
        processing_rebase_valid =
            imu_antialias_filter_rebase_input(
                &gyro_antialias_candidate,
                input_offset, &filtered_offset) &&
            imu_preintegrator_rebase_gyro_boundary(
                &preintegrator_candidate, filtered_offset);
    }
    if (continuous_rebase_ready && processing_rebase_valid) {
        /*
         * The SOS cascade has a finite-precision DC gain very close to, but
         * not assumed equal to, one. Rebase VQF by the exact filtered-domain
         * offset so its effective angular rate is continuous.
         */
        effective_new_external_bias[0] =
            old_external_gyro_bias_body_rad_s[0] -
            filtered_offset.x;
        effective_new_external_bias[1] =
            old_external_gyro_bias_body_rad_s[1] -
            filtered_offset.y;
        effective_new_external_bias[2] =
            old_external_gyro_bias_body_rad_s[2] -
            filtered_offset.z;
        vqf_candidate = pipeline->vqf;
        rebase_status = imu_vqf_rebase_external_gyro_bias(
            &vqf_candidate,
            old_external_gyro_bias_body_rad_s,
            effective_new_external_bias);
        rebase_failed =
            (rebase_status & IMU_VQF_STATUS_FAULT_MASK) != 0u;
    }
    rebase_transfer_failed =
        continuous_rebase_ready &&
        (!processing_rebase_valid || rebase_failed);

    if (accel_changed || !continuous_rebase_ready ||
        !processing_rebase_valid || rebase_failed) {
        if (!reset_vqf_for_calibration(pipeline)) {
            pipeline->pending_faults |=
                IMU_FAULT_CALIBRATION |
                IMU_FAULT_ESTIMATOR |
                IMU_FAULT_INTERNAL;
            pipeline->health.latched_faults |=
                IMU_FAULT_CALIBRATION |
                IMU_FAULT_ESTIMATOR |
                IMU_FAULT_INTERNAL;
        }
        if (rebase_transfer_failed) {
            pipeline->pending_faults |=
                IMU_FAULT_CALIBRATION |
                IMU_FAULT_ESTIMATOR;
            pipeline->health.latched_faults |=
                IMU_FAULT_CALIBRATION |
                IMU_FAULT_ESTIMATOR;
        }
        establish_calibration_reset_epoch(pipeline);
        pipeline->calibration_generation =
            new_calibration_generation;
        pipeline->have_calibration_generation = true;
        pipeline->calibration_boundary_pending = true;
        pipeline->calibration_reset_pending = true;
        pipeline->state_generation =
            next_state_generation(pipeline->state_generation);
        if (gyro_changed && !accel_changed &&
            !continuous_rebase_ready) {
            return IMU_PIPELINE_CALIBRATION_TRANSITION_GYRO_RESET;
        }
        return rebase_transfer_failed ?
            IMU_PIPELINE_CALIBRATION_TRANSITION_REBASE_RESET :
            IMU_PIPELINE_CALIBRATION_TRANSITION_ACCEL_RESET;
    }

    pipeline->gyro_antialias = gyro_antialias_candidate;
    pipeline->preintegrator = preintegrator_candidate;
    pipeline->vqf = vqf_candidate;
    pipeline->pending_gyro_uncalibrated = false;
    reject_stationary_evidence(pipeline);
    pipeline->calibration_generation = new_calibration_generation;
    pipeline->have_calibration_generation = true;
    pipeline->calibration_boundary_pending = true;
    pipeline->calibration_reset_pending = false;
    refresh_estimator_snapshot(pipeline);
    pipeline->state_generation =
        next_state_generation(pipeline->state_generation);
    return IMU_PIPELINE_CALIBRATION_TRANSITION_GYRO_REBASED;
}

static void reset_timing_and_estimator(imu_pipeline_t *pipeline)
{
    /*
     * reset_generation describes a sensor/driver reset, not an MCU reset.
     * The IRQ and DMA clocks keep running across it and must retain their
     * 32-to-64-bit epochs, especially after the low word has wrapped.
     */
    imu_tick_unwrapper_init(
        &pipeline->sensor_time,
        (uint32_t)(8u * 1000000u / pipeline->config.acquisition_hz));
    imu_clock_mapper_reset(&pipeline->clock);
    reset_processing_window(pipeline);
    pipeline->accel_elapsed_known = false;
    pipeline->have_input_sequence = false;
    pipeline->active_batch_irq_time_us = 0u;
    pipeline->active_batch_dma_time_us = 0u;
    pipeline->active_batch_irq_time_valid = false;
    pipeline->active_batch_dma_time_valid = false;
    pipeline->last_sample_irq_time_us = 0u;
    pipeline->last_sample_dma_time_us = 0u;
    pipeline->pending_time_sync_invalid = false;
    refresh_estimator_snapshot(pipeline);
}

static imu_faults_t input_faults(const imu_pipeline_input_t *input,
                                 bool finite)
{
    imu_faults_t faults = 0u;

    if ((input->flags & IMU_PIPELINE_INPUT_ONLINE) == 0u ||
        (input->flags & IMU_PIPELINE_INPUT_TRANSFER_ERROR) != 0u) {
        faults |= IMU_FAULT_COMMUNICATION;
    }
    if ((input->flags & IMU_PIPELINE_INPUT_CONFIG_ERROR) != 0u) {
        faults |= IMU_FAULT_SELF_TEST;
    }
    if ((input->flags &
         IMU_PIPELINE_INPUT_RUNTIME_CONFIG_ERROR) != 0u) {
        faults |= IMU_FAULT_CONFIGURATION;
    }
    if ((input->flags &
         IMU_PIPELINE_INPUT_RECOVERY_EXHAUSTED) != 0u) {
        faults |= IMU_FAULT_RECOVERY_TIMEOUT;
    }
    if ((input->flags & IMU_PIPELINE_INPUT_INTERNAL_ERROR) != 0u) {
        faults |= IMU_FAULT_INTERNAL;
    }
    if ((input->flags & IMU_PIPELINE_INPUT_SELF_TEST_COMPLETE) != 0u &&
        (input->flags & IMU_PIPELINE_INPUT_SELF_TEST_PASSED) == 0u) {
        faults |= IMU_FAULT_SELF_TEST;
    }
    if ((input->flags & IMU_PIPELINE_INPUT_SELF_TEST_PASSED) != 0u &&
        (input->flags & IMU_PIPELINE_INPUT_SELF_TEST_COMPLETE) == 0u) {
        faults |= IMU_FAULT_INTERNAL;
    }
    if ((input->flags & IMU_PIPELINE_INPUT_SELF_TEST_COMPLETE) != 0u &&
        (input->flags & IMU_PIPELINE_INPUT_SELF_TEST_STARTED) == 0u) {
        faults |= IMU_FAULT_INTERNAL;
    }
    if ((input->flags & IMU_PIPELINE_INPUT_FIFO_OVERFLOW) != 0u) {
        faults |= IMU_FAULT_FIFO_OVERFLOW;
    }
    if ((input->flags & IMU_PIPELINE_INPUT_FIFO_GAP) != 0u) {
        faults |= IMU_FAULT_FIFO_GAP;
    }
    if ((input->flags & IMU_PIPELINE_INPUT_TIMESTAMP_ERROR) != 0u) {
        faults |= IMU_FAULT_TIMESTAMP;
    }
    if (!input->irq_timestamp_valid ||
        !input->dma_complete_timestamp_valid) {
        faults |= IMU_FAULT_TIMESTAMP;
    }
    if ((input->flags & IMU_PIPELINE_INPUT_GYRO_CLIPPED) != 0u) {
        faults |= IMU_FAULT_GYRO_SATURATED;
    }
    if ((input->flags & IMU_PIPELINE_INPUT_ACCEL_CLIPPED) != 0u) {
        faults |= IMU_FAULT_ACCEL_SATURATED;
    }
    if ((input->flags & (IMU_PIPELINE_INPUT_GYRO_CALIBRATED |
                         IMU_PIPELINE_INPUT_ACCEL_CALIBRATED)) !=
        (IMU_PIPELINE_INPUT_GYRO_CALIBRATED |
         IMU_PIPELINE_INPUT_ACCEL_CALIBRATED)) {
        faults |= IMU_FAULT_CALIBRATION;
    }
    if (!finite) {
        faults |= IMU_FAULT_DATA_INVALID;
    }
    return faults;
}

static imu_sample_t make_core_sample(imu_pipeline_t *pipeline,
                                     const imu_pipeline_input_t *input,
                                     imu_vec3f_t gyro_rad_s,
                                     imu_vec3f_t specific_force_m_s2,
                                     uint64_t sensor_time_us,
                                     bool sensor_time_valid,
                                     uint64_t mapped_mcu_time_us,
                                     bool mcu_time_valid,
                                     bool gyro_valid,
                                     bool accel_valid,
                                     bool temperature_valid)
{
    imu_sample_t sample;

    memset(&sample, 0, sizeof(sample));
    sample.sequence = input->sequence;
    sample.sensor_tick = input->sensor_timestamp_us;
    sample.sensor_time_ticks = sensor_time_us;
    sample.mcu_time_us = mapped_mcu_time_us;
    sample.gyro_rad_s = gyro_rad_s;
    sample.accel_m_s2 = specific_force_m_s2;
    sample.temperature_c = input->temperature_c;
    sample.valid = IMU_VALID_SEQUENCE;
    if (sensor_time_valid) {
        sample.valid |= IMU_VALID_SENSOR_TICK | IMU_VALID_SENSOR_TIME;
    }
    if (mcu_time_valid) {
        sample.valid |= IMU_VALID_MCU_TIME;
    }
    if (gyro_valid) {
        sample.valid |= IMU_VALID_GYRO;
    }
    if (accel_valid) {
        sample.valid |= IMU_VALID_ACCEL;
    }
    if (temperature_valid) {
        sample.valid |= IMU_VALID_TEMPERATURE;
    }
    if ((input->flags & IMU_PIPELINE_INPUT_GYRO_CLIPPED) != 0u) {
        sample.flags |= IMU_SAMPLE_FLAG_GYRO_SATURATED;
    }
    if ((input->flags & IMU_PIPELINE_INPUT_ACCEL_CLIPPED) != 0u) {
        sample.flags |= IMU_SAMPLE_FLAG_ACCEL_SATURATED;
    }
    if ((input->flags & IMU_PIPELINE_INPUT_FIFO_GAP) != 0u) {
        sample.flags |= IMU_SAMPLE_FLAG_FIFO_GAP;
    }
    if ((input->flags & IMU_PIPELINE_INPUT_FIFO_OVERFLOW) != 0u) {
        sample.flags |= IMU_SAMPLE_FLAG_FIFO_OVERFLOW;
    }
    if (imu_clock_mapper_is_synchronized(&pipeline->clock)) {
        sample.flags |= IMU_SAMPLE_FLAG_CLOCK_ESTIMATED;
    }
    sample.reserved_zero = 0u;
    return sample;
}

typedef struct {
    uint64_t mapped_mcu_time_us;
    uint64_t irq_time_us;
    uint64_t dma_time_us;
    uint64_t health_time_us;
    bool mcu_time_valid;
    bool irq_time_valid;
    bool dma_time_valid;
    bool timestamp_fault;
    bool invalidate_time_sync;
} imu_pipeline_time_result_t;

static bool clock_anchor_is_rejected(
    imu_clock_anchor_result_t result)
{
    return result == IMU_CLOCK_ANCHOR_OUTLIER ||
           result == IMU_CLOCK_ANCHOR_NON_MONOTONIC ||
           result == IMU_CLOCK_ANCHOR_INVALID;
}

static uint64_t select_health_time(imu_pipeline_t *pipeline,
                                   uint64_t irq_time_us,
                                   bool irq_time_valid,
                                   uint64_t dma_time_us,
                                   bool dma_time_valid,
                                   bool *timestamp_fault)
{
    uint64_t candidate;
    uint64_t fallback = pipeline->have_health_time ?
        pipeline->last_health_time_us : pipeline->health.last_update_us;

    if (irq_time_valid) {
        candidate = irq_time_us;
    } else if (dma_time_valid) {
        candidate = dma_time_us;
    } else {
        return fallback;
    }
    if (candidate < fallback) {
        if (timestamp_fault != NULL) {
            *timestamp_fault = true;
        }
        return fallback;
    }

    pipeline->last_health_time_us = candidate;
    pipeline->have_health_time = true;
    return candidate;
}

static imu_pipeline_time_result_t update_clock(
    imu_pipeline_t *pipeline,
    const imu_pipeline_input_t *input,
    imu_fifo_batch_result_t fifo_result,
    uint64_t sensor_time_us,
    bool sensor_time_valid)
{
    imu_pipeline_time_result_t result;
    const bool batch_start =
        fifo_result == IMU_FIFO_BATCH_NEW ||
        (fifo_result == IMU_FIFO_BATCH_END &&
         input->fifo_batch_index == 0u);

    memset(&result, 0, sizeof(result));
    if (batch_start) {
        imu_tick_update_t irq_update = IMU_TICK_AMBIGUOUS;
        imu_tick_update_t dma_update = IMU_TICK_AMBIGUOUS;

        pipeline->active_batch_irq_time_us = 0u;
        pipeline->active_batch_dma_time_us = 0u;
        pipeline->active_batch_irq_time_valid = false;
        pipeline->active_batch_dma_time_valid = false;
        if (input->irq_timestamp_valid) {
            irq_update = imu_tick_unwrapper_update(
                &pipeline->irq_time, input->irq_timestamp_us,
                &pipeline->active_batch_irq_time_us);
            if (!imu_tick_update_is_accepted(irq_update)) {
                pipeline->active_batch_irq_time_us = 0u;
                result.timestamp_fault = true;
            } else {
                pipeline->active_batch_irq_time_valid = true;
                if (irq_update == IMU_TICK_GAP) {
                    result.timestamp_fault = true;
                }
            }
        } else {
            result.timestamp_fault = true;
        }
        if (input->dma_complete_timestamp_valid) {
            dma_update = imu_tick_unwrapper_update(
                &pipeline->dma_time,
                input->dma_complete_timestamp_us,
                &pipeline->active_batch_dma_time_us);
            if (!imu_tick_update_is_accepted(dma_update)) {
                pipeline->active_batch_dma_time_us = 0u;
                result.timestamp_fault = true;
            } else {
                pipeline->active_batch_dma_time_valid = true;
                if (dma_update == IMU_TICK_GAP) {
                    result.timestamp_fault = true;
                }
            }
        } else {
            result.timestamp_fault = true;
        }
    }

    result.irq_time_us = pipeline->active_batch_irq_time_us;
    result.dma_time_us = pipeline->active_batch_dma_time_us;
    result.irq_time_valid =
        pipeline->active_batch_irq_time_valid;
    result.dma_time_valid =
        pipeline->active_batch_dma_time_valid;
    result.health_time_us = select_health_time(
        pipeline,
        result.irq_time_us, result.irq_time_valid,
        result.dma_time_us, result.dma_time_valid,
        &result.timestamp_fault);

    if (fifo_result == IMU_FIFO_BATCH_END) {
        const bool nominal_batch =
            (uint32_t)input->fifo_batch_count ==
            pipeline->nominal_fifo_watermark;
        const bool exact_sensor_edge_anchor =
            (input->flags &
             IMU_PIPELINE_INPUT_SENSOR_EDGE_ANCHOR) != 0u;

        if ((nominal_batch || exact_sensor_edge_anchor) &&
            sensor_time_valid && result.irq_time_valid) {
            const imu_clock_anchor_result_t anchor_result =
                imu_clock_mapper_observe(
                    &pipeline->clock, sensor_time_us,
                    result.irq_time_us, NULL);

            pipeline->last_clock_anchor_result = anchor_result;
            pipeline->have_clock_anchor_result = true;
            if (anchor_result == IMU_CLOCK_ANCHOR_RATE_CLAMPED) {
                pipeline->clock_rate_clamp_count =
                    saturating_increment_u32(
                        pipeline->clock_rate_clamp_count);
                result.invalidate_time_sync = true;
            } else if (clock_anchor_is_rejected(anchor_result)) {
                result.invalidate_time_sync = true;
            }
        } else {
            pipeline->clock_skipped_anchor_count =
                saturating_increment_u32(
                    pipeline->clock_skipped_anchor_count);
        }
    }

    if (sensor_time_valid &&
        imu_clock_mapper_map(
            &pipeline->clock, sensor_time_us,
            &result.mapped_mcu_time_us)) {
        result.mcu_time_valid = true;
    }
    pipeline->last_sample_irq_time_us = result.irq_time_us;
    pipeline->last_sample_dma_time_us = result.dma_time_us;

    if (fifo_result == IMU_FIFO_BATCH_END) {
        pipeline->active_batch_irq_time_us = 0u;
        pipeline->active_batch_dma_time_us = 0u;
        pipeline->active_batch_irq_time_valid = false;
        pipeline->active_batch_dma_time_valid = false;
    }
    return result;
}

static void reset_estimator_after_numeric_fault(
    imu_pipeline_t *pipeline,
    imu_pipeline_transaction_work_t *work)
{
    imu_vqf_status_t reset_status;
    const float estimator_dt =
        1.0f / (float)pipeline->config.output_hz;

    work->private_estimator_stopped = true;
    /* Reinitialization can replace filter coefficients. */
    work->private_settings_unchanged = false;
    reset_status = imu_vqf_reset(&pipeline->vqf);
    if ((reset_status & IMU_VQF_STATUS_FAULT_MASK) != 0u) {
        (void)pipeline_vqf_init(
            &pipeline->vqf, &pipeline->config.vqf,
            estimator_dt, estimator_dt);
    }
    imu_antialias_filter_reset(&pipeline->gyro_antialias);
    imu_antialias_filter_reset(&pipeline->accel_antialias);
    imu_accel_confidence_reset(&pipeline->confidence);
    pipeline->trusted_accel_update_count = 0u;
    pipeline->accel_elapsed_known = true;
    pipeline->correction_age_us = UINT32_MAX;
    reset_stationary_evidence(pipeline);
    enter_reacquire(pipeline, true);
    refresh_estimator_snapshot(pipeline);
}

static void reject_accel_interval(
    imu_pipeline_t *pipeline,
    float dt_s,
    bool elapsed_known,
    imu_accel_reject_flags_t reason)
{
    (void)imu_accel_confidence_reject(
        &pipeline->confidence,
        elapsed_known ? dt_s : 0.0f,
        reason);
    /*
     * VQF's accelerometer filters run at their configured fixed observation
     * rate. A rejected observation is a missing sample, not permission to
     * give the next physical sample the rejected interval's statistical
     * weight. Keep gyro propagation continuous, discard the rejected accel
     * interval, and let the next valid adjacent accel interval use only its
     * own measured dt. Unknown elapsed time still forces the separate
     * fresh-epoch skip in update_estimator().
     */
    pipeline->accel_elapsed_known =
        elapsed_known && isfinite(dt_s) && dt_s > 0.0f;
    reject_stationary_evidence(pipeline);
    update_untrusted_estimator_state(pipeline);
    refresh_estimator_snapshot(pipeline);
}

static void update_stationary_bootstrap_state(
    imu_pipeline_t *pipeline,
    imu_accel_confidence_input_t *input,
    imu_vec3f_t average_gyro,
    imu_vec3f_t average_accel,
    uint32_t interval_us)
{
    const bool hard_reject =
        (input->reject_flags & IMU_ACCEL_REJECT_HARD_MASK) != 0u;

    if (hard_reject) {
        pipeline->stationary_evidence_epoch =
            next_stationary_evidence_epoch(
                pipeline->stationary_evidence_epoch);
        imu_stationary_detector_reject(
            &pipeline->stationary_detector);
    } else {
        const imu_stationary_update_t result =
            imu_stationary_detector_update(
                &pipeline->stationary_detector,
                average_gyro, average_accel, interval_us);
        if (result == IMU_STATIONARY_UPDATE_INVALID) {
            pipeline->stationary_evidence_epoch =
                next_stationary_evidence_epoch(
                    pipeline->stationary_evidence_epoch);
            input->reject_flags |=
                IMU_ACCEL_REJECT_INPUT_INVALID;
        }
    }

    pipeline->stationary_detected =
        imu_stationary_detector_is_stationary(
            &pipeline->stationary_detector);
    pipeline->stationary_bootstrap_elapsed_us =
        pipeline->stationary_detected ?
            pipeline->config.stationary.enter_dwell_us :
            pipeline->stationary_detector.stationary_evidence_us;
    input->stationary = pipeline->stationary_detected;
    input->stationary_bootstrap_active =
        pipeline->stationary_bootstrap_active;
    input->stationary_bootstrap_dwell_complete =
        pipeline->stationary_bootstrap_active &&
        pipeline->stationary_detected;
}

static void estimator_stage_gyro(
    imu_pipeline_t *pipeline,
    imu_pipeline_transaction_work_t *work)
{
    const imu_increment_t *increment = &work->private_increment;
    const bool interval_valid =
        (increment->valid & IMU_VALID_INTERVAL) != 0u;
    const bool gyro_valid =
        (increment->valid & IMU_VALID_DELTA_ANGLE) != 0u;
    float gyro[3];
    imu_vqf_status_t status;

    work->private_dt_s = increment->dt_s;
    work->private_estimator_stopped = false;
    if (!work->private_gyro_propagation_allowed) {
        if (interval_valid && isfinite(work->private_dt_s) &&
            work->private_dt_s > 0.0f) {
            advance_correction_age(pipeline, work->private_dt_s);
        }
        enter_reacquire(pipeline, true);
        reject_accel_interval(
            pipeline, work->private_dt_s, interval_valid,
            IMU_ACCEL_REJECT_GAP);
        refresh_estimator_snapshot(pipeline);
        work->private_estimator_stopped = true;
        return;
    }
    if (!interval_valid || !gyro_valid ||
        !isfinite(work->private_dt_s) ||
        work->private_dt_s <= 0.0f) {
        work->private_active_faults |= IMU_FAULT_DATA_INVALID;
        enter_reacquire(pipeline, true);
        reject_accel_interval(
            pipeline, 0.0f, false, IMU_ACCEL_REJECT_GAP);
        refresh_estimator_snapshot(pipeline);
        work->private_estimator_stopped = true;
        return;
    }

    advance_correction_age(pipeline, work->private_dt_s);
    work->private_average_gyro = imu_vec3f_scale(
        increment->delta_angle_rad, 1.0f / work->private_dt_s);
    if (!imu_vec3f_is_finite(work->private_average_gyro)) {
        work->private_active_faults |= IMU_FAULT_DATA_INVALID;
        enter_reacquire(pipeline, true);
        reject_accel_interval(
            pipeline, work->private_dt_s, true,
            IMU_ACCEL_REJECT_GAP);
        refresh_estimator_snapshot(pipeline);
        work->private_estimator_stopped = true;
        return;
    }
    gyro[0] = work->private_average_gyro.x;
    gyro[1] = work->private_average_gyro.y;
    gyro[2] = work->private_average_gyro.z;

    const float *bias = pipeline->vqf.gyro_bias_rad_s;
    const imu_vec3f_t residual = imu_vec3f(bias[0], bias[1], bias[2]);
    status = imu_vqf_update_gyro(
        &pipeline->vqf, gyro, work->private_dt_s);
    if ((status & IMU_VQF_STATUS_FAULT_MASK) == 0u) {
        pipeline->output.gyro_residual_flu_rad_s = residual;
    }
    work->private_predicted = quaternion_from_vqf(&pipeline->vqf);
    if ((status & IMU_VQF_STATUS_FAULT_MASK) != 0u) {
        work->private_active_faults |= IMU_FAULT_ESTIMATOR;
        reset_estimator_after_numeric_fault(pipeline, work);
    }
}

static void estimator_stage_confidence_stationary(
    imu_pipeline_t *pipeline,
    imu_pipeline_transaction_work_t *work)
{
    const imu_increment_t *increment = &work->private_increment;
    const bool accel_valid =
        (increment->valid & IMU_VALID_DELTA_VELOCITY) != 0u;
    float maximum_accel_dt;
    uint32_t interval_us;
    bool hard_reject;

    if (work->private_estimator_stopped) {
        return;
    }
    if (!work->private_physical_accel_available || !accel_valid) {
        if (!accel_valid) {
            work->private_active_faults |= IMU_FAULT_DATA_INVALID;
        }
        reject_accel_interval(
            pipeline, work->private_dt_s, true,
            ((increment->flags &
              (IMU_INCREMENT_FLAG_SOURCE_SATURATED |
               IMU_INCREMENT_FLAG_SOURCE_CLIPPED)) != 0u) ?
                IMU_ACCEL_REJECT_CLIPPED :
                IMU_ACCEL_REJECT_GAP);
        refresh_estimator_snapshot(pipeline);
        work->private_estimator_stopped = true;
        return;
    }

    work->private_average_accel = imu_vec3f_scale(
        increment->delta_velocity_m_s,
        1.0f / work->private_dt_s);
    if (!imu_vec3f_is_finite(work->private_average_accel)) {
        work->private_active_faults |= IMU_FAULT_DATA_INVALID;
        reject_accel_interval(
            pipeline, work->private_dt_s, true,
            IMU_ACCEL_REJECT_INPUT_INVALID);
        refresh_estimator_snapshot(pipeline);
        work->private_estimator_stopped = true;
        return;
    }
    maximum_accel_dt =
        (1.0f / (float)pipeline->config.output_hz) *
        IMU_VQF_DT_MAX_FACTOR;
    if (!pipeline->accel_elapsed_known ||
        !isfinite(work->private_dt_s) ||
        work->private_dt_s <= 0.0f ||
        work->private_dt_s > maximum_accel_dt) {
        /*
         * Do not duplicate the newest sample or invent a nominal dt to bridge
         * an unbounded observation gap. This physical sample establishes a
         * fresh accelerometer epoch; VQF resumes only with the next adjacent
         * accepted interval and the estimator requires reacquisition.
         */
        (void)imu_accel_confidence_reject(
            &pipeline->confidence, work->private_dt_s,
            IMU_ACCEL_REJECT_GAP);
        pipeline->accel_elapsed_known = true;
        reject_stationary_evidence(pipeline);
        enter_reacquire(pipeline, false);
        refresh_estimator_snapshot(pipeline);
        work->private_estimator_stopped = true;
        return;
    }

    memset(&work->private_confidence_input, 0,
           sizeof(work->private_confidence_input));
    work->private_confidence_input.accel_norm_m_s2 =
        imu_vec3f_norm(work->private_average_accel);
    if (!gravity_innovation(
            &work->private_predicted,
            work->private_average_accel,
            &work->private_confidence_input.gravity_innovation_rad)) {
        /*
         * Inputs have already passed the physical/numeric gates above.  A
         * failure here is therefore an estimator math-backend failure, not
         * low accelerometer confidence.  Publish and latch it explicitly.
         */
        work->private_active_faults |=
            IMU_FAULT_ESTIMATOR | IMU_FAULT_INTERNAL;
        reset_estimator_after_numeric_fault(pipeline, work);
        return;
    }
    work->private_confidence_input.dt_s = work->private_dt_s;
    if ((increment->flags &
         (IMU_INCREMENT_FLAG_SOURCE_SATURATED |
          IMU_INCREMENT_FLAG_SOURCE_CLIPPED)) != 0u) {
        work->private_confidence_input.reject_flags |=
            IMU_ACCEL_REJECT_CLIPPED;
    }
    if ((increment->flags &
         (IMU_INCREMENT_FLAG_GAP |
          IMU_INCREMENT_FLAG_NON_MONOTONIC_TIME |
          IMU_INCREMENT_FLAG_DT_OUT_OF_RANGE |
          IMU_INCREMENT_FLAG_TIME_INVALID)) != 0u) {
        work->private_confidence_input.reject_flags |=
            IMU_ACCEL_REJECT_GAP;
    }
    if (work->private_confidence_input.accel_norm_m_s2 <=
        pipeline->config.confidence.freefall_threshold_m_s2) {
        work->private_confidence_input.reject_flags |=
            IMU_ACCEL_REJECT_FREEFALL;
    }
    /*
     * This dwell/hysteresis rejects transient motion; it cannot prove rest.
     * A sustained apparent-force vector with norm g is
     * unobservable from static tilt to any accelerometer/gyro-only estimator.
     */
    interval_us = seconds_to_microseconds(work->private_dt_s);
    update_stationary_bootstrap_state(
        pipeline, &work->private_confidence_input,
        work->private_average_gyro, work->private_average_accel,
        interval_us);
    (void)imu_accel_confidence_update(
        &pipeline->confidence, &work->private_confidence_input);

    hard_reject =
        (pipeline->confidence.active_reject_flags &
         IMU_ACCEL_REJECT_HARD_MASK) != 0u;
    work->private_stationary_dwell_complete =
        pipeline->stationary_detected;
    work->private_bootstrap_blocked =
        pipeline->stationary_bootstrap_active &&
        !work->private_stationary_dwell_complete;

    /*
     * Preserve the official VQF estimator path for every physically valid
     * observation. Soft confidence evidence remains advisory telemetry.
     */
    if (hard_reject) {
        pipeline->accel_elapsed_known = true;
        (void)imu_vqf_invalidate_rest_evidence(&pipeline->vqf);
        update_untrusted_estimator_state(pipeline);
        refresh_estimator_snapshot(pipeline);
        work->private_estimator_stopped = true;
    }
}

static void estimator_stage_accel(
    imu_pipeline_t *pipeline,
    imu_pipeline_transaction_work_t *work)
{
    float accel[3];
    float corrected_innovation;
    bool trusted_correction;
    imu_vqf_status_t status;

    if (work->private_estimator_stopped) {
        return;
    }
    accel[0] = work->private_average_accel.x;
    accel[1] = work->private_average_accel.y;
    accel[2] = work->private_average_accel.z;
    status = imu_vqf_update_accel(
        &pipeline->vqf, accel, work->private_dt_s);
    if ((status & IMU_VQF_STATUS_FAULT_MASK) != 0u) {
        work->private_active_faults |= IMU_FAULT_ESTIMATOR;
        reset_estimator_after_numeric_fault(pipeline, work);
        return;
    }
    if ((status & IMU_VQF_STATUS_ACCEL_UPDATED) != 0u) {
        pipeline->accel_elapsed_known = true;
    } else {
        /*
         * A finite observation rejected by VQF is still one missing
         * fixed-rate sample. Do not transfer its elapsed time to the next
         * observation.
         */
        pipeline->accel_elapsed_known = true;
        (void)imu_vqf_invalidate_rest_evidence(&pipeline->vqf);
    }

    trusted_correction =
        (status & IMU_VQF_STATUS_ACCEL_UPDATED) != 0u &&
        !work->private_bootstrap_blocked;
    if (trusted_correction) {
        pipeline->trusted_accel_update_count =
            saturating_increment_u32(
                pipeline->trusted_accel_update_count);
        work->private_predicted =
            quaternion_from_vqf(&pipeline->vqf);
        if (!gravity_innovation(
                &work->private_predicted,
                work->private_average_accel,
                &corrected_innovation)) {
            work->private_active_faults |=
                IMU_FAULT_ESTIMATOR | IMU_FAULT_INTERNAL;
            reset_estimator_after_numeric_fault(pipeline, work);
            return;
        }
        accept_trusted_gravity(
            pipeline,
            work->private_stationary_dwell_complete &&
            isfinite(corrected_innovation) &&
            corrected_innovation <=
                pipeline->config.confidence
                    .innovation_full_trust_rad);
    } else {
        update_untrusted_estimator_state(pipeline);
    }
    refresh_estimator_snapshot(pipeline);
}

static void finish_increment_publication(
    imu_pipeline_t *pipeline,
    const imu_pipeline_input_t *input,
    imu_pipeline_transaction_work_t *work);

static void start_increment_publication(
    imu_pipeline_t *pipeline,
    const imu_pipeline_input_t *input,
    imu_pipeline_transaction_work_t *work,
    uint64_t irq_time_us,
    uint64_t dma_time_us,
    uint64_t health_time_us,
    imu_faults_t active_faults,
    bool raw_valid,
    bool gyro_window_calibrated,
    bool accel_window_calibrated,
    bool temperature_valid,
    bool time_sync_interval_invalid,
    bool defer_estimator)
{
    const imu_increment_t *increment = &work->private_increment;
    const bool interval_valid =
        (increment->valid & IMU_VALID_INTERVAL) != 0u;
    const bool gyro_increment_valid =
        (increment->valid & IMU_VALID_DELTA_ANGLE) != 0u;
    const bool accel_increment_valid =
        (increment->valid & IMU_VALID_DELTA_VELOCITY) != 0u;

    work->private_irq_time_us = irq_time_us;
    work->private_dma_time_us = dma_time_us;
    work->private_health_time_us = health_time_us;
    work->private_active_faults = active_faults;
    work->private_raw_valid =
        raw_valid &&
        (active_faults &
         IMU_PIPELINE_SOURCE_INVALIDATING_FAULTS) == 0u;
    work->private_gyro_window_calibrated =
        gyro_window_calibrated;
    work->private_accel_window_calibrated =
        accel_window_calibrated;
    work->private_temperature_valid = temperature_valid;
    work->private_time_sync_interval_invalid =
        time_sync_interval_invalid;
    work->private_calibration_valid =
        gyro_window_calibrated && accel_window_calibrated;
    work->private_delta_angle_valid =
        interval_valid && gyro_increment_valid &&
        gyro_window_calibrated &&
        (active_faults &
         IMU_PIPELINE_GYRO_INVALIDATING_FAULTS) == 0u;
    work->private_delta_velocity_valid =
        interval_valid && accel_increment_valid &&
        accel_window_calibrated &&
        (active_faults &
         IMU_PIPELINE_ACCEL_INVALIDATING_FAULTS) == 0u;
    work->private_increments_valid =
        work->private_delta_angle_valid &&
        work->private_delta_velocity_valid;
    if (!work->private_increments_valid) {
        work->private_active_faults |= IMU_FAULT_DATA_INVALID;
    }
    work->private_gyro_propagation_allowed =
        interval_valid && gyro_increment_valid &&
        gyro_window_calibrated &&
        (work->private_active_faults &
         IMU_PIPELINE_GYRO_INVALIDATING_FAULTS) == 0u;
    work->private_physical_accel_available =
        work->private_gyro_propagation_allowed &&
        accel_increment_valid && accel_window_calibrated &&
        (work->private_active_faults &
         IMU_PIPELINE_ACCEL_INVALIDATING_FAULTS) == 0u;
    work->private_publication_deferred = defer_estimator;

    pipeline->output.sequence = pipeline->output_sequence++;
    pipeline->output.sensor_end_time_us =
        increment->end_sensor_time_ticks;
    pipeline->output.irq_time_us = irq_time_us;
    pipeline->output.dma_complete_time_us = dma_time_us;
    pipeline->output.interval_end_time_us =
        ((increment->valid & IMU_VALID_MCU_TIME) != 0u) ?
            increment->end_mcu_time_us : 0u;
    pipeline->output.integration_dt_ns =
        seconds_to_nanoseconds(increment->dt_s);
    pipeline->output.gyro_residual_flu_rad_s = imu_vec3f(0.0f, 0.0f, 0.0f);
    pipeline->output.delta_angle_flu_rad =
        increment->delta_angle_rad;
    pipeline->output.delta_velocity_flu_m_s =
        increment->delta_velocity_m_s;
    pipeline->output.source_interval_count =
        increment->interval_count;
    pipeline->output.profile_id =
        pipeline->config.public_profile_id;
    pipeline->output.reset_generation = input->reset_generation;

    if (!defer_estimator) {
        estimator_stage_gyro(pipeline, work);
        estimator_stage_confidence_stationary(pipeline, work);
        estimator_stage_accel(pipeline, work);
        finish_increment_publication(pipeline, input, work);
    }
}

static void finish_increment_publication(
    imu_pipeline_t *pipeline,
    const imu_pipeline_input_t *input,
    imu_pipeline_transaction_work_t *work)
{
    const imu_increment_t *increment = &work->private_increment;
    imu_health_input_t health_input;
    const bool attitude_valid =
        pipeline->gyro_continuity_intact &&
        work->private_gyro_window_calibrated &&
        (pipeline->estimator_state ==
             IMU_PIPELINE_ESTIMATOR_TRACKING ||
         (pipeline->estimator_state ==
              IMU_PIPELINE_ESTIMATOR_COASTING &&
          pipeline->correction_age_us <=
              pipeline->config.estimator.max_coast_age_us)) &&
        imu_vqf_is_ready(&pipeline->vqf) &&
        (work->private_active_faults &
         IMU_PIPELINE_GYRO_INVALIDATING_FAULTS) == 0u;
    const bool gravity_aided =
        attitude_valid && pipeline->have_trusted_gravity &&
        pipeline->correction_age_us <=
            pipeline->config.estimator
                .max_gravity_correction_age_us;
    const bool time_sync =
        (increment->valid & IMU_VALID_MCU_TIME) != 0u &&
        imu_clock_mapper_is_synchronized(&pipeline->clock) &&
        !work->private_time_sync_interval_invalid &&
        (work->private_active_faults &
         IMU_PIPELINE_TIME_INVALIDATING_FAULTS) == 0u;
    const bool temperature_valid =
        work->private_temperature_valid &&
        (work->private_active_faults &
         (IMU_FAULT_COMMUNICATION | IMU_FAULT_DATA_INVALID |
          IMU_FAULT_SELF_TEST | IMU_FAULT_INTERNAL |
          IMU_FAULT_CONFIGURATION)) == 0u;

    memset(&health_input, 0, sizeof(health_input));
    health_input.now_us = work->private_health_time_us;
    if (work->private_raw_valid &&
        work->private_calibration_valid) {
        health_input.validity |= IMU_VALID_GYRO | IMU_VALID_ACCEL;
    }
    if (!work->private_calibration_valid) {
        work->private_active_faults |= IMU_FAULT_CALIBRATION;
    }
    if ((increment->valid & IMU_VALID_SENSOR_TIME) != 0u) {
        health_input.validity |= IMU_VALID_SENSOR_TIME;
    }
    health_input.active_faults = work->private_active_faults;
    health_input.start_requested = true;
    health_input.self_test_started =
        (input->flags & IMU_PIPELINE_INPUT_SELF_TEST_STARTED) != 0u;
    health_input.self_test_complete =
        (input->flags & IMU_PIPELINE_INPUT_SELF_TEST_COMPLETE) != 0u;
    /*
     * Physical self-test provenance is independent of acquisition continuity.
     * A successful bounded driver recovery changes the sensor reset generation,
     * which deliberately raises COMMUNICATION/DATA_INVALID for that interval.
     * Treating that discontinuity as a failed physical self-test would turn a
     * recoverable startup configuration fault into a terminal false failure.
     */
    health_input.self_test_passed =
        (input->flags & IMU_PIPELINE_INPUT_SELF_TEST_PASSED) != 0u &&
        (work->private_active_faults & IMU_FAULT_SELF_TEST) == 0u;
    /*
     * A bounded gyro-coasting attitude remains available to control and must
     * not make health flap during normal humanoid dynamics. Entering or
     * completing recovery is stricter and requires trusted TRACKING again.
     */
    health_input.alignment_complete = attitude_valid;
    health_input.recovery_complete =
        attitude_valid &&
        pipeline->estimator_state ==
            IMU_PIPELINE_ESTIMATOR_TRACKING;
    pipeline->output.health_state =
        imu_health_update(&pipeline->health, &health_input);
    pipeline->output.active_faults = pipeline->health.active_faults;
    pipeline->output.latched_faults = pipeline->health.latched_faults;

    pipeline->output.validity = 0u;
    if (work->private_raw_valid) {
        pipeline->output.validity |= IMU_PIPELINE_VALID_RAW;
    }
    if (work->private_calibration_valid) {
        pipeline->output.validity |= IMU_PIPELINE_VALID_CALIBRATED;
    }
    if (work->private_delta_angle_valid) {
        pipeline->output.validity |=
            IMU_PIPELINE_VALID_DELTA_ANGLE;
    }
    if (work->private_delta_velocity_valid) {
        pipeline->output.validity |=
            IMU_PIPELINE_VALID_DELTA_VELOCITY;
    }
    if (work->private_increments_valid) {
        pipeline->output.validity |= IMU_PIPELINE_VALID_INCREMENTS;
    }
    if (attitude_valid &&
        (pipeline->output.health_state == IMU_HEALTH_RUNNING ||
         pipeline->output.health_state == IMU_HEALTH_DEGRADED ||
         pipeline->output.health_state == IMU_HEALTH_RECOVERING)) {
        pipeline->output.validity |= IMU_PIPELINE_VALID_ATTITUDE |
                                     IMU_PIPELINE_VALID_YAW_RELATIVE;
        if (gravity_aided) {
            pipeline->output.validity |=
                IMU_PIPELINE_VALID_GRAVITY_AIDED;
        }
        if (pipeline->estimator_state ==
            IMU_PIPELINE_ESTIMATOR_COASTING) {
            pipeline->output.validity |=
                IMU_PIPELINE_VALID_ATTITUDE_COASTING;
        }
    }
    if (time_sync) {
        pipeline->output.validity |= IMU_PIPELINE_VALID_TIME_SYNC;
    }
    if (temperature_valid) {
        pipeline->output.validity |= IMU_PIPELINE_VALID_TEMPERATURE;
    }
    /*
     * FAILED is terminal until an explicit reset. No field may retain public
     * validity merely because the sample that crossed a recovery deadline was
     * otherwise finite, calibrated, and correctly timestamped.
     */
    if (pipeline->output.health_state == IMU_HEALTH_FAILED) {
        pipeline->output.validity = 0u;
    }
    pipeline->output.accel_confidence = pipeline->confidence.confidence;
    pipeline->output.accel_reject_flags =
        pipeline->confidence.active_reject_flags;
    refresh_estimator_snapshot(pipeline);
    pipeline->calibration_generation = input->calibration_generation;
    pipeline->output.calibration_generation = input->calibration_generation;
    pipeline->output_ready = true;
}

static imu_faults_t fifo_rejection_faults(
    imu_fifo_batch_result_t result)
{
    imu_faults_t faults =
        IMU_FAULT_FIFO_GAP | IMU_FAULT_DATA_INVALID;

    if (result == IMU_FIFO_BATCH_TIME_ORDER_ERROR) {
        faults |= IMU_FAULT_TIMESTAMP;
    }
    if (result == IMU_FIFO_BATCH_INVALID_ARGUMENT) {
        faults |= IMU_FAULT_INTERNAL;
    }
    return faults;
}

static bool publish_fifo_rejection(
    imu_pipeline_t *pipeline,
    imu_fifo_batch_result_t fifo_result,
    imu_faults_t additional_faults)
{
    imu_health_input_t health_input;
    const imu_quatf_t preserved_q = quaternion_from_vqf(&pipeline->vqf);
    const uint64_t health_time_us =
        select_health_time(
            pipeline, 0u, false, 0u, false, NULL);
    const imu_faults_t faults =
        pipeline->pending_faults | additional_faults |
        fifo_rejection_faults(fifo_result);

    reset_processing_window(pipeline);
    pipeline->pending_faults = 0u;
    pipeline->pending_time_sync_invalid = false;
    pipeline->pending_gyro_uncalibrated = false;
    pipeline->pending_accel_uncalibrated = false;
    pipeline->accel_elapsed_known = false;
    pipeline->have_input_sequence = false;
    pipeline->active_batch_irq_time_us = 0u;
    pipeline->active_batch_dma_time_us = 0u;
    pipeline->active_batch_irq_time_valid = false;
    pipeline->active_batch_dma_time_valid = false;
    pipeline->last_sample_irq_time_us = 0u;
    pipeline->last_sample_dma_time_us = 0u;
    (void)imu_accel_confidence_reject(
        &pipeline->confidence, 0.0f, IMU_ACCEL_REJECT_GAP);
    reject_stationary_evidence(pipeline);
    enter_reacquire(pipeline, true);

    memset(&pipeline->output, 0, sizeof(pipeline->output));
    pipeline->output.sequence = pipeline->output_sequence++;
    pipeline->output.interval_end_time_us = health_time_us;
    pipeline->output.q_wb = preserved_q;
    pipeline->output.active_faults = faults;
    pipeline->output.calibration_generation =
        pipeline->calibration_generation;
    pipeline->output.reset_generation = pipeline->reset_generation;
    pipeline->output.profile_id = pipeline->config.public_profile_id;
    pipeline->output.accel_confidence =
        pipeline->confidence.confidence;
    pipeline->output.accel_reject_flags =
        pipeline->confidence.active_reject_flags;
    refresh_estimator_snapshot(pipeline);
    pipeline->output.q_wb = preserved_q;

    memset(&health_input, 0, sizeof(health_input));
    health_input.now_us = health_time_us;
    health_input.active_faults = faults;
    health_input.start_requested = true;
    pipeline->output.health_state =
        imu_health_update(&pipeline->health, &health_input);
    pipeline->output.active_faults = pipeline->health.active_faults;
    pipeline->output.latched_faults = pipeline->health.latched_faults;
    pipeline->output_ready = true;
    complete_pending_calibration_boundary(pipeline);
    return true;
}

/* Both callers own their work space. Take the increment straight into
 * its final slot so the staged estimator can resume without copying it.
 * Keep the ingestion frame out of the other scheduler stages under LTO. */
#if defined(__GNUC__)
__attribute__((noinline))
#endif
static bool pipeline_push_internal(
    imu_pipeline_t *pipeline,
    const imu_pipeline_input_t *input,
    imu_pipeline_transaction_work_t *work,
    bool defer_estimator)
{
    imu_tick_update_t sensor_update;
    imu_fifo_batch_item_t fifo_item;
    imu_fifo_batch_result_t fifo_result;
    imu_pipeline_time_result_t time_result;
    imu_preintegrator_push_result_t push_result;
    imu_sample_t sample;
    uint64_t sensor_time_us = 0u;
    uint64_t previous_irq_time_us;
    uint64_t previous_dma_time_us;
    uint64_t previous_health_time_us;
    imu_vec3f_t control_gyro = imu_vec3f(0.0f, 0.0f, 0.0f);
    imu_vec3f_t control_accel = imu_vec3f(0.0f, 0.0f, 0.0f);
    imu_faults_t faults;
    imu_faults_t pending_before_input;
    bool pending_gyro_uncalibrated_before_input;
    bool pending_accel_uncalibrated_before_input;
    bool pending_time_sync_invalid_before_input;
    bool sensor_time_valid;
    bool finite;
    bool gyro_finite;
    bool accel_finite;
    bool sequence_gap = false;
    bool reset_changed = false;
    bool raw_valid;
    bool gyro_calibrated;
    bool accel_calibrated;
    bool temperature_valid;
    bool source_link_valid;
    bool gyro_input_usable;
    bool accel_input_usable;
    bool immediate_invalid_publication;
    bool gyro_filter_valid = false;
    bool accel_filter_valid = false;
    bool should_publish;
    bool driver_resync;
#if IMU_PIPELINE_PROFILE_DETAIL
    uint32_t profile_cycles;
#endif

    if (pipeline == NULL || !pipeline->initialized || input == NULL ||
        pipeline->output_ready) {
        return false;
    }
    IMU_PIPELINE_PROFILE_BEGIN(profile_cycles);
    pipeline->state_generation =
        next_state_generation(pipeline->state_generation);
    if (pipeline->have_calibration_generation &&
        input->calibration_generation !=
            pipeline->calibration_generation) {
        const imu_pipeline_fault_event_t event = {
            .mcu_time_us = input->irq_timestamp_us,
            .reset_generation = input->reset_generation,
            .faults = IMU_FAULT_CALIBRATION | IMU_FAULT_INTERNAL
        };

        /*
         * A generation change without the explicit transition API would mix
         * calibration domains. Publish a fail-closed discontinuity and keep
         * rejecting until the caller applies the declared transition.
         */
        return imu_pipeline_report_fault_event(pipeline, &event);
    }

    if (!pipeline->have_reset_generation) {
        pipeline->reset_generation = input->reset_generation;
        pipeline->have_reset_generation = true;
    } else if (input->reset_generation != pipeline->reset_generation) {
        reset_changed = true;
        pipeline->reset_generation = input->reset_generation;
        reset_timing_and_estimator(pipeline);
        imu_fifo_batch_tracker_reset(&pipeline->fifo_batch);
    }

    gyro_finite = imu_vec3f_is_finite(input->gyro_flu_rad_s);
    accel_finite =
        imu_vec3f_is_finite(input->specific_force_flu_m_s2);
    finite = gyro_finite && accel_finite;
    faults = input_faults(input, finite);
    if (reset_changed) {
        faults |= IMU_FAULT_COMMUNICATION | IMU_FAULT_DATA_INVALID;
    }

    driver_resync =
        input->fifo_batch_index == 0u &&
        (input->flags &
         (IMU_PIPELINE_INPUT_FIFO_GAP |
          IMU_PIPELINE_INPUT_FIFO_OVERFLOW)) != 0u;
    if (driver_resync &&
        !imu_fifo_batch_tracker_resync(
            &pipeline->fifo_batch, input->fifo_batch_sequence)) {
        pipeline->last_fifo_result =
            IMU_FIFO_BATCH_INVALID_ARGUMENT;
        return publish_fifo_rejection(
            pipeline, IMU_FIFO_BATCH_INVALID_ARGUMENT, faults);
    }
    fifo_item.sequence = input->fifo_batch_sequence;
    fifo_item.declared_count = (uint32_t)input->fifo_batch_count;
    fifo_item.index = (uint32_t)input->fifo_batch_index;
    fifo_item.irq_timestamp_us = input->irq_timestamp_us;
    fifo_item.dma_complete_timestamp_us =
        input->dma_complete_timestamp_us;
    fifo_item.irq_timestamp_valid =
        input->irq_timestamp_valid;
    fifo_item.dma_complete_timestamp_valid =
        input->dma_complete_timestamp_valid;
    fifo_result = imu_fifo_batch_tracker_push(
        &pipeline->fifo_batch, &fifo_item);
    pipeline->last_fifo_result = fifo_result;
    if (!imu_fifo_batch_result_is_accepted(fifo_result)) {
        if (fifo_result == IMU_FIFO_BATCH_FAULTED) {
            if (pipeline->calibration_boundary_pending) {
                return publish_fifo_rejection(
                    pipeline, fifo_result, faults);
            }
            return false;
        }
        return publish_fifo_rejection(pipeline, fifo_result, faults);
    }
    if (!pipeline->have_calibration_generation) {
        pipeline->calibration_generation =
            input->calibration_generation;
        pipeline->have_calibration_generation = true;
    }

    if (pipeline->have_input_sequence &&
        input->sequence != pipeline->last_input_sequence + 1u) {
        sequence_gap = true;
        faults |= IMU_FAULT_DATA_INVALID | IMU_FAULT_FIFO_GAP;
    }
    pipeline->last_input_sequence = input->sequence;
    pipeline->have_input_sequence = true;

    IMU_PIPELINE_PROFILE_NEXT(
        profile_cycles, IMU_PIPELINE_PROFILE_INGEST_VALIDATE_FIFO);
    if (sequence_gap || reset_changed ||
        (input->flags &
         (IMU_PIPELINE_INPUT_FIFO_GAP |
          IMU_PIPELINE_INPUT_FIFO_OVERFLOW |
          IMU_PIPELINE_INPUT_TIMESTAMP_ERROR)) != 0u) {
        imu_antialias_filter_reset(&pipeline->gyro_antialias);
        imu_antialias_filter_reset(&pipeline->accel_antialias);
    }
    source_link_valid =
        (input->flags & IMU_PIPELINE_INPUT_ONLINE) != 0u &&
        (input->flags &
         (IMU_PIPELINE_INPUT_TRANSFER_ERROR |
          IMU_PIPELINE_INPUT_CONFIG_ERROR |
          IMU_PIPELINE_INPUT_RUNTIME_CONFIG_ERROR |
          IMU_PIPELINE_INPUT_RECOVERY_EXHAUSTED)) == 0u;
    gyro_input_usable =
        source_link_valid && gyro_finite &&
        (input->flags & IMU_PIPELINE_INPUT_GYRO_CLIPPED) == 0u;
    accel_input_usable =
        source_link_valid && accel_finite &&
        (input->flags & IMU_PIPELINE_INPUT_ACCEL_CLIPPED) == 0u;
    immediate_invalid_publication =
        !gyro_input_usable || !accel_input_usable;
    if (gyro_input_usable) {
        gyro_filter_valid = imu_antialias_filter_update(
            &pipeline->gyro_antialias, input->gyro_flu_rad_s,
            &control_gyro);
    }
    if (!gyro_filter_valid) {
        faults |= IMU_FAULT_DATA_INVALID;
        imu_antialias_filter_reset(&pipeline->gyro_antialias);
    }
    if (accel_input_usable) {
        accel_filter_valid = imu_antialias_filter_update(
            &pipeline->accel_antialias,
            input->specific_force_flu_m_s2, &control_accel);
    }
    if (!accel_filter_valid) {
        faults |= IMU_FAULT_DATA_INVALID;
        imu_antialias_filter_reset(&pipeline->accel_antialias);
    }

    IMU_PIPELINE_PROFILE_NEXT(
        profile_cycles, IMU_PIPELINE_PROFILE_INGEST_FILTER);
    sensor_update = imu_tick_unwrapper_update(
        &pipeline->sensor_time, input->sensor_timestamp_us, &sensor_time_us);
    sensor_time_valid = imu_tick_update_is_accepted(sensor_update) &&
                        sensor_update != IMU_TICK_GAP &&
                        (input->flags & IMU_PIPELINE_INPUT_TIMESTAMP_ERROR) == 0u;
    if (!sensor_time_valid) {
        faults |= IMU_FAULT_TIMESTAMP;
        immediate_invalid_publication = true;
    }
    previous_irq_time_us = pipeline->last_sample_irq_time_us;
    previous_dma_time_us = pipeline->last_sample_dma_time_us;
    previous_health_time_us = pipeline->have_health_time ?
        pipeline->last_health_time_us : pipeline->health.last_update_us;
    pending_time_sync_invalid_before_input =
        pipeline->pending_time_sync_invalid;
    pending_before_input = pipeline->pending_faults;
    pending_gyro_uncalibrated_before_input =
        pipeline->pending_gyro_uncalibrated;
    pending_accel_uncalibrated_before_input =
        pipeline->pending_accel_uncalibrated;
    /*
     * Latch the previously qualified clock slope before observing this
     * endpoint. A rate learned at the end of a FIFO batch therefore applies
     * uniformly to subsequent intervals, never retrospectively to only the
     * final interval of the batch.
     */
    if (!refresh_preintegration_clock_rate(pipeline)) {
        return publish_internal_processing_failure(
            pipeline,
            pending_before_input | faults |
                IMU_FAULT_TIMESTAMP | IMU_FAULT_INTERNAL);
    }
    IMU_PIPELINE_PROFILE_NEXT(
        profile_cycles, IMU_PIPELINE_PROFILE_INGEST_CLOCK_PREPARE);
    time_result = update_clock(
        pipeline, input, fifo_result, sensor_time_us,
        sensor_time_valid);
    if (time_result.timestamp_fault) {
        faults |= IMU_FAULT_TIMESTAMP;
    }
    IMU_PIPELINE_PROFILE_NEXT(
        profile_cycles, IMU_PIPELINE_PROFILE_INGEST_CLOCK_UPDATE);
    sample = make_core_sample(pipeline, input, control_gyro, control_accel,
                              sensor_time_us,
                              sensor_time_valid,
                              time_result.mapped_mcu_time_us,
                              time_result.mcu_time_valid,
                              gyro_input_usable && gyro_filter_valid,
                              accel_input_usable && accel_filter_valid,
                              source_link_valid &&
                                  isfinite(input->temperature_c) &&
                                  (input->flags &
                                   IMU_PIPELINE_INPUT_TEMPERATURE_VALID) != 0u);
    if (sequence_gap || reset_changed) {
        sample.flags |= IMU_SAMPLE_FLAG_FIFO_GAP;
    }

    gyro_calibrated =
        (input->flags &
         IMU_PIPELINE_INPUT_GYRO_CALIBRATED) != 0u;
    accel_calibrated =
        (input->flags &
         IMU_PIPELINE_INPUT_ACCEL_CALIBRATED) != 0u;
    IMU_PIPELINE_PROFILE_NEXT(
        profile_cycles, IMU_PIPELINE_PROFILE_INGEST_SAMPLE);
    push_result = imu_preintegrator_push(&pipeline->preintegrator, &sample);
    if (push_result == IMU_PREINTEGRATOR_WINDOW_FULL) {
        if (!imu_preintegrator_take(&pipeline->preintegrator,
                                    &work->private_increment)) {
            return publish_internal_processing_failure(
                pipeline, pending_before_input | faults);
        }
        /*
         * WINDOW_FULL does not consume the current sample. Retry exactly
         * once after draining the bounded window so no sensor interval is
         * silently dropped. The normal cadence publishes before this path.
         */
        push_result = imu_preintegrator_push(
            &pipeline->preintegrator, &sample);
        if (push_result == IMU_PREINTEGRATOR_INVALID_ARGUMENT ||
            push_result == IMU_PREINTEGRATOR_WINDOW_FULL) {
            return publish_internal_processing_failure(
                pipeline, pending_before_input | faults);
        }
        start_increment_publication(
            pipeline, input, work,
            previous_irq_time_us, previous_dma_time_us,
            previous_health_time_us,
            pending_before_input | IMU_FAULT_INTERNAL,
            false,
            !pending_gyro_uncalibrated_before_input,
            !pending_accel_uncalibrated_before_input,
            false, pending_time_sync_invalid_before_input,
            defer_estimator);
        /*
         * WINDOW_FULL did not consume the current sample until after the
         * previous window was taken. Its faults therefore belong to the new
         * processing window, not the forced invalid publication above.
         */
        pipeline->pending_faults = faults;
        pipeline->pending_gyro_uncalibrated = !gyro_calibrated;
        pipeline->pending_accel_uncalibrated = !accel_calibrated;
        pipeline->pending_time_sync_invalid =
            time_result.invalidate_time_sync;
        complete_pending_calibration_boundary(pipeline);
        return true;
    }

    IMU_PIPELINE_PROFILE_NEXT(
        profile_cycles, IMU_PIPELINE_PROFILE_INGEST_PREINTEGRATE);
    pipeline->pending_faults = pending_before_input | faults;
    pipeline->pending_gyro_uncalibrated =
        pending_gyro_uncalibrated_before_input ||
        !gyro_calibrated;
    pipeline->pending_accel_uncalibrated =
        pending_accel_uncalibrated_before_input ||
        !accel_calibrated;
    pipeline->pending_time_sync_invalid =
        pending_time_sync_invalid_before_input ||
        time_result.invalidate_time_sync;
    should_publish =
        push_result == IMU_PREINTEGRATOR_GAP ||
        immediate_invalid_publication ||
        pipeline->preintegrator.interval_count >=
            (pipeline->config.acquisition_hz / pipeline->config.output_hz);
    if (!should_publish ||
        !imu_preintegrator_take(&pipeline->preintegrator,
                                &work->private_increment)) {
        if (pipeline->calibration_boundary_pending) {
            publish_calibration_boundary(pipeline);
            complete_pending_calibration_boundary(pipeline);
            return true;
        }
        return false;
    }

    raw_valid = gyro_input_usable && gyro_filter_valid &&
                accel_input_usable && accel_filter_valid;
    temperature_valid = isfinite(input->temperature_c) &&
        (input->flags & IMU_PIPELINE_INPUT_TEMPERATURE_VALID) != 0u;
    start_increment_publication(
        pipeline, input, work,
        time_result.irq_time_us,
        time_result.dma_time_us,
        time_result.health_time_us,
        pipeline->pending_faults,
        raw_valid,
        !pipeline->pending_gyro_uncalibrated,
        !pipeline->pending_accel_uncalibrated,
        temperature_valid,
        pipeline->pending_time_sync_invalid,
        defer_estimator);
    pipeline->pending_faults = 0u;
    pipeline->pending_gyro_uncalibrated = false;
    pipeline->pending_accel_uncalibrated = false;
    pipeline->pending_time_sync_invalid = false;
    complete_pending_calibration_boundary(pipeline);
    IMU_PIPELINE_PROFILE_NEXT(
        profile_cycles, IMU_PIPELINE_PROFILE_INGEST_PUBLICATION);
    return true;
}

bool imu_pipeline_push(imu_pipeline_t *pipeline,
                       const imu_pipeline_input_t *input)
{
    imu_pipeline_transaction_work_t work;
    return pipeline_push_internal(pipeline, input, &work, false);
}

static bool transaction_begin_internal(
    imu_pipeline_transaction_t *transaction,
    const imu_pipeline_t *committed,
    const imu_pipeline_input_t *input,
    bool allow_cached_candidate)
{
    bool reuse_candidate = false;

    if (transaction == NULL || committed == NULL || input == NULL ||
        !committed->initialized || committed->output_ready) {
        return false;
    }
    if (allow_cached_candidate) {
        if (transaction->private_cache_magic !=
                IMU_PIPELINE_TRANSACTION_CACHE_MAGIC ||
            transaction->phase !=
                IMU_PIPELINE_TRANSACTION_PHASE_IDLE) {
            return false;
        }
        reuse_candidate =
            transaction->private_cache_valid &&
            transaction->private_cache_origin == committed &&
            transaction->private_cache_state_generation ==
                committed->state_generation;
        if (reuse_candidate) {
            if (transaction->private_cache_hit_count != UINT32_MAX) {
                transaction->private_cache_hit_count++;
            }
            IMU_PIPELINE_PROFILE_EVENT(
                IMU_PIPELINE_PROFILE_TRANSACTION_CACHE_HIT);
        } else if (transaction->private_cache_miss_count != UINT32_MAX) {
            transaction->private_cache_miss_count++;
            IMU_PIPELINE_PROFILE_EVENT(
                IMU_PIPELINE_PROFILE_TRANSACTION_CACHE_MISS);
        }
    } else {
        /*
         * The legacy API accepts arbitrary caller storage. Clear the opt-in
         * marker before any commit can inspect cache metadata.
         */
        transaction->private_cache_magic = 0u;
        transaction->private_cache_valid = false;
    }

    /*
     * Invalidate the candidate before reuse. Only the deferred flag is read
     * on a step with no publication. Otherwise take() fills the increment,
     * and each stage initializes its outputs before the next stage uses them.
     */
    transaction->phase = IMU_PIPELINE_TRANSACTION_PHASE_IDLE;
    transaction->private_origin = NULL;
    transaction->private_origin_state_generation = 0u;
    transaction->private_work.private_publication_deferred = false;
    transaction->private_work.private_settings_unchanged = reuse_candidate;
    if (!reuse_candidate) {
        copy_pipeline_state(
            &transaction->private_candidate, committed, false);
    }
    /*
     * From this point the candidate is mutable. It cannot be reused after a
     * cancellation or failed commit; successful commit reauthorizes it below.
     */
    transaction->private_cache_valid = false;
    transaction->private_origin = committed;
    transaction->private_input = *input;
    transaction->private_origin_state_generation =
        committed->state_generation;
    transaction->phase = IMU_PIPELINE_TRANSACTION_PHASE_INGEST;
    return true;
}

bool imu_pipeline_transaction_begin(
    imu_pipeline_transaction_t *transaction,
    const imu_pipeline_t *committed,
    const imu_pipeline_input_t *input)
{
    return transaction_begin_internal(
        transaction, committed, input, false);
}

void imu_pipeline_transaction_init(
    imu_pipeline_transaction_t *transaction)
{
    if (transaction == NULL) {
        return;
    }
    memset(transaction, 0, sizeof(*transaction));
    transaction->private_cache_magic =
        IMU_PIPELINE_TRANSACTION_CACHE_MAGIC;
}

bool imu_pipeline_transaction_begin_cached(
    imu_pipeline_transaction_t *transaction,
    const imu_pipeline_t *committed,
    const imu_pipeline_input_t *input)
{
    return transaction_begin_internal(
        transaction, committed, input, true);
}

imu_pipeline_t *imu_pipeline_transaction_candidate(
    imu_pipeline_transaction_t *transaction)
{
    if (transaction == NULL ||
        transaction->phase !=
            IMU_PIPELINE_TRANSACTION_PHASE_INGEST ||
        transaction->private_work.private_publication_deferred) {
        return NULL;
    }
    /* A caller with a writable view may replace any settings. */
    transaction->private_work.private_settings_unchanged = false;
    return &transaction->private_candidate;
}

const imu_pipeline_t *imu_pipeline_transaction_prepared(
    const imu_pipeline_transaction_t *transaction)
{
    if (transaction == NULL ||
        transaction->phase != IMU_PIPELINE_TRANSACTION_PHASE_COMMIT_READY) {
        return NULL;
    }
    return &transaction->private_candidate;
}

imu_pipeline_input_t *imu_pipeline_transaction_input_candidate(
    imu_pipeline_transaction_t *transaction)
{
    if (transaction == NULL ||
        transaction->phase !=
            IMU_PIPELINE_TRANSACTION_PHASE_INGEST ||
        transaction->private_work.private_publication_deferred) {
        return NULL;
    }
    return &transaction->private_input;
}

bool imu_pipeline_transaction_adopt_prepared_output(
    imu_pipeline_transaction_t *transaction)
{
    if (transaction == NULL ||
        transaction->phase !=
            IMU_PIPELINE_TRANSACTION_PHASE_INGEST ||
        transaction->private_work.private_publication_deferred ||
        !transaction->private_candidate.output_ready) {
        return false;
    }
    transaction->phase =
        IMU_PIPELINE_TRANSACTION_PHASE_COMMIT_READY;
    return true;
}

bool imu_pipeline_transaction_output_ready(
    const imu_pipeline_transaction_t *transaction,
    bool *ready)
{
    const imu_pipeline_t *candidate =
        imu_pipeline_transaction_prepared(transaction);

    if (candidate == NULL || ready == NULL) {
        return false;
    }
    *ready = candidate->output_ready;
    return true;
}

imu_pipeline_transaction_step_result_t
imu_pipeline_transaction_step(
    imu_pipeline_transaction_t *transaction)
{
    imu_pipeline_t *candidate;
    imu_pipeline_transaction_work_t *work;

    if (transaction == NULL) {
        return IMU_PIPELINE_TRANSACTION_STEP_INVALID;
    }
    candidate = &transaction->private_candidate;
    work = &transaction->private_work;
    switch (transaction->phase) {
    case IMU_PIPELINE_TRANSACTION_PHASE_INGEST:
        if (candidate->output_ready) {
            transaction->phase =
                IMU_PIPELINE_TRANSACTION_PHASE_COMMIT_READY;
            return IMU_PIPELINE_TRANSACTION_STEP_READY;
        }
        (void)pipeline_push_internal(
            candidate, &transaction->private_input, work, true);
        if (!work->private_publication_deferred) {
            transaction->phase =
                IMU_PIPELINE_TRANSACTION_PHASE_COMMIT_READY;
            return IMU_PIPELINE_TRANSACTION_STEP_READY;
        }
        transaction->phase =
            IMU_PIPELINE_TRANSACTION_PHASE_VQF_GYRO;
        return IMU_PIPELINE_TRANSACTION_STEP_IN_PROGRESS;

    case IMU_PIPELINE_TRANSACTION_PHASE_VQF_GYRO:
        estimator_stage_gyro(candidate, work);
        transaction->phase =
            IMU_PIPELINE_TRANSACTION_PHASE_CONFIDENCE_STATIONARY;
        return IMU_PIPELINE_TRANSACTION_STEP_IN_PROGRESS;

    case IMU_PIPELINE_TRANSACTION_PHASE_CONFIDENCE_STATIONARY:
        estimator_stage_confidence_stationary(candidate, work);
        transaction->phase =
            IMU_PIPELINE_TRANSACTION_PHASE_VQF_ACCEL;
        return IMU_PIPELINE_TRANSACTION_STEP_IN_PROGRESS;

    case IMU_PIPELINE_TRANSACTION_PHASE_VQF_ACCEL:
        estimator_stage_accel(candidate, work);
        transaction->phase =
            IMU_PIPELINE_TRANSACTION_PHASE_PUBLISH_HEALTH;
        return IMU_PIPELINE_TRANSACTION_STEP_IN_PROGRESS;

    case IMU_PIPELINE_TRANSACTION_PHASE_PUBLISH_HEALTH:
        finish_increment_publication(
            candidate, &transaction->private_input, work);
        complete_pending_calibration_boundary(candidate);
        transaction->phase =
            IMU_PIPELINE_TRANSACTION_PHASE_COMMIT_READY;
        return IMU_PIPELINE_TRANSACTION_STEP_READY;

    case IMU_PIPELINE_TRANSACTION_PHASE_COMMIT_READY:
        return IMU_PIPELINE_TRANSACTION_STEP_READY;

    case IMU_PIPELINE_TRANSACTION_PHASE_IDLE:
    default:
        return IMU_PIPELINE_TRANSACTION_STEP_INVALID;
    }
}

imu_pipeline_transaction_phase_t
imu_pipeline_transaction_phase(
    const imu_pipeline_transaction_t *transaction)
{
    if (transaction == NULL) {
        return IMU_PIPELINE_TRANSACTION_PHASE_IDLE;
    }
    return transaction->phase;
}

static bool transaction_commit_is_valid(
    const imu_pipeline_transaction_t *transaction,
    const imu_pipeline_t *committed)
{
    return transaction != NULL && committed != NULL &&
        transaction->phase ==
            IMU_PIPELINE_TRANSACTION_PHASE_COMMIT_READY &&
        transaction->private_origin == committed &&
        committed->state_generation ==
            transaction->private_origin_state_generation;
}

static void transaction_publish(
    imu_pipeline_transaction_t *transaction,
    imu_pipeline_t *committed,
    bool took_output)
{
    const uint64_t generation =
        next_state_generation(committed->state_generation);

    /* Consuming an output advances the token once more, as in take_output. */
    transaction->private_candidate.state_generation =
        took_output ? next_state_generation(generation) : generation;
    copy_pipeline_state(
        committed, &transaction->private_candidate,
        transaction->private_work.private_settings_unchanged);
    transaction->phase = IMU_PIPELINE_TRANSACTION_PHASE_IDLE;
    transaction->private_origin = NULL;
    transaction->private_origin_state_generation = 0u;
    transaction->private_work.private_publication_deferred = false;
    if (transaction->private_cache_magic ==
            IMU_PIPELINE_TRANSACTION_CACHE_MAGIC) {
        transaction->private_cache_origin = committed;
        transaction->private_cache_state_generation =
            committed->state_generation;
        transaction->private_cache_valid = true;
    }
}

bool imu_pipeline_transaction_commit(
    imu_pipeline_transaction_t *transaction,
    imu_pipeline_t *committed)
{
    if (!transaction_commit_is_valid(transaction, committed)) {
        return false;
    }
    transaction_publish(transaction, committed, false);
    return true;
}

bool imu_pipeline_transaction_commit_and_take(
    imu_pipeline_transaction_t *transaction,
    imu_pipeline_t *committed,
    imu_pipeline_output_t *output,
    bool *have_output)
{
    if (output == NULL || have_output == NULL ||
        !transaction_commit_is_valid(transaction, committed)) {
        return false;
    }
    *have_output = transaction->private_candidate.output_ready;
    if (*have_output) {
        *output = transaction->private_candidate.output;
        transaction->private_candidate.output_ready = false;
    }
    transaction_publish(transaction, committed, *have_output);
    return true;
}

void imu_pipeline_transaction_cancel(
    imu_pipeline_transaction_t *transaction)
{
    if (transaction != NULL) {
        /*
         * Candidate data are unreachable while IDLE.  Retaining those bytes
         * avoids a large, latency-sensitive wipe on every normal sample while
         * preserving the rollback contract exactly: no candidate state is
         * copied into the committed pipeline.
         */
        transaction->phase = IMU_PIPELINE_TRANSACTION_PHASE_IDLE;
        transaction->private_origin = NULL;
        transaction->private_origin_state_generation = 0u;
        transaction->private_work.private_publication_deferred = false;
        transaction->private_cache_valid = false;
    }
}

bool imu_pipeline_report_fault_event(
    imu_pipeline_t *pipeline,
    const imu_pipeline_fault_event_t *event)
{
    imu_health_input_t health_input;
    imu_quatf_t preserved_q;
    imu_faults_t faults;
    imu_tick_update_t time_update;
    uint64_t irq_time_us = 0u;
    uint64_t health_time_us;
    bool discarded_gyro_anchor;
    bool reset_changed;

    if (pipeline == NULL || !pipeline->initialized || event == NULL ||
        event->faults == 0u ||
        (event->faults & ~IMU_FAULT_KNOWN_MASK) != 0u ||
        pipeline->output_ready) {
        return false;
    }
    pipeline->state_generation =
        next_state_generation(pipeline->state_generation);

    faults = pipeline->pending_faults |
             event->faults |
             IMU_FAULT_DATA_INVALID;
    preserved_q = pipeline->output.q_wb;
    time_update = imu_tick_unwrapper_update(
        &pipeline->irq_time, event->mcu_time_us, &irq_time_us);
    if (!imu_tick_update_is_accepted(time_update)) {
        faults |= IMU_FAULT_TIMESTAMP;
        irq_time_us = 0u;
    } else if (time_update == IMU_TICK_GAP) {
        faults |= IMU_FAULT_TIMESTAMP;
    }
    {
        bool health_timestamp_fault = false;

        health_time_us = select_health_time(
            pipeline, irq_time_us,
            imu_tick_update_is_accepted(time_update),
            0u, false, &health_timestamp_fault);
        if (health_timestamp_fault) {
            faults |= IMU_FAULT_TIMESTAMP;
        }
    }

    reset_changed = pipeline->have_reset_generation &&
                    event->reset_generation != pipeline->reset_generation;
    if (reset_changed) {
        imu_tick_unwrapper_init(
            &pipeline->sensor_time,
            (uint32_t)(8u * 1000000u /
                       pipeline->config.acquisition_hz));
        /*
         * event->reset_generation is a sensor reset. Preserve both MCU
         * timestamp unwrappers; time_update above has already advanced IRQ,
         * and the continuously running DMA clock shares that MCU epoch.
         */
        imu_clock_mapper_reset(&pipeline->clock);
        imu_fifo_batch_tracker_reset(&pipeline->fifo_batch);
        pipeline->active_batch_irq_time_us = 0u;
        pipeline->active_batch_dma_time_us = 0u;
        pipeline->active_batch_irq_time_valid = false;
        pipeline->active_batch_dma_time_valid = false;
        pipeline->last_sample_irq_time_us = 0u;
        pipeline->last_sample_dma_time_us = 0u;
        faults |= IMU_FAULT_COMMUNICATION;
    }
    pipeline->reset_generation = event->reset_generation;
    pipeline->have_reset_generation = true;

    discarded_gyro_anchor = pipeline->preintegrator.has_previous;
    reset_processing_window(pipeline);
    pipeline->accel_elapsed_known = false;
    (void)imu_accel_confidence_reject(
        &pipeline->confidence, 0.0f,
        (faults & IMU_FAULT_ACCEL_SATURATED) != 0u ?
            IMU_ACCEL_REJECT_CLIPPED :
            IMU_ACCEL_REJECT_GAP);
    reject_stationary_evidence(pipeline);
    if ((faults & IMU_PIPELINE_GYRO_INVALIDATING_FAULTS) != 0u ||
        reset_changed || discarded_gyro_anchor) {
        enter_reacquire(pipeline, true);
    } else {
        update_untrusted_estimator_state(pipeline);
    }
    pipeline->pending_faults = 0u;
    pipeline->pending_time_sync_invalid = false;
    pipeline->have_input_sequence = false;

    memset(&pipeline->output, 0, sizeof(pipeline->output));
    pipeline->output.sequence = pipeline->output_sequence++;
    pipeline->output.interval_end_time_us = health_time_us;
    pipeline->output.irq_time_us = irq_time_us;
    pipeline->output.q_wb = preserved_q;
    pipeline->output.active_faults = faults;
    pipeline->output.calibration_generation =
        pipeline->calibration_generation;
    pipeline->output.reset_generation = event->reset_generation;
    pipeline->output.profile_id = pipeline->config.public_profile_id;
    pipeline->output.accel_confidence =
        pipeline->confidence.confidence;
    pipeline->output.accel_reject_flags =
        pipeline->confidence.active_reject_flags;
    refresh_estimator_snapshot(pipeline);
    pipeline->output.q_wb = preserved_q;

    memset(&health_input, 0, sizeof(health_input));
    health_input.now_us = health_time_us;
    health_input.active_faults = faults;
    health_input.start_requested = true;
    pipeline->output.health_state =
        imu_health_update(&pipeline->health, &health_input);
    pipeline->output.active_faults = pipeline->health.active_faults;
    pipeline->output.latched_faults = pipeline->health.latched_faults;
    pipeline->output_ready = true;
    complete_pending_calibration_boundary(pipeline);
    return true;
}

bool imu_pipeline_take_output(imu_pipeline_t *pipeline,
                              imu_pipeline_output_t *output)
{
    if (pipeline == NULL || output == NULL || !pipeline->initialized ||
        !pipeline->output_ready) {
        return false;
    }
    *output = pipeline->output;
    pipeline->output_ready = false;
    pipeline->state_generation =
        next_state_generation(pipeline->state_generation);
    return true;
}

bool imu_pipeline_get_diagnostics(
    const imu_pipeline_t *pipeline,
    imu_pipeline_diagnostics_t *diagnostics)
{
    if (pipeline == NULL || diagnostics == NULL || !pipeline->initialized) {
        return false;
    }

    memset(diagnostics, 0, sizeof(*diagnostics));
    diagnostics->schema_version = IMU_PIPELINE_SCHEMA_VERSION;
    diagnostics->profile_id = pipeline->config.public_profile_id;
    diagnostics->clock_us_per_tick = pipeline->clock.us_per_tick;
    diagnostics->clock_rate_ppm =
        imu_clock_mapper_rate_ppm(&pipeline->clock);
    diagnostics->clock_last_residual_us =
        pipeline->clock.last_residual_us;
    diagnostics->clock_accepted_anchor_count =
        pipeline->clock.accepted_anchor_count;
    diagnostics->clock_rejected_anchor_count =
        pipeline->clock.rejected_anchor_count;
    diagnostics->clock_skipped_anchor_count =
        pipeline->clock_skipped_anchor_count;
    diagnostics->clock_rate_clamp_count =
        pipeline->clock_rate_clamp_count;
    diagnostics->sensor_timestamp_accepted_count =
        pipeline->sensor_time.accepted_count;
    diagnostics->sensor_timestamp_duplicate_count =
        pipeline->sensor_time.duplicate_count;
    diagnostics->sensor_timestamp_rejected_count =
        pipeline->sensor_time.rejected_count;
    diagnostics->fifo_accepted_sample_count =
        pipeline->fifo_batch.accepted_sample_count;
    diagnostics->fifo_completed_batch_count =
        pipeline->fifo_batch.completed_batch_count;
    diagnostics->fifo_rejected_sample_count =
        pipeline->fifo_batch.rejected_sample_count;
    diagnostics->fifo_reset_count =
        pipeline->fifo_batch.reset_count;
    diagnostics->fifo_resync_count =
        pipeline->fifo_batch.resync_count;
    diagnostics->health_transition_count =
        pipeline->health.transition_count;
    diagnostics->health_recovery_attempts =
        pipeline->health.recovery_attempts;
    diagnostics->trusted_accel_update_count =
        pipeline->trusted_accel_update_count;
    diagnostics->stationary_bootstrap_elapsed_us =
        pipeline->stationary_bootstrap_elapsed_us;
    diagnostics->stationary_accepted_sample_count =
        pipeline->stationary_detector.accepted_sample_count;
    diagnostics->stationary_rejected_sample_count =
        pipeline->stationary_detector.rejected_sample_count;
    diagnostics->stationary_completed_window_count =
        pipeline->stationary_detector.completed_window_count;
    diagnostics->stationary_transition_count =
        pipeline->stationary_detector.transition_count;
    diagnostics->estimator_generation =
        pipeline->estimator_generation;
    diagnostics->correction_age_us =
        pipeline->correction_age_us;
    diagnostics->reset_generation = pipeline->reset_generation;
    diagnostics->calibration_generation =
        pipeline->calibration_generation;
    diagnostics->health_state = pipeline->health.state;
    diagnostics->estimator_state =
        pipeline->estimator_state;
    diagnostics->fifo_state = pipeline->fifo_batch.state;
    diagnostics->last_fifo_result = pipeline->last_fifo_result;
    diagnostics->fifo_latched_fault =
        pipeline->fifo_batch.latched_fault;
    diagnostics->last_clock_anchor_result =
        pipeline->last_clock_anchor_result;
    diagnostics->accel_confidence = pipeline->confidence.confidence;
    diagnostics->stationary_gyro_mean_norm_rad_s =
        pipeline->stationary_detector.last_gyro_mean_norm_rad_s;
    diagnostics->stationary_gyro_vibration_rad_s =
        pipeline->stationary_detector.last_gyro_vibration_rad_s;
    diagnostics->stationary_accel_norm_error_m_s2 =
        pipeline->stationary_detector.last_accel_norm_error_m_s2;
    diagnostics->stationary_accel_vibration_m_s2 =
        pipeline->stationary_detector.last_accel_vibration_m_s2;
    diagnostics->stationary_jerk_rms_m_s3 =
        pipeline->stationary_detector.last_jerk_rms_m_s3;
    diagnostics->accel_reject_flags =
        pipeline->confidence.active_reject_flags;
    diagnostics->clock_synchronized =
        imu_clock_mapper_is_synchronized(&pipeline->clock);
    diagnostics->clock_anchor_result_valid =
        pipeline->have_clock_anchor_result;
    diagnostics->self_test_active =
        pipeline->health.self_test_active;
    diagnostics->stationary_detected =
        pipeline->stationary_detected;
    diagnostics->stationary_bootstrap_active =
        pipeline->stationary_bootstrap_active;
    return imu_vqf_get_diagnostics(&pipeline->vqf,
                                   &diagnostics->estimator);
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((cold, noinline))
#endif
bool imu_pipeline_get_runtime_diagnostics(
    const imu_pipeline_t *pipeline,
    imu_pipeline_runtime_diagnostics_t *diagnostics)
{
    imu_vqf_status_t estimator_status;

    if (pipeline == NULL || diagnostics == NULL || !pipeline->initialized) {
        return false;
    }
    memset(diagnostics, 0, sizeof(*diagnostics));

    estimator_status = imu_vqf_get_status(&pipeline->vqf);
    if ((estimator_status & IMU_VQF_STATUS_CONFIGURED) == 0u) {
        return false;
    }

    diagnostics->schema_version = IMU_PIPELINE_SCHEMA_VERSION;
    diagnostics->profile_id = pipeline->config.public_profile_id;
    diagnostics->clock_us_per_tick = pipeline->clock.us_per_tick;
    diagnostics->clock_rate_ppm =
        imu_clock_mapper_rate_ppm(&pipeline->clock);
    diagnostics->clock_last_residual_us =
        pipeline->clock.last_residual_us;
    diagnostics->clock_accepted_anchor_count =
        pipeline->clock.accepted_anchor_count;
    diagnostics->clock_rejected_anchor_count =
        pipeline->clock.rejected_anchor_count;
    diagnostics->sensor_timestamp_accepted_count =
        pipeline->sensor_time.accepted_count;
    diagnostics->sensor_timestamp_duplicate_count =
        pipeline->sensor_time.duplicate_count;
    diagnostics->sensor_timestamp_rejected_count =
        pipeline->sensor_time.rejected_count;
    diagnostics->health_transition_count =
        pipeline->health.transition_count;
    diagnostics->health_recovery_attempts =
        pipeline->health.recovery_attempts;
    diagnostics->trusted_accel_update_count =
        pipeline->trusted_accel_update_count;
    diagnostics->stationary_bootstrap_elapsed_us =
        pipeline->stationary_bootstrap_elapsed_us;
    diagnostics->stationary_accepted_sample_count =
        pipeline->stationary_detector.accepted_sample_count;
    diagnostics->stationary_rejected_sample_count =
        pipeline->stationary_detector.rejected_sample_count;
    diagnostics->stationary_completed_window_count =
        pipeline->stationary_detector.completed_window_count;
    diagnostics->stationary_transition_count =
        pipeline->stationary_detector.transition_count;
    diagnostics->estimator_generation =
        pipeline->estimator_generation;
    diagnostics->correction_age_us =
        pipeline->correction_age_us;
    diagnostics->reset_generation = pipeline->reset_generation;
    diagnostics->accel_confidence =
        pipeline->confidence.confidence;
    diagnostics->stationary_gyro_mean_norm_rad_s =
        pipeline->stationary_detector.last_gyro_mean_norm_rad_s;
    diagnostics->stationary_gyro_vibration_rad_s =
        pipeline->stationary_detector.last_gyro_vibration_rad_s;
    diagnostics->stationary_accel_norm_error_m_s2 =
        pipeline->stationary_detector.last_accel_norm_error_m_s2;
    diagnostics->stationary_accel_vibration_m_s2 =
        pipeline->stationary_detector.last_accel_vibration_m_s2;
    diagnostics->stationary_jerk_rms_m_s3 =
        pipeline->stationary_detector.last_jerk_rms_m_s3;
    diagnostics->accel_reject_flags =
        pipeline->confidence.active_reject_flags;
    diagnostics->estimator_status = estimator_status;
    diagnostics->estimator_sticky_status =
        pipeline->vqf.sticky_status;
    diagnostics->estimator_gyro_update_count =
        pipeline->vqf.gyro_update_count;
    diagnostics->estimator_accel_update_count =
        pipeline->vqf.accel_update_count;
    diagnostics->estimator_rejected_gyro_count =
        pipeline->vqf.rejected_gyro_count;
    diagnostics->estimator_rejected_accel_count =
        pipeline->vqf.rejected_accel_count;
    diagnostics->estimator_numeric_recovery_count =
        pipeline->vqf.numeric_recovery_count;
    diagnostics->estimator_state = pipeline->estimator_state;
    diagnostics->stationary_detected =
        pipeline->stationary_detected;
    diagnostics->stationary_bootstrap_active =
        pipeline->stationary_bootstrap_active;
    return true;
}
