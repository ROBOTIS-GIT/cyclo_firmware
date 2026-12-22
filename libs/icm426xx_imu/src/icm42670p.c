#include "icm42670p.h"

#include <stddef.h>
#include <string.h>

#include "cyclo_stm32_timebase.h"
#include "icm42688_fifo_codec.h"

#define ICM_DIR_READ                    0x80u
/*
 * The reset command may finish immediately before a 1 kHz HAL tick edge.
 * Waiting for only one observed millisecond tick could therefore permit
 * register access almost immediately.  Two tick transitions guarantee at
 * least one complete 1 ms quiet interval.  The shared microsecond timebase
 * cannot be used as the unconditional gate because it falls back to the same
 * HAL tick when a cycle counter is unavailable.
 */
#define ICM_RESET_QUIET_TICKS            2u
#define ICM_RESET_RETRY_MS              100u
#define ICM_RESET_TIMEOUT_MS            1000u
#define ICM_GYRO_RINGDOWN_GUARD_TIMEOUT_MS 1000u
/*
 * HAL ticks quantize the command interval to 1 ms. Five ticks leave margin
 * for boundary ordering while still rejecting a discontinuous microsecond
 * clock before the first self-test PWR_MGMT0 command.
 */
#define ICM_GYRO_RINGDOWN_CLOCK_SKEW_US 5000u
#define ICM42688_STARTUP_TIMEOUT_MS      1000u
#define ICM_MAX_RETRIES                 3u
#define ICM_MAX_CONSECUTIVE_ERRORS      8u
#define ICM_TEMP_UPDATE_MS              100u
#define ICM_REG_CHECK_INTERVAL_MS       50u
#define ICM42688_FIFO_READ_SAMPLES      ICM42670P_MAX_FIFO_READ_SAMPLES
#define ICM42688_FIFO_BACKLOG_RESET_SAMPLES 96u
#define ICM42688_FIFO_SAMPLE_SIZE       20u
#define ICM42688_FIFO_SIZE_BYTES        2048u
#define ICM_SPI_TIMEOUT_ITER            1000u
#ifndef ICM42688_ODR_HZ
#define ICM42688_ODR_HZ                 8000u
#endif

#if ICM42688_ODR_HZ == 8000u
#define ICM42688_SAMPLE_PERIOD_US       125u
#define REG88_GYRO_ODR_ACTIVE           0x03u
#define REG88_ACCEL_ODR_ACTIVE          0x03u
#define ICM42688_FIFO_WATERMARK_SAMPLES 8u
#elif ICM42688_ODR_HZ == 4000u
#define ICM42688_SAMPLE_PERIOD_US       250u
#define REG88_GYRO_ODR_ACTIVE           0x04u
#define REG88_ACCEL_ODR_ACTIVE          0x04u
#define ICM42688_FIFO_WATERMARK_SAMPLES 4u
#elif ICM42688_ODR_HZ == 2000u
#define ICM42688_SAMPLE_PERIOD_US       500u
#define REG88_GYRO_ODR_ACTIVE           0x05u
#define REG88_ACCEL_ODR_ACTIVE          0x05u
#define ICM42688_FIFO_WATERMARK_SAMPLES 2u
#elif ICM42688_ODR_HZ == 1000u
#define ICM42688_SAMPLE_PERIOD_US       1000u
#define REG88_GYRO_ODR_ACTIVE           0x06u
#define REG88_ACCEL_ODR_ACTIVE          0x06u
#define ICM42688_FIFO_WATERMARK_SAMPLES 1u
#else
#error "ICM42688_ODR_HZ must be 8000, 4000, 2000, or 1000"
#endif

#ifdef ICM_IMU_FIFO_WATERMARK
_Static_assert(ICM_IMU_FIFO_WATERMARK == ICM42688_FIFO_WATERMARK_SAMPLES,
               "build profile watermark and driver watermark differ");
#endif

#if ICM42688_USE_CLKIN_32KHZ && ICM42688_CLKIN_FREQUENCY_HZ != 32000u
#undef ICM42688_SAMPLE_PERIOD_US
#define ICM42688_SOURCE_RATE_HZ \
    (ICM42688_ODR_HZ * ICM42688_CLKIN_FREQUENCY_HZ / 32000u)
#define ICM42688_SAMPLE_PERIOD_US \
    ((1000000u + ICM42688_SOURCE_RATE_HZ / 2u) / ICM42688_SOURCE_RATE_HZ)
#else
#define ICM42688_SOURCE_RATE_HZ         ICM42688_ODR_HZ
#endif
#define ICM42688_FIFO_TS_MIN_US         ((ICM42688_SAMPLE_PERIOD_US * 2u) / 5u)
#define ICM42688_FIFO_TS_MAX_US         (ICM42688_SAMPLE_PERIOD_US * 2u)
#define ICM42688_FIFO_TS_SCALE_NUM      32u
#define ICM42688_FIFO_TS_SCALE_DEN      30u
#define ICM_ASYNC_PHASE_IDLE            0u
#define ICM_ASYNC_PHASE_WAIT_COUNT      1u
#define ICM_ASYNC_PHASE_WAIT_DATA       2u

#define REG_WHO_AM_I                    0x75u

#define REG88_DEVICE_CONFIG             0x11u
#define REG88_INT_CONFIG                0x14u
#define REG88_FIFO_CONFIG               0x16u
#define REG88_TEMP_DATA1                0x1du
#define REG88_ACCEL_DATA_X1             0x1fu
#define REG88_GYRO_DATA_X1              0x25u
#define REG88_INT_STATUS                0x2du
#define REG88_FIFO_COUNTH               0x2eu
#define REG88_FIFO_DATA                 0x30u
#define REG88_SIGNAL_PATH_RESET         0x4bu
#define REG88_INTF_CONFIG0              0x4cu
#define REG88_INTF_CONFIG1              0x4du
#define REG88_PWR_MGMT0                 0x4eu
#define REG88_GYRO_CONFIG0              0x4fu
#define REG88_ACCEL_CONFIG0             0x50u
#define REG88_GYRO_CONFIG1              0x51u
#define REG88_GYRO_ACCEL_CONFIG0        0x52u
#define REG88_ACCEL_CONFIG1             0x53u
#define REG88_TMST_CONFIG               0x54u
#define REG88_FIFO_CONFIG1              0x5fu
#define REG88_FIFO_CONFIG2              0x60u
#define REG88_FIFO_CONFIG3              0x61u
#define REG88_INT_CONFIG0               0x63u
#define REG88_INT_CONFIG1               0x64u
#define REG88_INT_SOURCE0               0x65u
#define REG88_INT_SOURCE1               0x66u
#define REG88_INT_SOURCE3               0x68u
#define REG88_INT_SOURCE4               0x69u
#define REG88_SELF_TEST_CONFIG          0x70u
#define REG88_WHO_AM_I                  0x75u
#define REG88_BANK_SEL                  0x76u

#define REG88_BANK1_GYRO_CONFIG_STATIC2 0x0bu
#define REG88_BANK1_GYRO_CONFIG_STATIC3 0x0cu
#define REG88_BANK1_GYRO_CONFIG_STATIC4 0x0du
#define REG88_BANK1_GYRO_CONFIG_STATIC5 0x0eu
#define REG88_BANK1_INTF_CONFIG5        0x7bu
#define REG88_BANK2_ACCEL_CONFIG_STATIC2 0x03u
#define REG88_BANK2_ACCEL_CONFIG_STATIC3 0x04u
#define REG88_BANK2_ACCEL_CONFIG_STATIC4 0x05u

#define BIT0                            (1u << 0)
#define BIT1                            (1u << 1)
#define BIT2                            (1u << 2)
#define BIT3                            (1u << 3)
#define BIT4                            (1u << 4)
#define BIT5                            (1u << 5)
#define BIT6                            (1u << 6)
#define BIT7                            (1u << 7)

#define INT_CONFIG_INT1_PUSH_PULL       BIT1
#define INT_CONFIG_INT1_ACTIVE_HIGH     BIT0
#define REG88_INT_CONFIG_INT2_LATCHED   BIT5
#define REG88_INT_CONFIG_INT2_PUSH_PULL BIT4
#define REG88_INT_CONFIG_INT2_ACTIVE_HIGH BIT3

#define PWR_GYRO_LOW_NOISE              (BIT3 | BIT2)
#define PWR_ACCEL_LOW_NOISE             (BIT1 | BIT0)
#define REG88_PWR_GYRO_MODE_MASK        (BIT3 | BIT2)
#define REG88_PWR_GYRO_MODE_STANDBY     BIT2
#define REG88_PWR_GYRO_MODE_LOW_NOISE   (BIT3 | BIT2)
#define REG88_PWR_ACCEL_MODE_MASK       (BIT1 | BIT0)
#define REG88_PWR_ACCEL_MODE_LOW_POWER  BIT1
#define REG88_PWR_ACCEL_MODE_LOW_NOISE  (BIT1 | BIT0)

#define GYRO_FS_2000_DPS                0x00u
#define GYRO_FS_CLEAR                   (BIT6 | BIT5)

#define ACCEL_FS_16G                    0x00u
#define ACCEL_FS_CLEAR                  (BIT6 | BIT5)

#define REG88_BANK0                     0u
#define REG88_BANK1                     BIT0
#define REG88_BANK2                     BIT1

#define REG88_DEVICE_SOFT_RESET         BIT0
#define REG88_INT_STATUS_RESET_DONE     BIT4
#define REG88_INT_STATUS_DATA_READY     BIT3
#define REG88_INT_STATUS_FIFO_FULL      BIT1
#define REG88_FIFO_CONFIG_BYPASS        0u
#define REG88_FIFO_CONFIG_STOP_ON_FULL  (BIT7 | BIT6)
#define REG88_INTF_FIFO_COUNT_ENDIAN    BIT5
#define REG88_INTF_SENSOR_DATA_ENDIAN   BIT4
#define REG88_INTF_DISABLE_I2C          (BIT1 | BIT0)
#define REG88_INTF_AFSR_SET             BIT6
#define REG88_INTF_AFSR_CLEAR           BIT7
#define REG88_INTF_RTC_MODE             BIT2
#define REG88_INTF_CLKSEL_AUTO          BIT0
#define REG88_INTF_CLKSEL_RESERVED      BIT1
#define REG88_GYRO_ODR_CLEAR_ACTIVE \
    ((uint8_t)(0x0fu & (uint8_t)~REG88_GYRO_ODR_ACTIVE))
#define REG88_ACCEL_ODR_CLEAR_ACTIVE \
    ((uint8_t)(0x0fu & (uint8_t)~REG88_ACCEL_ODR_ACTIVE))
#define REG88_GYRO_UI_FILT_ORD_CLEAR    (BIT3 | BIT2)
#define REG88_UI_FILT_BW_CLEAR          0xffu
#define REG88_ACCEL_UI_FILT_ORD_CLEAR   (BIT4 | BIT3)
#define REG88_TMST_ENABLE               (BIT4 | BIT2 | BIT0)
#define REG88_TMST_RES_RTC_TICK         BIT3
#define REG88_TMST_FSYNC_CLEAR          BIT1
#define REG88_FIFO_CFG1_ENABLE          (BIT5 | BIT4 | BIT2 | BIT1 | BIT0)
#define REG88_FIFO_CFG1_POLICY_CLEAR    (BIT6 | BIT3)
#define REG88_FIFO_CFG1_DATA_SOURCE_MASK \
    (BIT4 | BIT3 | BIT2 | BIT1 | BIT0)
#define REG88_INT_CLEAR_ON_FIFO_READ    BIT3
#define REG88_INT_CONFIG_MASK           (BIT5 | BIT4 | BIT3 | BIT2 | BIT1 | BIT0)
#define REG88_INT_CONFIG0_CLEAR_MASK    (BIT5 | BIT4 | BIT3 | BIT2 | BIT1 | BIT0)
#define REG88_INT_TPULSE_DURATION       BIT6
#define REG88_INT_TDEASSERT_DISABLE     BIT5
#define REG88_INT_ASYNC_RESET_CLEAR     BIT4
#define REG88_FIFO_THS_INT1_EN          BIT2
#define REG88_FIFO_FULL_INT1_EN         BIT1
#define REG88_UI_DRDY_INT1_EN           BIT3
#define REG88_FIFO_FULL_INT2_EN         BIT1
#define REG88_INT_SOURCE_FIFO_MASK      0x7fu
#define REG88_INT_SOURCE_MOTION_MASK    0x4fu
#define REG88_PIN9_FUNCTION_MASK        (BIT2 | BIT1)
#define REG88_PIN9_FUNCTION_CLKIN       BIT2
#define REG88_SIGNAL_FIFO_FLUSH         BIT1
#define REG88_FIFO_FLUSH_POLL_LIMIT     UINT8_C(8)
#define REG88_FIFO_HEADER_EMPTY         BIT7
#define REG88_FIFO_HEADER_ACCEL         BIT6
#define REG88_FIFO_HEADER_GYRO          BIT5
#define REG88_FIFO_HEADER_20BIT         BIT4
#define REG88_FIFO_HEADER_TIMESTAMP     (BIT3 | BIT2)
#define REG88_FIFO_HEADER_ODR_ACCEL     BIT1
#define REG88_FIFO_HEADER_ODR_GYRO      BIT0

#define REG88_GYRO_AAF_DIS_CLEAR        (BIT1 | BIT0)
#define REG88_GYRO_AAF_DELT_585_SET     (BIT3 | BIT2 | BIT0)
#define REG88_GYRO_AAF_DELT_585_CLEAR   (BIT5 | BIT4 | BIT1)
#define REG88_GYRO_AAF_DELTSQR_L_SET    (BIT7 | BIT5 | BIT3 | BIT1)
#define REG88_GYRO_AAF_DELTSQR_L_CLEAR  (BIT6 | BIT4 | BIT2 | BIT0)
#define REG88_GYRO_AAF_SHIFT_585_SET    BIT7
#define REG88_GYRO_AAF_SHIFT_585_CLEAR  (BIT6 | BIT5 | BIT4 | BIT3 | BIT2 | BIT1 | BIT0)
#define REG88_ACCEL_AAF_DELT_585_SET    (BIT4 | BIT3 | BIT1)
#define REG88_ACCEL_AAF_DELT_585_CLEAR  (BIT6 | BIT5 | BIT2 | BIT0)
#define REG88_ACCEL_AAF_DELTSQR_L_SET   (BIT7 | BIT5 | BIT3 | BIT1)
#define REG88_ACCEL_AAF_DELTSQR_L_CLEAR (BIT6 | BIT4 | BIT2 | BIT0)
#define REG88_ACCEL_AAF_SHIFT_585_SET   BIT7
#define REG88_ACCEL_AAF_SHIFT_585_CLEAR (BIT6 | BIT5 | BIT4 | BIT3 | BIT2 | BIT1 | BIT0)

/*
 * DS-000347 section 14.50 requires 8 us/no-deassert at 4 kHz and above. Below
 * 4 kHz it identifies 100 us pulse/minimum-deassert as the native setting.
 * INT1 remains pulsed at every rate; INT_ASYNC_RESET must be cleared for
 * proper pin operation.
 */
#define REG88_INT1_MODE_ACTIVE 0u
#if ICM42688_ODR_HZ >= 4000u
#define REG88_INT_CONFIG1_ACTIVE \
    (REG88_INT_TPULSE_DURATION | REG88_INT_TDEASSERT_DISABLE)
#define REG88_INT_CONFIG1_CLEAR REG88_INT_ASYNC_RESET_CLEAR
#else
#define REG88_INT_CONFIG1_ACTIVE 0u
#define REG88_INT_CONFIG1_CLEAR \
    (REG88_INT_TPULSE_DURATION | REG88_INT_TDEASSERT_DISABLE | \
     REG88_INT_ASYNC_RESET_CLEAR)
#endif

/*
 * At the production 1 kHz source rate, use one independent UI data-ready
 * pulse per sample and let FIFO provide latency buffering. FIFO-threshold
 * interrupt state can remain asserted across a count/data transaction and
 * strand a queued packet without a new edge. Characterization profiles keep
 * their multi-sample FIFO watermark interrupt so MCU wakeup remains 1 kHz.
 */
#if ICM42688_ODR_HZ == 1000u
#define REG88_PRIMARY_INT1_ACTIVE REG88_UI_DRDY_INT1_EN
#else
#define REG88_PRIMARY_INT1_ACTIVE REG88_FIFO_THS_INT1_EN
#endif

typedef struct {
    uint8_t bank;
    uint8_t reg;
    uint8_t set_bits;
    uint8_t clear_bits;
} reg_bank_cfg_t;

#if ICM42688_ENABLE_INT2_FIFO_FULL
#define REG88_INT_CONFIG_ACTIVE \
    (REG88_INT1_MODE_ACTIVE | INT_CONFIG_INT1_PUSH_PULL | \
     INT_CONFIG_INT1_ACTIVE_HIGH | \
     REG88_INT_CONFIG_INT2_LATCHED | \
     REG88_INT_CONFIG_INT2_PUSH_PULL | \
     REG88_INT_CONFIG_INT2_ACTIVE_HIGH)
#define REG88_INT_SOURCE3_ACTIVE REG88_FIFO_FULL_INT2_EN
#else
#define REG88_INT_CONFIG_ACTIVE \
    (REG88_INT1_MODE_ACTIVE | INT_CONFIG_INT1_PUSH_PULL | \
     INT_CONFIG_INT1_ACTIVE_HIGH)
#define REG88_INT_SOURCE3_ACTIVE 0u
#endif

#if ICM42688_USE_CLKIN_32KHZ
#define REG88_INTF_CONFIG1_ACTIVE \
    (REG88_INTF_AFSR_SET | REG88_INTF_RTC_MODE | \
     REG88_INTF_CLKSEL_AUTO)
#define REG88_INTF_CONFIG1_CLEAR \
    (REG88_INTF_AFSR_CLEAR | REG88_INTF_CLKSEL_RESERVED)
#define REG88_PIN9_FUNCTION_ACTIVE REG88_PIN9_FUNCTION_CLKIN
#define REG88_INT_SOURCE0_ACTIVE \
    (REG88_PRIMARY_INT1_ACTIVE | REG88_FIFO_FULL_INT1_EN)
#define REG88_TMST_CONFIG_ACTIVE \
    (REG88_TMST_ENABLE | REG88_TMST_RES_RTC_TICK)
#define REG88_TMST_CONFIG_CLEAR REG88_TMST_FSYNC_CLEAR
#else
#define REG88_INTF_CONFIG1_ACTIVE \
    (REG88_INTF_AFSR_SET | REG88_INTF_CLKSEL_AUTO)
#define REG88_INTF_CONFIG1_CLEAR \
    (REG88_INTF_AFSR_CLEAR | REG88_INTF_RTC_MODE | \
     REG88_INTF_CLKSEL_RESERVED)
#define REG88_PIN9_FUNCTION_ACTIVE 0u
#define REG88_INT_SOURCE0_ACTIVE REG88_PRIMARY_INT1_ACTIVE
#define REG88_TMST_CONFIG_ACTIVE REG88_TMST_ENABLE
#define REG88_TMST_CONFIG_CLEAR \
    (REG88_TMST_RES_RTC_TICK | REG88_TMST_FSYNC_CLEAR)
#endif

static const reg_bank_cfg_t icm42688_cfg[] = {
    { REG88_BANK0, REG88_INT_CONFIG,         REG88_INT_CONFIG_ACTIVE, (uint8_t)(REG88_INT_CONFIG_MASK & (uint8_t)~REG88_INT_CONFIG_ACTIVE) },
    { REG88_BANK0, REG88_FIFO_CONFIG,        REG88_FIFO_CONFIG_STOP_ON_FULL, 0u },
    { REG88_BANK0, REG88_INTF_CONFIG0,       REG88_INTF_FIFO_COUNT_ENDIAN | REG88_INTF_SENSOR_DATA_ENDIAN | REG88_INTF_DISABLE_I2C, 0u },
    { REG88_BANK0, REG88_GYRO_CONFIG0,       GYRO_FS_2000_DPS | REG88_GYRO_ODR_ACTIVE, GYRO_FS_CLEAR | REG88_GYRO_ODR_CLEAR_ACTIVE },
    { REG88_BANK0, REG88_ACCEL_CONFIG0,      ACCEL_FS_16G | REG88_ACCEL_ODR_ACTIVE, ACCEL_FS_CLEAR | REG88_ACCEL_ODR_CLEAR_ACTIVE },
    { REG88_BANK0, REG88_GYRO_CONFIG1,       0u, REG88_GYRO_UI_FILT_ORD_CLEAR },
    { REG88_BANK0, REG88_GYRO_ACCEL_CONFIG0, 0u, REG88_UI_FILT_BW_CLEAR },
    { REG88_BANK0, REG88_ACCEL_CONFIG1,      0u, REG88_ACCEL_UI_FILT_ORD_CLEAR },
    { REG88_BANK0, REG88_FIFO_CONFIG1,       REG88_FIFO_CFG1_ENABLE, REG88_FIFO_CFG1_POLICY_CLEAR },
    { REG88_BANK0, REG88_FIFO_CONFIG2,       ICM42688_FIFO_WATERMARK_SAMPLES * ICM42688_FIFO_SAMPLE_SIZE, 0u },
    { REG88_BANK0, REG88_FIFO_CONFIG3,       0u, 0u },
    { REG88_BANK0, REG88_INT_CONFIG0,        0u, REG88_INT_CONFIG0_CLEAR_MASK },
    { REG88_BANK0, REG88_INT_CONFIG1,        REG88_INT_CONFIG1_ACTIVE, REG88_INT_CONFIG1_CLEAR },
    { REG88_BANK0, REG88_INT_SOURCE0,        REG88_INT_SOURCE0_ACTIVE, (uint8_t)(REG88_INT_SOURCE_FIFO_MASK & (uint8_t)~REG88_INT_SOURCE0_ACTIVE) },
    { REG88_BANK0, REG88_INT_SOURCE1,        0u, REG88_INT_SOURCE_MOTION_MASK },
    { REG88_BANK0, REG88_INT_SOURCE3,        REG88_INT_SOURCE3_ACTIVE, (uint8_t)(REG88_INT_SOURCE_FIFO_MASK & (uint8_t)~REG88_INT_SOURCE3_ACTIVE) },
    { REG88_BANK0, REG88_INT_SOURCE4,        0u, REG88_INT_SOURCE_MOTION_MASK },
    { REG88_BANK1, REG88_BANK1_GYRO_CONFIG_STATIC2, 0u, REG88_GYRO_AAF_DIS_CLEAR },
    { REG88_BANK1, REG88_BANK1_GYRO_CONFIG_STATIC3, REG88_GYRO_AAF_DELT_585_SET, REG88_GYRO_AAF_DELT_585_CLEAR },
    { REG88_BANK1, REG88_BANK1_GYRO_CONFIG_STATIC4, REG88_GYRO_AAF_DELTSQR_L_SET, REG88_GYRO_AAF_DELTSQR_L_CLEAR },
    { REG88_BANK1, REG88_BANK1_GYRO_CONFIG_STATIC5, REG88_GYRO_AAF_SHIFT_585_SET, REG88_GYRO_AAF_SHIFT_585_CLEAR },
    { REG88_BANK2, REG88_BANK2_ACCEL_CONFIG_STATIC2, REG88_ACCEL_AAF_DELT_585_SET, REG88_ACCEL_AAF_DELT_585_CLEAR },
    { REG88_BANK2, REG88_BANK2_ACCEL_CONFIG_STATIC3, REG88_ACCEL_AAF_DELTSQR_L_SET, REG88_ACCEL_AAF_DELTSQR_L_CLEAR },
    { REG88_BANK2, REG88_BANK2_ACCEL_CONFIG_STATIC4, REG88_ACCEL_AAF_SHIFT_585_SET, REG88_ACCEL_AAF_SHIFT_585_CLEAR },
    /*
     * Clock/timestamp descriptors are deliberately last. In external-clock
     * builds the configuration loop verifies pin 9 as CLKIN and starts the
     * board clock between the first two writes, so neither RTC_MODE nor
     * RTC-tick timestamp resolution can precede a verified input waveform.
     */
    { REG88_BANK1, REG88_BANK1_INTF_CONFIG5, REG88_PIN9_FUNCTION_ACTIVE, (uint8_t)(REG88_PIN9_FUNCTION_MASK & (uint8_t)~REG88_PIN9_FUNCTION_ACTIVE) },
    { REG88_BANK0, REG88_INTF_CONFIG1,       REG88_INTF_CONFIG1_ACTIVE, REG88_INTF_CONFIG1_CLEAR },
    { REG88_BANK0, REG88_TMST_CONFIG,        REG88_TMST_CONFIG_ACTIVE, REG88_TMST_CONFIG_CLEAR },
};

/*
 * Keep the OFF->LN command out of the ordinary descriptor list so a future
 * table edit cannot accidentally place a sensor register write after it.
 */
static const reg_bank_cfg_t icm42688_power_cfg = {
    REG88_BANK0,
    REG88_PWR_MGMT0,
    PWR_GYRO_LOW_NOISE | PWR_ACCEL_LOW_NOISE,
    BIT5 | BIT4,
};

#define ICM42688_CONFIG_BANK0_LOW_START REG88_DEVICE_CONFIG
#define ICM42688_CONFIG_BANK0_LOW_LENGTH \
    (REG88_FIFO_CONFIG - ICM42688_CONFIG_BANK0_LOW_START + 1u)
#define ICM42688_CONFIG_BANK0_HIGH_START REG88_INTF_CONFIG0
#define ICM42688_CONFIG_BANK0_HIGH_LENGTH \
    (REG88_WHO_AM_I - ICM42688_CONFIG_BANK0_HIGH_START + 1u)
#define ICM42688_CONFIG_BANK1_START REG88_BANK1_GYRO_CONFIG_STATIC2
#define ICM42688_CONFIG_BANK1_LENGTH \
    (REG88_BANK1_GYRO_CONFIG_STATIC5 - ICM42688_CONFIG_BANK1_START + 1u)
#define ICM42688_CONFIG_BANK1_PIN9_START REG88_BANK1_INTF_CONFIG5
#define ICM42688_CONFIG_BANK1_PIN9_LENGTH 1u
#define ICM42688_CONFIG_BANK2_START REG88_BANK2_ACCEL_CONFIG_STATIC2
#define ICM42688_CONFIG_BANK2_LENGTH \
    (REG88_BANK2_ACCEL_CONFIG_STATIC4 - ICM42688_CONFIG_BANK2_START + 1u)

typedef struct {
    uint8_t before_bank0_low[ICM42688_CONFIG_BANK0_LOW_LENGTH];
    uint8_t expected_bank0_low[ICM42688_CONFIG_BANK0_LOW_LENGTH];
    uint8_t after_bank0_low[ICM42688_CONFIG_BANK0_LOW_LENGTH];
    uint8_t mask_bank0_low[ICM42688_CONFIG_BANK0_LOW_LENGTH];
    uint8_t before_bank0_high[ICM42688_CONFIG_BANK0_HIGH_LENGTH];
    uint8_t expected_bank0_high[ICM42688_CONFIG_BANK0_HIGH_LENGTH];
    uint8_t after_bank0_high[ICM42688_CONFIG_BANK0_HIGH_LENGTH];
    uint8_t mask_bank0_high[ICM42688_CONFIG_BANK0_HIGH_LENGTH];
    uint8_t before_bank1[ICM42688_CONFIG_BANK1_LENGTH];
    uint8_t expected_bank1[ICM42688_CONFIG_BANK1_LENGTH];
    uint8_t after_bank1[ICM42688_CONFIG_BANK1_LENGTH];
    uint8_t mask_bank1[ICM42688_CONFIG_BANK1_LENGTH];
    uint8_t before_bank1_pin9[ICM42688_CONFIG_BANK1_PIN9_LENGTH];
    uint8_t expected_bank1_pin9[ICM42688_CONFIG_BANK1_PIN9_LENGTH];
    uint8_t after_bank1_pin9[ICM42688_CONFIG_BANK1_PIN9_LENGTH];
    uint8_t mask_bank1_pin9[ICM42688_CONFIG_BANK1_PIN9_LENGTH];
    uint8_t before_bank2[ICM42688_CONFIG_BANK2_LENGTH];
    uint8_t expected_bank2[ICM42688_CONFIG_BANK2_LENGTH];
    uint8_t after_bank2[ICM42688_CONFIG_BANK2_LENGTH];
    uint8_t mask_bank2[ICM42688_CONFIG_BANK2_LENGTH];
    bool before_complete;
    bool after_complete;
} icm42688_config_capture_t;

static int16_t combine_i16(uint8_t msb, uint8_t lsb)
{
    return (int16_t)(((uint16_t)msb << 8) | lsb);
}

static uint32_t now_us(void)
{
    return cyclo_stm32_timebase_micros();
}

static uint32_t now_cycles(void)
{
    return cyclo_stm32_timebase_cycles_now();
}

static uint8_t config_mask_42688(const reg_bank_cfg_t *cfg)
{
    if (cfg->bank == REG88_BANK0 &&
        (cfg->reg == REG88_FIFO_CONFIG2 ||
         cfg->reg == REG88_FIFO_CONFIG3)) {
        return UINT8_MAX;
    }
    return (uint8_t)(cfg->set_bits | cfg->clear_bits);
}

static uint8_t config_expected_42688(const reg_bank_cfg_t *cfg,
                                     uint8_t before)
{
    if (cfg->bank == REG88_BANK0 &&
        (cfg->reg == REG88_FIFO_CONFIG2 ||
         cfg->reg == REG88_FIFO_CONFIG3)) {
        return cfg->set_bits;
    }
    return (uint8_t)((before & (uint8_t)~cfg->clear_bits) | cfg->set_bits);
}

static bool config_capture_slot_42688(
    icm42688_config_capture_t *capture,
    const reg_bank_cfg_t *cfg,
    uint8_t **before,
    uint8_t **expected,
    uint8_t **after,
    uint8_t **mask)
{
    uint8_t index;

    if (capture == NULL || cfg == NULL || before == NULL ||
        expected == NULL || after == NULL || mask == NULL) {
        return false;
    }
    if (cfg->bank == REG88_BANK0 &&
        cfg->reg >= ICM42688_CONFIG_BANK0_LOW_START &&
        cfg->reg < ICM42688_CONFIG_BANK0_LOW_START +
                       ICM42688_CONFIG_BANK0_LOW_LENGTH) {
        index = (uint8_t)(
            cfg->reg - ICM42688_CONFIG_BANK0_LOW_START);
        *before = &capture->before_bank0_low[index];
        *expected = &capture->expected_bank0_low[index];
        *after = &capture->after_bank0_low[index];
        *mask = &capture->mask_bank0_low[index];
        return true;
    }
    if (cfg->bank == REG88_BANK0 &&
        cfg->reg >= ICM42688_CONFIG_BANK0_HIGH_START &&
        cfg->reg < ICM42688_CONFIG_BANK0_HIGH_START +
                       ICM42688_CONFIG_BANK0_HIGH_LENGTH) {
        index = (uint8_t)(
            cfg->reg - ICM42688_CONFIG_BANK0_HIGH_START);
        *before = &capture->before_bank0_high[index];
        *expected = &capture->expected_bank0_high[index];
        *after = &capture->after_bank0_high[index];
        *mask = &capture->mask_bank0_high[index];
        return true;
    }
    if (cfg->bank == REG88_BANK1 &&
        cfg->reg >= ICM42688_CONFIG_BANK1_START &&
        cfg->reg < ICM42688_CONFIG_BANK1_START +
                       ICM42688_CONFIG_BANK1_LENGTH) {
        index = (uint8_t)(cfg->reg - ICM42688_CONFIG_BANK1_START);
        *before = &capture->before_bank1[index];
        *expected = &capture->expected_bank1[index];
        *after = &capture->after_bank1[index];
        *mask = &capture->mask_bank1[index];
        return true;
    }
    if (cfg->bank == REG88_BANK1 &&
        cfg->reg >= ICM42688_CONFIG_BANK1_PIN9_START &&
        cfg->reg < ICM42688_CONFIG_BANK1_PIN9_START +
                       ICM42688_CONFIG_BANK1_PIN9_LENGTH) {
        index = (uint8_t)(
            cfg->reg - ICM42688_CONFIG_BANK1_PIN9_START);
        *before = &capture->before_bank1_pin9[index];
        *expected = &capture->expected_bank1_pin9[index];
        *after = &capture->after_bank1_pin9[index];
        *mask = &capture->mask_bank1_pin9[index];
        return true;
    }
    if (cfg->bank == REG88_BANK2 &&
        cfg->reg >= ICM42688_CONFIG_BANK2_START &&
        cfg->reg < ICM42688_CONFIG_BANK2_START +
                       ICM42688_CONFIG_BANK2_LENGTH) {
        index = (uint8_t)(cfg->reg - ICM42688_CONFIG_BANK2_START);
        *before = &capture->before_bank2[index];
        *expected = &capture->expected_bank2[index];
        *after = &capture->after_bank2[index];
        *mask = &capture->mask_bank2[index];
        return true;
    }
    return false;
}

static bool prepare_config_masks_42688(
    icm42688_config_capture_t *capture)
{
    uint8_t *before;
    uint8_t *expected;
    uint8_t *after;
    uint8_t *mask;

    if (capture == NULL) {
        return false;
    }
    memset(capture->mask_bank0_low, 0,
           sizeof(capture->mask_bank0_low));
    memset(capture->mask_bank0_high, 0,
           sizeof(capture->mask_bank0_high));
    memset(capture->mask_bank1, 0,
           sizeof(capture->mask_bank1));
    memset(capture->mask_bank1_pin9, 0,
           sizeof(capture->mask_bank1_pin9));
    memset(capture->mask_bank2, 0,
           sizeof(capture->mask_bank2));

    for (uint8_t index = 0u;
         index < (uint8_t)(sizeof(icm42688_cfg) /
                           sizeof(icm42688_cfg[0]));
         ++index) {
        if (!config_capture_slot_42688(
                capture, &icm42688_cfg[index],
                &before, &expected, &after, &mask)) {
            return false;
        }
        (void)before;
        (void)expected;
        (void)after;
        *mask = config_mask_42688(&icm42688_cfg[index]);
    }
    if (!config_capture_slot_42688(
            capture, &icm42688_power_cfg,
            &before, &expected, &after, &mask)) {
        return false;
    }
    (void)before;
    (void)expected;
    (void)after;
    *mask = config_mask_42688(&icm42688_power_cfg);

    capture->mask_bank0_low[
        REG88_DEVICE_CONFIG -
        ICM42688_CONFIG_BANK0_LOW_START] =
            REG88_DEVICE_SOFT_RESET;
    capture->mask_bank0_high[
        REG88_SELF_TEST_CONFIG -
        ICM42688_CONFIG_BANK0_HIGH_START] = UINT8_C(0x7f);
    capture->mask_bank0_high[
        REG88_WHO_AM_I -
        ICM42688_CONFIG_BANK0_HIGH_START] = UINT8_MAX;
    return true;
}

#if ICM42688_ENABLE_CHARACTERIZATION_OBSERVERS
static void emit_config_snapshot_42688(
    icm42670p_t *dev,
    uint8_t bank,
    uint8_t start_address,
    const uint8_t *register_bytes,
    const uint8_t *comparison_masks,
    uint16_t register_length,
    icm42670p_config_snapshot_source_t source,
    icm42670p_config_snapshot_phase_t phase)
{
    const icm42670p_config_snapshot_t snapshot = {
        .mcu_time_us = now_us(),
        .reset_generation = dev->reset_count,
        .register_bank = bank,
        .start_address = start_address,
        .register_bytes = register_bytes,
        .comparison_masks = comparison_masks,
        .register_length = register_length,
        .source = source,
        .phase = phase,
        .complete_set = true,
        .in_band_observation = false,
    };

    if (dev->config_snapshot_observer != NULL) {
        dev->config_snapshot_observer(
            dev->config_snapshot_observer_user, &snapshot);
    }
}

static void emit_config_snapshots_before_42688(
    icm42670p_t *dev,
    const icm42688_config_capture_t *capture)
{
    if (capture == NULL || !capture->before_complete) {
        return;
    }
    emit_config_snapshot_42688(
        dev, REG88_BANK0, ICM42688_CONFIG_BANK0_LOW_START,
        capture->expected_bank0_low, capture->mask_bank0_low,
        ICM42688_CONFIG_BANK0_LOW_LENGTH,
        ICM42670P_CONFIG_SNAPSHOT_EXPECTED,
        ICM42670P_CONFIG_SNAPSHOT_BEFORE_CONFIG);
    emit_config_snapshot_42688(
        dev, REG88_BANK0, ICM42688_CONFIG_BANK0_HIGH_START,
        capture->expected_bank0_high, capture->mask_bank0_high,
        ICM42688_CONFIG_BANK0_HIGH_LENGTH,
        ICM42670P_CONFIG_SNAPSHOT_EXPECTED,
        ICM42670P_CONFIG_SNAPSHOT_BEFORE_CONFIG);
    emit_config_snapshot_42688(
        dev, REG88_BANK1, ICM42688_CONFIG_BANK1_START,
        capture->expected_bank1, capture->mask_bank1,
        ICM42688_CONFIG_BANK1_LENGTH,
        ICM42670P_CONFIG_SNAPSHOT_EXPECTED,
        ICM42670P_CONFIG_SNAPSHOT_BEFORE_CONFIG);
    emit_config_snapshot_42688(
        dev, REG88_BANK1, ICM42688_CONFIG_BANK1_PIN9_START,
        capture->expected_bank1_pin9, capture->mask_bank1_pin9,
        ICM42688_CONFIG_BANK1_PIN9_LENGTH,
        ICM42670P_CONFIG_SNAPSHOT_EXPECTED,
        ICM42670P_CONFIG_SNAPSHOT_BEFORE_CONFIG);
    emit_config_snapshot_42688(
        dev, REG88_BANK2, ICM42688_CONFIG_BANK2_START,
        capture->expected_bank2, capture->mask_bank2,
        ICM42688_CONFIG_BANK2_LENGTH,
        ICM42670P_CONFIG_SNAPSHOT_EXPECTED,
        ICM42670P_CONFIG_SNAPSHOT_BEFORE_CONFIG);
    emit_config_snapshot_42688(
        dev, REG88_BANK0, ICM42688_CONFIG_BANK0_LOW_START,
        capture->before_bank0_low, capture->mask_bank0_low,
        ICM42688_CONFIG_BANK0_LOW_LENGTH,
        ICM42670P_CONFIG_SNAPSHOT_PHYSICAL,
        ICM42670P_CONFIG_SNAPSHOT_BEFORE_CONFIG);
    emit_config_snapshot_42688(
        dev, REG88_BANK0, ICM42688_CONFIG_BANK0_HIGH_START,
        capture->before_bank0_high, capture->mask_bank0_high,
        ICM42688_CONFIG_BANK0_HIGH_LENGTH,
        ICM42670P_CONFIG_SNAPSHOT_PHYSICAL,
        ICM42670P_CONFIG_SNAPSHOT_BEFORE_CONFIG);
    emit_config_snapshot_42688(
        dev, REG88_BANK1, ICM42688_CONFIG_BANK1_START,
        capture->before_bank1, capture->mask_bank1,
        ICM42688_CONFIG_BANK1_LENGTH,
        ICM42670P_CONFIG_SNAPSHOT_PHYSICAL,
        ICM42670P_CONFIG_SNAPSHOT_BEFORE_CONFIG);
    emit_config_snapshot_42688(
        dev, REG88_BANK1, ICM42688_CONFIG_BANK1_PIN9_START,
        capture->before_bank1_pin9, capture->mask_bank1_pin9,
        ICM42688_CONFIG_BANK1_PIN9_LENGTH,
        ICM42670P_CONFIG_SNAPSHOT_PHYSICAL,
        ICM42670P_CONFIG_SNAPSHOT_BEFORE_CONFIG);
    emit_config_snapshot_42688(
        dev, REG88_BANK2, ICM42688_CONFIG_BANK2_START,
        capture->before_bank2, capture->mask_bank2,
        ICM42688_CONFIG_BANK2_LENGTH,
        ICM42670P_CONFIG_SNAPSHOT_PHYSICAL,
        ICM42670P_CONFIG_SNAPSHOT_BEFORE_CONFIG);
}

static void emit_config_snapshots_after_42688(
    icm42670p_t *dev,
    const icm42688_config_capture_t *capture)
{
    if (capture == NULL || !capture->after_complete) {
        return;
    }
    emit_config_snapshot_42688(
        dev, REG88_BANK0, ICM42688_CONFIG_BANK0_LOW_START,
        capture->after_bank0_low, capture->mask_bank0_low,
        ICM42688_CONFIG_BANK0_LOW_LENGTH,
        ICM42670P_CONFIG_SNAPSHOT_PHYSICAL,
        ICM42670P_CONFIG_SNAPSHOT_AFTER_CONFIG);
    emit_config_snapshot_42688(
        dev, REG88_BANK0, ICM42688_CONFIG_BANK0_HIGH_START,
        capture->after_bank0_high, capture->mask_bank0_high,
        ICM42688_CONFIG_BANK0_HIGH_LENGTH,
        ICM42670P_CONFIG_SNAPSHOT_PHYSICAL,
        ICM42670P_CONFIG_SNAPSHOT_AFTER_CONFIG);
    emit_config_snapshot_42688(
        dev, REG88_BANK1, ICM42688_CONFIG_BANK1_START,
        capture->after_bank1, capture->mask_bank1,
        ICM42688_CONFIG_BANK1_LENGTH,
        ICM42670P_CONFIG_SNAPSHOT_PHYSICAL,
        ICM42670P_CONFIG_SNAPSHOT_AFTER_CONFIG);
    emit_config_snapshot_42688(
        dev, REG88_BANK1, ICM42688_CONFIG_BANK1_PIN9_START,
        capture->after_bank1_pin9, capture->mask_bank1_pin9,
        ICM42688_CONFIG_BANK1_PIN9_LENGTH,
        ICM42670P_CONFIG_SNAPSHOT_PHYSICAL,
        ICM42670P_CONFIG_SNAPSHOT_AFTER_CONFIG);
    emit_config_snapshot_42688(
        dev, REG88_BANK2, ICM42688_CONFIG_BANK2_START,
        capture->after_bank2, capture->mask_bank2,
        ICM42688_CONFIG_BANK2_LENGTH,
        ICM42670P_CONFIG_SNAPSHOT_PHYSICAL,
        ICM42670P_CONFIG_SNAPSHOT_AFTER_CONFIG);
}

static void emit_config_snapshots_after_capture_42688(
    icm42670p_t *dev,
    const icm42688_config_capture_t *capture)
{
    if (capture == NULL || !capture->after_complete) {
        return;
    }
    emit_config_snapshot_42688(
        dev, REG88_BANK0, ICM42688_CONFIG_BANK0_LOW_START,
        capture->after_bank0_low, capture->mask_bank0_low,
        ICM42688_CONFIG_BANK0_LOW_LENGTH,
        ICM42670P_CONFIG_SNAPSHOT_PHYSICAL,
        ICM42670P_CONFIG_SNAPSHOT_AFTER_CAPTURE);
    emit_config_snapshot_42688(
        dev, REG88_BANK0, ICM42688_CONFIG_BANK0_HIGH_START,
        capture->after_bank0_high, capture->mask_bank0_high,
        ICM42688_CONFIG_BANK0_HIGH_LENGTH,
        ICM42670P_CONFIG_SNAPSHOT_PHYSICAL,
        ICM42670P_CONFIG_SNAPSHOT_AFTER_CAPTURE);
    emit_config_snapshot_42688(
        dev, REG88_BANK1, ICM42688_CONFIG_BANK1_START,
        capture->after_bank1, capture->mask_bank1,
        ICM42688_CONFIG_BANK1_LENGTH,
        ICM42670P_CONFIG_SNAPSHOT_PHYSICAL,
        ICM42670P_CONFIG_SNAPSHOT_AFTER_CAPTURE);
    emit_config_snapshot_42688(
        dev, REG88_BANK1, ICM42688_CONFIG_BANK1_PIN9_START,
        capture->after_bank1_pin9, capture->mask_bank1_pin9,
        ICM42688_CONFIG_BANK1_PIN9_LENGTH,
        ICM42670P_CONFIG_SNAPSHOT_PHYSICAL,
        ICM42670P_CONFIG_SNAPSHOT_AFTER_CAPTURE);
    emit_config_snapshot_42688(
        dev, REG88_BANK2, ICM42688_CONFIG_BANK2_START,
        capture->after_bank2, capture->mask_bank2,
        ICM42688_CONFIG_BANK2_LENGTH,
        ICM42670P_CONFIG_SNAPSHOT_PHYSICAL,
        ICM42670P_CONFIG_SNAPSHOT_AFTER_CAPTURE);
}

static void emit_fifo_int_status_observation_42688(
    icm42670p_t *dev,
    const icm42670p_int_status_observation_t *observation)
{
    const uint8_t comparison_mask = 0u;
    const icm42670p_config_snapshot_t snapshot = {
        .mcu_time_us = observation->mcu_time_us,
        .reset_generation = observation->reset_generation,
        .register_bank = REG88_BANK0,
        .start_address = REG88_INT_STATUS,
        .register_bytes = &observation->value,
        .comparison_masks = &comparison_mask,
        .register_length = 1u,
        .source = ICM42670P_CONFIG_SNAPSHOT_PHYSICAL,
        .phase = ICM42670P_CONFIG_SNAPSHOT_AFTER_CAPTURE,
        .complete_set = true,
        .in_band_observation = true,
    };

    if (dev->config_snapshot_observer != NULL) {
        dev->config_snapshot_observer(
            dev->config_snapshot_observer_user, &snapshot);
    }
}

static void emit_acquisition_startup_event_42688(
    icm42670p_t *dev,
    icm42670p_acquisition_startup_phase_t phase,
    uint32_t mcu_time_us,
    uint32_t detail,
    bool success)
{
    icm42670p_acquisition_startup_event_t event;

    if (dev == NULL || dev->acquisition_startup_observer == NULL) {
        return;
    }
    event.mcu_time_us = mcu_time_us;
    event.reset_generation = dev->reset_count;
    event.detail = detail;
    event.phase = phase;
    event.success = success;
    dev->acquisition_startup_observer(
        dev->acquisition_startup_observer_user, &event);
}
#else
#define emit_config_snapshots_before_42688(...) ((void)0)
#define emit_config_snapshots_after_42688(...) ((void)0)
#define emit_acquisition_startup_event_42688(...) ((void)0)
#endif

static void delay_us(uint32_t us)
{
    cyclo_stm32_timebase_delay_us(us);
}

static void record_transfer_error(icm42670p_t *dev);
static void clear_pending_samples(icm42670p_t *dev);
static void enter_error(icm42670p_t *dev);
static bool decode_fifo_42688_data(icm42670p_t *dev,
                                   const uint8_t *raw,
                                   uint8_t samples);
#if ICM42688_ENABLE_SELF_TEST
static bool self_test_runtime_reset(icm42670p_t *dev);
#endif
static void profile_observe_max(uint32_t cycles,
                                uint32_t *last_cycles,
                                uint32_t *max_cycles);
static void profile_observe_fifo_decode(icm42670p_t *dev,
                                        uint32_t cycles,
                                        uint8_t samples);
static void profile_observe_samples(uint32_t samples,
                                    uint32_t *last_samples,
                                    uint32_t *max_samples);

static void profile_observe_max(uint32_t cycles,
                                uint32_t *last_cycles,
                                uint32_t *max_cycles)
{
    if (last_cycles != NULL) {
        *last_cycles = cycles;
    }
    if (max_cycles != NULL && cycles > *max_cycles) {
        *max_cycles = cycles;
    }
}

static void profile_observe_fifo_decode(icm42670p_t *dev,
                                        uint32_t cycles,
                                        uint8_t samples)
{
    uint32_t pending_depth;

    if (dev == NULL) {
        return;
    }

    dev->profile_fifo_decode_last_cycles = cycles;
    if (cycles > dev->profile_fifo_decode_max_cycles) {
        dev->profile_fifo_decode_max_cycles = cycles;
    }
    dev->profile_fifo_decode_sum_cycles += cycles;
    dev->profile_fifo_decode_count++;
    dev->profile_fifo_decode_samples_last = samples;
    if ((uint32_t)samples > dev->profile_fifo_decode_samples_max) {
        dev->profile_fifo_decode_samples_max = samples;
    }
    if (samples == 0u) {
        dev->profile_fifo_decode_samples_0_count++;
    } else if (samples == 1u) {
        dev->profile_fifo_decode_samples_1_count++;
    } else if (samples == 2u) {
        dev->profile_fifo_decode_samples_2_count++;
    } else if (samples <= 4u) {
        dev->profile_fifo_decode_samples_3_4_count++;
    } else if (samples <= 8u) {
        dev->profile_fifo_decode_samples_5_8_count++;
    } else if (samples <= 16u) {
        dev->profile_fifo_decode_samples_9_16_count++;
    } else if (samples <= 32u) {
        dev->profile_fifo_decode_samples_17_32_count++;
    } else {
        dev->profile_fifo_decode_samples_over_32_count++;
    }
    dev->profile_fifo_decode_samples_sum += samples;

    pending_depth = 0u;
    if (dev->pending_count >= dev->pending_index) {
        pending_depth = (uint32_t)(dev->pending_count - dev->pending_index);
    }
    dev->profile_pending_depth_last = pending_depth;
    if (pending_depth > dev->profile_pending_depth_max) {
        dev->profile_pending_depth_max = pending_depth;
    }
}

static void profile_observe_samples(uint32_t samples,
                                    uint32_t *last_samples,
                                    uint32_t *max_samples)
{
    if (last_samples != NULL) {
        *last_samples = samples;
    }
    if (max_samples != NULL && samples > *max_samples) {
        *max_samples = samples;
    }
}

static void record_transfer_error(icm42670p_t *dev)
{
    dev->bad_transfer_count++;
    dev->error_count++;
    dev->consecutive_errors++;
    dev->status |= ICM42670P_STATUS_XFER_ERROR;
}

static void record_config_error(icm42670p_t *dev)
{
    dev->bad_register_count++;
    dev->error_count++;
    dev->consecutive_errors++;
    dev->status |= ICM42670P_STATUS_CFG_ERROR;
}

static bool blocking_spi_allowed(const icm42670p_t *dev)
{
    return dev != NULL &&
           dev->async_phase == ICM_ASYNC_PHASE_IDLE &&
           !dev->spi_recovery_failed;
}

static bool spi_recover(icm42670p_t *dev)
{
    SPI_TypeDef *spi;

    if (dev == NULL || dev->spi == NULL) {
        return false;
    }
    spi = dev->spi;
    for (uint32_t drained = 0u;
         drained < ICM42670P_SPI_RECOVERY_MAX_RX_BYTES &&
         LL_SPI_IsActiveFlag_RXNE(spi) != 0u;
         drained++) {
        (void)LL_SPI_ReceiveData8(spi);
    }
    if (LL_SPI_IsActiveFlag_OVR(spi) != 0u) {
        LL_SPI_ClearFlag_OVR(spi);
    }
    if (LL_SPI_IsActiveFlag_MODF(spi) != 0u) {
        LL_SPI_ClearFlag_MODF(spi);
    }
    if (LL_SPI_IsActiveFlag_CRCERR(spi) != 0u) {
        LL_SPI_ClearFlag_CRCERR(spi);
    }
    if (LL_SPI_IsActiveFlag_FRE(spi) != 0u) {
        LL_SPI_ClearFlag_FRE(spi);
    }
    dev->spi_recovery_failed =
        LL_SPI_IsActiveFlag_RXNE(spi) != 0u ||
        LL_SPI_IsActiveFlag_OVR(spi) != 0u ||
        LL_SPI_IsActiveFlag_MODF(spi) != 0u ||
        LL_SPI_IsActiveFlag_CRCERR(spi) != 0u ||
        LL_SPI_IsActiveFlag_FRE(spi) != 0u;
    return !dev->spi_recovery_failed;
}

static bool spi_begin_transfer(icm42670p_t *dev, uint16_t byte_count)
{
    if (byte_count == 0u) {
        return false;
    }
#if defined(SPI_CR1_CSTART)
    {
        uint32_t timeout = ICM_SPI_TIMEOUT_ITER;

    if (LL_SPI_IsEnabled(dev->spi) != 0u) {
        LL_SPI_Disable(dev->spi);
    }
    while (LL_SPI_IsActiveMasterTransfer(dev->spi) != 0u && timeout-- > 0u) {
    }
    if (LL_SPI_IsActiveMasterTransfer(dev->spi) != 0u) {
        record_transfer_error(dev);
        if (!spi_recover(dev)) {
            enter_error(dev);
        }
        return false;
    }
    }
#endif
    /*
     * Never start a transaction over residual RX data. A previous bounded
     * recovery may have failed while the peripheral kept asserting RXNE; only
     * a later clean bounded drain may release this fence.
     */
    if (!spi_recover(dev)) {
        record_transfer_error(dev);
        enter_error(dev);
        return false;
    }

#if defined(SPI_CR1_CSTART)
    LL_SPI_SetTransferSize(dev->spi, byte_count);
    LL_SPI_ClearFlag_EOT(dev->spi);
    LL_SPI_ClearFlag_TXTF(dev->spi);
    LL_SPI_Enable(dev->spi);
    LL_SPI_StartMasterTransfer(dev->spi);
#else
    (void)dev;
    (void)byte_count;
#endif
    return true;
}

static bool spi_end_transfer(icm42670p_t *dev)
{
#if defined(SPI_CR1_CSTART)
    uint32_t timeout = ICM_SPI_TIMEOUT_ITER;

    while (LL_SPI_IsActiveFlag_EOT(dev->spi) == 0u && timeout-- > 0u) {
    }
    if (LL_SPI_IsActiveFlag_EOT(dev->spi) == 0u) {
        record_transfer_error(dev);
        if (!spi_recover(dev)) {
            enter_error(dev);
        }
        return false;
    }
    LL_SPI_ClearFlag_EOT(dev->spi);
    LL_SPI_ClearFlag_TXTF(dev->spi);
    LL_SPI_Disable(dev->spi);
#else
    (void)dev;
#endif
    return true;
}

static void enter_reset(icm42670p_t *dev)
{
    if (dev->spi_recovery_failed && !spi_recover(dev)) {
        enter_error(dev);
        return;
    }
    if (dev->async_io.abort != NULL && dev->async_phase != ICM_ASYNC_PHASE_IDLE) {
        dev->async_io.abort(dev->async_io.user);
    }
#if ICM42688_ENABLE_SELF_TEST
    (void)self_test_runtime_reset(dev);
#endif
    dev->async_phase = ICM_ASYNC_PHASE_IDLE;
    dev->async_count_start_cycle = 0u;
    dev->async_data_start_cycle = 0u;
    clear_pending_samples(dev);
    dev->state = ICM42670P_STATE_RESET;
    dev->state_tick = HAL_GetTick();
    dev->retry = 0u;
    dev->consecutive_errors = 0u;
    dev->last_sample_us = 0u;
}

static void enter_error(icm42670p_t *dev)
{
    if (dev->async_io.abort != NULL && dev->async_phase != ICM_ASYNC_PHASE_IDLE) {
        dev->async_io.abort(dev->async_io.user);
    }
    dev->async_phase = ICM_ASYNC_PHASE_IDLE;
    clear_pending_samples(dev);
    dev->state = ICM42670P_STATE_ERROR;
    dev->state_tick = HAL_GetTick();
    dev->status &= (uint8_t)~ICM42670P_STATUS_ONLINE;
}

static void cs_low(icm42670p_t *dev)
{
    LL_GPIO_ResetOutputPin(dev->cs_port, dev->cs_pin);
}

static bool cs_high_checked(icm42670p_t *dev)
{
    uint32_t timeout = ICM_SPI_TIMEOUT_ITER;
    while (LL_SPI_IsActiveFlag_BSY(dev->spi) != 0u && timeout-- > 0u) {
    }
    LL_GPIO_SetOutputPin(dev->cs_port, dev->cs_pin);
    if (LL_SPI_IsActiveFlag_BSY(dev->spi) != 0u) {
        record_transfer_error(dev);
        if (!spi_recover(dev)) {
            enter_error(dev);
        }
        return false;
    }
    return true;
}

static bool spi_xfer_active(icm42670p_t *dev, uint8_t tx, uint8_t *rx)
{
    uint32_t timeout = ICM_SPI_TIMEOUT_ITER;

    while (LL_SPI_IsActiveFlag_TXE(dev->spi) == 0u && timeout-- > 0u) {
    }
    if (LL_SPI_IsActiveFlag_TXE(dev->spi) == 0u) {
        record_transfer_error(dev);
        if (!spi_recover(dev)) {
            enter_error(dev);
        }
        return false;
    }
    LL_SPI_TransmitData8(dev->spi, tx);

    timeout = ICM_SPI_TIMEOUT_ITER;
    while (LL_SPI_IsActiveFlag_RXNE(dev->spi) == 0u && timeout-- > 0u) {
    }
    if (LL_SPI_IsActiveFlag_RXNE(dev->spi) == 0u) {
        record_transfer_error(dev);
        if (!spi_recover(dev)) {
            enter_error(dev);
        }
        return false;
    }

    if (rx != NULL) {
        *rx = LL_SPI_ReceiveData8(dev->spi);
    } else {
        (void)LL_SPI_ReceiveData8(dev->spi);
    }

    return true;
}

static bool read_reg_checked(icm42670p_t *dev, uint8_t reg, uint8_t *value)
{
    bool ok;
    if (!blocking_spi_allowed(dev)) {
        return false;
    }
    cs_low(dev);
    ok = spi_begin_transfer(dev, 2u);
    ok = ok && spi_xfer_active(dev, reg | ICM_DIR_READ, NULL);
    ok = ok && spi_xfer_active(dev, 0xffu, value);
    ok = spi_end_transfer(dev) && ok;
    ok = cs_high_checked(dev) && ok;
    return ok;
}

static bool write_reg_checked(icm42670p_t *dev, uint8_t reg, uint8_t value)
{
    bool ok;
    if (!blocking_spi_allowed(dev)) {
        return false;
    }
    cs_low(dev);
    ok = spi_begin_transfer(dev, 2u);
    ok = ok && spi_xfer_active(dev, reg, NULL);
    ok = ok && spi_xfer_active(dev, value, NULL);
    ok = spi_end_transfer(dev) && ok;
    ok = cs_high_checked(dev) && ok;
    return ok;
}

static bool read_burst_checked(icm42670p_t *dev, uint8_t reg, uint8_t *out, uint16_t len)
{
    bool ok;
    if (!blocking_spi_allowed(dev) || out == NULL || len == 0u) {
        return false;
    }
    cs_low(dev);
    ok = spi_begin_transfer(dev, (uint16_t)(len + 1u));
    ok = ok && spi_xfer_active(dev, reg | ICM_DIR_READ, NULL);
    for (uint16_t i = 0u; i < len && ok; i++) {
        ok = spi_xfer_active(dev, 0xffu, &out[i]);
    }
    ok = spi_end_transfer(dev) && ok;
    ok = cs_high_checked(dev) && ok;
    return ok;
}

static bool select_bank_42688(icm42670p_t *dev, uint8_t bank)
{
    bool ok;

    if (!blocking_spi_allowed(dev)) {
        return false;
    }
    if (dev->reg_bank == bank) {
        return true;
    }

    cs_low(dev);
    ok = spi_begin_transfer(dev, 2u);
    ok = ok && spi_xfer_active(dev, REG88_BANK_SEL, NULL);
    ok = ok && spi_xfer_active(dev, bank, NULL);
    ok = spi_end_transfer(dev) && ok;
    ok = cs_high_checked(dev) && ok;
    if (ok) {
        dev->reg_bank = bank;
    }
    return ok;
}

static bool read_reg88_checked(icm42670p_t *dev, uint8_t bank, uint8_t reg, uint8_t *value)
{
    if (!select_bank_42688(dev, bank)) {
        return false;
    }
    return read_reg_checked(dev, reg, value);
}

static bool write_reg88_checked(icm42670p_t *dev, uint8_t bank, uint8_t reg, uint8_t value)
{
    if (!select_bank_42688(dev, bank)) {
        return false;
    }
    return write_reg_checked(dev, reg, value);
}

static bool read_burst88_checked(icm42670p_t *dev, uint8_t reg, uint8_t *out, uint16_t len)
{
    if (!select_bank_42688(dev, REG88_BANK0)) {
        return false;
    }
    return read_burst_checked(dev, reg, out, len);
}

static void spi_set_prescaler(icm42670p_t *dev, uint32_t prescaler)
{
    uint32_t was_enabled;

    if (!blocking_spi_allowed(dev) || dev->spi == NULL) {
        return;
    }

    was_enabled = LL_SPI_IsEnabled(dev->spi);
    if (was_enabled != 0u) {
        LL_SPI_Disable(dev->spi);
    }
    LL_SPI_SetBaudRatePrescaler(dev->spi, prescaler);
    if (was_enabled != 0u) {
        LL_SPI_Enable(dev->spi);
    }
}

static uint8_t native_status_from_status(const icm42670p_t *dev)
{
    uint8_t status = 0u;

    if ((dev->status & ICM42670P_STATUS_ONLINE) != 0u) {
        status |= ICM42670P_NATIVE_STATUS_ONLINE;
    }
    if ((dev->status & ICM42670P_STATUS_DATA_READY) != 0u) {
        status |= ICM42670P_NATIVE_STATUS_DATA_READY;
    }
    if ((dev->status & ICM42670P_STATUS_FIFO_ERROR) != 0u) {
        status |= ICM42670P_NATIVE_STATUS_FIFO_ERROR;
    }
    if ((dev->status & ICM42670P_STATUS_XFER_ERROR) != 0u) {
        status |= ICM42670P_NATIVE_STATUS_XFER_ERROR;
    }
    if ((dev->status & ICM42670P_STATUS_CFG_ERROR) != 0u) {
        status |= ICM42670P_NATIVE_STATUS_CFG_ERROR;
    }
    if (dev->chip == ICM42670P_CHIP_42688P) {
        status |= ICM42670P_NATIVE_STATUS_HIGH_RES;
    }
    status |= (uint8_t)(dev->native_status & ICM42670P_NATIVE_STATUS_COMPAT_CLIPPED);
    return status;
}

static void copy_latest_sample(const icm42670p_t *dev, icm42670p_sample_t *sample)
{
    icm42670p_self_test_status_t self_test_status;

    if (dev == NULL || sample == NULL) {
        return;
    }

    icm42670p_get_self_test_status(dev, &self_test_status);
    sample->timestamp_us = dev->last_sample_us;
    sample->sample_count = dev->sample_count;
    sample->native_update_count = dev->native_update_count;
    for (uint8_t i = 0u; i < 3u; i++) {
        sample->accel_g[i] = dev->accel_g[i];
        sample->gyro_rad_s[i] = dev->gyro_rad_s[i];
        sample->accel[i] = dev->accel[i];
        sample->gyro[i] = dev->gyro[i];
    }
    sample->temperature_cdeg = dev->temperature_cdeg;
    sample->status = dev->status;
    sample->native_status = native_status_from_status(dev);
    sample->clip_flags = dev->clip_flags;
    sample->who_am_i = dev->who_am_i;
    sample->fifo_timing_status = dev->fifo_timing_status;
    sample->sample_period_us = dev->sample_period_us;
    sample->source_rate_hz = dev->source_rate_hz;
    sample->fifo_timestamp_delta_us = dev->fifo_timestamp_delta_us;
    sample->fifo_timestamp_delta_min_us = dev->fifo_timestamp_delta_min_us;
    sample->fifo_timestamp_delta_max_us = dev->fifo_timestamp_delta_max_us;
    sample->fifo_max_backlog_samples = dev->fifo_max_backlog_samples;
    sample->fifo_invalid_timestamp_count = dev->fifo_invalid_timestamp_count;
    sample->fifo_backlog_reset_count = dev->fifo_backlog_reset_count;
    sample->fifo_skipped_sample_count = dev->fifo_skipped_sample_count;
    sample->bad_transfer_count = dev->bad_transfer_count;
    sample->config_error_count = dev->config_error_count;
    sample->fifo_overflow_count = dev->fifo_overflow_count;
    sample->fifo_reset_count = dev->fifo_reset_count;
    sample->self_test_reset_generation =
        self_test_status.reset_generation;
    sample->reset_generation = dev->reset_count;
    sample->fifo_batch_sequence = dev->fifo_batch_sequence;
    sample->irq_timestamp_us = dev->active_irq_timestamp_us;
    sample->dma_complete_timestamp_us = dev->dma_complete_timestamp_us;
    sample->irq_timestamp_valid = dev->active_irq_timestamp_valid;
    sample->irq_timestamp_sensor_edge =
        dev->active_irq_timestamp_valid &&
        dev->active_irq_data_ready_event_count != 0u &&
        dev->active_irq_data_ready_event_count ==
            dev->fifo_batch_count;
    sample->dma_complete_timestamp_valid =
        dev->dma_complete_timestamp_valid;
    sample->fifo_sensor_time_unwrapped_us =
        dev->fifo_sensor_time_unwrapped_us;
    sample->fifo_sensor_timestamp_raw = dev->fifo_sensor_timestamp_raw;
    sample->fifo_batch_index = dev->fifo_batch_index;
    sample->fifo_batch_count = dev->fifo_batch_count;
    sample->chip = dev->chip;
    sample->driver_state = dev->state;
    sample->recovery_attempt_count =
        dev->recovery_attempt_count;
    sample->spi_recovery_failed = dev->spi_recovery_failed;
    sample->self_test_started = self_test_status.started;
    sample->self_test_complete = self_test_status.complete;
    sample->self_test_passed = self_test_status.passed;
}

static void clear_pending_samples(icm42670p_t *dev)
{
    dev->pending_count = 0u;
    dev->pending_index = 0u;
}

static void compact_pending_samples(icm42670p_t *dev)
{
    uint8_t remaining;

    if (dev == NULL || dev->pending_index == 0u) {
        return;
    }
    if (dev->pending_index >= dev->pending_count) {
        clear_pending_samples(dev);
        return;
    }

    remaining = (uint8_t)(dev->pending_count - dev->pending_index);
    memmove(dev->pending,
            &dev->pending[dev->pending_index],
            (size_t)remaining * sizeof(dev->pending[0]));
    dev->pending_count = remaining;
    dev->pending_index = 0u;
}

static void append_pending_sample(icm42670p_t *dev)
{
    if (dev->pending_count >= (uint8_t)(sizeof(dev->pending) / sizeof(dev->pending[0]))) {
        dev->native_status |= ICM42670P_NATIVE_STATUS_COMPAT_CLIPPED;
        dev->fifo_skipped_sample_count++;
        return;
    }
    copy_latest_sample(dev, &dev->pending[dev->pending_count]);
    dev->pending_count++;
}

uint8_t icm42670p_read_reg(icm42670p_t *dev, uint8_t reg)
{
    uint8_t value = 0xffu;
    (void)read_reg_checked(dev, reg, &value);
    return value;
}

void icm42670p_write_reg(icm42670p_t *dev, uint8_t reg, uint8_t value)
{
    (void)write_reg_checked(dev, reg, value);
}

static bool read_register_range_42688(icm42670p_t *dev,
                                      uint8_t bank,
                                      uint8_t start_address,
                                      uint8_t *values,
                                      uint8_t length)
{
    uint8_t index;

    if (dev == NULL || values == NULL || length == 0u) {
        return false;
    }
    for (index = 0u; index < length; ++index) {
        if (!read_reg88_checked(
                dev, bank, (uint8_t)(start_address + index),
                &values[index])) {
            return false;
        }
    }
    return true;
}

static bool capture_config_before_42688(
    icm42670p_t *dev,
    icm42688_config_capture_t *capture)
{
    const uint8_t self_test_index =
        (uint8_t)(REG88_SELF_TEST_CONFIG -
                  ICM42688_CONFIG_BANK0_HIGH_START);
    const uint8_t who_am_i_index =
        (uint8_t)(REG88_WHO_AM_I -
                  ICM42688_CONFIG_BANK0_HIGH_START);

    if (capture == NULL ||
        !read_register_range_42688(
            dev, REG88_BANK0, ICM42688_CONFIG_BANK0_LOW_START,
            capture->before_bank0_low,
            ICM42688_CONFIG_BANK0_LOW_LENGTH) ||
        !read_register_range_42688(
            dev, REG88_BANK0, ICM42688_CONFIG_BANK0_HIGH_START,
            capture->before_bank0_high,
            ICM42688_CONFIG_BANK0_HIGH_LENGTH) ||
        !read_register_range_42688(
            dev, REG88_BANK1, ICM42688_CONFIG_BANK1_START,
            capture->before_bank1,
            ICM42688_CONFIG_BANK1_LENGTH) ||
        !read_register_range_42688(
            dev, REG88_BANK1, ICM42688_CONFIG_BANK1_PIN9_START,
            capture->before_bank1_pin9,
            ICM42688_CONFIG_BANK1_PIN9_LENGTH) ||
        !read_register_range_42688(
            dev, REG88_BANK2, ICM42688_CONFIG_BANK2_START,
            capture->before_bank2,
            ICM42688_CONFIG_BANK2_LENGTH)) {
        return false;
    }

    memcpy(capture->expected_bank0_low,
           capture->before_bank0_low,
           sizeof(capture->expected_bank0_low));
    memcpy(capture->expected_bank0_high,
           capture->before_bank0_high,
           sizeof(capture->expected_bank0_high));
    memcpy(capture->expected_bank1,
           capture->before_bank1,
           sizeof(capture->expected_bank1));
    memcpy(capture->expected_bank1_pin9,
           capture->before_bank1_pin9,
           sizeof(capture->expected_bank1_pin9));
    memcpy(capture->expected_bank2,
           capture->before_bank2,
           sizeof(capture->expected_bank2));

    capture->expected_bank0_low[
        REG88_DEVICE_CONFIG -
        ICM42688_CONFIG_BANK0_LOW_START] &=
            (uint8_t)~REG88_DEVICE_SOFT_RESET;
    capture->mask_bank0_low[
        REG88_DEVICE_CONFIG -
        ICM42688_CONFIG_BANK0_LOW_START] =
            REG88_DEVICE_SOFT_RESET;
    capture->expected_bank0_high[self_test_index] &=
        UINT8_C(0x80);
    capture->mask_bank0_high[self_test_index] = UINT8_C(0x7f);
    capture->expected_bank0_high[who_am_i_index] =
        ICM42688P_WHOAMI;
    capture->mask_bank0_high[who_am_i_index] = UINT8_MAX;
    return true;
}

static bool capture_config_after_42688(
    icm42670p_t *dev,
    icm42688_config_capture_t *capture)
{
    return capture != NULL &&
           read_register_range_42688(
               dev, REG88_BANK0, ICM42688_CONFIG_BANK0_LOW_START,
               capture->after_bank0_low,
               ICM42688_CONFIG_BANK0_LOW_LENGTH) &&
           read_register_range_42688(
               dev, REG88_BANK0, ICM42688_CONFIG_BANK0_HIGH_START,
               capture->after_bank0_high,
               ICM42688_CONFIG_BANK0_HIGH_LENGTH) &&
           read_register_range_42688(
               dev, REG88_BANK1, ICM42688_CONFIG_BANK1_START,
               capture->after_bank1,
               ICM42688_CONFIG_BANK1_LENGTH) &&
           read_register_range_42688(
               dev, REG88_BANK1, ICM42688_CONFIG_BANK1_PIN9_START,
               capture->after_bank1_pin9,
               ICM42688_CONFIG_BANK1_PIN9_LENGTH) &&
           read_register_range_42688(
               dev, REG88_BANK2, ICM42688_CONFIG_BANK2_START,
               capture->after_bank2,
               ICM42688_CONFIG_BANK2_LENGTH);
}

static bool prepare_expected_from_after_42688(
    icm42688_config_capture_t *capture)
{
    uint8_t *before;
    uint8_t *expected;
    uint8_t *after;
    uint8_t *mask;
    const uint8_t self_test_index =
        (uint8_t)(REG88_SELF_TEST_CONFIG -
                  ICM42688_CONFIG_BANK0_HIGH_START);
    const uint8_t who_am_i_index =
        (uint8_t)(REG88_WHO_AM_I -
                  ICM42688_CONFIG_BANK0_HIGH_START);

    if (capture == NULL || !prepare_config_masks_42688(capture)) {
        return false;
    }
    memcpy(capture->expected_bank0_low,
           capture->after_bank0_low,
           sizeof(capture->expected_bank0_low));
    memcpy(capture->expected_bank0_high,
           capture->after_bank0_high,
           sizeof(capture->expected_bank0_high));
    memcpy(capture->expected_bank1,
           capture->after_bank1,
           sizeof(capture->expected_bank1));
    memcpy(capture->expected_bank1_pin9,
           capture->after_bank1_pin9,
           sizeof(capture->expected_bank1_pin9));
    memcpy(capture->expected_bank2,
           capture->after_bank2,
           sizeof(capture->expected_bank2));

    for (uint8_t index = 0u;
         index < (uint8_t)(sizeof(icm42688_cfg) /
                           sizeof(icm42688_cfg[0]));
         ++index) {
        if (!config_capture_slot_42688(
                capture, &icm42688_cfg[index],
                &before, &expected, &after, &mask)) {
            return false;
        }
        (void)before;
        *expected =
            config_expected_42688(&icm42688_cfg[index], *after);
        *mask = config_mask_42688(&icm42688_cfg[index]);
    }
    if (!config_capture_slot_42688(
            capture, &icm42688_power_cfg,
            &before, &expected, &after, &mask)) {
        return false;
    }
    (void)before;
    *expected = PWR_GYRO_LOW_NOISE | PWR_ACCEL_LOW_NOISE;
    *mask = config_mask_42688(&icm42688_power_cfg);

    capture->expected_bank0_low[
        REG88_DEVICE_CONFIG -
        ICM42688_CONFIG_BANK0_LOW_START] &=
            (uint8_t)~REG88_DEVICE_SOFT_RESET;
    capture->expected_bank0_high[self_test_index] &=
        UINT8_C(0x80);
    capture->expected_bank0_high[who_am_i_index] =
        ICM42688P_WHOAMI;
    return true;
}

static bool masked_register_range_matches(const uint8_t *expected,
                                          const uint8_t *actual,
                                          const uint8_t *masks,
                                          uint8_t length)
{
    uint8_t index;

    if (expected == NULL || actual == NULL ||
        masks == NULL || length == 0u) {
        return false;
    }
    for (index = 0u; index < length; ++index) {
        if (((expected[index] ^ actual[index]) &
             masks[index]) != 0u) {
            return false;
        }
    }
    return true;
}

static bool captured_config_matches_42688(
    const icm42688_config_capture_t *capture)
{
    return capture != NULL &&
           masked_register_range_matches(
               capture->expected_bank0_low,
               capture->after_bank0_low,
               capture->mask_bank0_low,
               ICM42688_CONFIG_BANK0_LOW_LENGTH) &&
           masked_register_range_matches(
               capture->expected_bank0_high,
               capture->after_bank0_high,
               capture->mask_bank0_high,
               ICM42688_CONFIG_BANK0_HIGH_LENGTH) &&
           masked_register_range_matches(
               capture->expected_bank1,
               capture->after_bank1,
               capture->mask_bank1,
               ICM42688_CONFIG_BANK1_LENGTH) &&
           masked_register_range_matches(
               capture->expected_bank1_pin9,
               capture->after_bank1_pin9,
               capture->mask_bank1_pin9,
               ICM42688_CONFIG_BANK1_PIN9_LENGTH) &&
           masked_register_range_matches(
               capture->expected_bank2,
               capture->after_bank2,
               capture->mask_bank2,
               ICM42688_CONFIG_BANK2_LENGTH);
}

static bool reg88_set_clear_capture(
    icm42670p_t *dev,
    const reg_bank_cfg_t *cfg,
    icm42688_config_capture_t *capture)
{
    uint8_t value = 0u;
    uint8_t *before;
    uint8_t *expected;
    uint8_t *after;
    uint8_t *mask;

    if (!read_reg88_checked(dev, cfg->bank, cfg->reg, &value)) {
        return false;
    }
    if (!config_capture_slot_42688(
            capture, cfg, &before, &expected, &after, &mask)) {
        return false;
    }
    *before = value;
    *expected = config_expected_42688(cfg, value);
    *mask = config_mask_42688(cfg);
    (void)after;
    value = *expected;
    return write_reg88_checked(dev, cfg->bank, cfg->reg, value);
}

static bool set_fifo_interrupt_routes_42688(icm42670p_t *dev,
                                            bool enabled)
{
    bool ok = true;

    for (uint8_t index = 0u;
         index < (uint8_t)(sizeof(icm42688_cfg) /
                           sizeof(icm42688_cfg[0]));
         ++index) {
        const reg_bank_cfg_t *cfg = &icm42688_cfg[index];
        uint8_t value = 0u;

        if (cfg->bank != REG88_BANK0 ||
            (cfg->reg != REG88_INT_SOURCE0 &&
             cfg->reg != REG88_INT_SOURCE3)) {
            continue;
        }
        if (!read_reg88_checked(
                dev, cfg->bank, cfg->reg, &value)) {
            return false;
        }
        value &= (uint8_t)~REG88_INT_SOURCE_FIFO_MASK;
        if (enabled) {
            value |= cfg->set_bits;
        }
        ok = write_reg88_checked(
                 dev, cfg->bank, cfg->reg, value) &&
             ok;
    }
    return ok;
}

static bool check_bits(uint8_t value, uint8_t set_bits, uint8_t clear_bits)
{
    return ((value & set_bits) == set_bits) && ((value & clear_bits) == 0u);
}

static bool check_reg88(icm42670p_t *dev, const reg_bank_cfg_t *cfg)
{
    uint8_t value = 0u;
    if (!read_reg88_checked(dev, cfg->bank, cfg->reg, &value)) {
        return false;
    }
    if (cfg->bank == REG88_BANK0 &&
        (cfg->reg == REG88_FIFO_CONFIG2 || cfg->reg == REG88_FIFO_CONFIG3)) {
        return value == cfg->set_bits;
    }
    return check_bits(value, cfg->set_bits, cfg->clear_bits);
}

#if ICM42688_USE_CLKIN_32KHZ
static void increment_saturated_u32(uint32_t *value)
{
    if (value != NULL && *value != UINT32_MAX) {
        ++*value;
    }
}

static bool external_clock_io_complete(const icm42670p_t *dev)
{
#if ICM42688_CLKIN_ALWAYS_ON
    return dev != NULL;
#else
    return dev != NULL &&
           dev->external_clock_io.start != NULL &&
           dev->external_clock_io.stop != NULL &&
           dev->external_clock_io.is_running != NULL;
#endif
}

static bool external_clock_observed_running(const icm42670p_t *dev)
{
#if ICM42688_CLKIN_ALWAYS_ON
    /* The source is physically independent of the MCU. FIFO progress, not a
     * fabricated GPIO health predicate, qualifies acquisition downstream. */
    return dev != NULL && dev->external_clock_running;
#else
    return external_clock_io_complete(dev) &&
           dev->external_clock_io.is_running(
               dev->external_clock_io.user);
#endif
}

static bool start_external_clock_42688(icm42670p_t *dev)
{
#if ICM42688_CLKIN_ALWAYS_ON
    if (dev == NULL || dev->external_clock_rtc_mode_selected) {
        return false;
    }
    dev->external_clock_running = true;
    return true;
#else
    if (!external_clock_io_complete(dev) ||
        dev->external_clock_running ||
        dev->external_clock_rtc_mode_selected ||
        external_clock_observed_running(dev)) {
        if (dev != NULL) {
            increment_saturated_u32(
                &dev->external_clock_fault_count);
        }
        return false;
    }
    if (!dev->external_clock_io.start(
            dev->external_clock_io.user)) {
        const bool stopped =
            dev->external_clock_io.stop(
                dev->external_clock_io.user);
        const bool still_running =
            external_clock_observed_running(dev);

        /*
         * A failed start may have partially enabled the timer or GPIO mux.
         * Prove the shared pin was returned to high impedance through the
         * independent stop transaction before allowing any later reset.
         */
        increment_saturated_u32(
            &dev->external_clock_fault_count);
        dev->external_clock_running =
            !stopped || still_running;
        if (stopped && !still_running) {
            increment_saturated_u32(
                &dev->external_clock_stop_count);
        }
        return false;
    }
    if (!external_clock_observed_running(dev)) {
        const bool stopped =
            dev->external_clock_io.stop(
                dev->external_clock_io.user);
        const bool still_running =
            external_clock_observed_running(dev);

        /*
         * A callback that reports success but fails its independent health
         * check is not trusted. Force the board through stop() before any
         * sensor register can select RTC mode.
         */
        increment_saturated_u32(
            &dev->external_clock_fault_count);
        dev->external_clock_running =
            !stopped || still_running;
        if (stopped && !still_running) {
            increment_saturated_u32(
                &dev->external_clock_stop_count);
        }
        return false;
    }

    dev->external_clock_running = true;
    increment_saturated_u32(&dev->external_clock_start_count);
    /*
     * TDK specifies no CLKIN lock flag or minimum settling time. Four exact
     * 32-kHz cycles provide a deterministic synchronization guard before
     * RTC_MODE is selected; this is not treated as a measured lock proof.
     */
    delay_us(UINT32_C(125));
    if (!external_clock_observed_running(dev)) {
        increment_saturated_u32(
            &dev->external_clock_fault_count);
        return false;
    }
    return true;
#endif
}

static bool deactivate_external_clock_42688(icm42670p_t *dev)
{
    uint8_t intf_config1 = 0u;
    uint8_t verified = 0u;
    const bool observed_running =
        external_clock_observed_running(dev);
    bool stopped;

    if (!external_clock_io_complete(dev)) {
        increment_saturated_u32(
            &dev->external_clock_fault_count);
        return false;
    }
    if (!dev->external_clock_running &&
        !observed_running &&
        !dev->external_clock_rtc_mode_selected) {
        return true;
    }

    if (observed_running) {
        /*
         * Keep CLKIN present until RTC_MODE has been cleared and read back.
         * Stopping first could strand the sensor's synchronous register
         * interface; resetting while PWM still drives pin 9 could contend
         * with the pin's reset-default INT2 output.
         */
        if (!read_reg88_checked(
                dev, REG88_BANK0, REG88_INTF_CONFIG1,
                &intf_config1)) {
            increment_saturated_u32(
                &dev->external_clock_fault_count);
            return false;
        }
        if (dev->external_clock_rtc_mode_selected ||
            (intf_config1 & REG88_INTF_RTC_MODE) != 0u) {
            dev->external_clock_rtc_mode_selected = true;
            intf_config1 &= (uint8_t)~(
                REG88_INTF_RTC_MODE |
                REG88_INTF_CLKSEL_RESERVED);
            intf_config1 |= REG88_INTF_CLKSEL_AUTO;
            if (!write_reg88_checked(
                    dev, REG88_BANK0, REG88_INTF_CONFIG1,
                    intf_config1) ||
                !read_reg88_checked(
                    dev, REG88_BANK0, REG88_INTF_CONFIG1,
                    &verified) ||
                (verified & (REG88_INTF_RTC_MODE |
                             REG88_INTF_CLKSEL_RESERVED)) != 0u ||
                (verified & REG88_INTF_CLKSEL_AUTO) == 0u) {
                increment_saturated_u32(
                    &dev->external_clock_fault_count);
                return false;
            }
        }
        dev->external_clock_rtc_mode_selected = false;
    } else if (dev->external_clock_rtc_mode_selected) {
        /*
         * The source disappeared after RTC mode was selected. There is no
         * documented live failover and RTC_MODE cannot be proven clear.
         * Force the MCU pin high impedance, but retain the logical marker and
         * forbid both sensor and MCU resets until board power is cycled or a
         * separately qualified recovery mechanism restores the clock.
         */
        increment_saturated_u32(
            &dev->external_clock_fault_count);
#if !ICM42688_CLKIN_ALWAYS_ON
        stopped = dev->external_clock_io.stop(
            dev->external_clock_io.user);
        if (stopped &&
            !external_clock_observed_running(dev)) {
            dev->external_clock_running = false;
            increment_saturated_u32(
                &dev->external_clock_stop_count);
        } else {
            dev->external_clock_running = true;
        }
#endif
        return false;
    }

#if ICM42688_CLKIN_ALWAYS_ON
    /* RTC_MODE has been cleared/read back. The oscillator is not gateable.
     * INT2 routing stays disabled; sensor reset defaults to inactive OD INT2. */
    dev->external_clock_running = false;
    return true;
#endif
    stopped = dev->external_clock_io.stop(
        dev->external_clock_io.user);
    if (!stopped ||
        external_clock_observed_running(dev)) {
        increment_saturated_u32(
            &dev->external_clock_fault_count);
        /*
         * Conservatively retain the unsafe/unknown marker even if the timer
         * health predicate is false. Only a successful stop transaction may
         * authorize a later sensor reset.
         */
        dev->external_clock_running = true;
        return false;
    }
    dev->external_clock_running = false;
    increment_saturated_u32(&dev->external_clock_stop_count);
    return true;
}
#endif

static bool fifo_reset_42688_impl(icm42670p_t *dev,
                                 bool prove_stable_empty,
                                 bool restore_production_config,
                                 uint16_t *remaining_count_bytes)
{
    uint8_t pwr_mgmt0 = 0u;
    uint8_t fifo_config1 = 0u;
    uint8_t fifo_config = 0u;
    uint8_t signal_path_reset = 0u;
    uint8_t who_am_i = 0u;
    uint8_t fifo_count[2] = {0u, 0u};
    uint8_t gyro_mode;
    uint8_t accel_mode;
    bool gyro_running;
    bool accel_running;
    bool flush_complete = false;
    uint16_t count_bytes;
    uint8_t restore_fifo_config1;

    if (remaining_count_bytes != NULL) {
        *remaining_count_bytes = UINT16_MAX;
    }
    /*
     * FIFO_FLUSH/bypass discards buffered packets but does not reset the
     * sensor TMST domain. Deliberately preserve both the unwrapped timeline
     * and fifo_timestamp_accumulator fractional phase here. Only a device
     * soft reset clears them.
     */
    dev->fifo_reset_count++;
    if (!read_reg88_checked(
            dev, REG88_BANK0, REG88_PWR_MGMT0, &pwr_mgmt0) ||
        !read_reg88_checked(
            dev, REG88_BANK0, REG88_FIFO_CONFIG1, &fifo_config1)) {
        return false;
    }

    gyro_mode = pwr_mgmt0 & REG88_PWR_GYRO_MODE_MASK;
    accel_mode = pwr_mgmt0 & REG88_PWR_ACCEL_MODE_MASK;
    gyro_running =
        gyro_mode == REG88_PWR_GYRO_MODE_STANDBY ||
        gyro_mode == REG88_PWR_GYRO_MODE_LOW_NOISE;
    accel_running =
        accel_mode == REG88_PWR_ACCEL_MODE_LOW_POWER ||
        accel_mode == REG88_PWR_ACCEL_MODE_LOW_NOISE;

    /*
     * FIFO_CONFIG1 source/format bits are documented as safe to change while
     * the FIFO is filling. Stop every producer before the empty proof so a
     * new packet cannot race FIFO_COUNT. Preserve the complete register value
     * and restore it only after the proof succeeds.
     */
    if (!write_reg88_checked(
            dev, REG88_BANK0, REG88_FIFO_CONFIG1,
            (uint8_t)(fifo_config1 &
                      (uint8_t)~REG88_FIFO_CFG1_DATA_SOURCE_MASK))) {
        return false;
    }

    /*
     * TDK's reference driver uses FIFO_FLUSH while either sensor is running
     * outside accelerometer low-power mode. FIFO_CONFIG bypass/restore is only
     * used while both sensors are off or the accelerometer is in low-power
     * mode; the data sheet does not declare FIFO mode changes safe while the
     * FIFO is active.
     */
    if ((gyro_running || accel_running) &&
        accel_mode != REG88_PWR_ACCEL_MODE_LOW_POWER) {
        if (!write_reg88_checked(
                dev, REG88_BANK0, REG88_SIGNAL_PATH_RESET,
                REG88_SIGNAL_FIFO_FLUSH)) {
            return false;
        }
        for (uint8_t poll = 0u;
             poll < REG88_FIFO_FLUSH_POLL_LIMIT;
             ++poll) {
            if (!read_reg88_checked(
                    dev, REG88_BANK0, REG88_SIGNAL_PATH_RESET,
                    &signal_path_reset)) {
                return false;
            }
            if ((signal_path_reset & REG88_SIGNAL_FIFO_FLUSH) == 0u) {
                flush_complete = true;
                break;
            }
        }
        if (!flush_complete) {
            dev->fifo_overflow_count++;
            dev->status |= ICM42670P_STATUS_FIFO_ERROR;
            return false;
        }
    } else {
        if (!read_reg88_checked(
                dev, REG88_BANK0, REG88_FIFO_CONFIG, &fifo_config) ||
            !write_reg88_checked(
                dev, REG88_BANK0, REG88_FIFO_CONFIG,
                REG88_FIFO_CONFIG_BYPASS) ||
            !write_reg88_checked(
                dev, REG88_BANK0, REG88_FIFO_CONFIG, fifo_config) ||
            !read_reg88_checked(
                dev, REG88_BANK0, REG88_WHO_AM_I, &who_am_i) ||
            who_am_i != ICM42688P_WHOAMI) {
            return false;
        }
    }
    if (!read_burst88_checked(
            dev, REG88_FIFO_COUNTH, fifo_count,
            (uint16_t)sizeof(fifo_count))) {
        return false;
    }
    count_bytes =
        (uint16_t)(((uint16_t)fifo_count[0] << 8) | fifo_count[1]);
    if (remaining_count_bytes != NULL) {
        *remaining_count_bytes = count_bytes;
    }
    if (count_bytes != 0u) {
        return false;
    }
    if (prove_stable_empty) {
        /*
         * FIFO_COUNT is checked again after one complete source ODR while all
         * producers remain gated. This catches an in-flight write that began
         * before FIFO_CONFIG1 took effect.
         */
        delay_us(dev->sample_period_us != 0u ?
                     dev->sample_period_us :
                     ICM42688_SAMPLE_PERIOD_US);
        if (!read_burst88_checked(
                dev, REG88_FIFO_COUNTH, fifo_count,
                (uint16_t)sizeof(fifo_count))) {
            return false;
        }
        count_bytes =
            (uint16_t)(((uint16_t)fifo_count[0] << 8) |
                       fifo_count[1]);
        if (remaining_count_bytes != NULL) {
            *remaining_count_bytes = count_bytes;
        }
        if (count_bytes != 0u) {
            return false;
        }
    }
    restore_fifo_config1 = restore_production_config ?
        (uint8_t)((fifo_config1 & BIT7) |
                  REG88_FIFO_CFG1_ENABLE) :
        fifo_config1;
    return write_reg88_checked(
        dev, REG88_BANK0, REG88_FIFO_CONFIG1,
        restore_fifo_config1);
}

static bool fifo_reset_42688(icm42670p_t *dev)
{
    return fifo_reset_42688_impl(dev, false, true, NULL);
}

#if ICM42688_ENABLE_SELF_TEST
static bool fifo_reset_42688_preserve_config(icm42670p_t *dev)
{
    return fifo_reset_42688_impl(dev, false, false, NULL);
}
#endif

static bool fifo_reset_and_prove_empty_42688(
    icm42670p_t *dev,
    uint16_t *remaining_count_bytes)
{
    return fifo_reset_42688_impl(
        dev, true, true, remaining_count_bytes);
}

static bool discard_startup_fifo_42688(icm42670p_t *dev)
{
    uint8_t raw_count[2] = {0u, 0u};
    uint16_t fifo_count_bytes;
    uint16_t samples;
    uint16_t read_length;

    if (dev == NULL || dev->chip != ICM42670P_CHIP_42688P ||
        !blocking_spi_allowed(dev) ||
        !read_burst88_checked(
            dev, REG88_FIFO_COUNTH, raw_count,
            (uint16_t)sizeof(raw_count))) {
        return false;
    }
    fifo_count_bytes =
        (uint16_t)(((uint16_t)raw_count[0] << 8) | raw_count[1]);
    if (fifo_count_bytes >= ICM42688_FIFO_SIZE_BYTES) {
        dev->fifo_overflow_count++;
        dev->status |= ICM42670P_STATUS_FIFO_ERROR;
        return false;
    }

    samples = (uint16_t)(fifo_count_bytes /
                         ICM42688_FIFO_SAMPLE_SIZE);
    if (samples == 0u) {
        return true;
    }
    if (samples > ICM42688_STARTUP_DRAIN_MAX_SAMPLES) {
        samples = (uint16_t)ICM42688_STARTUP_DRAIN_MAX_SAMPLES;
    }
    read_length = (uint16_t)(samples * ICM42688_FIFO_SAMPLE_SIZE);
    if (read_length > sizeof(dev->async_raw) ||
        !read_burst88_checked(
            dev, REG88_FIFO_DATA, dev->async_raw, read_length)) {
        return false;
    }

    if (UINT32_MAX - dev->startup_discarded_bytes < read_length) {
        dev->startup_discarded_bytes = UINT32_MAX;
    } else {
        dev->startup_discarded_bytes += read_length;
    }
    if (dev->startup_drain_count != UINT32_MAX) {
        dev->startup_drain_count++;
    }
    return true;
}

#if ICM42688_ENABLE_SELF_TEST
static bool self_test_read_register(void *user,
                                    uint8_t bank,
                                    uint8_t reg,
                                    uint8_t *value)
{
    icm42670p_t *dev = user;

    return dev != NULL && dev->chip == ICM42670P_CHIP_42688P &&
           blocking_spi_allowed(dev) &&
           read_reg88_checked(dev, bank, reg, value);
}

static bool self_test_write_register(void *user,
                                     uint8_t bank,
                                     uint8_t reg,
                                     uint8_t value)
{
    icm42670p_t *dev = user;
    uint32_t first_enable_time_us = 0u;
    uint32_t first_enable_dwell_us = 0u;
    uint32_t first_enable_dwell_ms = 0u;
    uint32_t first_enable_dwell_tick_us = 0u;
    uint32_t clock_skew_us = 0u;
    bool first_gyro_enable;

    if (dev == NULL || dev->chip != ICM42670P_CHIP_42688P ||
        !blocking_spi_allowed(dev)) {
        return false;
    }

    first_gyro_enable =
        bank == REG88_BANK0 &&
        reg == REG88_PWR_MGMT0 &&
        (value & REG88_PWR_GYRO_MODE_MASK) ==
            REG88_PWR_GYRO_MODE_LOW_NOISE &&
        dev->gyro_ringdown_guard_count == 0u;
    if (first_gyro_enable) {
        if (!dev->gyro_reset_command_timestamp_valid ||
            dev->gyro_ringdown_guard_generation != dev->reset_count) {
            return false;
        }
        first_enable_time_us = now_us();
        first_enable_dwell_us =
            first_enable_time_us -
                dev->gyro_reset_command_timestamp_us;
        first_enable_dwell_ms =
            HAL_GetTick() - dev->gyro_reset_command_tick_ms;
        if (first_enable_dwell_ms >=
                ICM_GYRO_RINGDOWN_GUARD_TIMEOUT_MS ||
            first_enable_dwell_us >=
                ICM_GYRO_RINGDOWN_GUARD_TIMEOUT_MS * UINT32_C(1000)) {
            return false;
        }
        first_enable_dwell_tick_us =
            first_enable_dwell_ms * UINT32_C(1000);
        clock_skew_us =
            first_enable_dwell_us >= first_enable_dwell_tick_us ?
                first_enable_dwell_us - first_enable_dwell_tick_us :
                first_enable_dwell_tick_us - first_enable_dwell_us;
        if (clock_skew_us > ICM_GYRO_RINGDOWN_CLOCK_SKEW_US) {
            return false;
        }
#if ICM42688_CHARACTERIZE_GYRO_RINGDOWN_GUARD
        if (first_enable_dwell_us <
                ICM42688_GYRO_RINGDOWN_GUARD_REQUESTED_DWELL_US ||
            first_enable_dwell_ms <
                ICM42688_GYRO_RINGDOWN_GUARD_REQUESTED_DWELL_US /
                    UINT32_C(1000)) {
            return false;
        }
#endif
    }

    if (!write_reg88_checked(dev, bank, reg, value)) {
        return false;
    }
    if (first_gyro_enable) {
        dev->gyro_ringdown_guard_count = 1u;
        dev->gyro_ringdown_guard_actual_us = first_enable_dwell_us;
        dev->gyro_first_enable_command_timestamp_us =
            first_enable_time_us;
    }
    return true;
}

static icm42688_self_test_sample_status_t self_test_read_ui_sample(
    void *user,
    icm42688_self_test_capture_id_t capture,
    int16_t sample[ICM42688_SELF_TEST_AXIS_COUNT])
{
    icm42670p_t *dev = user;
    uint8_t status = 0u;
    uint8_t raw[ICM42688_SELF_TEST_AXIS_COUNT * 2u];
    uint8_t data_register;
    uint8_t axis;

    if (dev == NULL || sample == NULL ||
        dev->chip != ICM42670P_CHIP_42688P ||
        !blocking_spi_allowed(dev) ||
        capture >= ICM42688_SELF_TEST_CAPTURE_COUNT) {
        return ICM42688_SELF_TEST_SAMPLE_IO_ERROR;
    }
    if (!read_reg88_checked(
            dev, REG88_BANK0, REG88_INT_STATUS, &status)) {
        return ICM42688_SELF_TEST_SAMPLE_IO_ERROR;
    }
    if ((status & REG88_INT_STATUS_DATA_READY) == 0u) {
        return ICM42688_SELF_TEST_SAMPLE_NOT_READY;
    }

    if (capture == ICM42688_SELF_TEST_GYRO_OFF ||
        capture == ICM42688_SELF_TEST_GYRO_ON) {
        data_register = REG88_GYRO_DATA_X1;
    } else {
        data_register = REG88_ACCEL_DATA_X1;
    }
    if (!read_burst88_checked(
            dev, data_register, raw, (uint16_t)sizeof(raw))) {
        return ICM42688_SELF_TEST_SAMPLE_IO_ERROR;
    }
    for (axis = 0u; axis < ICM42688_SELF_TEST_AXIS_COUNT; ++axis) {
        sample[axis] =
            combine_i16(raw[axis * 2u], raw[axis * 2u + 1u]);
        if (sample[axis] == INT16_MIN) {
            return ICM42688_SELF_TEST_SAMPLE_INVALID;
        }
    }
    return ICM42688_SELF_TEST_SAMPLE_VALID;
}

static bool self_test_fifo_flush(void *user)
{
    icm42670p_t *dev = user;

    return dev != NULL && dev->chip == ICM42670P_CHIP_42688P &&
           blocking_spi_allowed(dev) &&
           fifo_reset_42688_preserve_config(dev);
}

static uint32_t self_test_now_ms(void *user)
{
    (void)user;
    return HAL_GetTick();
}

static bool self_test_runtime_reset(icm42670p_t *dev)
{
    icm42688_self_test_runtime_io_t io;

    if (dev == NULL) {
        return false;
    }
    memset(&io, 0, sizeof(io));
    io.read_register = self_test_read_register;
    io.write_register = self_test_write_register;
    io.read_ui_sample = self_test_read_ui_sample;
    io.fifo_flush = self_test_fifo_flush;
    io.now_ms = self_test_now_ms;
    io.user = dev;
#if ICM42688_ENABLE_CHARACTERIZATION_OBSERVERS
    dev->self_test_completion_mcu_time_us = 0u;
    dev->self_test_observer_emitted = false;
#endif
    return icm42688_self_test_runtime_init(&dev->self_test_runtime, &io);
}

#if ICM42688_ENABLE_CHARACTERIZATION_OBSERVERS
static void self_test_emit_once(icm42670p_t *dev)
{
    const icm42688_self_test_runtime_evidence_t *evidence;

    if (dev == NULL || dev->self_test_observer_emitted ||
        !icm42688_self_test_runtime_is_terminal(&dev->self_test_runtime)) {
        return;
    }
    evidence =
        icm42688_self_test_runtime_evidence(&dev->self_test_runtime);
    if (evidence == NULL) {
        return;
    }
    dev->self_test_completion_mcu_time_us = (uint64_t)now_us();
    dev->self_test_observer_emitted = true;
    if (dev->self_test_observer != NULL) {
        dev->self_test_observer(
            dev->self_test_observer_user,
            dev->self_test_completion_mcu_time_us,
            evidence);
    }
}
#else
#define self_test_emit_once(...) ((void)0)
#endif

static void self_test_fail_closed(icm42670p_t *dev)
{
    if (dev == NULL) {
        return;
    }
    dev->config_error_count++;
    record_config_error(dev);
    dev->status &= (uint8_t)~ICM42670P_STATUS_ONLINE;
    dev->state = ICM42670P_STATE_SELF_TEST_FAILED;
    dev->state_tick = HAL_GetTick();
}
#endif

static uint8_t fifo_timing_status(const icm42670p_t *dev)
{
    uint8_t status = 0u;

    if (dev == NULL) {
        return 0u;
    }

    if (dev->chip == ICM42670P_CHIP_42688P) {
        status |= ICM42670P_TIMING_STATUS_FIFO_TS_ACTIVE |
                  ICM42670P_TIMING_STATUS_HIGH_RES;
    } else {
        status |= ICM42670P_TIMING_STATUS_FALLBACK_PERIOD;
    }
    if (dev->fifo_max_backlog_samples > ICM42688_FIFO_READ_SAMPLES) {
        status |= ICM42670P_TIMING_STATUS_BACKLOG_WARNING;
    }
    if (dev->fifo_backlog_reset_count != 0u) {
        status |= ICM42670P_TIMING_STATUS_FIFO_RESET;
    }
    if (dev->fifo_invalid_timestamp_count != 0u) {
        status |= ICM42670P_TIMING_STATUS_INVALID_TS;
    }
    if ((dev->fifo_timing_status & ICM42670P_TIMING_STATUS_FALLBACK_PERIOD) != 0u) {
        status |= ICM42670P_TIMING_STATUS_FALLBACK_PERIOD;
    }
    if (!dev->active_irq_timestamp_valid ||
        !dev->dma_complete_timestamp_valid) {
        status |= ICM42670P_TIMING_STATUS_MCU_TIME_INVALID;
    }

    return status;
}

static void update_fifo_delta_stats(icm42670p_t *dev, uint16_t delta_us)
{
    if (dev == NULL || delta_us == 0u) {
        return;
    }

    dev->fifo_timestamp_delta_us = delta_us;
    if (dev->fifo_timestamp_delta_min_us == 0u ||
        delta_us < dev->fifo_timestamp_delta_min_us) {
        dev->fifo_timestamp_delta_min_us = delta_us;
    }
    if (delta_us > dev->fifo_timestamp_delta_max_us) {
        dev->fifo_timestamp_delta_max_us = delta_us;
    }
}

typedef enum {
    ICM42688_START_RESULT_FAILED_BEFORE_POWER = 0,
    ICM42688_START_RESULT_POWER_WRITE_AMBIGUOUS,
    ICM42688_START_RESULT_POWER_ENABLED,
} icm42688_start_result_t;

static icm42688_start_result_t configure_and_enable_42688(
    icm42670p_t *dev)
{
    bool ok;
    icm42688_config_capture_t capture;
    uint8_t *before = NULL;
    uint8_t *expected = NULL;
    uint8_t *after = NULL;
    uint8_t *mask = NULL;

    memset(&capture, 0, sizeof(capture));

    ok = capture_config_before_42688(dev, &capture);
    if (ok && !config_capture_slot_42688(
                  &capture, &icm42688_power_cfg,
                  &before, &expected, &after, &mask)) {
        ok = false;
    }
    if (ok &&
        ((*before & (REG88_PWR_GYRO_MODE_MASK |
                     REG88_PWR_ACCEL_MODE_MASK)) != 0u)) {
        ok = false;
    }
    for (uint8_t i = 0u;
         ok &&
         i < (uint8_t)(sizeof(icm42688_cfg) /
                       sizeof(icm42688_cfg[0]));
         i++) {
        const reg_bank_cfg_t *cfg = &icm42688_cfg[i];

#if ICM42688_USE_CLKIN_32KHZ
        if (cfg->bank == REG88_BANK0 &&
            cfg->reg == REG88_INTF_CONFIG1 &&
            (!dev->external_clock_running ||
             !external_clock_observed_running(dev))) {
            increment_saturated_u32(
                &dev->external_clock_fault_count);
            ok = false;
            break;
        }
#endif
#if ICM42688_USE_CLKIN_32KHZ
        if (cfg->bank == REG88_BANK0 &&
            cfg->reg == REG88_INTF_CONFIG1) {
            /*
             * The RTC_MODE write may reach the sensor even if its readback
             * fails. Mark it conservatively before attempting the write.
             */
            dev->external_clock_rtc_mode_selected = true;
        }
#endif
        ok = reg88_set_clear_capture(dev, cfg, &capture);
#if ICM42688_USE_CLKIN_32KHZ
        if (ok &&
            cfg->bank == REG88_BANK1 &&
            cfg->reg == REG88_BANK1_INTF_CONFIG5) {
            ok = check_reg88(dev, cfg) &&
                 start_external_clock_42688(dev);
        } else if (ok &&
                   cfg->bank == REG88_BANK0 &&
                   (cfg->reg == REG88_INTF_CONFIG1 ||
                    cfg->reg == REG88_TMST_CONFIG)) {
            ok = external_clock_observed_running(dev) &&
                 check_reg88(dev, cfg);
        }
#endif
    }
    /*
     * Keep both sensor interrupt routes quiet during the discard interval.
     * Their final values are restored only after the stable-empty proof, so
     * neither INT1 nor REV05 INT2 can accumulate a stale startup assertion.
     */
    if (ok) {
        ok = set_fifo_interrupt_routes_42688(dev, false);
    }
    if (!ok) {
#if ICM42688_USE_CLKIN_32KHZ
        /*
         * No sensor power command was attempted, so this is the one failure
         * path where RTC mode can be cleared and the pin made high-Z
         * immediately. If the register clear cannot be verified, CLKIN stays
         * running and recovery remains fail-closed.
         */
        (void)deactivate_external_clock_42688(dev);
#endif
        dev->config_error_count++;
        record_config_error(dev);
        emit_acquisition_startup_event_42688(
            dev,
            ICM42670P_ACQUISITION_STARTUP_PWR_COMMAND_COMPLETE,
            now_us(),
            PWR_GYRO_LOW_NOISE | PWR_ACCEL_LOW_NOISE,
            false);
        return ICM42688_START_RESULT_FAILED_BEFORE_POWER;
    }

    /*
     * PWR_MGMT0 is a literal command, not a read/modify/write: documented
     * bits 5:0 must become exactly 0x0f and reserved bits are written zero.
     */
    *expected = PWR_GYRO_LOW_NOISE | PWR_ACCEL_LOW_NOISE;
    *mask = config_mask_42688(&icm42688_power_cfg);
    (void)after;
    capture.before_complete = true;
    dev->startup_power_command_attempted = true;
    ok = write_reg88_checked(
        dev, icm42688_power_cfg.bank, icm42688_power_cfg.reg,
        *expected);
    /*
     * Timestamp after the blocking transfer. Elapsed startup time is therefore
     * conservative even if the command took effect before chip-select rose.
     * A failed transfer is treated as ambiguous and still enters the no-I/O
     * fence before recovery.
     */
    dev->startup_power_command_timestamp_us = now_us();
    dev->startup_power_command_tick_ms = HAL_GetTick();
    dev->startup_power_command_succeeded = ok;
    emit_acquisition_startup_event_42688(
        dev,
        ICM42670P_ACQUISITION_STARTUP_PWR_COMMAND_COMPLETE,
        dev->startup_power_command_timestamp_us,
        *expected,
        ok);
    emit_config_snapshots_before_42688(dev, &capture);
    if (!ok) {
        dev->config_error_count++;
        record_config_error(dev);
        return ICM42688_START_RESULT_POWER_WRITE_AMBIGUOUS;
    }
    return ICM42688_START_RESULT_POWER_ENABLED;
}

static bool finalize_configure_42688(icm42670p_t *dev)
{
    bool ok;
    icm42688_config_capture_t capture;
    uint16_t remaining_count_bytes = UINT16_MAX;
#if ICM42688_ENABLE_CHARACTERIZATION_OBSERVERS
    uint8_t physical_pwr_mgmt0 = 0u;
#endif

    memset(&capture, 0, sizeof(capture));
    ok = fifo_reset_and_prove_empty_42688(
        dev, &remaining_count_bytes);
    emit_acquisition_startup_event_42688(
        dev,
        ICM42670P_ACQUISITION_STARTUP_FIFO_FLUSH_COMPLETE,
        now_us(),
        remaining_count_bytes,
        ok);
    if (!ok) {
        dev->config_error_count++;
        record_config_error(dev);
        return false;
    }
    ok = set_fifo_interrupt_routes_42688(dev, true);
    capture.after_complete =
        ok && capture_config_after_42688(dev, &capture) &&
        prepare_expected_from_after_42688(&capture);
    ok = capture.after_complete &&
         captured_config_matches_42688(&capture);
#if ICM42688_ENABLE_CHARACTERIZATION_OBSERVERS
    if (capture.after_complete) {
        physical_pwr_mgmt0 =
            capture.after_bank0_high[
                REG88_PWR_MGMT0 -
                ICM42688_CONFIG_BANK0_HIGH_START];
    }
#endif
    emit_config_snapshots_after_42688(dev, &capture);

    ok = (dev->who_am_i == ICM42688P_WHOAMI) && ok;
    (void)select_bank_42688(dev, REG88_BANK0);
    emit_acquisition_startup_event_42688(
        dev,
        ICM42670P_ACQUISITION_STARTUP_READBACK_VERIFIED,
        now_us(),
        physical_pwr_mgmt0,
        ok);
    if (!ok) {
        dev->config_error_count++;
        record_config_error(dev);
    }
    return ok;
}

static bool read_temperature_42688(icm42670p_t *dev)
{
    uint8_t raw[2] = {0u, 0u};
    int16_t temp_raw;
    int32_t temp_cdeg;

    if (!read_burst88_checked(dev, REG88_TEMP_DATA1, raw, sizeof(raw))) {
        return false;
    }

    temp_raw = combine_i16(raw[0], raw[1]);
    dev->temperature_raw = temp_raw;
    temp_cdeg = 2500 + ((int32_t)temp_raw * 10000) / 13248;
    if (temp_cdeg > INT16_MAX) {
        temp_cdeg = INT16_MAX;
    } else if (temp_cdeg < INT16_MIN) {
        temp_cdeg = INT16_MIN;
    }
    dev->temperature_cdeg = (int16_t)temp_cdeg;
    dev->last_temp_tick = HAL_GetTick();
    return true;
}

static bool read_temperature_for_chip(icm42670p_t *dev)
{
    if (dev == NULL || dev->chip != ICM42670P_CHIP_42688P) {
        if (dev != NULL) {
            enter_error(dev);
        }
        return false;
    }
    return read_temperature_42688(dev);
}

static int16_t clamp_i32_to_i16(int32_t value)
{
    if (value > INT16_MAX) {
        return INT16_MAX;
    }
    if (value < INT16_MIN) {
        return INT16_MIN;
    }
    return (int16_t)value;
}

static bool decode_fifo_sample_42688(icm42670p_t *dev, const uint8_t *f, uint32_t timestamp_us)
{
    icm42688_fifo_packet_t decoded;
    icm42688_fifo_physical_t physical;
    int32_t accel_x;
    int32_t accel_y;
    int32_t accel_z;
    int32_t gyro_x;
    int32_t gyro_y;
    int32_t gyro_z;

    if (icm42688_fifo_decode_packet(f,
                                    ICM42688_FIFO_PACKET_SIZE,
                                    &decoded) != ICM42688_FIFO_CODEC_OK ||
        !icm42688_fifo_packet_to_physical(&decoded, &physical)) {
        return false;
    }
    accel_x = decoded.accel[0];
    accel_y = decoded.accel[1];
    accel_z = decoded.accel[2];
    gyro_x = decoded.gyro[0];
    gyro_y = decoded.gyro[1];
    gyro_z = decoded.gyro[2];
    dev->clip_flags = physical.clip_flags;
    for (uint8_t axis = 0u; axis < 3u; axis++) {
        dev->accel_g[axis] = physical.accel_g[axis];
        dev->gyro_rad_s[axis] = physical.gyro_rad_s[axis];
    }

    /* Legacy raw block compatibility projection. */
    dev->native_status &= (uint8_t)~ICM42670P_NATIVE_STATUS_COMPAT_CLIPPED;
    if ((accel_x / 16) > INT16_MAX || (accel_x / 16) < INT16_MIN ||
        (accel_y / 16) > INT16_MAX || (accel_y / 16) < INT16_MIN ||
        (accel_z / 16) > INT16_MAX || (accel_z / 16) < INT16_MIN ||
        (gyro_x / 16) > INT16_MAX || (gyro_x / 16) < INT16_MIN ||
        (gyro_y / 16) > INT16_MAX || (gyro_y / 16) < INT16_MIN ||
        (gyro_z / 16) > INT16_MAX || (gyro_z / 16) < INT16_MIN) {
        dev->native_status |= ICM42670P_NATIVE_STATUS_COMPAT_CLIPPED;
    }
    dev->accel[0] = clamp_i32_to_i16(accel_x / 16);
    dev->accel[1] = clamp_i32_to_i16(accel_y / 16);
    dev->accel[2] = clamp_i32_to_i16(accel_z / 16);
    dev->gyro[0] = clamp_i32_to_i16(gyro_x / 16);
    dev->gyro[1] = clamp_i32_to_i16(gyro_y / 16);
    dev->gyro[2] = clamp_i32_to_i16(gyro_z / 16);

    if (physical.temperature_valid) {
        dev->temperature_raw = decoded.temperature_raw;
        dev->temperature_cdeg = physical.temperature_cdeg;
        dev->last_temp_tick = HAL_GetTick();
    }

    dev->last_sample_us = timestamp_us;
    dev->sample_count++;
    dev->native_update_count++;
    dev->status = (uint8_t)((dev->status &
                             (ICM42670P_STATUS_FIFO_ERROR |
                              ICM42670P_STATUS_XFER_ERROR |
                              ICM42670P_STATUS_CFG_ERROR)) |
                            ICM42670P_STATUS_ONLINE |
                            ICM42670P_STATUS_DATA_READY);
    append_pending_sample(dev);
    return true;
}

static bool fifo_header_42688_is_valid(uint8_t header)
{
    return icm42688_fifo_header_valid(header);
}

static bool read_fifo_42688(icm42670p_t *dev)
{
    uint16_t count = 0u;
    uint8_t samples;
    uint8_t raw[3u + ICM42688_FIFO_READ_SAMPLES * ICM42688_FIFO_SAMPLE_SIZE];

    compact_pending_samples(dev);
    dev->active_irq_timestamp_us = dev->next_irq_timestamp_us;
    dev->active_irq_timestamp_valid =
        dev->next_irq_timestamp_valid;
    dev->active_irq_data_ready_event_count =
        dev->next_irq_data_ready_event_count;

    if (!read_burst88_checked(dev, REG88_FIFO_COUNTH, raw, 2u)) {
        return false;
    }
    count = (uint16_t)(((uint16_t)raw[0] << 8) | raw[1]);
    if (count >= ICM42688_FIFO_SIZE_BYTES) {
        dev->fifo_overflow_count++;
        dev->fifo_backlog_reset_count++;
        dev->status |= ICM42670P_STATUS_FIFO_ERROR;
        (void)fifo_reset_42688(dev);
        return false;
    }
    if (count < ICM42688_FIFO_SAMPLE_SIZE) {
        dev->fifo_empty_count++;
        return false;
    }

    samples = (uint8_t)(count / ICM42688_FIFO_SAMPLE_SIZE);
    if (samples > dev->fifo_max_backlog_samples) {
        dev->fifo_max_backlog_samples = samples;
    }
    if (samples > ICM42688_FIFO_BACKLOG_RESET_SAMPLES) {
        dev->fifo_overflow_count++;
        dev->fifo_backlog_reset_count++;
        dev->status |= ICM42670P_STATUS_FIFO_ERROR;
        (void)fifo_reset_42688(dev);
        return false;
    }
    if (samples > ICM42688_FIFO_READ_SAMPLES) {
        samples = ICM42688_FIFO_READ_SAMPLES;
    }

    if (!read_burst88_checked(dev, REG88_INT_STATUS, raw,
                              (uint16_t)(3u + samples * ICM42688_FIFO_SAMPLE_SIZE))) {
        return false;
    }
    if ((raw[0] & REG88_INT_STATUS_FIFO_FULL) != 0u) {
        dev->fifo_overflow_count++;
        dev->fifo_backlog_reset_count++;
        dev->status |= ICM42670P_STATUS_FIFO_ERROR;
        (void)fifo_reset_42688(dev);
        return false;
    }

    count = (uint16_t)(((uint16_t)raw[1] << 8) | raw[2]);
    if (count >= ICM42688_FIFO_SIZE_BYTES) {
        dev->fifo_overflow_count++;
        dev->fifo_backlog_reset_count++;
        dev->status |= ICM42670P_STATUS_FIFO_ERROR;
        (void)fifo_reset_42688(dev);
        return false;
    }
    if ((count / ICM42688_FIFO_SAMPLE_SIZE) < samples) {
        samples = (uint8_t)(count / ICM42688_FIFO_SAMPLE_SIZE);
    }
    if (samples > dev->fifo_max_backlog_samples) {
        dev->fifo_max_backlog_samples = samples;
    }

    if (samples == 0u) {
        dev->fifo_empty_count++;
        return false;
    }

    /*
     * The blocking path has no hardware transfer-complete capture. Preserve
     * the observation time for diagnostics, but never represent it as a DMA
     * completion anchor.
     */
    dev->dma_complete_timestamp_us = now_us();
    dev->dma_complete_timestamp_valid = false;
    return decode_fifo_42688_data(dev, raw, samples);
}

static bool async_io_available(const icm42670p_t *dev)
{
    return dev != NULL &&
           dev->async_io.start_read != NULL &&
           dev->async_io.complete != NULL;
}

static bool async_start_read(icm42670p_t *dev, uint8_t reg, uint16_t length)
{
    if (!async_io_available(dev) ||
        length == 0u ||
        length > (uint16_t)sizeof(dev->async_raw)) {
        return false;
    }

    if (!dev->async_io.start_read(dev->async_io.user,
                                  dev->spi,
                                  dev->cs_port,
                                  dev->cs_pin,
                                  reg,
                                  dev->async_raw,
                                  length)) {
        record_transfer_error(dev);
        dev->async_phase = ICM_ASYNC_PHASE_IDLE;
        return false;
    }
    return true;
}

static bool async_take_result(
    icm42670p_t *dev,
    icm42670p_async_completion_t *completion)
{
    icm42670p_async_completion_t result;

    if (!async_io_available(dev)) {
        return false;
    }
    memset(&result, 0, sizeof(result));
    if (!dev->async_io.complete(dev->async_io.user, &result)) {
        return false;
    }
    if (completion != NULL) {
        *completion = result;
    }
    if (!result.transfer_ok) {
        record_transfer_error(dev);
        dev->async_phase = ICM_ASYNC_PHASE_IDLE;
    }
    return true;
}

#if ICM42688_ENABLE_CHARACTERIZATION_OBSERVERS
static void observe_raw_fifo_42688(
    icm42670p_t *dev,
    const uint8_t *raw,
    uint8_t captured_samples,
    uint16_t fifo_count_bytes,
    uint16_t decode_status,
    uint64_t sensor_time_unwrapped_us,
    uint16_t batch_end_sensor_timestamp_raw,
    int16_t temperature_cdeg)
{
    icm42670p_raw_batch_t batch;

    if (dev == NULL || raw == NULL || dev->raw_batch_observer == NULL) {
        return;
    }
    memset(&batch, 0, sizeof(batch));
    batch.raw_fifo = &raw[3u];
    batch.raw_length =
        (uint16_t)((uint16_t)captured_samples *
                   ICM42688_FIFO_SAMPLE_SIZE);
    batch.fifo_count_bytes = fifo_count_bytes;
    batch.sample_count = captured_samples;
    batch.decode_status = decode_status;
    batch.batch_sequence = dev->fifo_batch_sequence;
    batch.reset_generation = dev->reset_count;
    batch.irq_timestamp_us = dev->active_irq_timestamp_us;
    batch.dma_complete_timestamp_us = dev->dma_complete_timestamp_us;
    batch.irq_timestamp_valid = dev->active_irq_timestamp_valid;
    batch.dma_complete_timestamp_valid =
        dev->dma_complete_timestamp_valid;
    batch.sensor_time_unwrapped_us = sensor_time_unwrapped_us;
    batch.batch_end_sensor_timestamp_raw =
        batch_end_sensor_timestamp_raw;
    batch.temperature_cdeg = temperature_cdeg;
    /*
     * This byte begins the combined FIFO transaction. INT_STATUS is R/C, so
     * downstream evidence must copy it from here instead of reading 0x2d.
     */
    batch.interrupt_status = raw[0];
    if (!dev->raw_batch_observer(dev->raw_batch_observer_user, &batch)) {
        dev->raw_batch_drop_count++;
    }
}
#else
#define observe_raw_fifo_42688(...) ((void)0)
#endif

static bool decode_fifo_42688_data(icm42670p_t *dev, const uint8_t *raw, uint8_t samples)
{
    uint32_t start_cycles;
    uint16_t count;
    uint16_t deltas_us[ICM42688_FIFO_READ_SAMPLES];
    uint16_t sensor_timestamps_raw[ICM42688_FIFO_READ_SAMPLES];
    uint32_t timestamps_us[ICM42688_FIFO_READ_SAMPLES];
    icm42688_fifo_timing_config_t timing;
    icm42688_fifo_timestamp_accumulator_t
        staged_timestamp_accumulator;
    uint64_t staged_sensor_time_unwrapped_us;
    uint32_t staged_invalid_timestamp_count;
    icm42688_fifo_codec_status_t codec_status = ICM42688_FIFO_CODEC_OK;
#if ICM42688_ENABLE_CHARACTERIZATION_OBSERVERS
    uint8_t captured_samples;
    int16_t batch_temperature_cdeg;
#endif
    bool batch_timestamp_invalid = false;
    bool got_sample = false;

    if (dev == NULL || raw == NULL || samples == 0u) {
        return false;
    }
#if ICM42688_ENABLE_CHARACTERIZATION_OBSERVERS
    captured_samples = samples;
#endif
    start_cycles = now_cycles();
    if (dev->profile_last_fifo_decode_cycle != 0u) {
        profile_observe_max(start_cycles - dev->profile_last_fifo_decode_cycle,
                            &dev->profile_fifo_decode_interval_last_cycles,
                            &dev->profile_fifo_decode_interval_max_cycles);
    }
    dev->profile_last_fifo_decode_cycle = start_cycles;
    dev->fifo_batch_sequence++;
    dev->fifo_batch_count = samples;
    count = (uint16_t)(((uint16_t)raw[1] << 8) | raw[2]);
    if ((raw[0] & REG88_INT_STATUS_FIFO_FULL) != 0u) {
        observe_raw_fifo_42688(
            dev, raw, captured_samples, count,
            ICM42670P_RAW_DECODE_FIFO_FULL,
            dev->fifo_sensor_time_unwrapped_us, 0u,
            dev->temperature_cdeg);
        dev->fifo_overflow_count++;
        dev->fifo_backlog_reset_count++;
        dev->status |= ICM42670P_STATUS_FIFO_ERROR;
        (void)fifo_reset_42688(dev);
        profile_observe_fifo_decode(dev, now_cycles() - start_cycles, 0u);
        return false;
    }

    if (count >= ICM42688_FIFO_SIZE_BYTES) {
        observe_raw_fifo_42688(
            dev, raw, captured_samples, count,
            ICM42670P_RAW_DECODE_COUNT_INVALID,
            dev->fifo_sensor_time_unwrapped_us,
            0u, dev->temperature_cdeg);
        dev->fifo_overflow_count++;
        dev->fifo_backlog_reset_count++;
        dev->status |= ICM42670P_STATUS_FIFO_ERROR;
        (void)fifo_reset_42688(dev);
        profile_observe_fifo_decode(dev, now_cycles() - start_cycles, 0u);
        return false;
    }
    if ((count / ICM42688_FIFO_SAMPLE_SIZE) < samples) {
        samples = (uint8_t)(count / ICM42688_FIFO_SAMPLE_SIZE);
    }
    /*
     * The count captured in the combined INT_STATUS/FIFO_COUNT/FIFO_DATA
     * transaction is authoritative for this batch. FIFO depth can shrink
     * between the preliminary count read and the DMA transaction, so keep
     * recorder metadata and per-sample batch metadata aligned with the
     * samples that are actually decoded.
     */
#if ICM42688_ENABLE_CHARACTERIZATION_OBSERVERS
    captured_samples = samples;
#endif
    dev->fifo_batch_count = samples;
    if (samples > dev->fifo_max_backlog_samples) {
        dev->fifo_max_backlog_samples = samples;
    }
    if (samples == 0u) {
        observe_raw_fifo_42688(
            dev, raw, captured_samples, count,
            ICM42670P_RAW_DECODE_NO_PACKETS,
            dev->fifo_sensor_time_unwrapped_us, 0u,
            dev->temperature_cdeg);
        dev->fifo_empty_count++;
        profile_observe_fifo_decode(dev, now_cycles() - start_cycles, 0u);
        return false;
    }
    dev->profile_fifo_count_raw_at_decode = count;
    dev->profile_fifo_count_attempts_last_decode =
        dev->profile_fifo_count_attempts_since_decode;
    dev->profile_fifo_count_empty_last_decode =
        dev->profile_fifo_count_empty_since_decode;
    dev->profile_fifo_count_attempts_since_decode = 0u;
    dev->profile_fifo_count_empty_since_decode = 0u;
#if ICM42688_USE_CLKIN_32KHZ
    if (!icm42688_fifo_timing_config_for_odr_and_clock(
            ICM42688_ODR_HZ,
            ICM42688_FIFO_CLOCK_EXTERNAL_RTC,
            ICM42688_FIFO_TIMESTAMP_RTC_TICK,
            ICM42688_CLKIN_FREQUENCY_HZ,
            &timing)) {
#else
    if (!icm42688_fifo_timing_config_for_odr(
            ICM42688_ODR_HZ, &timing)) {
#endif
        observe_raw_fifo_42688(
            dev, raw, captured_samples, count,
            ICM42670P_RAW_DECODE_BAD_TIMESTAMP,
            dev->fifo_sensor_time_unwrapped_us, 0u,
            dev->temperature_cdeg);
        if (dev->fifo_invalid_timestamp_count != UINT32_MAX) {
            dev->fifo_invalid_timestamp_count++;
        }
        dev->fifo_timing_status |=
            ICM42670P_TIMING_STATUS_FALLBACK_PERIOD;
        dev->fifo_timing_status = fifo_timing_status(dev);
        profile_observe_fifo_decode(
            dev, now_cycles() - start_cycles, 0u);
        return false;
    }
    /*
     * Timestamp conversion is transactional at the DMA-batch boundary.
     * A later malformed packet or conversion failure must not consume raw
     * counts, fractional carry, fallback count, or timeline from an earlier
     * packet in the same rejected batch.
     */
    staged_timestamp_accumulator =
        dev->fifo_timestamp_accumulator;
    staged_sensor_time_unwrapped_us =
        dev->fifo_sensor_time_unwrapped_us;
    staged_invalid_timestamp_count =
        dev->fifo_invalid_timestamp_count;

    for (uint8_t i = 0u; i < samples; i++) {
        const uint8_t *f = &raw[3u + i * ICM42688_FIFO_SAMPLE_SIZE];
        icm42688_fifo_packet_t decoded;
        bool timestamp_valid = false;

        codec_status = icm42688_fifo_decode_packet(
            f, ICM42688_FIFO_PACKET_SIZE, &decoded);
        if (!fifo_header_42688_is_valid(f[0]) ||
            codec_status != ICM42688_FIFO_CODEC_OK) {
            if (codec_status == ICM42688_FIFO_CODEC_OK) {
                codec_status = ICM42688_FIFO_CODEC_BAD_HEADER;
            }
            observe_raw_fifo_42688(
                dev, raw, captured_samples, count,
                (uint16_t)(ICM42670P_RAW_DECODE_CODEC_BASE +
                           (uint16_t)codec_status),
                dev->fifo_sensor_time_unwrapped_us, 0u,
                dev->temperature_cdeg);
            dev->bad_header_count++;
            dev->error_count++;
            dev->consecutive_errors++;
            dev->fifo_skipped_sample_count++;
            dev->status |= ICM42670P_STATUS_FIFO_ERROR;
            profile_observe_fifo_decode(dev, now_cycles() - start_cycles, i);
            return false;
        }
        sensor_timestamps_raw[i] = decoded.timestamp_raw;
        if (!icm42688_fifo_timestamp_accumulator_advance(
                &staged_timestamp_accumulator,
                decoded.timestamp_raw, &timing,
                &staged_sensor_time_unwrapped_us,
                &deltas_us[i], &timestamp_valid)) {
            observe_raw_fifo_42688(
                dev, raw, captured_samples, count,
                ICM42670P_RAW_DECODE_BAD_TIMESTAMP,
                dev->fifo_sensor_time_unwrapped_us, 0u,
                dev->temperature_cdeg);
            if (dev->fifo_invalid_timestamp_count != UINT32_MAX) {
                dev->fifo_invalid_timestamp_count++;
            }
            dev->fifo_timing_status |=
                ICM42670P_TIMING_STATUS_FALLBACK_PERIOD;
            dev->fifo_timing_status = fifo_timing_status(dev);
            profile_observe_fifo_decode(
                dev, now_cycles() - start_cycles, i);
            return false;
        }
        if (!timestamp_valid) {
            if (staged_invalid_timestamp_count != UINT32_MAX) {
                staged_invalid_timestamp_count++;
            }
            batch_timestamp_invalid = true;
        }
        timestamps_us[i] =
            (uint32_t)staged_sensor_time_unwrapped_us;
    }

    dev->fifo_timestamp_accumulator =
        staged_timestamp_accumulator;
    dev->fifo_sensor_time_unwrapped_us =
        staged_sensor_time_unwrapped_us;
    dev->fifo_invalid_timestamp_count =
        staged_invalid_timestamp_count;
    for (uint8_t i = 0u; i < samples; i++) {
        update_fifo_delta_stats(dev, deltas_us[i]);
    }
    /*
     * A timestamp failure belongs to the whole DMA batch: the replacement
     * nominal delta is not necessarily in the first sample dequeued by the
     * application.  Keep FALLBACK_PERIOD asserted on every sample from this
     * batch so no integration window can silently bridge the substituted
     * timestamp.  The first valid packet of the next batch clears the
     * transient bit; INVALID_TS remains the independent sticky diagnostic.
     */
    if (batch_timestamp_invalid) {
        dev->fifo_timing_status |=
            ICM42670P_TIMING_STATUS_FALLBACK_PERIOD;
    } else {
        dev->fifo_timing_status &=
            (uint8_t)~ICM42670P_TIMING_STATUS_FALLBACK_PERIOD;
    }
    dev->fifo_timing_status = fifo_timing_status(dev);
#if ICM42688_ENABLE_CHARACTERIZATION_OBSERVERS
    batch_temperature_cdeg = dev->temperature_cdeg;
    {
        icm42688_fifo_packet_t decoded;
        icm42688_fifo_physical_t physical;
        const uint8_t *last_packet =
            &raw[3u + (uint16_t)(samples - 1u) *
                         ICM42688_FIFO_SAMPLE_SIZE];

        if (icm42688_fifo_decode_packet(
                last_packet, ICM42688_FIFO_PACKET_SIZE, &decoded) ==
                ICM42688_FIFO_CODEC_OK &&
            icm42688_fifo_packet_to_physical(&decoded, &physical) &&
            physical.temperature_valid) {
            batch_temperature_cdeg = physical.temperature_cdeg;
        }
    }
#endif
    observe_raw_fifo_42688(
        dev, raw, captured_samples, count,
        batch_timestamp_invalid ?
            ICM42670P_RAW_DECODE_BAD_TIMESTAMP :
            ICM42670P_RAW_DECODE_OK,
        dev->fifo_sensor_time_unwrapped_us,
        sensor_timestamps_raw[samples - 1u],
        batch_temperature_cdeg);

    for (uint8_t i = 0u; i < samples; i++) {
        const uint8_t *f = &raw[3u + i * ICM42688_FIFO_SAMPLE_SIZE];
        dev->fifo_batch_index = i;
        dev->fifo_sensor_timestamp_raw = sensor_timestamps_raw[i];
        if (!decode_fifo_sample_42688(dev, f, timestamps_us[i])) {
            dev->bad_header_count++;
            dev->error_count++;
            dev->consecutive_errors++;
            dev->fifo_skipped_sample_count++;
            dev->status |= ICM42670P_STATUS_FIFO_ERROR;
            break;
        }
        got_sample = true;
    }

    if (got_sample) {
        dev->status = ICM42670P_STATUS_ONLINE | ICM42670P_STATUS_DATA_READY;
        dev->consecutive_errors = 0u;
    }
    dev->fifo_timing_status = fifo_timing_status(dev);
    profile_observe_fifo_decode(dev, now_cycles() - start_cycles, samples);
    return got_sample;
}

static bool read_fifo_42688_async(icm42670p_t *dev)
{
    icm42670p_async_completion_t completion;
    uint16_t count;
    uint8_t samples;
    bool ok;

    if (!async_io_available(dev)) {
        return read_fifo_42688(dev);
    }

    switch (dev->async_phase) {
    case ICM_ASYNC_PHASE_IDLE:
        compact_pending_samples(dev);
        dev->active_irq_timestamp_us = dev->next_irq_timestamp_us;
        dev->active_irq_timestamp_valid =
            dev->next_irq_timestamp_valid;
        dev->active_irq_data_ready_event_count =
            dev->next_irq_data_ready_event_count;
        if (!select_bank_42688(dev, REG88_BANK0)) {
            return false;
        }
        if (!async_start_read(dev, REG88_FIFO_COUNTH, 2u)) {
            dev->profile_fifo_count_start_fail_count++;
            return false;
        }
        dev->async_count_start_cycle = now_cycles();
        dev->profile_fifo_count_start_count++;
        dev->profile_fifo_count_attempts_since_decode++;
        if (dev->profile_last_fifo_decode_cycle != 0u) {
            profile_observe_max(dev->async_count_start_cycle -
                                dev->profile_last_fifo_decode_cycle,
                                &dev->profile_fifo_count_start_interval_last_cycles,
                                &dev->profile_fifo_count_start_interval_max_cycles);
        }
        dev->async_phase = ICM_ASYNC_PHASE_WAIT_COUNT;
        return false;

    case ICM_ASYNC_PHASE_WAIT_COUNT: {
        uint32_t start_cycles = now_cycles();
        uint32_t wait_cycles;

        if (!async_take_result(dev, &completion)) {
            return false;
        }
        ok = completion.transfer_ok;
        wait_cycles = start_cycles - dev->async_count_start_cycle;
        profile_observe_max(wait_cycles,
                            &dev->profile_fifo_count_wait_last_cycles,
                            &dev->profile_fifo_count_wait_max_cycles);
        if (!ok) {
            dev->profile_fifo_count_complete_fail_count++;
            profile_observe_max(now_cycles() - start_cycles,
                                &dev->profile_fifo_count_phase_last_cycles,
                                &dev->profile_fifo_count_phase_max_cycles);
            return false;
        }

        count = (uint16_t)(((uint16_t)dev->async_raw[0] << 8) | dev->async_raw[1]);
        dev->profile_fifo_count_raw_last = count;
        if (count >= ICM42688_FIFO_SIZE_BYTES) {
            dev->fifo_overflow_count++;
            dev->fifo_backlog_reset_count++;
            dev->status |= ICM42670P_STATUS_FIFO_ERROR;
            dev->async_phase = ICM_ASYNC_PHASE_IDLE;
            (void)fifo_reset_42688(dev);
            profile_observe_max(now_cycles() - start_cycles,
                                &dev->profile_fifo_count_phase_last_cycles,
                                &dev->profile_fifo_count_phase_max_cycles);
            return false;
        }
        if (count < ICM42688_FIFO_SAMPLE_SIZE) {
            dev->fifo_empty_count++;
            dev->profile_fifo_count_empty_count++;
            dev->profile_fifo_count_empty_since_decode++;
            dev->async_phase = ICM_ASYNC_PHASE_IDLE;
            profile_observe_max(now_cycles() - start_cycles,
                                &dev->profile_fifo_count_phase_last_cycles,
                                &dev->profile_fifo_count_phase_max_cycles);
            return false;
        }

        dev->profile_fifo_count_nonempty_count++;
        samples = (uint8_t)(count / ICM42688_FIFO_SAMPLE_SIZE);
        if (samples > dev->fifo_max_backlog_samples) {
            dev->fifo_max_backlog_samples = samples;
        }
        if (samples > ICM42688_FIFO_BACKLOG_RESET_SAMPLES) {
            dev->fifo_overflow_count++;
            dev->fifo_backlog_reset_count++;
            dev->status |= ICM42670P_STATUS_FIFO_ERROR;
            dev->async_phase = ICM_ASYNC_PHASE_IDLE;
            (void)fifo_reset_42688(dev);
            profile_observe_max(now_cycles() - start_cycles,
                                &dev->profile_fifo_count_phase_last_cycles,
                                &dev->profile_fifo_count_phase_max_cycles);
            return false;
        }
        if (samples > ICM42688_FIFO_READ_SAMPLES) {
            samples = ICM42688_FIFO_READ_SAMPLES;
        }
        dev->async_samples = samples;
        dev->dma_complete_timestamp_us = 0u;
        dev->dma_complete_timestamp_valid = false;
        profile_observe_samples(samples,
                                &dev->profile_fifo_count_samples_last,
                                &dev->profile_fifo_count_samples_max);

        if (!async_start_read(dev,
                              REG88_INT_STATUS,
                              (uint16_t)(3u + samples * ICM42688_FIFO_SAMPLE_SIZE))) {
            dev->profile_fifo_data_start_fail_count++;
            profile_observe_max(now_cycles() - start_cycles,
                                &dev->profile_fifo_count_phase_last_cycles,
                                &dev->profile_fifo_count_phase_max_cycles);
            return false;
        }
        dev->async_data_start_cycle = now_cycles();
        dev->async_phase = ICM_ASYNC_PHASE_WAIT_DATA;
        profile_observe_max(now_cycles() - start_cycles,
                            &dev->profile_fifo_count_phase_last_cycles,
                            &dev->profile_fifo_count_phase_max_cycles);
        return false;
    }

    case ICM_ASYNC_PHASE_WAIT_DATA: {
        uint32_t start_cycles = now_cycles();
        uint32_t wait_cycles;

        if (!async_take_result(dev, &completion)) {
            return false;
        }
        ok = completion.transfer_ok;
        dev->dma_complete_timestamp_us =
            completion.dma_complete_timestamp_us;
        dev->dma_complete_timestamp_valid =
            completion.transfer_ok &&
            completion.dma_complete_timestamp_valid;
        wait_cycles = start_cycles - dev->async_data_start_cycle;
        profile_observe_max(wait_cycles,
                            &dev->profile_fifo_data_wait_last_cycles,
                            &dev->profile_fifo_data_wait_max_cycles);
        profile_observe_samples(dev->async_samples,
                                &dev->profile_fifo_data_samples_last,
                                &dev->profile_fifo_data_samples_max);
        profile_observe_max(now_cycles() - start_cycles,
                            &dev->profile_fifo_data_complete_last_cycles,
                            &dev->profile_fifo_data_complete_max_cycles);
        dev->async_phase = ICM_ASYNC_PHASE_IDLE;
        if (!ok) {
            dev->profile_fifo_data_complete_fail_count++;
            return false;
        }
        ok = decode_fifo_42688_data(dev, dev->async_raw, dev->async_samples);
        if (!ok) {
            dev->profile_fifo_decode_fail_count++;
        }
        return ok;
    }

    default:
        if (dev->async_io.abort != NULL) {
            dev->async_io.abort(dev->async_io.user);
        }
        dev->async_phase = ICM_ASYNC_PHASE_IDLE;
        record_transfer_error(dev);
        return false;
    }
}

void icm42670p_set_irq_timestamp_us(icm42670p_t *dev,
                                    uint32_t irq_timestamp_us,
                                    bool timestamp_valid,
                                    uint32_t data_ready_event_count)
{
    if (dev == NULL) {
        return;
    }
    dev->next_irq_timestamp_us = irq_timestamp_us;
    dev->next_irq_timestamp_valid = timestamp_valid;
    dev->next_irq_data_ready_event_count =
        timestamp_valid && data_ready_event_count <= UINT8_MAX ?
            (uint8_t)data_ready_event_count : 0u;
}

#if ICM42688_ENABLE_CHARACTERIZATION_OBSERVERS
void icm42670p_set_raw_batch_observer(icm42670p_t *dev,
                                      icm42670p_raw_batch_observer_t observer,
                                      void *user)
{
    if (dev == NULL) {
        return;
    }
    dev->raw_batch_observer = observer;
    dev->raw_batch_observer_user = user;
}

void icm42670p_set_config_snapshot_observer(
    icm42670p_t *dev,
    icm42670p_config_snapshot_observer_t observer,
    void *user)
{
    if (dev == NULL) {
        return;
    }
    dev->config_snapshot_observer = observer;
    dev->config_snapshot_observer_user = user;
}

void icm42670p_set_acquisition_startup_observer(
    icm42670p_t *dev,
    icm42670p_acquisition_startup_observer_t observer,
    void *user)
{
    if (dev == NULL) {
        return;
    }
    dev->acquisition_startup_observer = observer;
    dev->acquisition_startup_observer_user = user;
}

icm42670p_capture_snapshot_result_t
icm42670p_capture_end_register_snapshot(
    icm42670p_t *dev,
    const icm42670p_int_status_observation_t *int_status)
{
    icm42688_config_capture_t capture;
    bool read_ok;
    bool restore_ok;

    if (dev == NULL ||
        dev->chip != ICM42670P_CHIP_42688P ||
        dev->config_snapshot_observer == NULL ||
        int_status == NULL ||
        !int_status->valid ||
        int_status->reset_generation != dev->reset_count) {
        return ICM42670P_CAPTURE_SNAPSHOT_INVALID;
    }
    if (!blocking_spi_allowed(dev)) {
        return ICM42670P_CAPTURE_SNAPSHOT_BUSY;
    }
    memset(&capture, 0, sizeof(capture));
    if (!prepare_config_masks_42688(&capture)) {
        return ICM42670P_CAPTURE_SNAPSHOT_INVALID;
    }
    read_ok = capture_config_after_42688(dev, &capture);
    restore_ok = select_bank_42688(dev, REG88_BANK0);
    if (!read_ok || !restore_ok) {
        return ICM42670P_CAPTURE_SNAPSHOT_IO_ERROR;
    }

    capture.after_complete = true;
    emit_config_snapshots_after_capture_42688(dev, &capture);
    emit_fifo_int_status_observation_42688(dev, int_status);
    return ICM42670P_CAPTURE_SNAPSHOT_COMPLETE;
}

void icm42670p_set_self_test_observer(
    icm42670p_t *dev,
    icm42670p_self_test_observer_t observer,
    void *user)
{
    if (dev == NULL) {
        return;
    }
#if ICM42688_ENABLE_SELF_TEST
    dev->self_test_observer = observer;
    dev->self_test_observer_user = user;
#else
    (void)observer;
    (void)user;
#endif
}
#endif

void icm42670p_get_self_test_status(
    const icm42670p_t *dev,
    icm42670p_self_test_status_t *status)
{
    if (status == NULL) {
        return;
    }
    memset(status, 0, sizeof(*status));
#if ICM42688_ENABLE_SELF_TEST
    if (dev != NULL) {
        const icm42688_self_test_runtime_evidence_t *evidence =
            icm42688_self_test_runtime_evidence(&dev->self_test_runtime);

        if (evidence != NULL &&
            evidence->reset_generation == dev->reset_count &&
            evidence->result !=
                ICM42688_SELF_TEST_RUNTIME_RESULT_NOT_STARTED) {
            status->reset_generation = evidence->reset_generation;
            status->result = evidence->result;
            status->fault_flags = evidence->fault_flags;
            status->started = true;
            status->complete =
                icm42688_self_test_runtime_is_terminal(
                    &dev->self_test_runtime);
            status->passed =
                status->complete &&
                evidence->result ==
                    ICM42688_SELF_TEST_RUNTIME_RESULT_PASS &&
                evidence->fault_flags == 0u &&
                evidence->evaluation_passed &&
                evidence->restore_succeeded &&
                evidence->fifo_flushed;
        }
    }
#else
    (void)dev;
    status->result = ICM42688_SELF_TEST_RUNTIME_RESULT_NOT_STARTED;
#endif
}

static bool read_fifo_for_chip(icm42670p_t *dev)
{
    if (dev == NULL || dev->chip != ICM42670P_CHIP_42688P) {
        if (dev != NULL) {
            enter_error(dev);
        }
        return false;
    }
    return read_fifo_42688_async(dev);
}

static void verify_next_config_register_42688(icm42670p_t *dev)
{
    const uint8_t ordinary_count =
        (uint8_t)(sizeof(icm42688_cfg) / sizeof(icm42688_cfg[0]));
    const uint8_t total = (uint8_t)(ordinary_count + 1u);
    const reg_bank_cfg_t *cfg;

    if ((HAL_GetTick() - dev->last_reg_check_tick) < ICM_REG_CHECK_INTERVAL_MS) {
        return;
    }
    dev->last_reg_check_tick = HAL_GetTick();

#if ICM42688_USE_CLKIN_32KHZ
    if (!dev->external_clock_running ||
        !external_clock_observed_running(dev)) {
        increment_saturated_u32(
            &dev->external_clock_fault_count);
        dev->config_error_count++;
        record_config_error(dev);
        enter_error(dev);
        return;
    }
#endif

    if (dev->config_check_index >= total) {
        dev->config_check_index = 0u;
    }

    cfg = dev->config_check_index < ordinary_count ?
        &icm42688_cfg[dev->config_check_index] :
        &icm42688_power_cfg;
    if (!check_reg88(dev, cfg)) {
        dev->config_error_count++;
        record_config_error(dev);
        enter_error(dev);
        return;
    }
    dev->config_check_index++;
}

static void verify_next_config_register_for_chip(icm42670p_t *dev)
{
    if (dev == NULL || dev->chip != ICM42670P_CHIP_42688P) {
        if (dev != NULL) {
            enter_error(dev);
        }
        return;
    }
    verify_next_config_register_42688(dev);
}

static void recover_if_needed(icm42670p_t *dev)
{
    if (dev->consecutive_errors >= ICM_MAX_CONSECUTIVE_ERRORS) {
        enter_error(dev);
    }
}

void icm42670p_init(icm42670p_t *dev,
                    SPI_TypeDef *spi,
                    GPIO_TypeDef *cs_port,
                    uint32_t cs_pin)
{
    memset(dev, 0, sizeof(*dev));
    icm42688_fifo_timestamp_accumulator_reset(
        &dev->fifo_timestamp_accumulator);
    dev->spi = spi;
    dev->cs_port = cs_port;
    dev->cs_pin = cs_pin;
    dev->state = ICM42670P_STATE_OFF;
    dev->chip = ICM42670P_CHIP_UNKNOWN;
    dev->sample_period_us = ICM42688_SAMPLE_PERIOD_US;
    dev->source_rate_hz = ICM42688_SOURCE_RATE_HZ;
    dev->fifo_timestamp_delta_us = ICM42688_SAMPLE_PERIOD_US;
    dev->fifo_timing_status = ICM42670P_TIMING_STATUS_FALLBACK_PERIOD;
    dev->temperature_cdeg = 2500;
#if ICM42688_ENABLE_SELF_TEST
    (void)self_test_runtime_reset(dev);
#endif
    LL_GPIO_SetOutputPin(dev->cs_port, dev->cs_pin);
    LL_SPI_Enable(spi);
}

void icm42670p_start(icm42670p_t *dev)
{
    if (dev == NULL) {
        return;
    }
#if ICM42688_USE_CLKIN_32KHZ
    if (!external_clock_io_complete(dev) ||
        dev->external_clock_running ||
        dev->external_clock_rtc_mode_selected ||
        external_clock_observed_running(dev)) {
        increment_saturated_u32(
            &dev->external_clock_fault_count);
        dev->config_error_count++;
        record_config_error(dev);
        enter_error(dev);
        return;
    }
#endif
    dev->recovery_attempt_count = 0u;
    enter_reset(dev);
    /*
     * This is the only place that arms the power-on access fence. Recovery
     * resets happen after a bounded backoff and must not accidentally consume
     * another startup-only delay budget.
     */
    dev->power_on_register_fence_pending = true;
}

bool icm42670p_prepare_mcu_reset(icm42670p_t *dev)
{
    if (dev == NULL) {
        return false;
    }
    if (dev->async_phase != ICM_ASYNC_PHASE_IDLE) {
        if (dev->async_io.abort == NULL) {
            return false;
        }
        dev->async_io.abort(dev->async_io.user);
    }
    dev->async_phase = ICM_ASYNC_PHASE_IDLE;
    dev->async_count_start_cycle = 0u;
    dev->async_data_start_cycle = 0u;
    clear_pending_samples(dev);

#if ICM42688_USE_CLKIN_32KHZ
    if (!external_clock_io_complete(dev) ||
        !deactivate_external_clock_42688(dev)) {
        enter_error(dev);
        return false;
    }
#endif

    dev->state = ICM42670P_STATE_OFF;
    dev->status &= (uint8_t)~ICM42670P_STATUS_ONLINE;
    return true;
}

void icm42670p_set_async_io(icm42670p_t *dev, const icm42670p_async_io_t *io)
{
    if (dev == NULL) {
        return;
    }
    if (dev->async_io.abort != NULL && dev->async_phase != ICM_ASYNC_PHASE_IDLE) {
        dev->async_io.abort(dev->async_io.user);
    }
    dev->async_phase = ICM_ASYNC_PHASE_IDLE;
    dev->async_samples = 0u;
    dev->async_count_start_cycle = 0u;
    dev->async_data_start_cycle = 0u;
    if (io == NULL) {
        memset(&dev->async_io, 0, sizeof(dev->async_io));
        return;
    }
    dev->async_io = *io;
}

bool icm42670p_set_external_clock_io(
    icm42670p_t *dev,
    const icm42670p_external_clock_io_t *io)
{
    if (dev == NULL || dev->state != ICM42670P_STATE_OFF ||
        dev->external_clock_running ||
        dev->external_clock_rtc_mode_selected) {
        return false;
    }
    if (io == NULL) {
        memset(&dev->external_clock_io, 0,
               sizeof(dev->external_clock_io));
        return true;
    }
    if (io->start == NULL || io->stop == NULL ||
        io->is_running == NULL) {
        return false;
    }
    dev->external_clock_io = *io;
    return true;
}

void icm42670p_get_profile(const icm42670p_t *dev, icm42670p_profile_t *profile)
{
    if (profile == NULL) {
        return;
    }
    memset(profile, 0, sizeof(*profile));
    if (dev == NULL) {
        return;
    }

    profile->fifo_count_phase_last_cycles =
        dev->profile_fifo_count_phase_last_cycles;
    profile->fifo_count_phase_max_cycles =
        dev->profile_fifo_count_phase_max_cycles;
    profile->fifo_data_complete_last_cycles =
        dev->profile_fifo_data_complete_last_cycles;
    profile->fifo_data_complete_max_cycles =
        dev->profile_fifo_data_complete_max_cycles;
    profile->fifo_decode_last_cycles =
        dev->profile_fifo_decode_last_cycles;
    profile->fifo_decode_max_cycles =
        dev->profile_fifo_decode_max_cycles;
    if (dev->profile_fifo_decode_count != 0u) {
        profile->fifo_decode_avg_cycles =
            (uint32_t)(dev->profile_fifo_decode_sum_cycles /
                       dev->profile_fifo_decode_count);
    }
    profile->fifo_decode_count = dev->profile_fifo_decode_count;
    profile->fifo_decode_samples_last =
        dev->profile_fifo_decode_samples_last;
    profile->fifo_decode_samples_max =
        dev->profile_fifo_decode_samples_max;
    profile->fifo_decode_samples_0_count =
        dev->profile_fifo_decode_samples_0_count;
    profile->fifo_decode_samples_1_count =
        dev->profile_fifo_decode_samples_1_count;
    profile->fifo_decode_samples_2_count =
        dev->profile_fifo_decode_samples_2_count;
    profile->fifo_decode_samples_3_4_count =
        dev->profile_fifo_decode_samples_3_4_count;
    profile->fifo_decode_samples_5_8_count =
        dev->profile_fifo_decode_samples_5_8_count;
    profile->fifo_decode_samples_9_16_count =
        dev->profile_fifo_decode_samples_9_16_count;
    profile->fifo_decode_samples_17_32_count =
        dev->profile_fifo_decode_samples_17_32_count;
    profile->fifo_decode_samples_over_32_count =
        dev->profile_fifo_decode_samples_over_32_count;
    profile->fifo_decode_samples_sum =
        dev->profile_fifo_decode_samples_sum;
    profile->pending_depth_last =
        dev->profile_pending_depth_last;
    profile->pending_depth_max =
        dev->profile_pending_depth_max;
    profile->fifo_count_wait_last_cycles =
        dev->profile_fifo_count_wait_last_cycles;
    profile->fifo_count_wait_max_cycles =
        dev->profile_fifo_count_wait_max_cycles;
    profile->fifo_data_wait_last_cycles =
        dev->profile_fifo_data_wait_last_cycles;
    profile->fifo_data_wait_max_cycles =
        dev->profile_fifo_data_wait_max_cycles;
    profile->fifo_count_samples_last =
        dev->profile_fifo_count_samples_last;
    profile->fifo_count_samples_max =
        dev->profile_fifo_count_samples_max;
    profile->fifo_data_samples_last =
        dev->profile_fifo_data_samples_last;
    profile->fifo_data_samples_max =
        dev->profile_fifo_data_samples_max;
    profile->fifo_count_start_interval_last_cycles =
        dev->profile_fifo_count_start_interval_last_cycles;
    profile->fifo_count_start_interval_max_cycles =
        dev->profile_fifo_count_start_interval_max_cycles;
    profile->fifo_decode_interval_last_cycles =
        dev->profile_fifo_decode_interval_last_cycles;
    profile->fifo_decode_interval_max_cycles =
        dev->profile_fifo_decode_interval_max_cycles;
    profile->running_pre_fifo_last_cycles =
        dev->profile_running_pre_fifo_last_cycles;
    profile->running_pre_fifo_max_cycles =
        dev->profile_running_pre_fifo_max_cycles;
    profile->running_temp_last_cycles =
        dev->profile_running_temp_last_cycles;
    profile->running_temp_max_cycles =
        dev->profile_running_temp_max_cycles;
    profile->running_temp_count =
        dev->profile_running_temp_count;
    profile->running_reg_check_last_cycles =
        dev->profile_running_reg_check_last_cycles;
    profile->running_reg_check_max_cycles =
        dev->profile_running_reg_check_max_cycles;
    profile->running_reg_check_count =
        dev->profile_running_reg_check_count;
}

void icm42670p_reset_profile(icm42670p_t *dev)
{
    if (dev == NULL) {
        return;
    }

    dev->profile_fifo_count_phase_last_cycles = 0u;
    dev->profile_fifo_count_phase_max_cycles = 0u;
    dev->profile_fifo_data_complete_last_cycles = 0u;
    dev->profile_fifo_data_complete_max_cycles = 0u;
    dev->profile_fifo_decode_last_cycles = 0u;
    dev->profile_fifo_decode_max_cycles = 0u;
    dev->profile_fifo_decode_sum_cycles = 0u;
    dev->profile_fifo_decode_count = 0u;
    dev->profile_fifo_decode_samples_last = 0u;
    dev->profile_fifo_decode_samples_max = 0u;
    dev->profile_fifo_decode_samples_0_count = 0u;
    dev->profile_fifo_decode_samples_1_count = 0u;
    dev->profile_fifo_decode_samples_2_count = 0u;
    dev->profile_fifo_decode_samples_3_4_count = 0u;
    dev->profile_fifo_decode_samples_5_8_count = 0u;
    dev->profile_fifo_decode_samples_9_16_count = 0u;
    dev->profile_fifo_decode_samples_17_32_count = 0u;
    dev->profile_fifo_decode_samples_over_32_count = 0u;
    dev->profile_fifo_decode_samples_sum = 0u;
    dev->profile_pending_depth_last = 0u;
    dev->profile_pending_depth_max = 0u;
    dev->profile_fifo_count_wait_last_cycles = 0u;
    dev->profile_fifo_count_wait_max_cycles = 0u;
    dev->profile_fifo_data_wait_last_cycles = 0u;
    dev->profile_fifo_data_wait_max_cycles = 0u;
    dev->profile_fifo_count_samples_last = 0u;
    dev->profile_fifo_count_samples_max = 0u;
    dev->profile_fifo_data_samples_last = 0u;
    dev->profile_fifo_data_samples_max = 0u;
    dev->profile_fifo_count_start_interval_last_cycles = 0u;
    dev->profile_fifo_count_start_interval_max_cycles = 0u;
    dev->profile_fifo_decode_interval_last_cycles = 0u;
    dev->profile_fifo_decode_interval_max_cycles = 0u;
    dev->profile_fifo_count_start_count = 0u;
    dev->profile_fifo_count_empty_count = 0u;
    dev->profile_fifo_count_nonempty_count = 0u;
    dev->profile_fifo_count_raw_last = 0u;
    dev->profile_fifo_count_raw_at_decode = 0u;
    dev->profile_fifo_count_attempts_since_decode = 0u;
    dev->profile_fifo_count_empty_since_decode = 0u;
    dev->profile_fifo_count_attempts_last_decode = 0u;
    dev->profile_fifo_count_empty_last_decode = 0u;
    dev->profile_fifo_count_start_fail_count = 0u;
    dev->profile_fifo_data_start_fail_count = 0u;
    dev->profile_fifo_count_complete_fail_count = 0u;
    dev->profile_fifo_data_complete_fail_count = 0u;
    dev->profile_fifo_decode_fail_count = 0u;
    dev->profile_running_pre_fifo_last_cycles = 0u;
    dev->profile_running_pre_fifo_max_cycles = 0u;
    dev->profile_running_temp_last_cycles = 0u;
    dev->profile_running_temp_max_cycles = 0u;
    dev->profile_running_temp_count = 0u;
    dev->profile_running_reg_check_last_cycles = 0u;
    dev->profile_running_reg_check_max_cycles = 0u;
    dev->profile_running_reg_check_count = 0u;
    dev->profile_last_fifo_decode_cycle = 0u;
}

bool icm42670p_service_pending(const icm42670p_t *dev)
{
    return dev != NULL && dev->async_phase != ICM_ASYNC_PHASE_IDLE;
}

bool icm42670p_service_ready(const icm42670p_t *dev)
{
    if (dev == NULL) {
        return false;
    }
    if (dev->async_phase == ICM_ASYNC_PHASE_IDLE) {
        return true;
    }
    if (dev->async_io.ready != NULL) {
        return dev->async_io.ready(dev->async_io.user);
    }
    return true;
}

static bool begin_42688_after_reset(icm42670p_t *dev)
{
    if (dev == NULL || dev->chip != ICM42670P_CHIP_42688P) {
        return false;
    }
#if ICM42688_ENABLE_SELF_TEST
    if (!blocking_spi_allowed(dev) ||
        !icm42688_self_test_runtime_start(
            &dev->self_test_runtime, dev->reset_count)) {
        self_test_fail_closed(dev);
        return false;
    }
    dev->state = ICM42670P_STATE_SELF_TEST;
    dev->state_tick = HAL_GetTick();
    return true;
#else
    dev->state = ICM42670P_STATE_START_SENSORS;
    dev->state_tick = HAL_GetTick();
    return true;
#endif
}

bool icm42670p_poll(icm42670p_t *dev)
{
    uint8_t value = 0u;
    uint8_t who_am_i = 0u;

    switch (dev->state) {
    case ICM42670P_STATE_OFF:
        return false;

    case ICM42670P_STATE_RESET:
        /*
         * DS-000347 Table 4 specifies 1 ms from power-up before the first
         * register read/write. Do not rely on unrelated application setup
         * (including estimator initialization) to provide that delay. Two
         * unsigned HAL tick transitions guarantee a full millisecond despite
         * tick-edge phase and remain correct across uint32_t wrap.
         */
        if (dev->power_on_register_fence_pending) {
            if ((HAL_GetTick() - dev->state_tick) <
                ICM42688_POWER_ON_REGISTER_FENCE_TICKS) {
                return false;
            }
            dev->power_on_register_fence_pending = false;
        }
        dev->status = 0u;
        dev->reset_count++;
        dev->gyro_ringdown_guard_count = 0u;
        dev->gyro_ringdown_guard_generation = dev->reset_count;
#if ICM42688_CHARACTERIZE_GYRO_RINGDOWN_GUARD
        dev->gyro_ringdown_guard_requested_us =
            ICM42688_GYRO_RINGDOWN_GUARD_REQUESTED_DWELL_US;
#else
        dev->gyro_ringdown_guard_requested_us = 0u;
#endif
        dev->gyro_ringdown_guard_actual_us = 0u;
        dev->gyro_first_enable_command_timestamp_us = 0u;
        dev->gyro_reset_command_timestamp_us = 0u;
        dev->gyro_reset_command_tick_ms = 0u;
        dev->gyro_reset_command_timestamp_valid = false;
        dev->startup_sequence_generation = dev->reset_count;
        dev->startup_power_command_timestamp_us = 0u;
        dev->startup_power_command_tick_ms = 0u;
        dev->startup_settle_actual_us = 0u;
        dev->startup_discarded_bytes = 0u;
        dev->startup_drain_count = 0u;
        dev->startup_power_command_attempted = false;
        dev->startup_power_command_succeeded = false;
        dev->fifo_sensor_time_unwrapped_us = 0u;
        icm42688_fifo_timestamp_accumulator_reset(
            &dev->fifo_timestamp_accumulator);
        dev->fifo_sensor_timestamp_raw = 0u;
        dev->chip = ICM42670P_CHIP_UNKNOWN;
        dev->reg_bank = 0xffu;
        (void)select_bank_42688(dev, REG88_BANK0);
        if (!read_reg_checked(dev, REG_WHO_AM_I, &who_am_i)) {
            enter_error(dev);
            return false;
        }
        dev->who_am_i = who_am_i;
        if (who_am_i == ICM42688P_WHOAMI) {
            dev->chip = ICM42670P_CHIP_42688P;
            dev->sample_period_us = ICM42688_SAMPLE_PERIOD_US;
            dev->source_rate_hz = ICM42688_SOURCE_RATE_HZ;
            dev->fifo_timestamp_delta_us = ICM42688_SAMPLE_PERIOD_US;
            dev->fifo_timestamp_delta_min_us = 0u;
            dev->fifo_timestamp_delta_max_us = 0u;
            dev->fifo_timing_status = ICM42670P_TIMING_STATUS_FIFO_TS_ACTIVE |
                                      ICM42670P_TIMING_STATUS_HIGH_RES;
            spi_set_prescaler(dev, LL_SPI_BAUDRATEPRESCALER_DIV8);
            if (!write_reg88_checked(dev, REG88_BANK0, REG88_DEVICE_CONFIG, REG88_DEVICE_SOFT_RESET)) {
                enter_error(dev);
                return false;
            }
            dev->gyro_reset_command_timestamp_us = now_us();
            dev->gyro_reset_command_tick_ms = HAL_GetTick();
            dev->gyro_reset_command_timestamp_valid = true;
        }
        else {
            enter_error(dev);
            return false;
        }
        dev->state = ICM42670P_STATE_WAIT_RESET;
        dev->state_tick = HAL_GetTick();
        return false;

    case ICM42670P_STATE_WAIT_RESET:
        if ((HAL_GetTick() - dev->state_tick) <
            ICM_RESET_QUIET_TICKS) {
            return false;
        }

        if (dev->chip == ICM42670P_CHIP_42688P) {
            if (read_reg88_checked(dev, REG88_BANK0, REG88_WHO_AM_I, &dev->who_am_i) &&
                dev->who_am_i == ICM42688P_WHOAMI &&
                read_reg88_checked(dev, REG88_BANK0, REG88_DEVICE_CONFIG, &value) &&
                value == 0u &&
                read_reg88_checked(dev, REG88_BANK0, REG88_INT_STATUS, &value) &&
                ((value & REG88_INT_STATUS_RESET_DONE) != 0u)) {
#if ICM42688_CHARACTERIZE_GYRO_RINGDOWN_GUARD
                if (!dev->gyro_reset_command_timestamp_valid ||
                    dev->gyro_ringdown_guard_generation !=
                        dev->reset_count) {
                    self_test_fail_closed(dev);
                    return false;
                }
                dev->state =
                    ICM42670P_STATE_WAIT_GYRO_RINGDOWN_GUARD;
                return false;
#else
                (void)begin_42688_after_reset(dev);
                return false;
#endif
            }
        }
        else {
            enter_error(dev);
            return false;
        }

        if ((HAL_GetTick() - dev->state_tick) > ICM_RESET_TIMEOUT_MS) {
            if (++dev->retry >= ICM_MAX_RETRIES) {
                enter_error(dev);
            } else {
                dev->state = ICM42670P_STATE_RESET;
            }
        }
        return false;

#if ICM42688_CHARACTERIZE_GYRO_RINGDOWN_GUARD
    case ICM42670P_STATE_WAIT_GYRO_RINGDOWN_GUARD: {
        const uint32_t elapsed_us =
            now_us() - dev->gyro_reset_command_timestamp_us;
        const uint32_t elapsed_ms =
            HAL_GetTick() - dev->gyro_reset_command_tick_ms;

        if (!dev->gyro_reset_command_timestamp_valid ||
            dev->gyro_ringdown_guard_generation != dev->reset_count) {
            self_test_fail_closed(dev);
            return false;
        }
        if (elapsed_ms >= ICM_GYRO_RINGDOWN_GUARD_TIMEOUT_MS) {
            self_test_fail_closed(dev);
            return false;
        }
        if (elapsed_us >=
                ICM42688_GYRO_RINGDOWN_GUARD_REQUESTED_DWELL_US &&
            elapsed_ms <
                ICM42688_GYRO_RINGDOWN_GUARD_REQUESTED_DWELL_US /
                    UINT32_C(1000)) {
            self_test_fail_closed(dev);
            return false;
        }
        if (elapsed_us <
                ICM42688_GYRO_RINGDOWN_GUARD_REQUESTED_DWELL_US ||
            elapsed_ms <
                ICM42688_GYRO_RINGDOWN_GUARD_REQUESTED_DWELL_US /
                    UINT32_C(1000)) {
            return false;
        }
        (void)begin_42688_after_reset(dev);
        return false;
    }
#endif

#if ICM42688_ENABLE_SELF_TEST
    case ICM42670P_STATE_SELF_TEST: {
        icm42688_self_test_runtime_step_result_t step_result =
            icm42688_self_test_runtime_step(&dev->self_test_runtime);

        if (step_result == ICM42688_SELF_TEST_RUNTIME_STEP_INVALID ||
            step_result == ICM42688_SELF_TEST_RUNTIME_STEP_IDLE) {
            self_test_fail_closed(dev);
            return false;
        }
        if (icm42688_self_test_runtime_is_terminal(
                &dev->self_test_runtime)) {
            icm42670p_self_test_status_t self_test_status;

            self_test_emit_once(dev);
            icm42670p_get_self_test_status(dev, &self_test_status);
            if (!self_test_status.passed) {
                self_test_fail_closed(dev);
                return false;
            }
#if ICM42688_POST_SELF_TEST_SOFT_RESET
            dev->state =
                ICM42670P_STATE_POST_SELF_TEST_SOFT_RESET;
#else
            dev->state = ICM42670P_STATE_START_SENSORS;
#endif
            dev->state_tick = HAL_GetTick();
        }
        return false;
    }

#if ICM42688_POST_SELF_TEST_SOFT_RESET
    case ICM42670P_STATE_POST_SELF_TEST_SOFT_RESET:
        /*
         * ICM-42688-P SIGNAL_PATH_RESET bit 4 is reserved.  A full
         * sensor soft reset is DEVICE_CONFIG.SOFT_RESET_CONFIG bit 0.
         * This characterization-only reset is attempted exactly once;
         * any write failure is terminal so it cannot recursively rerun
         * self-test or issue another reset command.
         */
        if (dev->chip != ICM42670P_CHIP_42688P ||
            !blocking_spi_allowed(dev) ||
            !write_reg88_checked(
                dev, REG88_BANK0, REG88_DEVICE_CONFIG,
                REG88_DEVICE_SOFT_RESET)) {
            self_test_fail_closed(dev);
            return false;
        }
        dev->reg_bank = UINT8_MAX;
        dev->fifo_sensor_time_unwrapped_us = 0u;
        icm42688_fifo_timestamp_accumulator_reset(
            &dev->fifo_timestamp_accumulator);
        dev->fifo_sensor_timestamp_raw = 0u;
        dev->state =
            ICM42670P_STATE_WAIT_POST_SELF_TEST_SOFT_RESET;
        dev->state_tick = HAL_GetTick();
        return false;

    case ICM42670P_STATE_WAIT_POST_SELF_TEST_SOFT_RESET: {
        uint32_t elapsed_ms = HAL_GetTick() - dev->state_tick;

        /*
         * The data sheet requires no register access for 1 ms after
         * SOFT_RESET_CONFIG.  Once that interval has elapsed, WHO_AM_I,
         * the self-cleared DEVICE_CONFIG value, and the read-to-clear
         * RESET_DONE status form the completion gate.  DEVICE_CONFIG is
         * checked before consuming RESET_DONE.  Incomplete reset state
         * may settle until the bounded timeout; an SPI error or identity
         * mismatch fails immediately.
         *
         * reset_count deliberately remains unchanged.  No sample is
         * published between the boot reset and this cleanup reset, and
         * preserving the logical generation keeps the completed
         * self-test evidence bound to the first published raw data.
         */
        if (elapsed_ms < ICM_RESET_QUIET_TICKS) {
            return false;
        }
        if (!blocking_spi_allowed(dev) ||
            !read_reg88_checked(
                dev, REG88_BANK0, REG88_WHO_AM_I,
                &dev->who_am_i) ||
            dev->who_am_i != ICM42688P_WHOAMI ||
            !read_reg88_checked(
                dev, REG88_BANK0, REG88_DEVICE_CONFIG, &value)) {
            self_test_fail_closed(dev);
            return false;
        }
        if (value != 0u) {
            if (elapsed_ms >= ICM_RESET_TIMEOUT_MS) {
                self_test_fail_closed(dev);
            }
            return false;
        }
        if (!read_reg88_checked(
                dev, REG88_BANK0, REG88_INT_STATUS, &value)) {
            self_test_fail_closed(dev);
            return false;
        }
        if ((value & REG88_INT_STATUS_RESET_DONE) != 0u) {
            if (dev->post_self_test_soft_reset_count !=
                UINT32_MAX) {
                dev->post_self_test_soft_reset_count++;
            }
            dev->post_self_test_soft_reset_generation =
                dev->reset_count;
            dev->state = ICM42670P_STATE_START_SENSORS;
            dev->state_tick = HAL_GetTick();
            return false;
        }
        if (elapsed_ms >= ICM_RESET_TIMEOUT_MS) {
            self_test_fail_closed(dev);
        }
        return false;
    }
#endif

    case ICM42670P_STATE_SELF_TEST_FAILED:
        return false;
#endif

    case ICM42670P_STATE_START_SENSORS: {
        icm42688_start_result_t start_result;

        if (dev->chip != ICM42670P_CHIP_42688P ||
            !blocking_spi_allowed(dev)) {
            enter_error(dev);
            return false;
        }
        start_result = configure_and_enable_42688(dev);
        if (start_result ==
            ICM42688_START_RESULT_FAILED_BEFORE_POWER) {
            enter_error(dev);
            return false;
        }
        /*
         * Even a failed SPI transaction may have reached PWR_MGMT0. Both the
         * success and ambiguous paths therefore observe the same no-I/O fence.
         */
        dev->state =
            ICM42670P_STATE_WAIT_STARTUP_REGISTER_FENCE;
        dev->state_tick = dev->startup_power_command_tick_ms;
        return false;
    }

    case ICM42670P_STATE_WAIT_STARTUP_REGISTER_FENCE:
    {
        const uint32_t elapsed_us =
            now_us() -
            dev->startup_power_command_timestamp_us;
        const uint32_t elapsed_ticks =
            HAL_GetTick() -
            dev->startup_power_command_tick_ms;

        if (!dev->startup_power_command_attempted ||
            dev->startup_sequence_generation != dev->reset_count) {
            enter_error(dev);
            return false;
        }
        if (elapsed_us < ICM42688_STARTUP_REGISTER_FENCE_US ||
            elapsed_ticks <
                ICM42688_STARTUP_REGISTER_FENCE_TICKS) {
            if (elapsed_us >=
                    ICM42688_STARTUP_TIMEOUT_MS * UINT32_C(1000) ||
                elapsed_ticks >= ICM42688_STARTUP_TIMEOUT_MS) {
                dev->config_error_count++;
                record_config_error(dev);
                emit_acquisition_startup_event_42688(
                    dev,
                    ICM42670P_ACQUISITION_STARTUP_ACCESS_FENCE_COMPLETE,
                    dev->startup_power_command_timestamp_us +
                        elapsed_us,
                    elapsed_us,
                    false);
                enter_error(dev);
            }
            return false;
        }
        if (!dev->startup_power_command_succeeded) {
            enter_error(dev);
            return false;
        }
        emit_acquisition_startup_event_42688(
            dev,
            ICM42670P_ACQUISITION_STARTUP_ACCESS_FENCE_COMPLETE,
            dev->startup_power_command_timestamp_us + elapsed_us,
            elapsed_us,
            true);
        dev->state = ICM42670P_STATE_DISCARD_STARTUP_SAMPLES;
        dev->state_tick = HAL_GetTick();
        return false;
    }

    case ICM42670P_STATE_DISCARD_STARTUP_SAMPLES: {
        const uint32_t elapsed_us =
            now_us() -
            dev->startup_power_command_timestamp_us;
        const uint32_t elapsed_ticks =
            HAL_GetTick() -
            dev->startup_power_command_tick_ms;

        if (!dev->startup_power_command_attempted ||
            !dev->startup_power_command_succeeded ||
            dev->startup_sequence_generation != dev->reset_count) {
            emit_acquisition_startup_event_42688(
                dev,
                ICM42670P_ACQUISITION_STARTUP_DISCARD_DRAIN_COMPLETE,
                now_us(),
                dev->startup_discarded_bytes /
                    ICM42688_FIFO_SAMPLE_SIZE,
                false);
            enter_error(dev);
            return false;
        }
        if (elapsed_us >= ICM42688_STARTUP_DISCARD_US &&
            elapsed_ticks >=
                ICM42688_STARTUP_DISCARD_TICKS) {
            dev->startup_settle_actual_us = elapsed_us;
            emit_acquisition_startup_event_42688(
                dev,
                ICM42670P_ACQUISITION_STARTUP_DISCARD_DRAIN_COMPLETE,
                dev->startup_power_command_timestamp_us +
                    elapsed_us,
                dev->startup_discarded_bytes /
                    ICM42688_FIFO_SAMPLE_SIZE,
                true);
            dev->state = ICM42670P_STATE_FINALIZE_STARTUP;
            dev->state_tick = HAL_GetTick();
            return false;
        }
        if (elapsed_us >=
                ICM42688_STARTUP_TIMEOUT_MS * UINT32_C(1000) ||
            elapsed_ticks >= ICM42688_STARTUP_TIMEOUT_MS ||
            !discard_startup_fifo_42688(dev)) {
            dev->config_error_count++;
            record_config_error(dev);
            emit_acquisition_startup_event_42688(
                dev,
                ICM42670P_ACQUISITION_STARTUP_DISCARD_DRAIN_COMPLETE,
                dev->startup_power_command_timestamp_us +
                    elapsed_us,
                dev->startup_discarded_bytes /
                    ICM42688_FIFO_SAMPLE_SIZE,
                false);
            enter_error(dev);
        }
        return false;
    }

    case ICM42670P_STATE_FINALIZE_STARTUP:
        if (dev->chip != ICM42670P_CHIP_42688P ||
            dev->startup_settle_actual_us <
                ICM42688_STARTUP_DISCARD_US ||
            !finalize_configure_42688(dev) ||
            !read_temperature_for_chip(dev)) {
            enter_error(dev);
            return false;
        }
        if (dev->startup_sequence_count != UINT32_MAX) {
            dev->startup_sequence_count++;
        }
        dev->startup_sequence_generation = dev->reset_count;
        dev->status = ICM42670P_STATUS_ONLINE;
        dev->state = ICM42670P_STATE_RUNNING;
        dev->state_tick = HAL_GetTick();
        dev->last_reg_check_tick = HAL_GetTick();
        dev->consecutive_errors = 0u;
        dev->recovery_attempt_count = 0u;
        return false;

    case ICM42670P_STATE_CONFIGURE:
        enter_error(dev);
        return false;

    case ICM42670P_STATE_RUNNING:
    {
        uint32_t pre_fifo_start_cycles = now_cycles();
        bool temp_due =
            (HAL_GetTick() - dev->last_temp_tick) >= ICM_TEMP_UPDATE_MS;
        bool reg_check_due =
            (HAL_GetTick() - dev->last_reg_check_tick) >= ICM_REG_CHECK_INTERVAL_MS;

        if (dev->async_phase != ICM_ASYNC_PHASE_IDLE) {
            bool got_sample = read_fifo_for_chip(dev);
            recover_if_needed(dev);
            return got_sample;
        }

        if (temp_due) {
            uint32_t temp_start_cycles = now_cycles();
            (void)read_temperature_for_chip(dev);
            profile_observe_max(now_cycles() - temp_start_cycles,
                                &dev->profile_running_temp_last_cycles,
                                &dev->profile_running_temp_max_cycles);
            dev->profile_running_temp_count++;
        }
        if (reg_check_due) {
            uint32_t reg_start_cycles = now_cycles();
            verify_next_config_register_for_chip(dev);
            profile_observe_max(now_cycles() - reg_start_cycles,
                                &dev->profile_running_reg_check_last_cycles,
                                &dev->profile_running_reg_check_max_cycles);
            dev->profile_running_reg_check_count++;
        } else {
            verify_next_config_register_for_chip(dev);
        }
        recover_if_needed(dev);
        if (dev->state != ICM42670P_STATE_RUNNING) {
            return false;
        }
        profile_observe_max(now_cycles() - pre_fifo_start_cycles,
                            &dev->profile_running_pre_fifo_last_cycles,
                            &dev->profile_running_pre_fifo_max_cycles);
        return read_fifo_for_chip(dev);
    }

    case ICM42670P_STATE_ERROR:
    default:
        /*
         * A failed PWR_MGMT0 transfer is ambiguous: the gyro may have entered
         * low-noise mode even when the MCU observed a bus error. Never issue
         * the recovery soft reset before the documented 45 ms minimum ON time
         * has elapsed on both independent MCU clocks.
         */
        if (dev->chip == ICM42670P_CHIP_42688P &&
            dev->startup_power_command_attempted &&
            ((now_us() -
                  dev->startup_power_command_timestamp_us) <
                 ICM42688_MIN_GYRO_ON_US ||
             (HAL_GetTick() -
                  dev->startup_power_command_tick_ms) <
                 ICM42688_MIN_GYRO_ON_TICKS)) {
            return false;
        }
        if ((HAL_GetTick() - dev->state_tick) >= ICM_RESET_RETRY_MS) {
            if (dev->recovery_attempt_count <
                ICM42688_MAX_RECOVERY_ATTEMPTS) {
                dev->recovery_attempt_count++;
#if ICM42688_USE_CLKIN_32KHZ
                /*
                 * A reset restores pin 9 to INT2. RTC mode must therefore be
                 * cleared while CLKIN is still present, and the MCU output
                 * must then be disconnected before issuing that reset.
                 */
                if (!deactivate_external_clock_42688(dev)) {
                    dev->state_tick = HAL_GetTick();
                    return false;
                }
#endif
                enter_reset(dev);
            }
        }
        return false;
    }
}

void icm42670p_get_sample(const icm42670p_t *dev, icm42670p_sample_t *sample)
{
    copy_latest_sample(dev, sample);
}

bool icm42670p_pop_sample(icm42670p_t *dev, icm42670p_sample_t *sample)
{
    if (dev == NULL || sample == NULL || dev->pending_index >= dev->pending_count) {
        return false;
    }

    *sample = dev->pending[dev->pending_index];
    dev->pending_index++;
    if (dev->pending_index >= dev->pending_count) {
        clear_pending_samples(dev);
    }
    return true;
}
