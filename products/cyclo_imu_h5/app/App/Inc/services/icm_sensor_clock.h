#ifndef ICM_SENSOR_CLOCK_H
#define ICM_SENSOR_CLOCK_H
#include <stdbool.h>
#include <stdint.h>
#define ICM_SENSOR_CLOCK_TIMER_INPUT_HZ UINT32_C(240000000)
#define ICM_SENSOR_CLOCK_OUTPUT_HZ UINT32_C(32000)
#define ICM_SENSOR_CLOCK_PERIOD_TICKS UINT32_C(7500)
#define ICM_SENSOR_CLOCK_COMPARE UINT32_C(3750)
_Static_assert(ICM_SENSOR_CLOCK_TIMER_INPUT_HZ % ICM_SENSOR_CLOCK_PERIOD_TICKS == 0u &&
               ICM_SENSOR_CLOCK_TIMER_INPUT_HZ / ICM_SENSOR_CLOCK_PERIOD_TICKS == ICM_SENSOR_CLOCK_OUTPUT_HZ,
               "TIM1 must produce exact nominal 32 kHz");
_Static_assert(ICM_SENSOR_CLOCK_COMPARE * 2u == ICM_SENSOR_CLOCK_PERIOD_TICKS,
               "CLKIN must have 50 percent duty");
bool icm_sensor_clock_prepare(void);
bool icm_sensor_clock_start(void *user);
bool icm_sensor_clock_stop(void *user);
bool icm_sensor_clock_is_running(void *user);
#endif
