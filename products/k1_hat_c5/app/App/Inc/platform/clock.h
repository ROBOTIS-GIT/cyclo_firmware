#ifndef K1_HAT_C5_PLATFORM_CLOCK_H_
#define K1_HAT_C5_PLATFORM_CLOCK_H_

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  PLATFORM_CLOCK_OK = 0,
  PLATFORM_CLOCK_HSE_TIMEOUT,
  PLATFORM_CLOCK_PSIS_TIMEOUT,
  PLATFORM_CLOCK_SYSCLK_TIMEOUT,
} platform_clock_result_t;

platform_clock_result_t platform_clock_config(void);

#ifdef __cplusplus
}
#endif

#endif
