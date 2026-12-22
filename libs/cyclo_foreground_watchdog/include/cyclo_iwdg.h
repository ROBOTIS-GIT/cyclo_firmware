#ifndef CYCLO_IWDG_H_
#define CYCLO_IWDG_H_

#include <stdint.h>

#define CYCLO_IWDG_KEY_ENABLE        UINT32_C(0x0000CCCC)
#define CYCLO_IWDG_KEY_RELOAD        UINT32_C(0x0000AAAA)
#define CYCLO_IWDG_KEY_WRITE_ENABLE  UINT32_C(0x00005555)
#define CYCLO_IWDG_KEY_WRITE_DISABLE UINT32_C(0x00000000)
#define CYCLO_IWDG_MAX_RELOAD        UINT32_C(0x00000FFF)
#define CYCLO_IWDG_MAX_WINDOW        UINT32_C(0x00000FFF)

typedef struct {
  volatile uint32_t *key;
  volatile uint32_t *prescaler;
  volatile uint32_t *reload;
  const volatile uint32_t *status;
  volatile uint32_t *window;
} cyclo_iwdg_registers_t;

typedef struct {
  uint32_t prescaler;
  uint32_t reload;
  uint32_t update_mask;
  uint32_t max_update_polls;
} cyclo_iwdg_config_t;

typedef enum {
  CYCLO_IWDG_START_OK = 0,
  CYCLO_IWDG_START_INVALID,
  CYCLO_IWDG_START_UPDATE_TIMEOUT,
} cyclo_iwdg_start_result_t;

cyclo_iwdg_start_result_t cyclo_iwdg_start(
    const cyclo_iwdg_registers_t *registers,
    const cyclo_iwdg_config_t *config);
void cyclo_iwdg_refresh(const cyclo_iwdg_registers_t *registers);

#endif
