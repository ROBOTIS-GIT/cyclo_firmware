#include "cyclo_iwdg.h"

#include <stdbool.h>
#include <stddef.h>

static bool registers_valid(const cyclo_iwdg_registers_t *registers)
{
  return registers != NULL && registers->key != NULL &&
         registers->prescaler != NULL && registers->reload != NULL &&
         registers->status != NULL && registers->window != NULL;
}

cyclo_iwdg_start_result_t cyclo_iwdg_start(
    const cyclo_iwdg_registers_t *registers,
    const cyclo_iwdg_config_t *config)
{
  if (!registers_valid(registers) || config == NULL ||
      config->prescaler > UINT32_C(0xF) ||
      config->reload > CYCLO_IWDG_MAX_RELOAD ||
      config->update_mask == 0u || config->max_update_polls == 0u) {
    return CYCLO_IWDG_START_INVALID;
  }

  *registers->key = CYCLO_IWDG_KEY_ENABLE;
  *registers->key = CYCLO_IWDG_KEY_WRITE_ENABLE;
  *registers->prescaler = config->prescaler;
  *registers->reload = config->reload;
  *registers->window = CYCLO_IWDG_MAX_WINDOW;

  for (uint32_t poll = 0u; poll < config->max_update_polls; poll++) {
    if ((*registers->status & config->update_mask) == 0u) {
      *registers->key = CYCLO_IWDG_KEY_WRITE_DISABLE;
      *registers->key = CYCLO_IWDG_KEY_RELOAD;
      return CYCLO_IWDG_START_OK;
    }
  }

  *registers->key = CYCLO_IWDG_KEY_WRITE_DISABLE;
  return CYCLO_IWDG_START_UPDATE_TIMEOUT;
}

void cyclo_iwdg_refresh(const cyclo_iwdg_registers_t *registers)
{
  if (registers_valid(registers)) {
    *registers->key = CYCLO_IWDG_KEY_RELOAD;
  }
}
