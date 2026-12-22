/**
  ******************************************************************************
  * @file           : mx_def.h
  * @brief          : Minimal CubeMX2 status definitions for generated init code.
  ******************************************************************************
  */

#ifndef MX_DEF_H
#define MX_DEF_H

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
  SYSTEM_OK                        = 0xEAEAEAEAU,
  SYSTEM_PRESYSTEM_ERROR           = 0xF5F5F5F5U,
  SYSTEM_STARTUP_ERROR             = 0x96969696U,
  SYSTEM_INTERRUPTS_ERROR          = 0x5A5A5A5AU,
  SYSTEM_CLOCK_ERROR               = 0xA5A5A5A5U,
  SYSTEM_RESOURCES_ISOLATION_ERROR = 0x3C3C3C3CU,
  SYSTEM_POWER_ERROR               = 0xC3C3C3C3U,
  SYSTEM_PERIPHERAL_ERROR          = 0x6D6D6D6DU,
  SYSTEM_POSTSYSTEM_ERROR          = 0xB2B2B2B2U
} system_status_t;

#ifdef __cplusplus
}
#endif

#endif /* MX_DEF_H */
