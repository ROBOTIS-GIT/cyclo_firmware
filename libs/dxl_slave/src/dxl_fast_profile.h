/* Private packet tracing. The general library accepts a HAL observer by
 * default. Products without one remove the call sites and argument loads. */
#ifndef DXL_FAST_PROFILE_H
#define DXL_FAST_PROFILE_H

#include "dxl_slave.h"

#ifndef DXL_ENABLE_PROFILE_MARKS
#define DXL_ENABLE_PROFILE_MARKS 1
#endif
#ifndef DXL_FAST_PROFILE_DETAIL
#define DXL_FAST_PROFILE_DETAIL 0
#endif

#if DXL_ENABLE_PROFILE_MARKS
static inline void dxl_fast_profile(dxl_slave_t *slave, uint16_t event, uint16_t value, uint32_t aux)
{
    if (slave != NULL &&
        slave->hal != NULL &&
        slave->hal->profile_mark != NULL) {
        slave->hal->profile_mark(slave->hal, event, value, aux);
    }
}
#else
#define dxl_fast_profile(slave, event, value, aux) ((void)0)
#endif

#if DXL_FAST_PROFILE_DETAIL
#define dxl_fast_profile_detail dxl_fast_profile
#else
#define dxl_fast_profile_detail(slave, event, value, aux) ((void)0)
#endif

#endif
