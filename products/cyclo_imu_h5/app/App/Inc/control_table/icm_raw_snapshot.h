#ifndef ICM_RAW_SNAPSHOT_H
#define ICM_RAW_SNAPSHOT_H

#include "icm_dxl_ct.h"
#include "icm42670p.h"

/* Sensor-native engineering units, before calibration and frame transforms. */
void icm_raw_snapshot_pack(uint8_t data[ICM_CT_RAW_NATIVE_LEN],
                           const icm42670p_sample_t *sample);

#endif
