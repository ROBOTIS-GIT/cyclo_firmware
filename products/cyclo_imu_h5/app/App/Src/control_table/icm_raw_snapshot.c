#include "icm_raw_snapshot.h"

#include <math.h>
#include <string.h>

static void store32(uint8_t *data, uint32_t value)
{
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
    memcpy(data, &value, sizeof(value));
#else
    for (unsigned i = 0u; i < 4u; ++i) data[i] = (uint8_t)(value >> (8u * i));
#endif
}

void icm_raw_snapshot_pack(uint8_t data[ICM_CT_RAW_NATIVE_LEN],
                           const icm42670p_sample_t *sample)
{
    bool valid = true;
    _Static_assert(ICM_CT_RAW_NATIVE_LEN == 40u, "Update the raw sample encoder");
    data[0] = 1u;
    if (sample == NULL) {
        memset(data + 1u, 0, ICM_CT_RAW_NATIVE_LEN - 1u);
        return;
    }
    for (unsigned i = 0u; i < 3u; ++i) {
        if (!isfinite(sample->gyro_rad_s[i]) || !isfinite(sample->accel_g[i]) ||
            fabsf(sample->gyro_rad_s[i]) >= 2048.0f || fabsf(sample->accel_g[i]) >= 2048.0f) {
            valid = false;
        }
    }
    valid = valid && (sample->native_status & 3u) == 3u;
    data[1] = (valid ? 1u : 0u) |
              (sample->irq_timestamp_valid && sample->dma_complete_timestamp_valid ? 2u : 0u);
    data[2] = sample->clip_flags;
    data[3] = sample->native_status;
    store32(data + 4u, sample->sample_count);
    store32(data + 8u, sample->timestamp_us);
    if (valid) {
        for (unsigned i = 0u; i < 3u; ++i) {
            store32(data + 12u + 4u * i, (uint32_t)(int32_t)roundf(sample->gyro_rad_s[i] * 1048576.0f));
            store32(data + 24u + 4u * i, (uint32_t)(int32_t)roundf(sample->accel_g[i] * 1048576.0f));
        }
    } else {
        /* Reused banks must not expose the preceding sample's axes. */
        memset(data + 12u, 0, 24u);
    }
    data[36] = (uint8_t)sample->temperature_cdeg;
    data[37] = (uint8_t)((uint16_t)sample->temperature_cdeg >> 8u);
    data[38] = (uint8_t)sample->sample_period_us;
    data[39] = (uint8_t)(sample->sample_period_us >> 8u);
}
