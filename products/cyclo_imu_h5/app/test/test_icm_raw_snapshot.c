#include <assert.h>
#include <math.h>
#include <string.h>
#include "icm_raw_snapshot.h"

static uint32_t load32(const uint8_t *p)
{
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

int main(void)
{
    uint8_t data[ICM_CT_RAW_NATIVE_LEN];
    icm42670p_sample_t s = {0};
    _Static_assert(ICM_CT_RAW_NATIVE_BASE == 624u, "legacy CT must not move");
    _Static_assert(ICM_CT_RAW_NATIVE_END == 664u, "raw block size");
    s.native_status = 3u;
    s.sample_count = UINT32_MAX;
    s.timestamp_us = UINT32_MAX;
    s.irq_timestamp_valid = s.dma_complete_timestamp_valid = true;
    s.gyro_rad_s[0] = -0.5f;
    s.accel_g[2] = 1.0f;
    s.temperature_cdeg = -1234;
    s.sample_period_us = 1000u;
    s.clip_flags = 8u;
    icm_raw_snapshot_pack(data, &s);
    assert(data[0] == 1u && data[1] == 3u && data[2] == 8u);
    assert(load32(data + 4) == UINT32_MAX && load32(data + 8) == UINT32_MAX);
    assert((int32_t)load32(data + 12) == -524288);
    assert(load32(data + 32) == 1048576u);
    assert((int16_t)(data[36] | data[37] << 8) == -1234);
    assert((data[38] | data[39] << 8) == 1000u);
    memset(data, 0xa5, sizeof(data));
    s.gyro_rad_s[0] = NAN;
    icm_raw_snapshot_pack(data, &s);
    assert(data[1] == 2u && load32(data + 12) == 0u);
    for (unsigned i = 12; i < 36; ++i) assert(data[i] == 0u);
    s.gyro_rad_s[0] = 2048.0f;
    icm_raw_snapshot_pack(data, &s);
    assert(data[1] == 2u);
    s.gyro_rad_s[0] = 0.0f;
    s.native_status = 0u;
    icm_raw_snapshot_pack(data, &s);
    assert(data[1] == 2u);
    memset(data, 0xa5, sizeof(data));
    icm_raw_snapshot_pack(data, NULL);
    for (unsigned i = 1; i < sizeof(data); ++i) assert(data[i] == 0u);
    assert(data[0] == 1u && data[1] == 0u && load32(data + 4) == 0u);
    return 0;
}
