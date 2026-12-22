/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include <assert.h>

#include "../App/Inc/control_table/icm_dxl_ct.h"

#define TEST_DXL_PACKET_BYTES 1280u
#define TEST_STATUS_BYTES(length) \
    ((length) + (((length) + 2u) / 3u) + 11u)

_Static_assert(ICM_HANDOFF_DIAGNOSTICS == 1u,
               "test must compile the handoff layout");
_Static_assert(ICM_CT_DEBUG_DIAGNOSTICS == 0u,
               "handoff layout must not enable legacy diagnostics");
_Static_assert(ICM_CT_RAW_NATIVE_END == 664u,
               "legacy contiguous read window changed");
_Static_assert(ICM_CT_PRODUCTION_DIAG_BASE == 664u,
               "handoff diagnostic block must follow the production table");
_Static_assert(ICM_CT_PRODUCTION_DIAG_LEN == 276u,
               "handoff diagnostic block length changed");
_Static_assert(ICM_CT_PRODUCTION_DIAG_END == 940u,
               "handoff diagnostic end changed");
_Static_assert(ICM_CT_FACTORY_DATA_BASE == 2816u &&
               ICM_CT_FACTORY_DATA_SIZE == 160u && ICM_CT_SIZE == 2976u,
               "factory identity window changed");
_Static_assert(ICM_CT_PRODUCTION_SIZE == ICM_CT_SIZE,
               "factory identity must also be readable in production");
/* Factory identity is a sparse read, not a request to enlarge realtime
 * packet buffers to contain the whole address space. */
_Static_assert(TEST_STATUS_BYTES(ICM_CT_PRODUCTION_DIAG_END) == 1265u,
               "worst-case stuffing calculation changed");
_Static_assert(TEST_STATUS_BYTES(ICM_CT_PRODUCTION_DIAG_END) <= TEST_DXL_PACKET_BYTES,
               "1280-byte packet cannot hold handoff table");
_Static_assert(TEST_STATUS_BYTES(ICM_CT_RAW_NATIVE_END) <= 1024u &&
               TEST_STATUS_BYTES(ICM_CT_FACTORY_DATA_SIZE) <= 1024u,
               "bounded production reads must still fit a 1024-byte packet");

int main(void)
{
    assert(ICM_CT_PRODUCTION_DIAG_END <= ICM_CT_FACTORY_DATA_BASE);
    assert(ICM_CT_FACTORY_DATA_BASE + ICM_CT_FACTORY_DATA_SIZE == ICM_CT_SIZE);
    return 0;
}
