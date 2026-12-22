#include "icm42670p.h"

void characterization_observer_api_must_be_unavailable(icm42670p_t *device)
{
    icm42670p_set_raw_batch_observer(device, 0, 0);
}
