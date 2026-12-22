#include <stdint.h>
#include <string.h>

#include "icm42670p.h"

#if ICM42688_ENABLE_CHARACTERIZATION_OBSERVERS != 0
#error "disabled observer contract test requires observers to be compiled out"
#endif

int main(void)
{
    icm42670p_t device;
    icm42670p_self_test_status_t self_test_status;

    memset(&device, 0, sizeof(device));
    memset(&self_test_status, 0, sizeof(self_test_status));

    /*
     * Core acquisition and self-test status types remain available. Observer
     * types and setters are checked separately by the expected-failure compile
     * and the object-symbol audit in the library Makefile.
     */
    device.fifo_batch_sequence = UINT32_C(7);
    self_test_status.reset_generation = device.fifo_batch_sequence;
    return self_test_status.reset_generation == UINT32_C(7) ? 0 : 1;
}
