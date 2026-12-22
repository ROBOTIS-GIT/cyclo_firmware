/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdio.h>

#include "test_cases.h"
#include "test_support.h"

int main(void)
{
    test_frame();
    test_filter();
    test_confidence();
    test_fault_sequence();
    test_fifo_batch();
    test_time();
    test_preintegration();
    test_health();
    test_mount_alignment();
    test_precision_level();
    test_profile();
    test_stationary();

    if (test_failure_count != 0u) {
        (void)fprintf(stderr,
                      "imu_core: %u/%u checks failed\n",
                      (unsigned int)test_failure_count,
                      (unsigned int)test_check_count);
        return 1;
    }

    (void)printf("imu_core: PASS (%u checks)\n",
                 (unsigned int)test_check_count);
    return 0;
}
