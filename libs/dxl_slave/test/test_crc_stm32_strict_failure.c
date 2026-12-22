#include <signal.h>
#include <sys/resource.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include "unity.h"

#include "dxl_protocol.h"
#include "mx_crc.h"

dxl_fake_crc_t dxl_fake_crc;
bool dxl_fake_crc_corrupt_output = true;
uint32_t dxl_fake_crc_set_initial_count;
uint32_t dxl_fake_crc_reset_count;
uint32_t dxl_fake_crc_feed_count;
uint32_t dxl_fake_crc_read_count;

void setUp(void)
{
    dxl_fake_crc.initial = 0u;
    dxl_fake_crc.value = 0u;
    dxl_fake_crc_set_initial_count = 0u;
    dxl_fake_crc_reset_count = 0u;
    dxl_fake_crc_feed_count = 0u;
    dxl_fake_crc_read_count = 0u;
}

void tearDown(void)
{
}

static void test_strict_backend_reports_failed_self_test(void)
{
    dxl_crc16_init();
    TEST_ASSERT_EQUAL(DXL_CRC_ACCEL_MODE_FAILED, dxl_crc16_accel_mode());
}

static void assert_failed_backend_traps(bool incremental)
{
    static const uint8_t data[] = {0xffu};
    int status = 0;
    pid_t child;

    dxl_crc16_init();
    TEST_ASSERT_EQUAL(DXL_CRC_ACCEL_MODE_FAILED, dxl_crc16_accel_mode());

    child = fork();
    TEST_ASSERT_TRUE(child >= 0);
    if (child == 0) {
        const struct rlimit no_core = {0, 0};

        (void)setrlimit(RLIMIT_CORE, &no_core);
        if (incremental) {
            (void)dxl_crc16_update(0u, data[0]);
        } else {
            (void)dxl_crc16_calc(0u, data, (uint16_t)sizeof(data));
        }
        _exit(0);
    }

    TEST_ASSERT_EQUAL(child, waitpid(child, &status, 0));
    TEST_ASSERT_TRUE(WIFSIGNALED(status));
    TEST_ASSERT_TRUE(
        WTERMSIG(status) == SIGILL || WTERMSIG(status) == SIGTRAP);
}

static void test_strict_failed_buffered_calculation_traps(void)
{
    assert_failed_backend_traps(false);
}

static void test_strict_failed_incremental_update_traps(void)
{
    assert_failed_backend_traps(true);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_strict_backend_reports_failed_self_test);
    RUN_TEST(test_strict_failed_buffered_calculation_traps);
    RUN_TEST(test_strict_failed_incremental_update_traps);
    return UNITY_END();
}
