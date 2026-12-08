#include <zephyr/sys/printk.h>
#include <zephyr/ztest.h>

void test_main(void) {
    ztest_run_all(NULL, false, 1, 1);
    ztest_verify_all_test_suites_ran();

    uint32_t failures = 0U;
    for (struct ztest_unit_test* test = _ztest_unit_test_list_start;
         test < _ztest_unit_test_list_end; ++test) {
        failures += test->stats->fail_count;
    }

    printk("\nTEST_RESULT:%u\n", (failures == 0U) ? 0U : 1U);
}
