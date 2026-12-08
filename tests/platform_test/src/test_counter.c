#include <zephyr/device.h>
#include <zephyr/drivers/counter.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

static const struct device* const rtc_dev = DEVICE_DT_GET(DT_NODELABEL(rtc));
static K_SEM_DEFINE(alarm_sem, 0, 1);
static uint32_t alarm_fired_ticks;

static void rtc_alarm_cb(const struct device* dev, uint8_t chan_id,
                         uint32_t ticks, void* user_data) {
    ARG_UNUSED(dev);
    ARG_UNUSED(chan_id);
    ARG_UNUSED(user_data);
    alarm_fired_ticks = ticks;
    k_sem_give(&alarm_sem);
}

ZTEST_SUITE(mw320_counter, NULL, NULL, NULL, NULL, NULL);

ZTEST(mw320_counter, test_device_ready_and_freq) {
    zassert_true(device_is_ready(rtc_dev), "RTC counter device not ready");
    uint32_t freq = counter_get_frequency(rtc_dev);
    zassert_equal(freq, 1024U, "Expected 1024 Hz RTC frequency, got %u", freq);
}

ZTEST(mw320_counter, test_counter_advances) {
    uint32_t t0 = 0U;
    uint32_t t1 = 0U;

    zassert_ok(counter_get_value(rtc_dev, &t0));
    k_msleep(50);
    zassert_ok(counter_get_value(rtc_dev, &t1));

    uint32_t delta = t1 - t0;
    zassert_true(delta >= 30U && delta <= 100U,
                 "Expected ~51 ticks in 50ms, got %u (t0=%u, t1=%u)", delta, t0,
                 t1);
}

ZTEST(mw320_counter, test_alarm_fires_and_cancels) {
    k_sem_reset(&alarm_sem);
    alarm_fired_ticks = 0U;

    struct counter_alarm_cfg cfg = {
        .flags = 0U,
        .ticks = counter_us_to_ticks(rtc_dev, 50000U),
        .callback = rtc_alarm_cb,
        .user_data = NULL,
    };

    zassert_ok(counter_set_channel_alarm(rtc_dev, 0U, &cfg));
    zassert_ok(k_sem_take(&alarm_sem, K_MSEC(500)),
               "RTC alarm did not fire within 500ms");

    /* Schedule a distant alarm and cancel it */
    cfg.ticks = counter_us_to_ticks(rtc_dev, 5000000U);
    zassert_ok(counter_set_channel_alarm(rtc_dev, 0U, &cfg));
    zassert_ok(counter_cancel_channel_alarm(rtc_dev, 0U));
}
