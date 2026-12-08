#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/dma.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

static const struct device* const dma_dev = DEVICE_DT_GET(DT_NODELABEL(dma0));

static uint8_t __aligned(4) src_buf[256];
static uint8_t __aligned(4) dst_buf[256];
static uint8_t __aligned(4) dst_buf2[128];

struct dma_test_sync {
    struct k_sem done;
    int status;
    uint32_t channel;
};

static void dma_test_cb(const struct device* dev, void* user_data,
                        uint32_t channel, int status) {
    ARG_UNUSED(dev);
    struct dma_test_sync* sync = (struct dma_test_sync*)user_data;
    sync->status = status;
    sync->channel = channel;
    k_sem_give(&sync->done);
}

static void* dma_setup(void) {
    zassert_true(device_is_ready(dma_dev), "DMA device not ready");
    return NULL;
}

ZTEST_SUITE(mw320_dma, NULL, dma_setup, NULL, NULL, NULL);

static void run_m2m_test(uint32_t ch, uint32_t width, uint32_t burst,
                         size_t len) {
    struct dma_test_sync sync;
    k_sem_init(&sync.done, 0, 1);
    sync.status = -1;
    sync.channel = 0xFFU;

    for (size_t i = 0U; i < len; i++) {
        src_buf[i] = (uint8_t)((i * 13U + ch + width) ^ 0x5AU);
    }
    memset(dst_buf, 0, sizeof(dst_buf));

    struct dma_block_config blk = {
        .source_address = (uint32_t)src_buf,
        .dest_address = (uint32_t)dst_buf,
        .block_size = len,
        .source_addr_adj = DMA_ADDR_ADJ_INCREMENT,
        .dest_addr_adj = DMA_ADDR_ADJ_INCREMENT,
    };

    struct dma_config cfg = {
        .channel_direction = MEMORY_TO_MEMORY,
        .source_data_size = width,
        .dest_data_size = width,
        .source_burst_length = burst,
        .dest_burst_length = burst,
        .block_count = 1U,
        .head_block = &blk,
        .dma_callback = dma_test_cb,
        .user_data = &sync,
    };

    zassert_ok(dma_config(dma_dev, ch, &cfg));
    zassert_ok(dma_start(dma_dev, ch));
    zassert_ok(k_sem_take(&sync.done, K_MSEC(200)),
               "DMA ch%u width=%u burst=%u timed out", ch, width, burst);
    zassert_equal(sync.status, DMA_STATUS_COMPLETE);
    zassert_equal(sync.channel, ch);
    zassert_mem_equal(dst_buf, src_buf, len);
}

ZTEST(mw320_dma, test_m2m_widths_and_bursts) {
    run_m2m_test(0U, 1U, 1U, 64U);
    run_m2m_test(1U, 2U, 4U, 128U);
    run_m2m_test(2U, 4U, 8U, 256U);
    run_m2m_test(3U, 4U, 16U, 256U);
}

ZTEST(mw320_dma, test_reload_and_multi_channel) {
    struct dma_test_sync sync0;
    struct dma_test_sync sync1;
    k_sem_init(&sync0.done, 0, 1);
    k_sem_init(&sync1.done, 0, 1);

    for (size_t i = 0U; i < 128U; i++) {
        src_buf[i] = (uint8_t)(i ^ 0x33U);
    }
    memset(dst_buf, 0, 128U);
    memset(dst_buf2, 0, 128U);

    struct dma_block_config blk0 = {
        .source_address = (uint32_t)src_buf,
        .dest_address = (uint32_t)dst_buf,
        .block_size = 128U,
        .source_addr_adj = DMA_ADDR_ADJ_INCREMENT,
        .dest_addr_adj = DMA_ADDR_ADJ_INCREMENT,
    };
    struct dma_config cfg0 = {
        .channel_direction = MEMORY_TO_MEMORY,
        .source_data_size = 4U,
        .dest_data_size = 4U,
        .source_burst_length = 4U,
        .dest_burst_length = 4U,
        .block_count = 1U,
        .head_block = &blk0,
        .dma_callback = dma_test_cb,
        .user_data = &sync0,
    };

    struct dma_block_config blk1 = {
        .source_address = (uint32_t)src_buf,
        .dest_address = (uint32_t)dst_buf2,
        .block_size = 128U,
        .source_addr_adj = DMA_ADDR_ADJ_INCREMENT,
        .dest_addr_adj = DMA_ADDR_ADJ_INCREMENT,
    };
    struct dma_config cfg1 = {
        .channel_direction = MEMORY_TO_MEMORY,
        .source_data_size = 4U,
        .dest_data_size = 4U,
        .source_burst_length = 4U,
        .dest_burst_length = 4U,
        .block_count = 1U,
        .head_block = &blk1,
        .dma_callback = dma_test_cb,
        .user_data = &sync1,
    };

    zassert_ok(dma_config(dma_dev, 4U, &cfg0));
    zassert_ok(dma_config(dma_dev, 5U, &cfg1));
    zassert_ok(dma_start(dma_dev, 4U));
    zassert_ok(dma_start(dma_dev, 5U));

    zassert_ok(k_sem_take(&sync0.done, K_MSEC(200)));
    zassert_ok(k_sem_take(&sync1.done, K_MSEC(200)));
    zassert_mem_equal(dst_buf, src_buf, 128U);
    zassert_mem_equal(dst_buf2, src_buf, 128U);

    /* Reload ch4 with fresh pattern */
    for (size_t i = 0U; i < 64U; i++) {
        src_buf[i] = (uint8_t)(0xFFU - i);
    }
    memset(dst_buf, 0, 64U);
    zassert_ok(dma_reload(dma_dev, 4U, (uint32_t)src_buf, (uint32_t)dst_buf,
                          64U));
    zassert_ok(dma_start(dma_dev, 4U));
    zassert_ok(k_sem_take(&sync0.done, K_MSEC(200)));
    zassert_mem_equal(dst_buf, src_buf, 64U);
}
