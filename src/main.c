#include <string.h>
#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(main, LOG_LEVEL_DBG);

#include <zephyr/app_version.h>
#include <zephyr/device.h>
#include <zephyr/dfu/mcuboot.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/net/http/server.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/reboot.h>

#include "boot_utils.h"
#include "config_manager.h"
#include "controller.h"
#include "diag.h"
#include "leds.h"
#include "matter_endpoints.h"
#include "mqtt.h"
#ifdef CONFIG_SOC_88MW320
#include "mw_watchdog.h"
#endif
#include "network.h"
#ifdef CONFIG_BOOTLOADER_MCUBOOT
#include "ota.h"
#endif
#include "ota_button.h"
#include "pic_uart.h"
#include "sesame_syslog.h"
#include "time_util.h"
#include "watchdog_mon.h"

K_MSGQ_DEFINE(ctrl_queue, sizeof(ctrl_msg_t), 8, 4);

#if DT_NODE_EXISTS(DT_NODELABEL(sw_wifi))
static const struct gpio_dt_spec wifi_button =
    GPIO_DT_SPEC_GET(DT_NODELABEL(sw_wifi), gpios);
#endif

extern char __sram1_bss_start[];
extern char __sram1_bss_end[];
#ifdef CONFIG_SOC_88MW320
static int zero_sram1_bss(void) {
    memset(__sram1_bss_start, 0, __sram1_bss_end - __sram1_bss_start);
    return 0;
}
SYS_INIT(zero_sram1_bss, PRE_KERNEL_1, 0);
#endif

#if DT_NODE_EXISTS(DT_NODELABEL(sw_wifi))
static struct gpio_callback wifi_button_cb_data;

static void wifi_button_pressed(const struct device* dev,
                                struct gpio_callback* cb, uint32_t pins) {
    ctrl_msg_t msg = {.type = CTRL_MSG_WIFI_BUTTON};
    k_msgq_put(&ctrl_queue, &msg, K_NO_WAIT);
}
#endif

struct mcuboot_info g_mcuboot_info;

const struct mcuboot_info* mcuboot_get_info(void) { return &g_mcuboot_info; }

void matter_task_start(void);

int main(void) {
    LOG_INF("Sesame app starting up");
    const struct mcuboot_info* retained = boot_info_read();
    if (retained) {
        memcpy(&g_mcuboot_info, retained, sizeof(g_mcuboot_info));
        LOG_INF("MCUboot retained info: ver=%s, slot=%u, gen=%u, confirmed=%s",
                g_mcuboot_info.version_str, g_mcuboot_info.slot,
                g_mcuboot_info.gen_level,
                g_mcuboot_info.confirmed ? "true" : "false");
    } else {
        LOG_WRN("MCUboot retained info not available or invalid");
    }
    leds_init();

    // Force timer inclusion for chip-gn
    struct k_timer dummy_timer;
    k_timer_init(&dummy_timer, NULL, NULL);
#if defined(CONFIG_WATCHDOG) && DT_NODE_HAS_STATUS_OKAY(DT_ALIAS(watchdog0))
    init_watchdog();
#endif
    watchdog_mon_init();

    LOG_INF("Firmware version: %s", SESAME_VERSION_STR);
    if (load_config() == 0) {
        LOG_INF("Config loaded successfully");
    } else {
        LOG_WRN("Failed to load config, using defaults");
    }

    diag_init();

#ifdef CONFIG_BOOTLOADER_MCUBOOT
    check_ota_test_image();
    if (ota_status == OTA_STATUS_TESTING) {
        set_ota_led_pattern(LED_BLUE, LED_OFF, LED_BLUE, LED_OFF);
    } else
#endif
    {
        set_ota_led_pattern(LED_GREEN, LED_GREEN, LED_OFF, LED_OFF);
    }

    setup_rtc();
    network_init();
    syslog_init();

#ifndef CONFIG_BOARD_NATIVE_SIM
    if (app_config.has_network_config &&
        strlen(app_config.network_config.ssid) > 0) {
        start_sta();
    } else {
        start_ap();
    }
#else
    LOG_INF("Ethernet enabled: AP/STA not started. Simulating L4_CONNECTED");
    k_event_post(&network_events, L4_UP_EVENT);
    k_event_post(&network_events, IPV4_UP_EVENT);
    k_event_post(&network_events, IPV6_UP_EVENT);
    diag_set_net_flags(true, true, true);
#endif

    http_server_start();

#if DT_NODE_EXISTS(DT_NODELABEL(sw_wifi))
    if (gpio_is_ready_dt(&wifi_button)) {
        gpio_pin_configure_dt(&wifi_button, GPIO_INPUT | GPIO_PULL_UP);
        gpio_pin_interrupt_configure_dt(&wifi_button, GPIO_INT_EDGE_TO_ACTIVE);
        gpio_init_callback(&wifi_button_cb_data, wifi_button_pressed,
                           BIT(wifi_button.pin));
        gpio_add_callback(wifi_button.port, &wifi_button_cb_data);
    }

#endif
    ota_button_init();
    LOG_INF("System ready");

#ifdef CONFIG_CHIP
    matter_task_start();
#endif

    int64_t last_diag_update_ms = 0;

    while (1) {
        ctrl_msg_t msg;
        int get_ret = k_msgq_get(&ctrl_queue, &msg, K_MSEC(1000));
        if (get_ret == 0) {
            switch (msg.type) {
                case CTRL_MSG_WIFI_BUTTON:
                    start_ap();
                    break;
                case CTRL_MSG_OTA_BUTTON:
                    LOG_INF("OTA button short press: rebooting...");
                    diag_record_snapshot(DIAG_REBOOT_OTA_BTN_SHORT);
                    k_msleep(250);
                    sys_reboot(SYS_REBOOT_COLD);
                    break;
                case CTRL_MSG_OTA_BUTTON_DUMP:
                    LOG_WRN(
                        "OTA button long press: dumping diagnostics and "
                        "rebooting...");
                    set_ota_led_pattern(LED_RED, LED_RED, LED_RED, LED_RED);
                    diag_dump_threads_to_log();
                    diag_record_snapshot(DIAG_REBOOT_OTA_BTN_LONG);
                    k_msleep(500);
                    sys_reboot(SYS_REBOOT_COLD);
                    break;
                case CTRL_MSG_WIFI_CONFIG:
                    app_config.network_config = msg.msg.network_cfg;
                    app_config.has_network_config = true;
                    if (save_network_config() == 0) {
                        diag_record_snapshot(DIAG_REBOOT_CONFIG_SAVE);
                        k_msleep(1000);
                        sys_reboot(SYS_REBOOT_COLD);
                    } else {
                        LOG_ERR(
                            "Failed to save network config, aborting reboot");
                    }
                    break;
                case CTRL_MSG_MQTT_CONFIG:
                    app_config.mqtt_config = msg.msg.mqtt_cfg;
                    app_config.has_mqtt_config = true;
                    if (save_mqtt_config() == 0) {
                        diag_record_snapshot(DIAG_REBOOT_CONFIG_SAVE);
                        k_msleep(1000);
                        sys_reboot(SYS_REBOOT_COLD);
                    } else {
                        LOG_ERR("Failed to save mqtt config, aborting reboot");
                    }
                    break;
                case CTRL_MSG_LOGGING_CONFIG:
                    app_config.logging_config = msg.msg.logging_cfg;
                    app_config.has_logging_config = true;
                    if (save_logging_config() == 0) {
                        diag_record_snapshot(DIAG_REBOOT_CONFIG_SAVE);
                        k_msleep(1000);
                        sys_reboot(SYS_REBOOT_COLD);
                    } else {
                        LOG_ERR(
                            "Failed to save logging config, aborting reboot");
                    }
                    break;
                case CTRL_MSG_RESTART:
                    LOG_INF("Restarting system...");
                    diag_record_snapshot(DIAG_REBOOT_HTTP_RESTART);
                    k_msleep(500);
                    sys_reboot(SYS_REBOOT_COLD);
                    break;
                case CTRL_MSG_DOOR_CONTROL: {
                    if (pic_is_updating()) {
                        LOG_WRN("Ignoring door command during PIC update");
                        break;
                    }
                    pic_cmd_t pcmd = PIC_CMD_UNKNOWN;
                    switch (msg.msg.door_control.command) {
                        case DOOR_CMD_OPEN:
                            pcmd = PIC_CMD_OPEN;
                            break;
                        case DOOR_CMD_CLOSE:
                            pcmd = PIC_CMD_CLOSE;
                            break;
                        case DOOR_CMD_STOP:
                            pcmd = PIC_CMD_STOP;
                            break;
                        default:
                            break;
                    }

                    if (pcmd != PIC_CMD_UNKNOWN) {
                        int ret = k_msgq_put(&pic_queue, &pcmd, K_MSEC(1000));
                        if (ret != 0) {
                            LOG_ERR(
                                "Failed to enqueue door cmd %d to pic_queue: "
                                "%d",
                                pcmd, ret);
                        }
                    }
                    break;
                }
#ifdef CONFIG_BOOTLOADER_MCUBOOT
                case CTRL_MSG_OTA_UPGRADE:
                    ota_client_start(&msg.msg.ota_upgrade);
                    break;
                case CTRL_MSG_OTA_PROMOTE:
                    ota_promote_image();
                    break;
#endif
                case CTRL_MSG_DOOR_STATE_UPDATE:
                    publish_state(&msg.msg.door_state);
#ifdef CONFIG_CHIP
                    matter_update_door_state(&msg.msg.door_state);
#endif
                    break;
                case CTRL_MSG_LIGHT_CONTROL: {
                    if (pic_is_updating()) {
                        LOG_WRN("Ignoring light command during PIC update");
                        break;
                    }
                    pic_cmd_t pcmd = msg.msg.light_control.on
                                         ? PIC_CMD_LIGHT_ON
                                         : PIC_CMD_LIGHT_OFF;
                    int ret = k_msgq_put(&pic_queue, &pcmd, K_MSEC(1000));
                    if (ret != 0) {
                        LOG_ERR("Failed to enqueue light cmd %d: %d", pcmd,
                                ret);
                    }
                    break;
                }
                case CTRL_MSG_LIGHT_STATE_UPDATE:
                    publish_light_state(msg.msg.light_state.on);
                    break;
                default:
                    break;
            }
        }

        int64_t now_ms = k_uptime_get();
        if (now_ms - last_diag_update_ms >= 10000) {
            diag_record_update_live();
            last_diag_update_ms = now_ms;
        }

        watchdog_mon_checkin(WDT_SUBSYS_MAIN);
        watchdog_mon_tick();
    }
    return 0;
}
