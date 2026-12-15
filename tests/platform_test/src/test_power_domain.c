#include <zephyr/device.h>
#include <zephyr/pm/device.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/ztest.h>

#define MW320_PMU_BASE DT_REG_ADDR(DT_NODELABEL(pmu))
#define MW320_PMU_IO_PAD_PWR_CFG_OFF 0xA4U
#define MW320_PMU_WLAN_CTRL_OFF 0x118U

#define MW320_PMU_IO_PAD_GPIO_PDB(idx) BIT((uint32_t)(idx))
#define MW320_PMU_IO_PAD_GPIO_LOW_VDDB(idx) BIT(12U + (uint32_t)(idx))
#define MW320_PMU_IO_PAD_GPIO_AON_PDB BIT(19)
#define MW320_PMU_WLAN_CTRL_PD BIT(0)
#define MW320_PMU_WLAN_CTRL_REFCLK_SYS_REQ BIT(1)

ZTEST_SUITE(mw320_power_domain, NULL, NULL, NULL, NULL, NULL);

ZTEST(mw320_power_domain, test_domains_ready_and_active) {
    static const struct device* const domains[] = {
        DEVICE_DT_GET(DT_NODELABEL(pd_aon)),
        DEVICE_DT_GET(DT_NODELABEL(pd_mem)),
        DEVICE_DT_GET(DT_NODELABEL(pd_mcu)),
        DEVICE_DT_GET(DT_NODELABEL(pd_vddio0)),
        DEVICE_DT_GET(DT_NODELABEL(pd_vddio1)),
        DEVICE_DT_GET(DT_NODELABEL(pd_vddio2)),
        DEVICE_DT_GET(DT_NODELABEL(pd_vddio3)),
        DEVICE_DT_GET(DT_NODELABEL(pd_wlan)),
    };

    for (size_t i = 0U; i < ARRAY_SIZE(domains); i++) {
        enum pm_device_state state = PM_DEVICE_STATE_OFF;
        zassert_true(device_is_ready(domains[i]), "Domain %zu not ready", i);
        zassert_ok(pm_device_state_get(domains[i], &state));
        zassert_equal(state, PM_DEVICE_STATE_ACTIVE,
                      "Domain %zu not ACTIVE at boot (state=%d)", i, state);
    }

    uint32_t pad = sys_read32(MW320_PMU_BASE + MW320_PMU_IO_PAD_PWR_CFG_OFF);
    zassert_not_equal(pad & MW320_PMU_IO_PAD_GPIO_AON_PDB, 0U,
                      "AON PDB should be enabled at boot");
}

ZTEST(mw320_power_domain, test_vddio_each_bank) {
    static const struct device* const vddio_devs[] = {
        DEVICE_DT_GET(DT_NODELABEL(pd_vddio0)),
        DEVICE_DT_GET(DT_NODELABEL(pd_vddio1)),
        DEVICE_DT_GET(DT_NODELABEL(pd_vddio2)),
        DEVICE_DT_GET(DT_NODELABEL(pd_vddio3)),
    };

    for (uint32_t i = 0U; i < ARRAY_SIZE(vddio_devs); i++) {
        const struct device* dev = vddio_devs[i];
        uint32_t pdb_bit = MW320_PMU_IO_PAD_GPIO_PDB(i);
        uint32_t low_vddb_bit = MW320_PMU_IO_PAD_GPIO_LOW_VDDB(i);
        uint32_t bank_mask = pdb_bit | low_vddb_bit;

        uint32_t before =
            sys_read32(MW320_PMU_BASE + MW320_PMU_IO_PAD_PWR_CFG_OFF);
        zassert_equal(before & bank_mask, bank_mask,
                      "VDDIO%u PDB/LOW_VDDB should be set at boot (0x%08x)", i,
                      before);

        int susp_rc = pm_device_action_run(dev, PM_DEVICE_ACTION_SUSPEND);
        uint32_t suspended_pad =
            sys_read32(MW320_PMU_BASE + MW320_PMU_IO_PAD_PWR_CFG_OFF);
        /* Always resume before asserting so UART0 console on VDDIO0 is powered
         */
        int res_rc = pm_device_action_run(dev, PM_DEVICE_ACTION_RESUME);
        uint32_t resumed_pad =
            sys_read32(MW320_PMU_BASE + MW320_PMU_IO_PAD_PWR_CFG_OFF);

        zassert_ok(susp_rc, "VDDIO%u SUSPEND failed: %d", i, susp_rc);
        zassert_ok(res_rc, "VDDIO%u RESUME failed: %d", i, res_rc);
        zassert_equal(suspended_pad & pdb_bit, 0U,
                      "VDDIO%u PDB should be cleared on SUSPEND", i);
        zassert_equal(suspended_pad & low_vddb_bit, 0U,
                      "VDDIO%u LOW_VDDB should be cleared on SUSPEND", i);
        zassert_equal(suspended_pad & ~bank_mask, before & ~bank_mask,
                      "Other IO_PAD_PWR_CFG bits modified on VDDIO%u SUSPEND",
                      i);
        zassert_equal(resumed_pad, before,
                      "IO_PAD_PWR_CFG should be restored on VDDIO%u RESUME", i);
    }
}

ZTEST(mw320_power_domain, test_wlan_toggle_preserves_refclk) {
    const struct device* dev = DEVICE_DT_GET(DT_NODELABEL(pd_wlan));
    zassert_true(device_is_ready(dev));

    uint32_t before = sys_read32(MW320_PMU_BASE + MW320_PMU_WLAN_CTRL_OFF);
    zassert_not_equal(before & MW320_PMU_WLAN_CTRL_PD, 0U,
                      "WLAN PD should be set at boot");
    zassert_not_equal(before & MW320_PMU_WLAN_CTRL_REFCLK_SYS_REQ, 0U,
                      "WLAN REFCLK_SYS_REQ should be set at boot");

    zassert_ok(pm_device_action_run(dev, PM_DEVICE_ACTION_SUSPEND));
    uint32_t suspended = sys_read32(MW320_PMU_BASE + MW320_PMU_WLAN_CTRL_OFF);
    zassert_ok(pm_device_action_run(dev, PM_DEVICE_ACTION_RESUME));
    uint32_t resumed = sys_read32(MW320_PMU_BASE + MW320_PMU_WLAN_CTRL_OFF);

    zassert_equal(suspended & MW320_PMU_WLAN_CTRL_PD, 0U,
                  "WLAN PD should be cleared on SUSPEND");
    zassert_not_equal(suspended & MW320_PMU_WLAN_CTRL_REFCLK_SYS_REQ, 0U,
                      "WLAN REFCLK_SYS_REQ must be preserved on SUSPEND");
    zassert_not_equal(resumed & MW320_PMU_WLAN_CTRL_PD, 0U,
                      "WLAN PD should be restored on RESUME");
    zassert_not_equal(resumed & MW320_PMU_WLAN_CTRL_REFCLK_SYS_REQ, 0U,
                      "WLAN REFCLK_SYS_REQ must be preserved on RESUME");
}

ZTEST(mw320_power_domain, test_aon_mem_mcu_lifecycle_and_cascade) {
    const struct device* aon = DEVICE_DT_GET(DT_NODELABEL(pd_aon));
    const struct device* mem = DEVICE_DT_GET(DT_NODELABEL(pd_mem));
    const struct device* mcu = DEVICE_DT_GET(DT_NODELABEL(pd_mcu));
    const struct device* vddio1 = DEVICE_DT_GET(DT_NODELABEL(pd_vddio1));

    uint32_t before_pad =
        sys_read32(MW320_PMU_BASE + MW320_PMU_IO_PAD_PWR_CFG_OFF);
    uint32_t before_wlan = sys_read32(MW320_PMU_BASE + MW320_PMU_WLAN_CTRL_OFF);

    /*
     * Zephyr device PM requires ACTIVE -> SUSPEND -> TURN_OFF -> TURN_ON ->
     * RESUME -> ACTIVE. Calling TURN_OFF directly from ACTIVE must fail.
     */
    zassert_equal(pm_device_action_run(aon, PM_DEVICE_ACTION_TURN_OFF),
                  -ENOTSUP);

    zassert_ok(pm_device_action_run(aon, PM_DEVICE_ACTION_SUSPEND));
    zassert_ok(pm_device_action_run(aon, PM_DEVICE_ACTION_TURN_OFF));
    zassert_ok(pm_device_action_run(mem, PM_DEVICE_ACTION_SUSPEND));
    zassert_ok(pm_device_action_run(mem, PM_DEVICE_ACTION_TURN_OFF));

    zassert_equal(sys_read32(MW320_PMU_BASE + MW320_PMU_IO_PAD_PWR_CFG_OFF),
                  before_pad, "AON/MEM TURN_OFF must not touch IO_PAD_PWR_CFG");
    zassert_equal(sys_read32(MW320_PMU_BASE + MW320_PMU_WLAN_CTRL_OFF),
                  before_wlan, "AON/MEM TURN_OFF must not touch WLAN_CTRL");

    zassert_ok(pm_device_action_run(aon, PM_DEVICE_ACTION_TURN_ON));
    zassert_ok(pm_device_action_run(aon, PM_DEVICE_ACTION_RESUME));
    zassert_ok(pm_device_action_run(mem, PM_DEVICE_ACTION_TURN_ON));
    zassert_ok(pm_device_action_run(mem, PM_DEVICE_ACTION_RESUME));

    /*
     * Verify hierarchical cascade: when vddio1 (parented under pd_mcu) is
     * SUSPENDED and pd_mcu transitions TURN_OFF -> TURN_ON, vddio1 transitions
     * OFF -> SUSPENDED automatically.
     */
    enum pm_device_state st = PM_DEVICE_STATE_ACTIVE;
    zassert_ok(pm_device_action_run(vddio1, PM_DEVICE_ACTION_SUSPEND));
    zassert_ok(pm_device_action_run(mcu, PM_DEVICE_ACTION_SUSPEND));
    zassert_ok(pm_device_action_run(mcu, PM_DEVICE_ACTION_TURN_OFF));

    zassert_ok(pm_device_state_get(vddio1, &st));
    zassert_equal(
        st, PM_DEVICE_STATE_OFF,
        "pd_mcu TURN_OFF should cascade to suspended child pd_vddio1");

    zassert_ok(pm_device_action_run(mcu, PM_DEVICE_ACTION_TURN_ON));
    zassert_ok(pm_device_state_get(vddio1, &st));
    zassert_equal(st, PM_DEVICE_STATE_SUSPENDED,
                  "pd_mcu TURN_ON should cascade to child pd_vddio1");

    zassert_ok(pm_device_action_run(mcu, PM_DEVICE_ACTION_RESUME));
    zassert_ok(pm_device_action_run(vddio1, PM_DEVICE_ACTION_RESUME));

    zassert_equal(sys_read32(MW320_PMU_BASE + MW320_PMU_IO_PAD_PWR_CFG_OFF),
                  before_pad);
    zassert_equal(sys_read32(MW320_PMU_BASE + MW320_PMU_WLAN_CTRL_OFF),
                  before_wlan);
}
