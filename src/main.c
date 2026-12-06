/*
 * Copyright (c) 2026 Arne Wendt (@bitmeal)
 * SPDX-License-Identifier: MPL-2.0
 */

#include <stdlib.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/watchdog.h>

#include <zephyr/pm/device.h>
#include <zephyr/sys/poweroff.h>

#include <zephyr/mgmt/mcumgr/mgmt/mgmt.h>
#include <zephyr/mgmt/mcumgr/mgmt/callbacks.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

#include "retained.h"
#include "settings.h"

#include "bluetooth.h"
#include "ant.h"
#include "spi.h"


static const struct gpio_dt_spec wake_signal = GPIO_DT_SPEC_GET(DT_ALIAS(wake_pin), gpios);
static struct gpio_callback wake_cb_data;

#define POWEROFF_RETRY_DELAY_MS 1000
#define SYS_POWEROFF_DELAY 500
#define SPI_INACTIVITY_POWEROFF_MS 15000

#define WDT_TIMEOUT_MS 30000U
#define WDT_FEED_INTERVAL_MS 10000U

static const struct device *wdt_dev;
static int wdt_channel_id = -1;

static atomic_t dfu_in_progress = ATOMIC_INIT(0);
static atomic_t wake_pin_seen_high = ATOMIC_INIT(0);

static void poweroff(struct k_work *work);
K_WORK_DELAYABLE_DEFINE(poweroff_work, poweroff);

static void wdt_feed_handler(struct k_work *work);
K_WORK_DELAYABLE_DEFINE(wdt_feed_work, wdt_feed_handler);

static void wdt_feed_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	if (wdt_dev != NULL && wdt_channel_id >= 0) {
		(void)wdt_feed(wdt_dev, wdt_channel_id);
		k_work_schedule(&wdt_feed_work, K_MSEC(WDT_FEED_INTERVAL_MS));
	}
}

static void wdt_init(void)
{
	wdt_dev = DEVICE_DT_GET(DT_NODELABEL(wdt0));
	if (!device_is_ready(wdt_dev)) {
		LOG_ERR("Watchdog device not ready");
		wdt_dev = NULL;
		return;
	}

	struct wdt_timeout_cfg wdt_cfg = {
		.window = {
			.min = 0U,
			.max = WDT_TIMEOUT_MS,
		},
		.callback = NULL,
		.flags = WDT_FLAG_RESET_SOC,
	};

	wdt_channel_id = wdt_install_timeout(wdt_dev, &wdt_cfg);
	if (wdt_channel_id < 0) {
		LOG_ERR("Watchdog install timeout failed (rc %d)", wdt_channel_id);
		return;
	}

	int err = wdt_setup(wdt_dev, WDT_OPT_PAUSE_HALTED_BY_DBG | WDT_OPT_PAUSE_IN_SLEEP);
	if (err != 0) {
		LOG_ERR("Watchdog setup failed (rc %d)", err);
		wdt_channel_id = -1;
		return;
	}

	(void)wdt_feed(wdt_dev, wdt_channel_id);
	k_work_schedule(&wdt_feed_work, K_MSEC(WDT_FEED_INTERVAL_MS));
	LOG_INF("Hardware watchdog started (timeout %ums)", WDT_TIMEOUT_MS);
}

static bool poweroff_is_blocked(void)
{
	if (bluetooth_is_active()) {
		return true;
	}

	/* Clear stale DFU flag if BLE has already shut down */
	if (atomic_get(&dfu_in_progress) != 0) {
		atomic_set(&dfu_in_progress, 0);
	}

	return false;
}

static bool is_int_wakeup_mode(void)
{
	return spim_is_int_active_high() && (atomic_get(&wake_pin_seen_high) == 0);
}

static void evaluate_wake_state(void)
{
	if (!gpio_is_ready_dt(&wake_signal)) {
		return;
	}

	int val = gpio_pin_get_dt(&wake_signal);
	if (val > 0) {
		atomic_set(&wake_pin_seen_high, 1);
		k_work_cancel_delayable(&poweroff_work);
		return;
	}

	if (poweroff_is_blocked()) {
		LOG_DBG("Wake signal inactive, deferring poweroff while BLE/DFU is active");
		return;
	}

	if (is_int_wakeup_mode()) {
		LOG_INF("INT-wakeup mode (2249): scheduling inactivity poweroff in %dms", SPI_INACTIVITY_POWEROFF_MS);
		k_work_reschedule(&poweroff_work, K_MSEC(SPI_INACTIVITY_POWEROFF_MS));
	} else {
		LOG_INF("Will power off in %dms", SYS_POWEROFF_DELAY);
		k_work_reschedule(&poweroff_work, K_MSEC(SYS_POWEROFF_DELAY));
	}
}

static void on_spim_activity(void)
{
	if (is_int_wakeup_mode() && !poweroff_is_blocked()) {
		k_work_reschedule(&poweroff_work, K_MSEC(SPI_INACTIVITY_POWEROFF_MS));
	}
}

static void on_bluetooth_shutdown(void)
{
	evaluate_wake_state();
}

static void wake_cb_handler(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(cb);
	ARG_UNUSED(pins);

	int val = gpio_pin_get_dt(&wake_signal);
	if (val > 0) {
		atomic_set(&wake_pin_seen_high, 1);
		k_work_cancel_delayable(&poweroff_work);
	} else if (!is_int_wakeup_mode()) {
		k_work_reschedule(&poweroff_work, K_MSEC(SYS_POWEROFF_DELAY));
	}
}

static enum mgmt_cb_return dfu_status_cb(uint32_t event, enum mgmt_cb_return _prev_status,
                                int32_t *_rc, uint16_t *_group, bool *_abort_more,
                                void *_data, size_t _data_size)
{
	ARG_UNUSED(_prev_status);
	ARG_UNUSED(_rc);
	ARG_UNUSED(_group);
	ARG_UNUSED(_abort_more);
	ARG_UNUSED(_data);
	ARG_UNUSED(_data_size);

	if (event == MGMT_EVT_OP_IMG_MGMT_DFU_STARTED) {
		atomic_set(&dfu_in_progress, 1);
		k_work_cancel_delayable(&poweroff_work);
		LOG_INF("DFU started; blocking poweroff");
	} else if (event == MGMT_EVT_OP_IMG_MGMT_DFU_STOPPED) {
		atomic_set(&dfu_in_progress, 0);
		LOG_INF("DFU stopped");
		evaluate_wake_state();
	} else if (event == MGMT_EVT_OP_IMG_MGMT_DFU_PENDING) {
		atomic_set(&dfu_in_progress, 0);
		// reset boot count on firmware update
		retained_reset_boots();

		LOG_INF("Reset boot count after DFU; enable BT on next boot");
	}

	return MGMT_CB_OK;
}

static struct mgmt_callback dfu_started_reg = {
	.callback = dfu_status_cb,
	.event_id = MGMT_EVT_OP_IMG_MGMT_DFU_STARTED,
};

static struct mgmt_callback dfu_stopped_reg = {
	.callback = dfu_status_cb,
	.event_id = MGMT_EVT_OP_IMG_MGMT_DFU_STOPPED,
};

static struct mgmt_callback dfu_pending_reg = {
	.callback = dfu_status_cb,
	.event_id = MGMT_EVT_OP_IMG_MGMT_DFU_PENDING,
};

static void poweroff(struct k_work *work)
{
	ARG_UNUSED(work);

	if (poweroff_is_blocked())
	{
		LOG_INF("Poweroff deferred: BLE/DFU active");
		return;
	}

	if (gpio_pin_get_dt(&wake_signal) != 0)
	{
		LOG_INF("Poweroff cancelled: wake signal active again");
		return;
	}

	(void)gpio_remove_callback(wake_signal.port, &wake_cb_data);
	int ret = gpio_pin_interrupt_configure_dt(&wake_signal, GPIO_INT_LEVEL_ACTIVE);

	if (ret != 0)
	{
		LOG_ERR("Error %d: failed to configure wake interrupt on %s pin %d",
			ret, wake_signal.port->name, wake_signal.pin);

		(void)gpio_add_callback(wake_signal.port, &wake_cb_data);
		(void)gpio_pin_interrupt_configure_dt(&wake_signal, GPIO_INT_EDGE_BOTH);
		k_work_schedule(&poweroff_work, K_MSEC(POWEROFF_RETRY_DELAY_MS));
	}
	else
	{
		LOG_INF("Set up wake signal at %s pin %d", wake_signal.port->name, wake_signal.pin);

		k_work_cancel_delayable(&wdt_feed_work);

		/* Cleanly shut down radios, flush pending settings, and suspend SPI pins.
		 * In INT-wakeup mode (TL 2249), keep P0.22 armed LEVEL_HIGH for System OFF wake.
		 */
		bool keep_int_wake = is_int_wakeup_mode();
		(void)stop_ant_device();
		(void)stop_bluetooth_services();
		spim_suspend(keep_int_wake);

		/* Update the retained state */
		retained_inc_off_count();

		LOG_INF("Powering OFF NOW (int_wake=%d)", keep_int_wake ? 1 : 0);
		sys_poweroff();

		// infinite loop for emulated power off
		while(true){ continue; }
	}
}

int main(void)
{
	int ret;

	///////////////////////////////////////////
	wdt_init();

	///////////////////////////////////////////
	LOG_INF("reading BOOT state...");

	bool retained_ok = retained_validate();
	if( !retained_ok )
	{
		LOG_WRN("Retained data is INVALID; initializing");
	}

	/* Increment for this boot attempt and update. */
	uint32_t boots = retained_inc_boots();

	LOG_INF("Boot: %u; Uptime: %llus", boots, retained_get_uptime_seconds());

	///////////////////////////////////////////
	LOG_INF("registering management callbacks...");
	mgmt_callback_register(&dfu_started_reg);
	mgmt_callback_register(&dfu_stopped_reg);
	mgmt_callback_register(&dfu_pending_reg);
	bluetooth_set_shutdown_cb(on_bluetooth_shutdown);

	///////////////////////////////////////////
	LOG_INF("initializing settings storage...");
	ret = start_settings_subsys();
	if (ret != 0)
	{
		LOG_ERR("Settings subsystem failed to initialize (rc %d)", ret);
	}

	///////////////////////////////////////////
	if( boots <= 1U )
	{
		LOG_INF("starting bluetooth services...");

		start_bluetooth_services();
		LOG_INF("OK bluetooth advertising");
	}
	else
	{
		LOG_INF("will not start bluetooth");
	}
	///////////////////////////////////////////
	LOG_INF("starting ANT+ device...");

	ret = start_ant_device();
	if (ret != 0)
	{
		LOG_ERR("ANT+ device failed to start (rc %d)", ret);
	}
	else
	{
		LOG_INF("OK ANT+ device");
	}

	///////////////////////////////////////////
	LOG_INF("starting GPIO and power management...");

	if (!gpio_is_ready_dt(&wake_signal))
	{
		LOG_ERR("Error: wake signal device %s is not ready",
				wake_signal.port->name);
		return EXIT_FAILURE;
	}

	ret = gpio_pin_configure_dt(&wake_signal, GPIO_INPUT);
	if (ret != 0)
	{
		LOG_ERR("Error %d: failed to configure %s pin %d",
			   ret, wake_signal.port->name, wake_signal.pin);
		return EXIT_FAILURE;
	}

	gpio_init_callback(&wake_cb_data, wake_cb_handler, BIT(wake_signal.pin));
	ret = gpio_add_callback(wake_signal.port, &wake_cb_data);
	if (ret != 0)
	{
		LOG_ERR("Error %d: failed to add wake callback on %s pin %d",
			   ret, wake_signal.port->name, wake_signal.pin);
		return EXIT_FAILURE;
	}

	ret = gpio_pin_interrupt_configure_dt(&wake_signal, GPIO_INT_EDGE_BOTH);
	if (ret != 0)
	{
		LOG_ERR("Error %d: failed to configure wake edge interrupt on %s pin %d",
			   ret, wake_signal.port->name, wake_signal.pin);
		return EXIT_FAILURE;
	}

	///////////////////////////////////////////
	LOG_INF("starting SPI sensor interface...");
	spim_set_activity_cb(on_spim_activity);
	ret = spim_init();
	if (ret != 0)
	{
		LOG_ERR("SPI sensor interface failed to initialize (rc %d)", ret);
	}

	///////////////////////////////////////////
	LOG_INF("Evaluating initial wake signal state");
	evaluate_wake_state();

	return EXIT_SUCCESS;
}
