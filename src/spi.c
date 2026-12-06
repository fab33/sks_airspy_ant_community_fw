/*
 * Copyright (c) 2025 Arne Wendt (@bitmeal)
 * SPDX-License-Identifier: MPL-2.0
 */

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/sys/atomic.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(spim, LOG_LEVEL_INF);

#include "spi.h"
#include "zbus_com.h"
#include "sensor.h"

// SPI:
//  /INT (SV) or INT (TL 2249): polarity auto-detected from idle level
//  CLK: idle low
//  sample on CLK rise
//  freq: 47 / 4.5317e-3 ^= 10.37 kHz

#define SPI_MASTER_DT_LABEL spi_master
#define SPI_MASTER_NODE DT_NODELABEL(SPI_MASTER_DT_LABEL)

// SPI slave
const struct device *spim_dev;
static const struct gpio_dt_spec clk_gpio = GPIO_DT_SPEC_GET(SPI_MASTER_NODE, clk_gpios);
static const struct gpio_dt_spec miso_gpio = GPIO_DT_SPEC_GET(SPI_MASTER_NODE, miso_gpios);
static const struct gpio_dt_spec int_gpio = GPIO_DT_SPEC_GET(SPI_MASTER_NODE, cs_gpios);

static const struct spi_config spim_cfg = {
	// .frequency = 125000,
	.frequency = 10000,
	.operation =	SPI_WORD_SET(8) |
					// SPI_TRANSFER_MSB |
					SPI_OP_MODE_MASTER,
	.slave = 0,
};
#define SPIM_INT_TRANSFER_DELAY_MS 0

#define SPIM_WQ_STACK_SIZE 1024
#define SPIM_WQ_PRIORITY (CONFIG_SYSTEM_WORKQUEUE_PRIORITY + 1)
K_THREAD_STACK_DEFINE(spim_wq_stack, SPIM_WQ_STACK_SIZE);
static struct k_work_q spim_work_q;
static bool spim_wq_started;

static atomic_t int_active_high = ATOMIC_INIT(0);
static uint32_t valid_frame_count;
static uint8_t consec_frame_err;
static spim_activity_cb_t activity_cb;

static void spim_receive(struct k_work *work);
K_WORK_DELAYABLE_DEFINE(spim_receive_work, spim_receive);

static struct gpio_callback int_cb_data;
void int_cb_handler(const struct device *dev, struct gpio_callback *cb,
						  uint32_t pins)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(cb);
	ARG_UNUSED(pins);

	LOG_DBG("interrupt signal received from slave; scheduling SPI receive");

	k_work_schedule_for_queue(&spim_work_q, &spim_receive_work, K_MSEC(SPIM_INT_TRANSFER_DELAY_MS));
}

static int spim_configure_int_edge(bool active_high)
{
	gpio_flags_t edge = active_high ? GPIO_INT_EDGE_RISING : GPIO_INT_EDGE_FALLING;
	int ret = gpio_pin_interrupt_configure(int_gpio.port, int_gpio.pin, edge);
	if (ret != 0)
	{
		LOG_ERR("Error %d: failed to configure %s edge interrupt on %s pin %d",
			ret, active_high ? "rising" : "falling", int_gpio.port->name, int_gpio.pin);
		return ret;
	}

	atomic_set(&int_active_high, active_high ? 1 : 0);
	LOG_INF("SPI INT configured active-%s on %s pin %d",
		active_high ? "HIGH" : "LOW", int_gpio.port->name, int_gpio.pin);
	return 0;
}

bool spim_is_int_active_high(void)
{
	return atomic_get(&int_active_high) != 0;
}

void spim_set_activity_cb(spim_activity_cb_t cb)
{
	activity_cb = cb;
}

int spim_init(void)
{
	int ret;

	spim_dev = DEVICE_DT_GET(SPI_MASTER_NODE);

	if (spim_dev == NULL)
	{
		LOG_ERR("Could not get SPI master device");
		return EXIT_FAILURE;
	}

	if (!device_is_ready(spim_dev))
	{
		LOG_ERR("SPI slave device not ready!");
		return EXIT_FAILURE;
	}

	if (!gpio_is_ready_dt(&int_gpio))
	{
		LOG_ERR("Error: SPIM interrupt GPIO device %s is not ready",
				int_gpio.port->name);
		return EXIT_FAILURE;
	}

	ret = gpio_pin_configure(int_gpio.port, int_gpio.pin, GPIO_INPUT);
	if (ret != 0)
	{
		LOG_ERR("Error %d: failed to configure %s pin %d",
			   ret, int_gpio.port->name, int_gpio.pin);
		return EXIT_FAILURE;
	}

	/* Auto-detect INT idle polarity (3 samples over 6 ms to avoid landing mid-pulse):
	 * - SV (classic FXTH87): idle HIGH (1) -> active-LOW (falling edge)
	 * - TL 2249 (newer FXTH87): idle LOW (0) -> active-HIGH (rising edge)
	 */
	int high_samples = 0;
	for (int i = 0; i < 3; i++)
	{
		if (gpio_pin_get_raw(int_gpio.port, int_gpio.pin) > 0)
		{
			high_samples++;
		}
		if (i < 2)
		{
			k_msleep(3);
		}
	}
	bool detected_active_high = (high_samples < 2);

	valid_frame_count = 0;
	consec_frame_err = 0;

	if (!spim_wq_started)
	{
		k_work_queue_init(&spim_work_q);
		k_work_queue_start(&spim_work_q, spim_wq_stack,
				   K_THREAD_STACK_SIZEOF(spim_wq_stack),
				   SPIM_WQ_PRIORITY, NULL);
		spim_wq_started = true;
	}

	gpio_init_callback(&int_cb_data, int_cb_handler, BIT(int_gpio.pin));

	ret = gpio_add_callback(int_gpio.port, &int_cb_data);
	if (ret != 0)
	{
		LOG_ERR("Error %d: failed to configure callback for interrupt on %s pin %d",
			ret, int_gpio.port->name, int_gpio.pin);
		return EXIT_FAILURE;
	}

	ret = spim_configure_int_edge(detected_active_high);
	if (ret != 0)
	{
		return EXIT_FAILURE;
	}

	LOG_DBG("SPI device %s OK", spim_dev->name);

	return EXIT_SUCCESS;
}

void spim_suspend(bool keep_int_wakeup)
{
	if (gpio_is_ready_dt(&int_gpio))
	{
		(void)gpio_remove_callback(int_gpio.port, &int_cb_data);
		if (!keep_int_wakeup)
		{
			(void)gpio_pin_interrupt_configure(int_gpio.port, int_gpio.pin, GPIO_INT_DISABLE);
		}
	}

	struct k_work_sync sync;
	(void)k_work_cancel_delayable_sync(&spim_receive_work, &sync);

	if (gpio_is_ready_dt(&clk_gpio))
	{
		(void)gpio_pin_configure_dt(&clk_gpio, GPIO_DISCONNECTED);
	}
	if (gpio_is_ready_dt(&miso_gpio))
	{
		(void)gpio_pin_configure_dt(&miso_gpio, GPIO_DISCONNECTED);
	}
	if (gpio_is_ready_dt(&int_gpio))
	{
		if (keep_int_wakeup)
		{
			(void)gpio_pin_interrupt_configure(int_gpio.port, int_gpio.pin, GPIO_INT_LEVEL_HIGH);
		}
		else
		{
			(void)gpio_pin_configure_dt(&int_gpio, GPIO_DISCONNECTED);
		}
	}
}

static void spim_receive(struct k_work *work)
{
	ARG_UNUSED(work);
	int err;

	struct sensor_readings_t sensor_data;

	static uint8_t rx_buffer[SENSOR_BUFFER_SIZE];
#if IS_ENABLED(CONFIG_LOG)
	uint8_t raw_rx[SENSOR_BUFFER_SIZE];
#endif
	struct spi_buf rx_buf = {.buf = rx_buffer, .len = sizeof(rx_buffer),};
	const struct spi_buf_set rx = {.buffers = &rx_buf, .count = 1};

	err = spi_read(spim_dev, &spim_cfg, &rx);
	if (err < 0)
	{
		LOG_ERR("SPI error: %d", err);
	}
	else
	{
#if IS_ENABLED(CONFIG_LOG)
		memcpy(raw_rx, rx_buffer, sizeof(raw_rx));
#endif
		err = decode_sensor_buffer(rx_buffer, &sensor_data);

		if (err == SENSOR_ERROR_CHK)
		{
			LOG_WRN("SPI sensor data checksum error! buff: %x; decoder: %x", rx_buffer[5], sensor_data.checksum);
#if IS_ENABLED(CONFIG_LOG)
			LOG_HEXDUMP_WRN(raw_rx, sizeof(raw_rx), "SPI raw (chk err):");
#endif
			return;
		}
		else if (err != EXIT_SUCCESS)
		{
			LOG_WRN("SPI sensor data rejected (err %d)", err);
#if IS_ENABLED(CONFIG_LOG)
			LOG_HEXDUMP_WRN(raw_rx, sizeof(raw_rx), "SPI raw (rejected):");
#endif

			if (err == SENSOR_ERROR_FRAME && valid_frame_count == 0U)
			{
				consec_frame_err++;
				if (consec_frame_err >= 2U)
				{
					bool flipped = !spim_is_int_active_high();
					LOG_WRN("Consecutive empty SPI frames; flipping INT polarity to active-%s",
						flipped ? "HIGH" : "LOW");
					consec_frame_err = 0U;
					(void)spim_configure_int_edge(flipped);
				}
			}
			return;
		}

		consec_frame_err = 0U;
		valid_frame_count++;

		LOG_HEXDUMP_INF(rx_buffer, sizeof(rx_buffer), "SPI rx:");
		LOG_INF("P[hPa]: %d; T[C]: %d; V[mV]: %d", sensor_data.pressure_hpa, sensor_data.temperature_c, sensor_data.voltage_mv);

		spim_activity_cb_t cb = activity_cb;
		if (cb != NULL)
		{
			cb();
		}

		err = zbus_chan_pub(&sensor_data_chan, &sensor_data, K_MSEC(250));
		if (err != 0)
		{
			LOG_WRN("Failed publishing sensor data to zbus (err %d)", err);
		}
	}
}
