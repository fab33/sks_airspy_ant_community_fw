/*
 * Copyright (c) 2026 Arne Wendt (@bitmeal)
 * SPDX-License-Identifier: MPL-2.0
 */

#ifndef INCLUDE_APP_ANT_H__
#define INCLUDE_APP_ANT_H__

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/zbus/zbus.h>
#include <ant_profiles/tpms/ant_tpms_common_types.h>

#define ANT_TPMS_CONFIG_ROLE_SETTINGS_KEY "role"
#define ANT_TPMS_CONFIG_ALARM_LOW_SETTINGS_KEY "alL"
#define ANT_TPMS_CONFIG_ALARM_HIGH_SETTINGS_KEY "alH"
#define ANT_TPMS_CONFIG_PRESS_OFFSET_SETTINGS_KEY "pOff"
#define ANT_TPMS_CONFIG_TX_POWER_SETTINGS_KEY "txPwr"

#define ANT_TPMS_PRESS_OFFSET_MIN_HPA (-500)
#define ANT_TPMS_PRESS_OFFSET_MAX_HPA (500)
#define ANT_TPMS_TX_POWER_MAX 4U
#define ANT_TPMS_TX_POWER_DEFAULT 4U

struct ant_tpms_diagnostics_t {
	bool has_reading;
	int16_t raw_pressure_hpa;
	uint16_t comp_pressure_hpa;
	int8_t temperature_c;
	int16_t voltage_mv;
	uint8_t flags;
	uint32_t uptime_s;
};

int start_ant_device(void);
int stop_ant_device(void);

void ant_sensor_data_handler_cb(const struct zbus_channel *chan);

ant_tpms_role_t ant_tpms_get_role(void);
int ant_tpms_set_role(ant_tpms_role_t role);

uint16_t ant_tpms_get_alarm_low(void);
int ant_tpms_set_alarm_low(uint16_t alarm_low_hpa);

uint16_t ant_tpms_get_alarm_high(void);
int ant_tpms_set_alarm_high(uint16_t alarm_high_hpa);

int16_t ant_tpms_get_pressure_offset(void);
int ant_tpms_set_pressure_offset(int16_t offset_hpa);

uint8_t ant_tpms_get_tx_power(void);
int ant_tpms_set_tx_power(uint8_t level);

void ant_tpms_get_diagnostics(struct ant_tpms_diagnostics_t *out);

#endif // INCLUDE_APP_ANT_H__