/*
 * Copyright (c) 2026 Arne Wendt (@bitmeal)
 * SPDX-License-Identifier: MPL-2.0
 */

#include <errno.h>
#include <stdbool.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>

#include "app_version.h"

#include "ant.h"

#include <ant_interface.h>
#include <ant_parameters.h>
#include <ant_key_manager.h>

#include <ant_profiles/tpms/ant_tpms.h>
#include <ant_profiles/tpms/ant_tpms_utils.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(ant, LOG_LEVEL_INF);

#include "common.h"
#include "retained.h"
#include "settings.h"
#include "zbus_com.h"
#include "sensor.h"

static void ant_tpms_evt_handler(ant_tpms_profile_t * p_profile, ant_tpms_evt_t event);
static void ant_tpms_config_handler(ant_tpms_profile_t *p_profile, ant_tpms_page16_data_t *p_page16);

TPMS_SENS_PROFILE_CONFIG_DEF(tpms, ant_tpms_config_handler, ant_tpms_evt_handler);
ant_channel_config_t tpms_channel_tpms_sens_config;
static ant_tpms_profile_t tpms;

static atomic_t ant_started = ATOMIC_INIT(0);

static bool has_pressure_reading;
static int16_t last_pressure_hpa;
static int8_t last_temperature_c;
static int16_t last_filtered_voltage_mv;
static uint8_t last_sensor_flags;
static int16_t pressure_offset_hpa;
static uint8_t tx_power_level = ANT_TPMS_TX_POWER_DEFAULT;
static struct sensor_volt_filter_t volt_filter;

static struct {
  bool save_role;
  bool save_alarm_low;
  bool save_alarm_high;
  ant_tpms_role_t role;
  uint16_t alarm_low;
  uint16_t alarm_high;
} pending_config_save;

static void config_save_work_handler(struct k_work *work)
{
  ARG_UNUSED(work);

  bool save_role;
  bool save_alarm_low;
  bool save_alarm_high;
  ant_tpms_role_t role;
  uint16_t alarm_low;
  uint16_t alarm_high;

  k_spinlock_key_t key = k_spin_lock(&tpms.lock);
  save_role = pending_config_save.save_role;
  save_alarm_low = pending_config_save.save_alarm_low;
  save_alarm_high = pending_config_save.save_alarm_high;
  role = pending_config_save.role;
  alarm_low = pending_config_save.alarm_low;
  alarm_high = pending_config_save.alarm_high;
  pending_config_save.save_role = false;
  pending_config_save.save_alarm_low = false;
  pending_config_save.save_alarm_high = false;
  k_spin_unlock(&tpms.lock, key);

  if (save_role)
  {
    int rc = settings_save_one(ANT_TPMS_CONFIG_ROLE_SETTINGS_KEY, &role, sizeof(role));
    if (rc)
    {
      LOG_WRN("failed saving %s; (rc %d)", ANT_TPMS_CONFIG_ROLE_SETTINGS_KEY, rc);
    }
    else
    {
      LOG_INF("saved %s: %u", ANT_TPMS_CONFIG_ROLE_SETTINGS_KEY, (unsigned int)role);
    }
  }

  if (save_alarm_low)
  {
    int rc = settings_save_one(ANT_TPMS_CONFIG_ALARM_LOW_SETTINGS_KEY, &alarm_low, sizeof(alarm_low));
    if (rc)
    {
      LOG_WRN("failed saving %s; (rc %d)", ANT_TPMS_CONFIG_ALARM_LOW_SETTINGS_KEY, rc);
    }
    else
    {
      LOG_INF("saved %s: %u", ANT_TPMS_CONFIG_ALARM_LOW_SETTINGS_KEY, alarm_low);
    }
  }

  if (save_alarm_high)
  {
    int rc = settings_save_one(ANT_TPMS_CONFIG_ALARM_HIGH_SETTINGS_KEY, &alarm_high, sizeof(alarm_high));
    if (rc)
    {
      LOG_WRN("failed saving %s; (rc %d)", ANT_TPMS_CONFIG_ALARM_HIGH_SETTINGS_KEY, rc);
    }
    else
    {
      LOG_INF("saved %s: %u", ANT_TPMS_CONFIG_ALARM_HIGH_SETTINGS_KEY, alarm_high);
    }
  }
}

static K_WORK_DEFINE(config_save_work, config_save_work_handler);

static void update_page1_pressure_and_alarms_locked(void)
{
  if (!has_pressure_reading)
  {
    return;
  }

  tpms.page_1.pressure = ant_tpms_compute_compensated_pressure(
      last_pressure_hpa,
      tpms.page_16.ambient_pressure,
      ANT_TPMS_AMBIENT_DEFAULT,
      SENSOR_CLAMP_PRESS_LOW_HPA,
      pressure_offset_hpa);

  tpms.page_1.alarms = ant_tpms_evaluate_alarms(
      tpms.page_1.pressure,
      tpms.page_16.alarm_low_pressure,
      tpms.page_16.alarm_high_pressure);
}

static void ant_tpms_evt_handler(ant_tpms_profile_t * p_profile, ant_tpms_evt_t event)
{
  ARG_UNUSED(p_profile);

  switch (event) {
    case ANT_TPMS_PAGE_1_UPDATED:
      break;
    case ANT_TPMS_PAGE_16_UPDATED:
      break;
    case ANT_TPMS_PAGE_80_UPDATED:
      break;
    case ANT_TPMS_PAGE_81_UPDATED:
      break;
    case ANT_TPMS_PAGE_82_UPDATED:
      break;
    default:
      break;
  }
}

static void ant_evt_handler(ant_evt_t *p_ant_evt)
{
  ant_tpms_sens_evt_handler(p_ant_evt, &tpms);
}

static void ant_tpms_config_handler(ant_tpms_profile_t *p_profile, ant_tpms_page16_data_t *p_page16)
{
  ARG_UNUSED(p_profile);

  bool schedule_save = false;

  k_spinlock_key_t key = k_spin_lock(&tpms.lock);

  // reset: 10-00-ff-ff-ff-ff-ff-ff
  if ( p_page16->command == ANT_TPMS_CONFIG_EMPTY_RESET &&
        p_page16->ambient_pressure == 0xffff &&
        p_page16->alarm_low_pressure == 0xffff &&
        p_page16->alarm_high_pressure == 0xffff )
  {
    ant_tpms_page16_data_t defaults = DEFAULT_ANT_TPMS_page16();
    if (tpms.page_16.role != defaults.role)
    {
      pending_config_save.role = defaults.role;
      pending_config_save.save_role = true;
      schedule_save = true;
    }
    if (tpms.page_16.alarm_low_pressure != defaults.alarm_low_pressure)
    {
      pending_config_save.alarm_low = defaults.alarm_low_pressure;
      pending_config_save.save_alarm_low = true;
      schedule_save = true;
    }
    if (tpms.page_16.alarm_high_pressure != defaults.alarm_high_pressure)
    {
      pending_config_save.alarm_high = defaults.alarm_high_pressure;
      pending_config_save.save_alarm_high = true;
      schedule_save = true;
    }
    tpms.page_16 = defaults;
  }

  // configure role
  if ( p_page16->command & ANT_TPMS_CONFIG_SET_ROLE)
  {
    if (p_page16->role <= ANT_TPMS_ROLE_REAR && tpms.page_16.role != p_page16->role)
    {
      tpms.page_16.role = p_page16->role;
      pending_config_save.role = tpms.page_16.role;
      pending_config_save.save_role = true;
      schedule_save = true;
    }
  }

  // configure ambient pressure offset (runtime only, not persisted)
  if ( p_page16->command & ANT_TPMS_CONFIG_SET_AMBIENT)
  {
    tpms.page_16.ambient_pressure = p_page16->ambient_pressure;
  }

  // configure low pressure alarm
  if ( p_page16->command & ANT_TPMS_CONFIG_SET_ALARM_LOW)
  {
    if (tpms.page_16.alarm_low_pressure != p_page16->alarm_low_pressure)
    {
      tpms.page_16.alarm_low_pressure = p_page16->alarm_low_pressure;
      pending_config_save.alarm_low = tpms.page_16.alarm_low_pressure;
      pending_config_save.save_alarm_low = true;
      schedule_save = true;
    }
  }

  // configure high pressure alarm
  if ( p_page16->command & ANT_TPMS_CONFIG_SET_ALARM_HIGH)
  {
    if (tpms.page_16.alarm_high_pressure != p_page16->alarm_high_pressure)
    {
      tpms.page_16.alarm_high_pressure = p_page16->alarm_high_pressure;
      pending_config_save.alarm_high = tpms.page_16.alarm_high_pressure;
      pending_config_save.save_alarm_high = true;
      schedule_save = true;
    }
  }

  // immediately sync page 1 role, pressure compensation and alarms
  tpms.page_1.role = tpms.page_16.role;
  update_page1_pressure_and_alarms_locked();

  k_spin_unlock(&tpms.lock, key);

  if (schedule_save)
  {
    k_work_submit(&config_save_work);
  }
}

void ant_sensor_data_handler_cb(const struct zbus_channel *chan)
{
  const struct sensor_readings_t *msg = zbus_chan_const_msg(chan);

  LOG_DBG("Updating ANT+ pages with sensor data");

  uint32_t operating_time = (uint32_t)retained_get_uptime_seconds();

  k_spinlock_key_t key = k_spin_lock(&tpms.lock);

  int16_t filtered_voltage_mv = sensor_volt_filter_update(&volt_filter, msg->voltage_mv);

  // page 82: battery state and uptime
  uint8_t battery_perc = battery_level_percent(filtered_voltage_mv);
  ANT_COMMON_page82_BATTERY_STATE battery_state = ANT_COMMON_page82_BATTERY_STATE_INVALID;
  if(battery_perc >= 100)
  {
    battery_state = ANT_COMMON_page82_BATTERY_STATE_NEW;
  }
  else if(battery_perc >= 50) // < 100
  {
    battery_state = ANT_COMMON_page82_BATTERY_STATE_GOOD;
  }
  else if(battery_perc >= 15) // < 50
  {
    battery_state = ANT_COMMON_page82_BATTERY_STATE_OK;
  }
  else if(battery_perc >= 5) // < 15
  {
    battery_state = ANT_COMMON_page82_BATTERY_STATE_LOW;
  }
  else // < 5
  {
    battery_state = ANT_COMMON_page82_BATTERY_STATE_CRITICAL;
  }

  if ((msg->flags & SENSOR_FLAG_UNDERVOLTAGE) != 0U &&
      battery_state != ANT_COMMON_page82_BATTERY_STATE_CRITICAL)
  {
    battery_state = ANT_COMMON_page82_BATTERY_STATE_LOW;
  }

  last_pressure_hpa = msg->pressure_hpa;
  last_temperature_c = msg->temperature_c;
  last_filtered_voltage_mv = filtered_voltage_mv;
  last_sensor_flags = msg->flags;
  has_pressure_reading = true;
  update_page1_pressure_and_alarms_locked();

  tpms.page_82.operating_time = operating_time;
  tpms.page_82.battery_voltage_mv = (uint16_t)filtered_voltage_mv;
  tpms.page_82.battery_status = battery_state;

  k_spin_unlock(&tpms.lock, key);
}

static int profile_setup(void)
{
    int rc;

    uint16_t device_id = 0;
    rc = load_immediate_value(DEVICE_ID_SETTINGS_KEY, &device_id, sizeof(device_id));
    if (rc != 0 || device_id == 0x0000U)
    {
      device_id = get_hwid_16bit();
      LOG_WRN("failed reading valid %s for ANT+ device_id (rc %d); falling back to HW ID %u",
              DEVICE_ID_SETTINGS_KEY, rc, device_id);
    }

  tpms_channel_tpms_sens_config = (ant_channel_config_t) {
        .channel_number    = 0,                       // hardware ANT channel 0
        .channel_type      = TPMS_SENS_CHANNEL_TYPE,
        .ext_assign        = TPMS_EXT_ASSIGN,
        .rf_freq           = TPMS_ANTPLUS_RF_FREQ,
        .transmission_type = 5,                       // transmission type: use common pages
        .device_type       = TPMS_DEVICE_TYPE,
        .device_number     = device_id,               // device number id
        .channel_period    = TPMS_MSG_PERIOD,
        .network_number    = 0,                       // network number
    };

  int err = ant_tpms_sens_init(&tpms,
    TPMS_SENS_CHANNEL_CONFIG(tpms),
    TPMS_SENS_PROFILE_CONFIG(tpms));
  if (err) {
    LOG_ERR("ant_tpms_sens_init failed: %d", err);
    return err;
  }

  ant_tpms_role_t role = ANT_TPMS_ROLE_NONE;
  if (load_immediate_value(ANT_TPMS_CONFIG_ROLE_SETTINGS_KEY, &role, sizeof(role)) != 0 ||
      role > ANT_TPMS_ROLE_REAR) {
    role = ANT_TPMS_ROLE_NONE;
  }

  uint16_t alarm_low = 0xFFFFu;
  if (load_immediate_value(ANT_TPMS_CONFIG_ALARM_LOW_SETTINGS_KEY, &alarm_low, sizeof(alarm_low)) != 0) {
    alarm_low = 0xFFFFu;
  }

  uint16_t alarm_high = 0xFFFFu;
  if (load_immediate_value(ANT_TPMS_CONFIG_ALARM_HIGH_SETTINGS_KEY, &alarm_high, sizeof(alarm_high)) != 0) {
    alarm_high = 0xFFFFu;
  }

  int16_t press_offset = 0;
  if (load_immediate_value(ANT_TPMS_CONFIG_PRESS_OFFSET_SETTINGS_KEY, &press_offset, sizeof(press_offset)) != 0 ||
      press_offset < ANT_TPMS_PRESS_OFFSET_MIN_HPA || press_offset > ANT_TPMS_PRESS_OFFSET_MAX_HPA) {
    press_offset = 0;
  }

  uint8_t tx_pwr = ANT_TPMS_TX_POWER_DEFAULT;
  if (load_immediate_value(ANT_TPMS_CONFIG_TX_POWER_SETTINGS_KEY, &tx_pwr, sizeof(tx_pwr)) != 0 ||
      tx_pwr > ANT_TPMS_TX_POWER_MAX) {
    tx_pwr = ANT_TPMS_TX_POWER_DEFAULT;
  }

  k_spinlock_key_t key = k_spin_lock(&tpms.lock);
  sensor_volt_filter_reset(&volt_filter);
  pressure_offset_hpa = press_offset;
  tx_power_level = tx_pwr;
  tpms.page_1.role = role;
  tpms.page_16.role = role;
  tpms.page_16.alarm_low_pressure = alarm_low;
  tpms.page_16.alarm_high_pressure = alarm_high;

  tpms.page_81.sw_revision_major = (uint8_t)(APP_VERSION_MAJOR * 10U + APP_VERSION_MINOR);
  tpms.page_81.sw_revision_minor = (uint8_t)APP_PATCHLEVEL;
  tpms.page_81.serial_number  = get_hwid_16bit();

  // mark as unused with 0xff
  tpms.page_82.battery_count = 0xf;
  tpms.page_82.battery_id = 0xf;
  k_spin_unlock(&tpms.lock, key);

  err = ant_channel_radio_tx_power_set(tpms.channel_number, tx_pwr, 0);
  if (err != 0) {
    LOG_WRN("ant_channel_radio_tx_power_set (lvl %u) failed: %d", tx_pwr, err);
  } else {
    LOG_INF("ANT+ TX power set to level %u", tx_pwr);
  }

  err = ant_tpms_sens_open(&tpms);
  if (err) {
    LOG_ERR("ant_tpms_sens_open failed: %d", err);
    return err;
  }

  atomic_set(&ant_started, 1);
  LOG_DBG("OK ant_tpms_sens_open");
  return err;
}

static int ant_stack_setup(void)
{
  int err = ant_init();
  if (err) {
    LOG_ERR("ant_init failed: %d", err);
    return err;
  }
  LOG_DBG("OK ant_init");
  LOG_INF("ANT Version %s", ANT_VERSION_STRING);

  err = ant_cb_register(&ant_evt_handler);
  if (err) {
    LOG_ERR("ant_cb_register failed: %d", err);
    return err;
  }

  err = ant_plus_key_set(0); // default network number
  if (err) {
    LOG_ERR("ant_plus_key_set failed: %d", err);
  }
  return err;
}

int start_ant_device(void)
{
  LOG_INF("ANT+ TPMS device starting...");

  int err = ant_stack_setup();
  if (err) {
    LOG_ERR("ANT stack setup failed (rc %d)", err);
    return err;
  }

  err = profile_setup();
  if (err) {
    LOG_ERR("ANT+ profile setup failed (rc %d)", err);
    return err;
  }

  return 0;
}

int stop_ant_device(void)
{
  struct k_work_sync sync;
  k_work_flush(&config_save_work, &sync);

  if (!atomic_cas(&ant_started, 1, 0)) {
    return 0;
  }

  int err = ant_channel_close(tpms.channel_number);
  if (err != 0) {
    LOG_WRN("ant_channel_close failed: %d", err);
  }
  return err;
}

ant_tpms_role_t ant_tpms_get_role(void)
{
  k_spinlock_key_t key = k_spin_lock(&tpms.lock);
  ant_tpms_role_t role = tpms.page_16.role;
  k_spin_unlock(&tpms.lock, key);
  return role;
}

int ant_tpms_set_role(ant_tpms_role_t role)
{
  if (role > ANT_TPMS_ROLE_REAR) {
    return -EINVAL;
  }

  k_spinlock_key_t key = k_spin_lock(&tpms.lock);
  bool unchanged = (tpms.page_16.role == role) && !pending_config_save.save_role;
  k_spin_unlock(&tpms.lock, key);
  if (unchanged) {
    return 0;
  }

  int rc = settings_save_one(ANT_TPMS_CONFIG_ROLE_SETTINGS_KEY, &role, sizeof(role));
  if (rc != 0) {
    LOG_WRN("failed saving %s (rc %d)", ANT_TPMS_CONFIG_ROLE_SETTINGS_KEY, rc);
    return rc;
  }

  key = k_spin_lock(&tpms.lock);
  pending_config_save.save_role = false;
  tpms.page_16.role = role;
  tpms.page_1.role = role;
  k_spin_unlock(&tpms.lock, key);

  LOG_INF("BLE set %s: %u", ANT_TPMS_CONFIG_ROLE_SETTINGS_KEY, (unsigned int)role);
  return 0;
}

uint16_t ant_tpms_get_alarm_low(void)
{
  k_spinlock_key_t key = k_spin_lock(&tpms.lock);
  uint16_t val = tpms.page_16.alarm_low_pressure;
  k_spin_unlock(&tpms.lock, key);
  return val;
}

int ant_tpms_set_alarm_low(uint16_t alarm_low_hpa)
{
  k_spinlock_key_t key = k_spin_lock(&tpms.lock);
  uint16_t alarm_high = tpms.page_16.alarm_high_pressure;
  bool unchanged = (tpms.page_16.alarm_low_pressure == alarm_low_hpa) && !pending_config_save.save_alarm_low;
  k_spin_unlock(&tpms.lock, key);

  if (alarm_low_hpa != 0xFFFFu && alarm_high != 0xFFFFu && alarm_low_hpa > alarm_high) {
    return -EINVAL;
  }
  if (unchanged) {
    return 0;
  }

  int rc = settings_save_one(ANT_TPMS_CONFIG_ALARM_LOW_SETTINGS_KEY, &alarm_low_hpa, sizeof(alarm_low_hpa));
  if (rc != 0) {
    LOG_WRN("failed saving %s (rc %d)", ANT_TPMS_CONFIG_ALARM_LOW_SETTINGS_KEY, rc);
    return rc;
  }

  key = k_spin_lock(&tpms.lock);
  pending_config_save.save_alarm_low = false;
  tpms.page_16.alarm_low_pressure = alarm_low_hpa;
  update_page1_pressure_and_alarms_locked();
  k_spin_unlock(&tpms.lock, key);

  LOG_INF("BLE set %s: %u", ANT_TPMS_CONFIG_ALARM_LOW_SETTINGS_KEY, alarm_low_hpa);
  return 0;
}

uint16_t ant_tpms_get_alarm_high(void)
{
  k_spinlock_key_t key = k_spin_lock(&tpms.lock);
  uint16_t val = tpms.page_16.alarm_high_pressure;
  k_spin_unlock(&tpms.lock, key);
  return val;
}

int ant_tpms_set_alarm_high(uint16_t alarm_high_hpa)
{
  k_spinlock_key_t key = k_spin_lock(&tpms.lock);
  uint16_t alarm_low = tpms.page_16.alarm_low_pressure;
  bool unchanged = (tpms.page_16.alarm_high_pressure == alarm_high_hpa) && !pending_config_save.save_alarm_high;
  k_spin_unlock(&tpms.lock, key);

  if (alarm_high_hpa != 0xFFFFu && alarm_low != 0xFFFFu && alarm_low > alarm_high_hpa) {
    return -EINVAL;
  }
  if (unchanged) {
    return 0;
  }

  int rc = settings_save_one(ANT_TPMS_CONFIG_ALARM_HIGH_SETTINGS_KEY, &alarm_high_hpa, sizeof(alarm_high_hpa));
  if (rc != 0) {
    LOG_WRN("failed saving %s (rc %d)", ANT_TPMS_CONFIG_ALARM_HIGH_SETTINGS_KEY, rc);
    return rc;
  }

  key = k_spin_lock(&tpms.lock);
  pending_config_save.save_alarm_high = false;
  tpms.page_16.alarm_high_pressure = alarm_high_hpa;
  update_page1_pressure_and_alarms_locked();
  k_spin_unlock(&tpms.lock, key);

  LOG_INF("BLE set %s: %u", ANT_TPMS_CONFIG_ALARM_HIGH_SETTINGS_KEY, alarm_high_hpa);
  return 0;
}

int16_t ant_tpms_get_pressure_offset(void)
{
  k_spinlock_key_t key = k_spin_lock(&tpms.lock);
  int16_t val = pressure_offset_hpa;
  k_spin_unlock(&tpms.lock, key);
  return val;
}

int ant_tpms_set_pressure_offset(int16_t offset_hpa)
{
  if (offset_hpa < ANT_TPMS_PRESS_OFFSET_MIN_HPA || offset_hpa > ANT_TPMS_PRESS_OFFSET_MAX_HPA) {
    return -EINVAL;
  }

  k_spinlock_key_t key = k_spin_lock(&tpms.lock);
  bool unchanged = (pressure_offset_hpa == offset_hpa);
  k_spin_unlock(&tpms.lock, key);
  if (unchanged) {
    return 0;
  }

  int rc = settings_save_one(ANT_TPMS_CONFIG_PRESS_OFFSET_SETTINGS_KEY, &offset_hpa, sizeof(offset_hpa));
  if (rc != 0) {
    LOG_WRN("failed saving %s (rc %d)", ANT_TPMS_CONFIG_PRESS_OFFSET_SETTINGS_KEY, rc);
    return rc;
  }

  key = k_spin_lock(&tpms.lock);
  pressure_offset_hpa = offset_hpa;
  update_page1_pressure_and_alarms_locked();
  k_spin_unlock(&tpms.lock, key);

  LOG_INF("BLE set %s: %d", ANT_TPMS_CONFIG_PRESS_OFFSET_SETTINGS_KEY, offset_hpa);
  return 0;
}

uint8_t ant_tpms_get_tx_power(void)
{
  k_spinlock_key_t key = k_spin_lock(&tpms.lock);
  uint8_t val = tx_power_level;
  k_spin_unlock(&tpms.lock, key);
  return val;
}

int ant_tpms_set_tx_power(uint8_t level)
{
  if (level > ANT_TPMS_TX_POWER_MAX) {
    return -EINVAL;
  }

  k_spinlock_key_t key = k_spin_lock(&tpms.lock);
  bool unchanged = (tx_power_level == level);
  k_spin_unlock(&tpms.lock, key);
  if (unchanged) {
    return 0;
  }

  int rc = settings_save_one(ANT_TPMS_CONFIG_TX_POWER_SETTINGS_KEY, &level, sizeof(level));
  if (rc != 0) {
    LOG_WRN("failed saving %s (rc %d)", ANT_TPMS_CONFIG_TX_POWER_SETTINGS_KEY, rc);
    return rc;
  }

  key = k_spin_lock(&tpms.lock);
  tx_power_level = level;
  k_spin_unlock(&tpms.lock, key);

  if (atomic_get(&ant_started) != 0) {
    int err = ant_channel_radio_tx_power_set(tpms.channel_number, level, 0);
    if (err != 0) {
      LOG_WRN("ant_channel_radio_tx_power_set (lvl %u) failed: %d", level, err);
    }
  }

  LOG_INF("BLE set %s: %u", ANT_TPMS_CONFIG_TX_POWER_SETTINGS_KEY, level);
  return 0;
}

void ant_tpms_get_diagnostics(struct ant_tpms_diagnostics_t *out)
{
  if (out == NULL) {
    return;
  }

  uint32_t uptime_s = (uint32_t)retained_get_uptime_seconds();

  k_spinlock_key_t key = k_spin_lock(&tpms.lock);
  out->has_reading = has_pressure_reading;
  out->raw_pressure_hpa = last_pressure_hpa;
  out->comp_pressure_hpa = tpms.page_1.pressure;
  out->temperature_c = last_temperature_c;
  out->voltage_mv = last_filtered_voltage_mv;
  out->flags = last_sensor_flags;
  out->uptime_s = uptime_s;
  k_spin_unlock(&tpms.lock, key);
}
