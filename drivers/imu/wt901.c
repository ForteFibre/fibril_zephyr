/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 *
 * WitMotion WT901, an attitude sensor read over I2C.
 *
 * The register layout and the full scales are those PCMainFW's
 * lib/FFHardware WT901I2C read. doc/drivers/wt901.md has the layout and what
 * is known only from that driver.
 */

#define DT_DRV_COMPAT witmotion_wt901

#include <errno.h>

#include <drivers/imu.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>

LOG_MODULE_REGISTER(imu_wt901, CONFIG_IMU_LOG_LEVEL);

/* AX AY AZ, GX GY GZ, HX HY HZ, roll pitch yaw: twelve int16 registers. */
#define WT901_REG_FIRST 0x34U
#define WT901_REG_COUNT 12U
#define WT901_ACCEL 0U
#define WT901_GYRO 3U
#define WT901_ROLL 9U
#define WT901_PITCH 10U
#define WT901_YAW 11U

/* Each register is a fraction of its full scale, 32768 being the full scale. */
#define WT901_PI 3.14159265358979F
#define WT901_ACCEL_FULL_SCALE (16.0F * 9.80665F)
#define WT901_GYRO_FULL_SCALE (2000.0F * WT901_PI / 180.0F)
#define WT901_ANGLE_FULL_SCALE WT901_PI
#define WT901_RAW_FULL_SCALE 32768.0F
#define WT901_RAW_HALF_TURN 32768
#define WT901_RAW_TURN 65536

struct wt901_config
{
  struct i2c_dt_spec i2c;
  uint32_t poll_period_ms;
  uint32_t stale_timeout_ms;
  uint32_t offline_timeout_ms;
};

struct wt901_data
{
  const struct device * dev;
  struct k_spinlock lock;

  struct imu_feedback feedback;
  bool yaw_following;
  int16_t yaw_prev;
  int64_t yaw_raw;

  struct k_work_delayable poll;
  int64_t next_poll_ms;
};

static float wt901_scaled(const uint8_t * regs, size_t index, float full_scale)
{
  return (float)(int16_t)sys_get_le16(&regs[2U * index]) * full_scale / WT901_RAW_FULL_SCALE;
}

/* Called with the lock held. Starts from 0 rather than from the device's yaw,
 * so a fresh image and every imu_reset() face 0, as the R6093U does after its
 * reset command. */
static void wt901_follow_yaw(struct wt901_data * data, int16_t raw)
{
  if (!data->yaw_following) {
    data->yaw_raw = 0;
    data->yaw_following = true;
    data->feedback.yaw_epoch++;
  } else {
    int32_t diff = (int32_t)raw - data->yaw_prev;

    if (diff > WT901_RAW_HALF_TURN) {
      diff -= WT901_RAW_TURN;
    } else if (diff < -WT901_RAW_HALF_TURN) {
      diff += WT901_RAW_TURN;
    }

    data->yaw_raw += diff;
  }

  data->yaw_prev = raw;
}

static void wt901_poll(struct k_work * work)
{
  struct k_work_delayable * dwork = k_work_delayable_from_work(work);
  struct wt901_data * data = CONTAINER_OF(dwork, struct wt901_data, poll);
  const struct wt901_config * config = data->dev->config;
  uint8_t regs[2U * WT901_REG_COUNT];
  k_spinlock_key_t key;
  int ret;

  const int64_t now = k_uptime_get();

  /* An absolute deadline, so neither the transfer nor the tick that a
   * relative delay adds stretches the period. A deadline already missed is
   * skipped rather than caught up in a burst. */
  data->next_poll_ms += config->poll_period_ms;
  if (data->next_poll_ms <= now) {
    data->next_poll_ms = now + config->poll_period_ms;
  }
  k_work_schedule(dwork, K_TIMEOUT_ABS_MS(data->next_poll_ms));

  ret = i2c_burst_read_dt(&config->i2c, WT901_REG_FIRST, regs, sizeof(regs));

  key = k_spin_lock(&data->lock);

  if (ret < 0) {
    data->feedback.error_count++;
    k_spin_unlock(&data->lock, key);
    LOG_DBG("%s: read failed (%d)", data->dev->name, ret);
    return;
  }

  struct imu_feedback * fb = &data->feedback;

  for (size_t axis = 0; axis < 3; axis++) {
    fb->accel[axis] = wt901_scaled(regs, WT901_ACCEL + axis, WT901_ACCEL_FULL_SCALE);
    fb->gyro[axis] = wt901_scaled(regs, WT901_GYRO + axis, WT901_GYRO_FULL_SCALE);
  }

  fb->roll = wt901_scaled(regs, WT901_ROLL, WT901_ANGLE_FULL_SCALE);
  fb->pitch = wt901_scaled(regs, WT901_PITCH, WT901_ANGLE_FULL_SCALE);

  wt901_follow_yaw(data, (int16_t)sys_get_le16(&regs[2U * WT901_YAW]));
  fb->yaw = (float)data->yaw_raw * WT901_ANGLE_FULL_SCALE / WT901_RAW_FULL_SCALE;

  fb->valid_mask = IMU_FEEDBACK_ACCEL | IMU_FEEDBACK_GYRO | IMU_FEEDBACK_ATTITUDE;
  fb->timestamp_ms = k_uptime_get();

  k_spin_unlock(&data->lock, key);
}

static int wt901_get_feedback(const struct device * dev, struct imu_feedback * feedback)
{
  const struct wt901_config * config = dev->config;
  struct wt901_data * data = dev->data;
  k_spinlock_key_t key;
  int64_t age;

  if (feedback == NULL) {
    return -EINVAL;
  }

  key = k_spin_lock(&data->lock);

  if (data->feedback.valid_mask == 0U) {
    k_spin_unlock(&data->lock, key);
    return -ENODATA;
  }

  *feedback = data->feedback;

  k_spin_unlock(&data->lock, key);

  age = k_uptime_get() - feedback->timestamp_ms;
  feedback->online = age <= (int64_t)config->offline_timeout_ms;
  feedback->stale = age > (int64_t)config->stale_timeout_ms;

  if (!feedback->online) {
    return -EIO;
  }

  return feedback->stale ? -EAGAIN : 0;
}

static int wt901_reset(const struct device * dev)
{
  struct wt901_data * data = dev->data;
  k_spinlock_key_t key;

  key = k_spin_lock(&data->lock);
  data->yaw_following = false;
  k_spin_unlock(&data->lock, key);

  return 0;
}

static const struct imu_driver_api wt901_api = {
  .get_feedback = wt901_get_feedback,
  .reset = wt901_reset,
};

static int wt901_init(const struct device * dev)
{
  const struct wt901_config * config = dev->config;
  struct wt901_data * data = dev->data;

  if (!i2c_is_ready_dt(&config->i2c)) {
    LOG_ERR("%s: I2C bus %s not ready", dev->name, config->i2c.bus->name);
    return -ENODEV;
  }

  data->dev = dev;
  k_work_init_delayable(&data->poll, wt901_poll);
  data->next_poll_ms = k_uptime_get();
  k_work_schedule(&data->poll, K_NO_WAIT);

  return 0;
}

#define WT901_INIT(inst)                                                                    \
  BUILD_ASSERT(DT_INST_PROP(inst, poll_period_ms) > 0, "poll-period-ms must be positive"); \
  BUILD_ASSERT(                                                                             \
    DT_INST_PROP(inst, stale_timeout_ms) <= DT_INST_PROP(inst, offline_timeout_ms),        \
    "stale-timeout-ms must not exceed offline-timeout-ms");                                 \
                                                                                            \
  static const struct wt901_config wt901_config_##inst = {                                  \
    .i2c = I2C_DT_SPEC_INST_GET(inst),                                                      \
    .poll_period_ms = DT_INST_PROP(inst, poll_period_ms),                                   \
    .stale_timeout_ms = DT_INST_PROP(inst, stale_timeout_ms),                               \
    .offline_timeout_ms = DT_INST_PROP(inst, offline_timeout_ms),                           \
  };                                                                                        \
                                                                                            \
  static struct wt901_data wt901_data_##inst;                                               \
                                                                                            \
  DEVICE_DT_INST_DEFINE(                                                                    \
    inst, wt901_init, NULL, &wt901_data_##inst, &wt901_config_##inst, POST_KERNEL,          \
    CONFIG_IMU_INIT_PRIORITY, &wt901_api);

DT_INST_FOREACH_STATUS_OKAY(WT901_INIT)
