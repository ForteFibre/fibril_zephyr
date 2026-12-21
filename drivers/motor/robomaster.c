/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

#include <math.h>

#include <drivers/motor.h>
#include <drivers/motor/robomaster.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/can.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(motor_dji_robomaster, CONFIG_MOTOR_LOG_LEVEL);

#define ROBOMASTER_MAX_MOTORS 8
#define ROBOMASTER_GROUP_SIZE 4
#define ROBOMASTER_GROUP_COUNT 2
#define ROBOMASTER_MAX_CANS 4
#define ROBOMASTER_RX_ID_BASE 0x200U
#define ROBOMASTER_TX_ID_GROUP0 0x200U
#define ROBOMASTER_TX_ID_GROUP1 0x1FFU
#define ROBOMASTER_RX_FILTER_MASK 0x7F0U
#define ROBOMASTER_ENCODER_WRAP 8192
#define ROBOMASTER_ENCODER_HALF_WRAP (ROBOMASTER_ENCODER_WRAP / 2)
#define ROBOMASTER_CANBUS_UNKNOWN 0xFF
#define ROBOMASTER_START_RETRY_MS 500

#define ROBOMASTER_RAD_S_PER_RPM (2.0F * 3.14159265358979F / 60.0F)

struct robomaster_model_scale
{
  /* Current code per A, the same for the command and the feedback. */
  float codes_per_amp;
  /* Largest command code the controller takes. */
  int16_t full_scale_code;
  bool reports_temperature;
};

/* Not yet checked against DJI's documents or a motor; doc/drivers/robomaster.md
 * says which parts are assumed. */
static const struct robomaster_model_scale robomaster_model_scales[] = {
  [ROBOMASTER_MODEL_C610] = {
    .codes_per_amp = 10000.0F / 10.0F,
    .full_scale_code = 10000,
    .reports_temperature = false,
  },
  [ROBOMASTER_MODEL_C620] = {
    .codes_per_amp = 16384.0F / 20.0F,
    .full_scale_code = 16384,
    .reports_temperature = true,
  },
};

struct robomaster_transport_config
{
  const struct device * const * can_devs;
  size_t can_count;
  uint32_t feedback_timeout_ms;
};

struct robomaster_transport_data
{
  struct k_spinlock lock;
  const struct device * dev;
  const struct device * motors[ROBOMASTER_MAX_MOTORS];
  struct k_work tx_work;
  struct k_timer tx_timer;
  /* Cleared for a bus that has not been started yet; see the retry below. */
  bool started[ROBOMASTER_MAX_CANS];
  int64_t last_start_retry;
};

struct robomaster_motor_config
{
  const struct device * transport;
  uint8_t motor_id;
  /* What the devicetree's `model` says; robomaster_motor_set_model()
   * replaces it at run time. */
  enum robomaster_model initial_model;
  /* INFINITY when the node sets no max-current-ma: the model's full range. */
  float max_current_a;
};

struct robomaster_motor_data
{
  struct k_spinlock lock;
  /* Under `lock`. */
  enum robomaster_model model;
  bool enabled;
  bool has_last_orientation;
  uint8_t detected_can_bus;
  uint16_t last_orientation_raw;
  int16_t requested_current;
  struct motor_feedback feedback;
  robomaster_rotor_callback_t rotor_callback;
  void * rotor_user_data;
};

static const struct motor_driver_api robomaster_motor_api;

static int robomaster_transport_find_can_bus(
  const struct robomaster_transport_config * config, const struct device * can_dev)
{
  for (size_t i = 0; i < config->can_count; ++i) {
    if (config->can_devs[i] == can_dev) {
      return (int)i;
    }
  }

  return -ENODEV;
}

/*
 * Bring up any bus that would not start earlier. Called from the transmit work
 * but throttled to ROBOMASTER_START_RETRY_MS, because can_start() on a
 * controller stuck in initialisation mode costs a hardware timeout.
 */
static void robomaster_transport_retry_start(const struct device * dev)
{
  const struct robomaster_transport_config * config = dev->config;
  struct robomaster_transport_data * data = dev->data;
  const int64_t now = k_uptime_get();

  if ((now - data->last_start_retry) < ROBOMASTER_START_RETRY_MS) {
    return;
  }

  data->last_start_retry = now;

  for (size_t i = 0; i < config->can_count; ++i) {
    if (data->started[i]) {
      continue;
    }

    const int ret = can_start(config->can_devs[i]);

    if ((ret == 0) || (ret == -EALREADY)) {
      data->started[i] = true;
      LOG_INF("CAN bus %u started", (unsigned int)i);
    }
  }
}

/*
 * Passed to can_send() only so that it does not wait. With no completion
 * callback it blocks until the frame reaches the wire, which would park this
 * work, and the whole system workqueue with it, on a bus nobody acknowledges.
 * Nothing is done with the result because the next tick sends the same command
 * again.
 */
static void robomaster_tx_done(const struct device * can_dev, int error, void * user_data)
{
  ARG_UNUSED(can_dev);
  ARG_UNUSED(error);
  ARG_UNUSED(user_data);
}

static void robomaster_transport_tx_work_handler(struct k_work * work)
{
  struct robomaster_transport_data * transport =
    CONTAINER_OF(work, struct robomaster_transport_data, tx_work);
  const struct device * transport_dev = transport->dev;
  const struct robomaster_transport_config * config = transport_dev->config;
  struct can_frame frame = {
    .dlc = can_bytes_to_dlc(8U),
    .flags = 0U,
  };

  robomaster_transport_retry_start(transport_dev);

  for (size_t can_bus = 0; can_bus < config->can_count; ++can_bus) {
    if (!transport->started[can_bus]) {
      continue;
    }

    for (size_t group = 0; group < ROBOMASTER_GROUP_COUNT; ++group) {
      memset(frame.data, 0, sizeof(frame.data));

      bool has_motor_on_bus = false;
      for (size_t slot = 0; slot < ROBOMASTER_GROUP_SIZE; ++slot) {
        const struct device * motor_dev = transport->motors[group * ROBOMASTER_GROUP_SIZE + slot];
        if (motor_dev == NULL || motor_dev->data == NULL) {
          continue;
        }

        const struct robomaster_motor_data * motor = motor_dev->data;
        if (motor->detected_can_bus != can_bus) {
          continue;
        }

        has_motor_on_bus = true;
        sys_put_be16(
          motor->enabled ? (uint16_t)motor->requested_current : 0,
          &frame.data[slot * sizeof(int16_t)]);
      }

      if (!has_motor_on_bus) {
        continue;
      }

      frame.id = (group == 0U) ? ROBOMASTER_TX_ID_GROUP0 : ROBOMASTER_TX_ID_GROUP1;
      /* The result covers queueing only, and a frame the controller would not
       * take is replaced by the next tick's rather than re-sent from here. */
      (void)can_send(config->can_devs[can_bus], &frame, K_NO_WAIT, robomaster_tx_done, NULL);
    }
  }
}

static void robomaster_transport_tx_timer_handler(struct k_timer * timer)
{
  struct robomaster_transport_data * transport = k_timer_user_data_get(timer);

  k_work_submit(&transport->tx_work);
}

static void robomaster_rx_callback(
  const struct device * can_dev, struct can_frame * frame, void * user_data)
{
  ARG_UNUSED(can_dev);

  if (
    (frame->id < (ROBOMASTER_RX_ID_BASE + 1U)) ||
    (frame->id > (ROBOMASTER_RX_ID_BASE + ROBOMASTER_MAX_MOTORS))) {
    return;
  }

  if (can_dlc_to_bytes(frame->dlc) < 7U) {
    return;
  }

  uint8_t motor_id = (uint8_t)(frame->id - ROBOMASTER_RX_ID_BASE);
  if ((motor_id < 1U) || (motor_id > ROBOMASTER_MAX_MOTORS)) {
    return;
  }

  const struct device * transport_dev = user_data;
  const struct robomaster_transport_config * config = transport_dev->config;
  struct robomaster_transport_data * transport = transport_dev->data;

  int can_bus = robomaster_transport_find_can_bus(config, can_dev);
  if (can_bus < 0) {
    return;
  }

  const struct device * motor_dev = transport->motors[motor_id - 1U];

  if (motor_dev == NULL) {
    return;
  }

  struct robomaster_motor_data * motor = motor_dev->data;
  uint16_t orientation_raw = sys_get_be16(&frame->data[0]);
  int16_t velocity = (int16_t)sys_get_be16(&frame->data[2]);
  int16_t current = (int16_t)sys_get_be16(&frame->data[4]);
  uint8_t temperature = frame->data[6];
  const uint32_t now_cycle = k_cycle_get_32();
  const int64_t now_ms = k_uptime_get();

  k_spinlock_key_t key = k_spin_lock(&motor->lock);
  const struct robomaster_model_scale * scale = &robomaster_model_scales[motor->model];

  if (motor->detected_can_bus != ROBOMASTER_CANBUS_UNKNOWN && motor->detected_can_bus != can_bus) {
    k_spin_unlock(&motor->lock, key);
    return;
  } else {
    motor->detected_can_bus = (uint8_t)can_bus;
  }

  /* The same test robomaster_motor_get_feedback() applies, taken before this
   * frame refreshes the timestamp. */
  const struct robomaster_rotor_sample rotor = {
    .orientation = orientation_raw,
    .cycle = now_cycle,
    .continuous = motor->has_last_orientation &&
                  ((config->feedback_timeout_ms == 0U) ||
                   ((now_ms - motor->feedback.timestamp_ms) <= config->feedback_timeout_ms)),
  };
  const robomaster_rotor_callback_t rotor_callback = motor->rotor_callback;
  void * const rotor_user_data = motor->rotor_user_data;

  if (motor->has_last_orientation) {
    int32_t delta = (int32_t)orientation_raw - (int32_t)motor->last_orientation_raw;
    if (delta > ROBOMASTER_ENCODER_HALF_WRAP) {
      delta -= ROBOMASTER_ENCODER_WRAP;
    } else if (delta < -ROBOMASTER_ENCODER_HALF_WRAP) {
      delta += ROBOMASTER_ENCODER_WRAP;
    }
    motor->feedback.position += delta;
  } else {
    motor->feedback.position = orientation_raw;
    motor->has_last_orientation = true;
  }

  motor->last_orientation_raw = orientation_raw;
  motor->feedback.valid_mask = MOTOR_FEEDBACK_CURRENT | MOTOR_FEEDBACK_VELOCITY |
                               MOTOR_FEEDBACK_POSITION | MOTOR_FEEDBACK_ORIENTATION;
  motor->feedback.current = (float)current / scale->codes_per_amp;
  motor->feedback.velocity = (float)velocity * ROBOMASTER_RAD_S_PER_RPM;
  motor->feedback.orientation = orientation_raw;
  if (scale->reports_temperature) {
    motor->feedback.valid_mask |= MOTOR_FEEDBACK_TEMPERATURE;
    motor->feedback.temperature = (float)temperature;
  }
  motor->feedback.online = true;
  motor->feedback.stale = false;
  motor->feedback.timestamp_ms = now_ms;
  k_spin_unlock(&motor->lock, key);

  /* Outside the lock, so the listener can read this motor's feedback. */
  if (rotor_callback != NULL) {
    rotor_callback(motor_dev, &rotor, rotor_user_data);
  }
}

int robomaster_motor_set_rotor_callback(
  const struct device * motor, robomaster_rotor_callback_t callback, void * user_data)
{
  struct robomaster_motor_data * data;
  k_spinlock_key_t key;
  int ret = 0;

  if ((motor == NULL) || (motor->api != &robomaster_motor_api)) {
    return -EINVAL;
  }

  data = motor->data;
  key = k_spin_lock(&data->lock);

  if ((callback != NULL) && (data->rotor_callback != NULL)) {
    ret = -EBUSY;
  } else {
    data->rotor_callback = callback;
    data->rotor_user_data = user_data;
  }

  k_spin_unlock(&data->lock, key);

  return ret;
}

static int robomaster_transport_init(const struct device * dev)
{
  const struct robomaster_transport_config * config = dev->config;
  struct robomaster_transport_data * data = dev->data;
  const struct can_filter filter = {
    .id = ROBOMASTER_RX_ID_BASE,
    .mask = ROBOMASTER_RX_FILTER_MASK,
    .flags = 0U,
  };

  if (config->can_count > ROBOMASTER_MAX_CANS) {
    LOG_ERR("Too many CAN devices (%u)", (unsigned int)config->can_count);
    return -EINVAL;
  }

  data->dev = dev;
  k_work_init(&data->tx_work, robomaster_transport_tx_work_handler);
  k_timer_init(&data->tx_timer, robomaster_transport_tx_timer_handler, NULL);
  k_timer_user_data_set(&data->tx_timer, data);

  for (size_t i = 0; i < config->can_count; ++i) {
    if (!device_is_ready(config->can_devs[i])) {
      LOG_ERR("CAN bus %u not ready", (unsigned int)i);
      return -ENODEV;
    }

    int filter_id =
      can_add_rx_filter(config->can_devs[i], robomaster_rx_callback, (void *)dev, &filter);
    if (filter_id < 0) {
      LOG_ERR("Failed to add RX filter on CAN bus %u (%d)", (unsigned int)i, filter_id);
      return filter_id;
    }

    /*
     * A bus whose transceiver has no power holds RX dominant, and a controller
     * then never leaves initialisation mode. That is the normal state of a
     * board powered from the debug probe alone, so it must not be fatal. Keep
     * the other buses and the motor devices usable and retry the start from
     * the transmit work, so the bus comes up whenever the motor supply does.
     */
    int ret = can_start(config->can_devs[i]);
    if ((ret < 0) && (ret != -EALREADY)) {
      LOG_WRN("CAN bus %u not startable yet (%d), retrying", (unsigned int)i, ret);
      continue;
    }

    data->started[i] = true;
  }

  data->last_start_retry = k_uptime_get();
  k_timer_start(&data->tx_timer, K_MSEC(1), K_MSEC(1));

  return 0;
}

static int robomaster_transport_register_motor(
  const struct device * transport_dev, const struct device * motor_dev, uint8_t motor_id)
{
  struct robomaster_transport_data * transport = transport_dev->data;
  k_spinlock_key_t key;

  if ((motor_id < 1U) || (motor_id > ROBOMASTER_MAX_MOTORS)) {
    return -EINVAL;
  }

  key = k_spin_lock(&transport->lock);
  if (transport->motors[motor_id - 1U] != NULL) {
    k_spin_unlock(&transport->lock, key);
    return -EALREADY;
  }
  struct robomaster_motor_data * motor_data = motor_dev->data;
  const struct robomaster_motor_config * motor_config = motor_dev->config;

  memset(motor_data, 0, sizeof(struct robomaster_motor_data));
  motor_data->detected_can_bus = ROBOMASTER_CANBUS_UNKNOWN;
  motor_data->model = motor_config->initial_model;
  transport->motors[motor_id - 1U] = motor_dev;
  k_spin_unlock(&transport->lock, key);

  return 0;
}

static int robomaster_motor_enable(const struct device * dev)
{
  struct robomaster_motor_data * data = dev->data;
  k_spinlock_key_t key;

  key = k_spin_lock(&data->lock);
  data->enabled = true;
  k_spin_unlock(&data->lock, key);

  return 0;
}

static int robomaster_motor_disable(const struct device * dev)
{
  struct robomaster_motor_data * data = dev->data;
  k_spinlock_key_t key;

  key = k_spin_lock(&data->lock);
  data->enabled = false;
  k_spin_unlock(&data->lock, key);

  return 0;
}

static int robomaster_motor_set_output(
  const struct device * dev, enum motor_output_mode mode, float value)
{
  const struct robomaster_motor_config * config = dev->config;
  struct robomaster_motor_data * data = dev->data;
  k_spinlock_key_t key;

  if (mode != MOTOR_OUTPUT_MODE_CURRENT) {
    return -ENOTSUP;
  }

  if (!isfinite(value)) {
    return -EINVAL;
  }

  key = k_spin_lock(&data->lock);

  /* Converted under the lock, so a model changed meanwhile cannot pair this
   * scale with the other model's range. */
  const struct robomaster_model_scale * scale = &robomaster_model_scales[data->model];
  const float limit =
    MIN(config->max_current_a * scale->codes_per_amp, (float)scale->full_scale_code);

  data->requested_current = (int16_t)lroundf(CLAMP(value * scale->codes_per_amp, -limit, limit));
  k_spin_unlock(&data->lock, key);

  return 0;
}

static int robomaster_motor_get_feedback(const struct device * dev, void * feedback)
{
  const struct robomaster_motor_config * config = dev->config;
  const struct robomaster_transport_config * transport_config = config->transport->config;
  struct robomaster_motor_data * data = dev->data;
  struct motor_feedback * out = feedback;
  k_spinlock_key_t key;
  int ret = 0;

  if (out == NULL) {
    return -EINVAL;
  }

  key = k_spin_lock(&data->lock);
  *out = data->feedback;

  if (!data->feedback.online) {
    ret = -ENODATA;
  } else if (
    (transport_config->feedback_timeout_ms > 0U) &&
    ((k_uptime_get() - data->feedback.timestamp_ms) > transport_config->feedback_timeout_ms)) {
    out->stale = true;
    ret = -EAGAIN;
  }

  k_spin_unlock(&data->lock, key);

  return ret;
}

static int robomaster_motor_get_info(const struct device * dev, struct motor_info * info)
{
  ARG_UNUSED(dev);

  info->output_modes = MOTOR_OUTPUT_MODE_CURRENT;
  info->counts_per_rev = (float)ROBOMASTER_ENCODER_WRAP;
  /* The accumulator is seeded with the rotor angle, so count 0 is the rotor's
   * zero in the turn it powered up in. */
  info->zero_counts = 0.0F;

  return 0;
}

int robomaster_motor_set_model(const struct device * dev, enum robomaster_model model)
{
  if ((dev == NULL) || (dev->api != &robomaster_motor_api)) {
    return -EINVAL;
  }

  if ((model != ROBOMASTER_MODEL_C610) && (model != ROBOMASTER_MODEL_C620)) {
    return -EINVAL;
  }

  struct robomaster_motor_data * data = dev->data;
  k_spinlock_key_t key = k_spin_lock(&data->lock);

  /* A code requested under the old model would mean another current. */
  if (data->model != model) {
    data->requested_current = 0;
  }
  data->model = model;
  k_spin_unlock(&data->lock, key);

  return 0;
}

static int robomaster_motor_init(const struct device * dev)
{
  const struct robomaster_motor_config * config = dev->config;

  if (!device_is_ready(config->transport)) {
    LOG_ERR("Transport not ready for motor %u", config->motor_id);
    return -ENODEV;
  }

  if (config->motor_id < 1U || config->motor_id > ROBOMASTER_MAX_MOTORS) {
    LOG_ERR("Invalid motor ID %u", config->motor_id);
    return -EINVAL;
  }

  return robomaster_transport_register_motor(config->transport, dev, config->motor_id);
}

static const struct motor_driver_api robomaster_motor_api = {
  .enable = robomaster_motor_enable,
  .disable = robomaster_motor_disable,
  .set_output = robomaster_motor_set_output,
  .get_feedback = robomaster_motor_get_feedback,
  .get_info = robomaster_motor_get_info,
};

#define DT_DRV_COMPAT dji_robomaster

#define ROBOMASTER_CAN_DEV_ELEM(idx, inst) DEVICE_DT_GET(DT_INST_PHANDLE_BY_IDX(inst, cans, idx))

#define ROBOMASTER_TRANSPORT_DEFINE(inst)                                                \
  BUILD_ASSERT(                                                                          \
    DT_INST_PROP_LEN(inst, cans) <= ROBOMASTER_MAX_CANS,                                 \
    "Too many CAN devices configured for RoboMaster transport");                         \
  static const struct device * const robomaster_can_devs_##inst[] = {                    \
    LISTIFY(DT_INST_PROP_LEN(inst, cans), ROBOMASTER_CAN_DEV_ELEM, (, ), inst)};         \
  static struct robomaster_transport_data robomaster_transport_data_##inst;              \
  static const struct robomaster_transport_config robomaster_transport_config_##inst = { \
    .can_devs = robomaster_can_devs_##inst,                                              \
    .can_count = DT_INST_PROP_LEN(inst, cans),                                           \
    .feedback_timeout_ms = DT_INST_PROP_OR(inst, feedback_timeout_ms, 100),              \
  };                                                                                     \
  DEVICE_DT_INST_DEFINE(                                                                 \
    inst, robomaster_transport_init, NULL, &robomaster_transport_data_##inst,            \
    &robomaster_transport_config_##inst, POST_KERNEL, CONFIG_MOTOR_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(ROBOMASTER_TRANSPORT_DEFINE)

#undef DT_DRV_COMPAT
#define DT_DRV_COMPAT dji_robomaster_motor

#define ROBOMASTER_MODEL_INIT(inst) DT_INST_ENUM_IDX(inst, model)

#define ROBOMASTER_MAX_CURRENT_INIT(inst)                                                  \
  COND_CODE_1(DT_INST_NODE_HAS_PROP(inst, max_current_ma),                                \
              ((float)DT_INST_PROP(inst, max_current_ma) / 1000.0F), (INFINITY))

#define ROBOMASTER_MOTOR_DEFINE(inst)                                            \
  BUILD_ASSERT(DT_INST_PROP_OR(inst, max_current_ma, 1) > 0,                     \
               "max-current-ma must be positive");                               \
  static struct robomaster_motor_data robomaster_motor_data_##inst;              \
  static const struct robomaster_motor_config robomaster_motor_config_##inst = { \
    .transport = DEVICE_DT_GET(DT_INST_PARENT(inst)),                            \
    .motor_id = DT_INST_REG_ADDR(inst),                                          \
    .initial_model = ROBOMASTER_MODEL_INIT(inst),                                        \
    .max_current_a = ROBOMASTER_MAX_CURRENT_INIT(inst),                          \
  };                                                                             \
  DEVICE_DT_INST_DEFINE(                                                         \
    inst, robomaster_motor_init, NULL, &robomaster_motor_data_##inst,            \
    &robomaster_motor_config_##inst, POST_KERNEL, CONFIG_MOTOR_INIT_PRIORITY,    \
    &robomaster_motor_api);

DT_INST_FOREACH_STATUS_OKAY(ROBOMASTER_MOTOR_DEFINE)
