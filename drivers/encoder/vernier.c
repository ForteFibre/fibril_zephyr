/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 *
 * One gear's absolute position over several revolutions, from two single-turn
 * absolute encoders on pinions with different tooth counts.
 *
 * The inputs already follow their pinions continuously, so the two readings are
 * only needed to say which revolution pinion A is in. That is an integer which
 * never changes while everything works, so a wrong answer is caught by an exact
 * comparison rather than by a limit on the speed.
 *
 * There is no thread or timer: a sample is evaluated when the feedback is read.
 */

#define DT_DRV_COMPAT fibril_vernier_encoder

#include <errno.h>
#include <stdlib.h>

#include <drivers/encoder.h>
#include <drivers/encoder/vernier.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include "encoder_accum.h"
#include "vernier_math.h"

LOG_MODULE_REGISTER(encoder_vernier, CONFIG_ENCODER_LOG_LEVEL);

/** Resolution of the reported position: 65536 counts per gear revolution. */
#define VERNIER_RESOLUTION_BITS 16U

/* Dividing 1/65536 teeth by the gear's tooth count then gives counts. */
BUILD_ASSERT(VERNIER_RESOLUTION_BITS == VERNIER_TOOTH_BITS);

#define VERNIER_INPUT_FIELDS \
  (ENCODER_FEEDBACK_POSITION | ENCODER_FEEDBACK_VELOCITY | ENCODER_FEEDBACK_SINGLE_TURN)

struct vernier_config
{
  const struct device * input_a;
  const struct device * input_b;
  uint32_t teeth_a;
  uint32_t teeth_b;
  uint32_t gear_teeth;
  uint32_t zero_a;
  uint32_t zero_b;
  int32_t max_mismatch;
  uint8_t confirm_samples;
  bool invert;
  /** False only for a run-time slot that vernier_slot_assign() has not filled. */
  bool assigned;
};

struct vernier_data
{
  struct k_spinlock lock;
  struct vernier_geometry geometry;
  uint8_t bits_a;
  uint8_t bits_b;

  struct encoder_feedback feedback;
  struct vernier_diagnostics diagnostics;

  /** Whether origin, and with it the position, means anything. */
  bool established;
  /**
   * What to add to input A's accumulated position so that it counts from the
   * gear's zero, in counts of input A. Compared modulo the unique range.
   */
  int64_t origin;
  /** Origin the latest samples agreed on without matching the current one. */
  int64_t candidate;
  uint8_t candidate_count;
  uint8_t consecutive_rejects;
  /** Position before the offset of encoder_set_position(). */
  int64_t raw_position;
  int64_t bias;

  /** The pair evaluated last, so that reading twice does not count it twice. */
  bool evaluated;
  uint32_t cycle_a;
  uint32_t cycle_b;
  int result;
};

static const struct encoder_driver_api vernier_api;

static int64_t vernier_floor_mod(int64_t value, int64_t modulus)
{
  int64_t remainder = value % modulus;

  return (remainder < 0) ? (remainder + modulus) : remainder;
}

/** @brief Input counts, or counts per second, in 1/65536 gear teeth. */
static int64_t vernier_counts_to_teeth(int64_t counts, uint32_t teeth, uint8_t bits)
{
  return counts * (int64_t)teeth * (int64_t)BIT64(VERNIER_TOOTH_BITS - bits);
}

static int64_t vernier_range_counts(const struct vernier_data * data)
{
  return (int64_t)data->geometry.revolutions_a * (int64_t)BIT64(data->bits_a);
}

/** @brief Give up on the current sample while the last good position stays. */
static int vernier_unavailable(struct vernier_data * data, bool online)
{
  data->feedback.stale = true;
  data->feedback.online = online && data->established;

  if (!data->established) {
    return -ENODATA;
  }

  return data->feedback.online ? -EAGAIN : -EIO;
}

static int vernier_reject(const struct vernier_config * config, struct vernier_data * data)
{
  data->feedback.error_count++;

  if (data->consecutive_rejects < config->confirm_samples) {
    data->consecutive_rejects++;
  }

  return vernier_unavailable(data, data->consecutive_rejects < config->confirm_samples);
}

/**
 * @brief Compare the origin a sample implies with the one in use.
 *
 * @return True when the sample may be used, which includes the sample that
 *         completes a new origin.
 */
static bool vernier_check_origin(
  const struct vernier_config * config, struct vernier_data * data, int64_t origin)
{
  const int64_t range = vernier_range_counts(data);

  if (data->established && (vernier_floor_mod(origin - data->origin, range) == 0)) {
    data->candidate_count = 0U;
    return true;
  }

  if ((data->candidate_count == 0U) ||
      (vernier_floor_mod(origin - data->candidate, range) != 0)) {
    data->candidate = origin;
    data->candidate_count = 0U;
  }

  data->candidate_count++;

  return data->candidate_count >= config->confirm_samples;
}

static int vernier_evaluate(
  const struct vernier_config * config, struct vernier_data * data,
  const struct encoder_feedback * a, const struct encoder_feedback * b)
{
  const int64_t span_a = (int64_t)BIT64(data->bits_a);
  const int64_t span_b = (int64_t)BIT64(data->bits_b);
  const int64_t single_a = vernier_floor_mod((int64_t)a->single_turn - config->zero_a, span_a);
  const int64_t single_b = vernier_floor_mod((int64_t)b->single_turn - config->zero_b, span_b);
  const int64_t speed_a = vernier_counts_to_teeth(a->velocity, config->teeth_a, data->bits_a);
  const int64_t speed_b = vernier_counts_to_teeth(b->velocity, config->teeth_b, data->bits_b);

  /* The inputs are read one after the other. Input B is carried back to the
   * instant of input A with its own velocity, which does not depend on the
   * position computed here, so an error cannot feed itself. */
  const int32_t skew_cycles = (int32_t)(b->sample_cycle - a->sample_cycle);
  const int32_t skew_us = (skew_cycles < 0) ? -(int32_t)k_cyc_to_us_near32(-skew_cycles)
                                            : (int32_t)k_cyc_to_us_near32(skew_cycles);

  struct vernier_solution solution;

  vernier_solve(
    &data->geometry, vernier_counts_to_teeth(single_a, config->teeth_a, data->bits_a),
    vernier_counts_to_teeth(single_b, config->teeth_b, data->bits_b) -
      ((speed_b * skew_us) / (int64_t)USEC_PER_SEC),
    &solution);

  const int32_t millitooth =
    (int32_t)(((int64_t)solution.mismatch * 1000) / VERNIER_TOOTH);

  data->diagnostics.skew_us = skew_us;
  data->diagnostics.mismatch_millitooth = millitooth;
  data->diagnostics.max_mismatch_millitooth =
    MAX(data->diagnostics.max_mismatch_millitooth, (uint32_t)abs(millitooth));

  if (abs(solution.mismatch) > config->max_mismatch) {
    data->diagnostics.mismatch_rejects++;
    data->candidate_count = 0U;
    return vernier_reject(config, data);
  }

  const int64_t absolute = ((int64_t)solution.revolution_a * span_a) + single_a;
  const int64_t origin = absolute - a->position;
  const bool was_established = data->established;

  if (!vernier_check_origin(config, data, origin)) {
    if (!was_established) {
      return vernier_unavailable(data, false);
    }

    data->diagnostics.revolution_rejects++;
    return vernier_reject(config, data);
  }

  if (data->candidate_count > 0U) {
    /* A new origin. The gear is taken to be in the half of the unique range
     * nearest its zero, so that a start just below zero reads as just below
     * zero rather than as the top of the range. */
    const int64_t range = vernier_range_counts(data);

    data->origin = ((2 * absolute) >= range) ? (origin - range) : origin;
    data->candidate_count = 0U;
    data->established = true;
    data->bias = 0;
    data->feedback.position_epoch++;
  }

  data->consecutive_rejects = 0U;

  /* Halving the mismatch puts the result midway between the two pinions. */
  const int64_t teeth =
    vernier_counts_to_teeth(a->position + data->origin, config->teeth_a, data->bits_a) -
    (solution.mismatch / 2);
  const int64_t gear_teeth = (int64_t)config->gear_teeth;
  const int64_t gear_position = (teeth - vernier_floor_mod(teeth, gear_teeth)) / gear_teeth;
  const int64_t speed = (speed_a + speed_b) / (2 * gear_teeth);
  const int64_t sign = config->invert ? -1 : 1;

  data->raw_position = sign * gear_position;

  data->feedback.valid_mask = VERNIER_INPUT_FIELDS;
  data->feedback.position = data->raw_position + data->bias;
  data->feedback.velocity = (int32_t)CLAMP(sign * speed, INT32_MIN, INT32_MAX);
  data->feedback.sample_interval_us = a->sample_interval_us;
  data->feedback.sample_cycle = a->sample_cycle;
  data->feedback.single_turn =
    (uint32_t)(data->raw_position & (int64_t)BIT64_MASK(VERNIER_RESOLUTION_BITS));
  data->feedback.timestamp_ms = MIN(a->timestamp_ms, b->timestamp_ms);
  data->feedback.online = true;
  data->feedback.stale = false;

  return 0;
}

/** @brief Take in the latest pair of readings. The caller holds the lock. */
static int vernier_update(const struct device * dev)
{
  const struct vernier_config * config = dev->config;
  struct vernier_data * data = dev->data;
  struct encoder_feedback a;
  struct encoder_feedback b;

  if (!config->assigned) {
    return vernier_unavailable(data, false);
  }

  const int ret_a = encoder_get_feedback(config->input_a, &a);
  const int ret_b = encoder_get_feedback(config->input_b, &b);

  if ((ret_a != 0) || (ret_b != 0)) {
    /* An old reading next to a fresh one could be carried into another
     * revolution, so nothing is computed until both are fresh. */
    data->evaluated = false;

    return vernier_unavailable(
      data, ((ret_a == 0) || (ret_a == -EAGAIN)) && ((ret_b == 0) || (ret_b == -EAGAIN)));
  }

  if (data->evaluated && (a.sample_cycle == data->cycle_a) && (b.sample_cycle == data->cycle_b)) {
    return data->result;
  }

  data->evaluated = true;
  data->cycle_a = a.sample_cycle;
  data->cycle_b = b.sample_cycle;

  if (((a.valid_mask & b.valid_mask) & VERNIER_INPUT_FIELDS) != VERNIER_INPUT_FIELDS) {
    /* The first reading after a start or a gap has no velocity yet. */
    data->result = vernier_unavailable(data, true);
  } else {
    data->result = vernier_evaluate(config, data, &a, &b);
  }

  return data->result;
}

static int vernier_get_feedback(const struct device * dev, void * feedback)
{
  struct vernier_data * data = dev->data;
  struct encoder_feedback * out = feedback;

  if (out == NULL) {
    return -EINVAL;
  }

  k_spinlock_key_t key = k_spin_lock(&data->lock);
  const int ret = vernier_update(dev);

  *out = data->feedback;

  k_spin_unlock(&data->lock, key);

  return ret;
}

static int vernier_get_resolution(const struct device * dev, uint8_t * resolution)
{
  ARG_UNUSED(dev);

  if (resolution == NULL) {
    return -EINVAL;
  }

  *resolution = VERNIER_RESOLUTION_BITS;

  return 0;
}

static int vernier_set_position(const struct device * dev, int64_t position)
{
  struct vernier_data * data = dev->data;
  int ret = 0;

  if ((position > ENCODER_ACCUM_POSITION_LIMIT) || (position < -ENCODER_ACCUM_POSITION_LIMIT)) {
    return -EINVAL;
  }

  k_spinlock_key_t key = k_spin_lock(&data->lock);

  (void)vernier_update(dev);

  if (!data->feedback.online) {
    ret = -ENODATA;
  } else {
    data->bias = position - data->raw_position;
    data->feedback.position = position;
  }

  k_spin_unlock(&data->lock, key);

  return ret;
}

/** @brief Forget the origin, after which the next samples establish a new one. */
static void vernier_forget(struct vernier_data * data)
{
  k_spinlock_key_t key = k_spin_lock(&data->lock);

  data->established = false;
  data->candidate_count = 0U;
  data->consecutive_rejects = 0U;
  data->evaluated = false;
  data->feedback.valid_mask = 0U;
  data->feedback.online = false;
  data->feedback.stale = true;

  k_spin_unlock(&data->lock, key);
}

static int vernier_set_zero(const struct device * dev)
{
  const struct vernier_config * config = dev->config;
  int ret;

  if (!config->assigned) {
    return -ENODATA;
  }

  if ((config->zero_a != 0U) || (config->zero_b != 0U)) {
    /* The zero the inputs store and the one in the devicetree would add up. */
    return -ENOTSUP;
  }

  ret = encoder_set_zero(config->input_a);
  if (ret == 0) {
    ret = encoder_set_zero(config->input_b);
    /* Input A has moved its zero even when input B refused. */
    vernier_forget(dev->data);
  }

  return ret;
}

static int vernier_reset(const struct device * dev)
{
  const struct vernier_config * config = dev->config;
  int ret;

  if (!config->assigned) {
    return -ENODATA;
  }

  ret = encoder_reset(config->input_a);
  if (ret == 0) {
    ret = encoder_reset(config->input_b);
    vernier_forget(dev->data);
  }

  return ret;
}

static const struct encoder_driver_api vernier_api = {
  .get_feedback = vernier_get_feedback,
  .get_resolution = vernier_get_resolution,
  .set_zero = vernier_set_zero,
  .set_position = vernier_set_position,
  .reset = vernier_reset,
};

static bool vernier_is_encoder(const struct device * dev)
{
  return (dev != NULL) && (dev->api == &vernier_api);
}

int vernier_get_diagnostics(const struct device * dev, struct vernier_diagnostics * diagnostics)
{
  if (!vernier_is_encoder(dev) || (diagnostics == NULL)) {
    return -EINVAL;
  }

  struct vernier_data * data = dev->data;
  k_spinlock_key_t key = k_spin_lock(&data->lock);

  *diagnostics = data->diagnostics;

  k_spin_unlock(&data->lock, key);

  return 0;
}

int vernier_clear_diagnostics(const struct device * dev)
{
  if (!vernier_is_encoder(dev)) {
    return -EINVAL;
  }

  struct vernier_data * data = dev->data;
  k_spinlock_key_t key = k_spin_lock(&data->lock);

  data->diagnostics = (struct vernier_diagnostics){0};

  k_spin_unlock(&data->lock, key);

  return 0;
}

static int vernier_input_init(
  const struct device * dev, const struct device * input, uint32_t zero, uint8_t * bits)
{
  int ret;

  if (!device_is_ready(input)) {
    LOG_ERR("%s: input %s not ready", dev->name, input->name);
    return -ENODEV;
  }

  ret = encoder_get_resolution(input, bits);
  if (ret < 0) {
    LOG_ERR("%s: input %s has no single-turn position (%d)", dev->name, input->name, ret);
    return ret;
  }

  if ((*bits > VERNIER_TOOTH_BITS) || (zero >= BIT64(*bits))) {
    LOG_ERR("%s: input %s: resolution or input-zero-counts out of range", dev->name, input->name);
    return -EINVAL;
  }

  return 0;
}

static int vernier_setup(const struct device * dev, const struct vernier_config * config)
{
  struct vernier_data * data = dev->data;
  int ret;

  ret = vernier_geometry_init(&data->geometry, config->teeth_a, config->teeth_b);
  if (ret < 0) {
    LOG_ERR("%s: pinions of %u and %u teeth cannot form a vernier", dev->name, config->teeth_a,
            config->teeth_b);
    return ret;
  }

  ret = vernier_input_init(dev, config->input_a, config->zero_a, &data->bits_a);
  if (ret < 0) {
    return ret;
  }

  ret = vernier_input_init(dev, config->input_b, config->zero_b, &data->bits_b);
  if (ret < 0) {
    return ret;
  }

  return 0;
}

static int vernier_init(const struct device * dev)
{
  const struct vernier_config * config = dev->config;
  struct vernier_data * data = dev->data;

  data->feedback.stale = true;

  return config->assigned ? vernier_setup(dev, config) : 0;
}

/* -------------------------------------------------------------------------- */
/* Run-time slots                                                             */
/* -------------------------------------------------------------------------- */

#if CONFIG_ENCODER_VERNIER_RUNTIME_SLOTS > 0

/* Unassigned until vernier_slot_assign(), so the configuration is in RAM. */
#define VERNIER_SLOT_DEFINE(idx, _)                                                           \
  static struct vernier_data vernier_slot_data_##idx;                                         \
  static struct vernier_config vernier_slot_config_##idx;                                     \
  DEVICE_DEFINE(                                                                              \
    vernier_slot_##idx, "vernier_slot" #idx, vernier_init, NULL, &vernier_slot_data_##idx,    \
    &vernier_slot_config_##idx, POST_KERNEL, CONFIG_ENCODER_INIT_PRIORITY, &vernier_api);

#define VERNIER_SLOT_REF(idx, _) DEVICE_GET(vernier_slot_##idx)

LISTIFY(CONFIG_ENCODER_VERNIER_RUNTIME_SLOTS, VERNIER_SLOT_DEFINE, ())

static const struct device * const vernier_slots[] = {
  LISTIFY(CONFIG_ENCODER_VERNIER_RUNTIME_SLOTS, VERNIER_SLOT_REF, (, ))};

const struct device * vernier_slot(uint8_t index)
{
  return (index < ARRAY_SIZE(vernier_slots)) ? vernier_slots[index] : NULL;
}

/** @brief The slot's configuration, or NULL when @p dev is not a slot. */
static struct vernier_config * vernier_slot_config_of(const struct device * dev)
{
  for (size_t i = 0; i < ARRAY_SIZE(vernier_slots); i++) {
    if (vernier_slots[i] == dev) {
      /* Only a slot's configuration lives in RAM; a devicetree node's is const. */
      return (struct vernier_config *)dev->config;
    }
  }

  return NULL;
}

int vernier_slot_assign(const struct device * dev, const struct vernier_slot_config * slot_config)
{
  struct vernier_config * slot = vernier_slot_config_of(dev);

  if ((slot == NULL) || (slot_config == NULL)) {
    return -EINVAL;
  }

  if (slot->assigned) {
    return -EALREADY;
  }

  if ((slot_config->inputs[0] == NULL) || (slot_config->inputs[1] == NULL) ||
      (slot_config->inputs[0] == slot_config->inputs[1]) || (slot_config->gear_teeth == 0U) ||
      !IN_RANGE(slot_config->max_mismatch_millitooth, 1, 500) ||
      !IN_RANGE(slot_config->confirm_samples, 1, 100)) {
    return -EINVAL;
  }

  const struct vernier_config config = {
    .input_a = slot_config->inputs[0],
    .input_b = slot_config->inputs[1],
    .teeth_a = slot_config->input_teeth[0],
    .teeth_b = slot_config->input_teeth[1],
    .gear_teeth = slot_config->gear_teeth,
    .zero_a = slot_config->input_zero_counts[0],
    .zero_b = slot_config->input_zero_counts[1],
    .max_mismatch =
      (int32_t)(((int64_t)slot_config->max_mismatch_millitooth * VERNIER_TOOTH) / 1000),
    .confirm_samples = slot_config->confirm_samples,
    .assigned = true,
  };
  /* Nothing evaluates the slot's data until `assigned` is set below. */
  const int ret = vernier_setup(dev, &config);

  if (ret != 0) {
    return ret;
  }

  struct vernier_data * data = dev->data;
  k_spinlock_key_t key = k_spin_lock(&data->lock);

  *slot = config;

  k_spin_unlock(&data->lock, key);

  return 0;
}

#else

const struct device * vernier_slot(uint8_t index)
{
  ARG_UNUSED(index);

  return NULL;
}

int vernier_slot_assign(const struct device * dev, const struct vernier_slot_config * slot_config)
{
  ARG_UNUSED(dev);
  ARG_UNUSED(slot_config);

  return -EINVAL;
}

#endif

#define VERNIER_INIT(inst)                                                                    \
  BUILD_ASSERT(DT_INST_PROP_LEN(inst, inputs) == 2, "a vernier encoder takes two inputs");    \
  BUILD_ASSERT(DT_INST_PROP_LEN(inst, input_teeth) == 2, "input-teeth takes two values");     \
  BUILD_ASSERT(                                                                               \
    DT_INST_PROP_LEN(inst, input_zero_counts) == 2, "input-zero-counts takes two values");    \
  BUILD_ASSERT(                                                                               \
    IN_RANGE(DT_INST_PROP(inst, gear_teeth), 1, UINT16_MAX), "gear-teeth out of range");      \
  BUILD_ASSERT(                                                                               \
    IN_RANGE(DT_INST_PROP(inst, max_mismatch_millitooth), 1, 500),                            \
    "max-mismatch-millitooth out of range");                                                  \
  BUILD_ASSERT(                                                                               \
    IN_RANGE(DT_INST_PROP(inst, confirm_samples), 1, 100), "confirm-samples out of range");   \
                                                                                              \
  static const struct vernier_config vernier_config_##inst = {                                \
    .input_a = DEVICE_DT_GET(DT_INST_PHANDLE_BY_IDX(inst, inputs, 0)),                        \
    .input_b = DEVICE_DT_GET(DT_INST_PHANDLE_BY_IDX(inst, inputs, 1)),                        \
    .teeth_a = DT_INST_PROP_BY_IDX(inst, input_teeth, 0),                                     \
    .teeth_b = DT_INST_PROP_BY_IDX(inst, input_teeth, 1),                                     \
    .gear_teeth = DT_INST_PROP(inst, gear_teeth),                                             \
    .zero_a = DT_INST_PROP_BY_IDX(inst, input_zero_counts, 0),                                \
    .zero_b = DT_INST_PROP_BY_IDX(inst, input_zero_counts, 1),                                \
    .max_mismatch =                                                                           \
      (int32_t)((DT_INST_PROP(inst, max_mismatch_millitooth) * VERNIER_TOOTH) / 1000),        \
    .confirm_samples = DT_INST_PROP(inst, confirm_samples),                                   \
    .invert = DT_INST_PROP(inst, invert_direction),                                           \
    .assigned = true,                                                                         \
  };                                                                                          \
                                                                                              \
  static struct vernier_data vernier_data_##inst;                                             \
                                                                                              \
  DEVICE_DT_INST_DEFINE(                                                                      \
    inst, vernier_init, NULL, &vernier_data_##inst, &vernier_config_##inst, POST_KERNEL,      \
    CONFIG_ENCODER_INIT_PRIORITY, &vernier_api);

DT_INST_FOREACH_STATUS_OKAY(VERNIER_INIT)
