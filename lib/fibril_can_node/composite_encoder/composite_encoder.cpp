/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 *
 * Encoders made of two others: the schema's CompositeEncoder block type
 * (doc/adr/0030). The parameters say which encoders and how to combine them,
 * and are applied once, when the connection settles. The result is an encoder
 * class device that device_table hands to the block types that refer to it.
 */

#define DT_DRV_COMPAT fibril_fcan_composite_encoder

#include <array>
#include <cmath>
#include <cstdint>

#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>

#include <drivers/encoder.h>
#include <drivers/encoder/vernier.h>
#include <fibril_can_node/composite_encoder.hpp>
#include <fibril_can_node/device_table.hpp>
#include <fibril_can_node/func.h>

#include "schema_gen.hpp"

LOG_MODULE_REGISTER(fcan_composite_encoder, CONFIG_FIBRIL_CAN_NODE_LOG_LEVEL);

BUILD_ASSERT(
  DT_NUM_INST_STATUS_OKAY(DT_DRV_COMPAT) == 1,
  "exactly one enabled fibril,fcan-composite-encoder node");
BUILD_ASSERT(
  DT_HAS_COMPAT_STATUS_OKAY(fibril_fcan_devices),
  "CompositeEncoder finds its inputs through a fibril,fcan-devices node");

static constexpr uint8_t max_encoders = CONFIG_FIBRIL_CAN_NODE_COMPOSITE_ENCODER_MAX;

BUILD_ASSERT(
  CONFIG_ENCODER_VERNIER_RUNTIME_SLOTS >= max_encoders,
  "CONFIG_ENCODER_VERNIER_RUNTIME_SLOTS must cover every CompositeEncoder instance");

/* kind values. Never renumbered nor reused. */
enum composite_kind : uint8_t {
  KIND_NONE = 1,
  KIND_VERNIER = 2,
  KIND_REDUNDANT = 3,
};

/* Samples in a row that must agree before the position is established, the
 * default of the driver's binding. */
static constexpr uint8_t confirm_samples = 5;

/* The parameters of one instance. */
struct values
{
  uint8_t kind;
  std::array<uint8_t, 2> input_kind;
  std::array<uint8_t, 2> input_id;
  std::array<uint16_t, 2> input_teeth;
  uint16_t gear_teeth;
  std::array<float, 2> input_zero;
  float max_mismatch;

  bool operator==(const values & o) const
  {
    return (kind == o.kind) && (input_kind == o.input_kind) && (input_id == o.input_id) &&
           (input_teeth == o.input_teeth) && (gear_teeth == o.gear_teeth) &&
           (input_zero == o.input_zero) && (max_mismatch == o.max_mismatch);
  }
};

struct encoder_state
{
  /* As settle() read them. */
  struct values seen;
  const struct device * inputs[2];
  /* nullptr when the instance is unused or its parameters are wrong. */
  const struct device * dev;
  /* Counts per revolution of dev, 0 when it has no single-turn position. */
  float counts_per_rev;
  /* Set last, once the fields above are final: the tick reads them. */
  atomic_t connected;
};

static struct encoder_state states[max_encoders];

static struct values read_values(uint8_t inst)
{
  const fcan_gen::compositeencoder e(inst);

  return {
    .kind = e.param_kind(),
    .input_kind = e.param_input__kind(),
    .input_id = e.param_input__id(),
    .input_teeth = e.param_vernier__input_teeth(),
    .gear_teeth = e.param_vernier__gear_teeth(),
    .input_zero = e.param_vernier__input_zero(),
    .max_mismatch = e.param_vernier__max_mismatch(),
  };
}

static float counts_per_rev(const struct device * dev)
{
  uint8_t bits;

  return (encoder_get_resolution(dev, &bits) == 0) ? std::ldexp(1.0F, bits) : 0.0F;
}

static const struct device * find_input(uint8_t inst, uint8_t index)
{
  const struct values & v = states[inst].seen;

  if (v.input_kind[index] == device_table::ENCODER_COMPOSITE) {
    LOG_ERR("composite encoder %u: input %u is a composite encoder itself", inst, index);
    return nullptr;
  }

  /* Logs why when there is none. */
  const struct device * dev =
    device_table::find_encoder(v.input_kind[index], v.input_id[index]);

  if ((dev == nullptr) || !device_is_ready(dev)) {
    LOG_ERR(
      "composite encoder %u: input/kind[%u] %u, input/id[%u] %u unusable", inst, index,
      v.input_kind[index], index, v.input_id[index]);
    return nullptr;
  }

  return dev;
}

static const struct device * make_vernier(uint8_t inst)
{
  const struct encoder_state & s = states[inst];
  struct vernier_slot_config config = {};

  for (uint8_t i = 0; i < 2U; i++) {
    const float span = counts_per_rev(s.inputs[i]);
    const float zero = s.seen.input_zero[i];

    if (span == 0.0F) {
      LOG_ERR("composite encoder %u: input %u has no single-turn position", inst, i);
      return nullptr;
    }
    if (!std::isfinite(zero) || (std::fabs(zero) > 1.0F)) {
      LOG_ERR("composite encoder %u: vernier/input_zero[%u] is not within a revolution", inst, i);
      return nullptr;
    }

    config.inputs[i] = s.inputs[i];
    config.input_teeth[i] = s.seen.input_teeth[i];
    /* A negative zero wraps to the same angle, since span is a power of two. */
    config.input_zero_counts[i] =
      (uint32_t)std::lround(zero * span) & ((uint32_t)span - 1U);
  }

  if (!((s.seen.max_mismatch >= 0.001F) && (s.seen.max_mismatch <= 0.5F))) {
    LOG_ERR("composite encoder %u: vernier/max_mismatch must be 0.001 to 0.5 teeth", inst);
    return nullptr;
  }

  config.gear_teeth = s.seen.gear_teeth;
  config.max_mismatch_millitooth = (uint16_t)std::lround(s.seen.max_mismatch * 1000.0F);
  config.confirm_samples = confirm_samples;

  const struct device * dev = vernier_slot(inst);
  const int ret = vernier_slot_assign(dev, &config);

  if (ret != 0) {
    LOG_ERR(
      "composite encoder %u: a vernier of %u and %u teeth on a gear of %u refused (%d)", inst,
      config.input_teeth[0], config.input_teeth[1], config.gear_teeth, ret);
    return nullptr;
  }

  return dev;
}

static const struct device * make(uint8_t inst)
{
  struct encoder_state & s = states[inst];

  switch (s.seen.kind) {
  case KIND_NONE:
    s.inputs[0] = find_input(inst, 0);
    return s.inputs[0];
  case KIND_VERNIER:
    s.inputs[0] = find_input(inst, 0);
    s.inputs[1] = find_input(inst, 1);
    if ((s.inputs[0] == nullptr) || (s.inputs[1] == nullptr)) {
      return nullptr;
    }
    return make_vernier(inst);
  case KIND_REDUNDANT:
    LOG_ERR("composite encoder %u: kind 3 (redundant) is not implemented", inst);
    return nullptr;
  default:
    LOG_ERR("composite encoder %u: no kind %u", inst, s.seen.kind);
    return nullptr;
  }
}

namespace composite_encoder
{

void settle()
{
  for (uint8_t i = 0; i < max_encoders; i++) {
    struct encoder_state & s = states[i];

    s.seen = read_values(i);
    if (s.seen.kind == device_table::none) {
      continue;
    }

    s.dev = make(i);
    if (s.dev == nullptr) {
      continue;
    }

    s.counts_per_rev = counts_per_rev(s.dev);
    atomic_set(&s.connected, 1);
    LOG_INF("composite encoder %u: kind %u", i, s.seen.kind);
  }
}

const struct device * find(uint8_t id)
{
  return (id < max_encoders) ? states[id].dev : nullptr;
}

bool unchanged(uint8_t id)
{
  if (id >= max_encoders) {
    return true;
  }

  const struct values & v = states[id].seen;

  if (!(read_values(id) == v)) {
    return false;
  }

  for (uint8_t i = 0; i < 2U; i++) {
    if ((states[id].inputs[i] != nullptr) &&
        !device_table::encoder_unchanged(v.input_kind[i], v.input_id[i])) {
      return false;
    }
  }

  return true;
}

static void add_devices(const struct values & v, connection_group::device_set & set)
{
  if (v.kind == device_table::none) {
    return;
  }

  /* Without combining, input 1 is not read. */
  const uint8_t used = (v.kind == KIND_NONE) ? 1U : 2U;

  for (uint8_t i = 0; i < used; i++) {
    /* A composite encoder is refused as an input; following it could loop. */
    if (v.input_kind[i] != device_table::ENCODER_COMPOSITE) {
      device_table::add_encoder_devices(v.input_kind[i], v.input_id[i], set);
    }
  }
}

void add_input_devices(uint8_t id, connection_group::device_set & set)
{
  if (id < max_encoders) {
    add_devices(states[id].seen, set);
    add_devices(read_values(id), set);
  }
}

} /* namespace composite_encoder */

static void publish(uint8_t inst)
{
  const struct encoder_state & s = states[inst];
  struct encoder_feedback fb = {};
  struct vernier_diagnostics diag = {};
  /* First, so that the inputs below are no older than what it was made of. */
  const bool ready = encoder_get_feedback(s.dev, &fb) == 0;

  if (s.seen.kind == KIND_VERNIER) {
    (void)vernier_get_diagnostics(s.dev, &diag);
  }

  auto pub = fcan_gen::compositeencoder(inst).publish_diagnostics();

  if (!pub) {
    return;
  }

  pub->is_ready = ready;
  pub->position =
    (s.counts_per_rev > 0.0F) ? ((float)fb.position / s.counts_per_rev) : std::nanf("");
  pub->mismatch = (float)diag.mismatch_millitooth * 0.001F;
  pub->max_mismatch = (float)diag.max_mismatch_millitooth * 0.001F;
  pub->mismatch_rejects = diag.mismatch_rejects;
  pub->revolution_rejects = diag.revolution_rejects;

  for (uint8_t i = 0; i < 2U; i++) {
    struct encoder_feedback in = {};

    pub->input_online[i] = false;
    pub->input_angle[i] = 0.0F;
    if (s.inputs[i] == nullptr) {
      continue;
    }

    (void)encoder_get_feedback(s.inputs[i], &in);
    pub->input_online[i] = in.online;

    const float span = counts_per_rev(s.inputs[i]);

    if ((span > 0.0F) && ((in.valid_mask & ENCODER_FEEDBACK_SINGLE_TURN) != 0U)) {
      pub->input_angle[i] = (float)in.single_turn / span;
    }
  }
}

static void configure(uint8_t count, bool * enabled)
{
  device_table::settle();

  for (uint8_t i = 0; i < count; i++) {
    const bool connected = atomic_get(&states[i].connected) != 0;

    enabled[i] = connected && composite_encoder::unchanged(i);
    if (connected && !enabled[i]) {
      LOG_WRN("composite encoder %u: parameters changed, disabled until a restart", i);
    }
  }
}

static int composite_encoder_func_start(void)
{
  fcan_gen::compositeencoder::on_configure(
    [](uint8_t count, bool * enabled) noexcept { configure(count, enabled); });

  for (uint8_t i = 0; i < max_encoders; i++) {
    /* Called only for a value that differs from the stored one, once the
     * connection has settled: every such change would go unapplied. */
    fcan_gen::compositeencoder(i).on_param_set_configured(
      [](fcan_gen::compositeencoder::param_id, const uint8_t *, uint8_t) noexcept {
        LOG_WRN("a composite encoder changes only with a restart; PARAM_SET refused");
        return false;
      });
  }

  return 0;
}

static void composite_encoder_func_tick(void)
{
  for (uint8_t i = 0; i < max_encoders; i++) {
    if (atomic_get(&states[i].connected) != 0) {
      publish(i);
    }
  }
}

FIBRIL_FCAN_FUNC_DEFINE(
  composite_encoders,
  .array = fcan_gen::compositeencoder::block_array_index,
  .count = max_encoders,
  .start = composite_encoder_func_start,
  .tick = composite_encoder_func_tick);
