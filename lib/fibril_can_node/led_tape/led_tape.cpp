/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 *
 * The LED tapes led_zone draws on. Binds the schema's LedTape block type to
 * the devicetree's list, one instance per tape, and applies its parameters.
 */

#define DT_DRV_COMPAT fibril_fcan_led_tape

#include <algorithm>
#include <array>
#include <atomic>

#include <zephyr/devicetree.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include <drivers/led_tape.h>
#include <fibril_can_node/func.h>
#include <fibril_can_node/led_tape.hpp>

#include "schema_gen.hpp"

LOG_MODULE_REGISTER(fcan_led_tape, CONFIG_FIBRIL_CAN_NODE_LOG_LEVEL);

BUILD_ASSERT(
  DT_NUM_INST_STATUS_OKAY(DT_DRV_COMPAT) == 1,
  "exactly one enabled fibril,fcan-led-tape node; put every tape in its tapes");

#define TAPE_DEVICE(node, prop, idx) DEVICE_DT_GET(DT_PHANDLE_BY_IDX(node, prop, idx))

static const struct device * const tapes[] = {
  DT_INST_FOREACH_PROP_ELEM_SEP(0, tapes, TAPE_DEVICE, (, ))};

BUILD_ASSERT(ARRAY_SIZE(tapes) <= fcan_gen::ledtape::max_count,
             "more tapes listed than CONFIG_FIBRIL_CAN_NODE_LED_TAPE_MAX");

/* What refresh() took over last. Only the drawing thread touches these. */
static size_t lengths[ARRAY_SIZE(tapes)];
static fibril::color::LinearRgb gains[ARRAY_SIZE(tapes)];

/* Set by the parameter handler, on the thread that polls the node. */
static std::atomic<bool> params_changed{true};

static uint16_t duty(float light)
{
  /* Comparisons, because fminf and lroundf are calls on a Cortex-M4 and this
   * runs three times per LED. */
  return (uint16_t)(((light < 0.0F) ? 0.0F : ((light > 1.0F) ? 1.0F : light)) * 65535.0F + 0.5F);
}

size_t led_tapes::count()
{
  return ARRAY_SIZE(tapes);
}

size_t led_tapes::length(uint8_t tape)
{
  return lengths[tape];
}

bool led_tapes::refresh()
{
  bool resized = false;

  if (!params_changed.exchange(false)) {
    return false;
  }

  for (uint8_t i = 0; i < (uint8_t)ARRAY_SIZE(tapes); i++) {
    const fcan_gen::ledtape tape(i);
    const size_t capacity = led_tape_get_capacity(tapes[i]);
    size_t length = tape.param_length();

    if (length > capacity) {
      LOG_WRN(
        "tape %u: length %u is more than chain-length %u", i, (unsigned)length,
        (unsigned)capacity);
      length = capacity;
    }
    if (length == 0U) {
      length = capacity;
    }
    if (length != lengths[i]) {
      (void)led_tape_set_length(tapes[i], length);
      lengths[i] = length;
      resized = true;
    }

    const float limit = tape.param_max_brightness();
    const auto gain = tape.param_gain();

    gains[i] = {gain[0] * limit, gain[1] * limit, gain[2] * limit};

    if (led_tape_set_dither(tapes[i], tape.param_dither()) != 0) {
      LOG_WRN("tape %u: dither %u refused", i, tape.param_dither());
    }
  }

  return resized;
}

void led_tapes::clear()
{
  static constexpr std::array<struct led_tape_rgb16, 16> off{};

  for (size_t i = 0; i < ARRAY_SIZE(tapes); i++) {
    for (size_t first = 0; first < lengths[i]; first += off.size()) {
      (void)led_tape_write(tapes[i], first, off.data(), std::min(off.size(), lengths[i] - first));
    }
  }
}

void led_tapes::write(
  uint8_t tape, size_t first, const fibril::color::LinearRgb * colors, size_t count)
{
  const auto & gain = gains[tape];
  std::array<struct led_tape_rgb16, 16> out;

  while (count > 0U) {
    const size_t n = std::min(out.size(), count);

    for (size_t i = 0; i < n; i++) {
      out[i] = {duty(colors[i].r * gain.r), duty(colors[i].g * gain.g), duty(colors[i].b * gain.b)};
    }
    (void)led_tape_write(tapes[tape], first, out.data(), n);

    first += n;
    colors += n;
    count -= n;
  }
}

static int led_tape_func_init(void)
{
  for (const auto * tape : tapes) {
    if (!device_is_ready(tape)) {
      LOG_ERR("%s not ready", tape->name);
      return -ENODEV;
    }
  }

  return 0;
}

static int led_tape_func_start(void)
{
  for (uint8_t i = 0; i < (uint8_t)ARRAY_SIZE(tapes); i++) {
    fcan_gen::ledtape(i).on_params_changed([](uint32_t) noexcept { params_changed = true; });
  }

  return 0;
}

FIBRIL_FCAN_FUNC_DEFINE(
  led_tape_ports,
  .array = fcan_gen::ledtape::block_array_index,
  .count = (uint8_t)ARRAY_SIZE(tapes),
  .init = led_tape_func_init,
  .start = led_tape_func_start);
