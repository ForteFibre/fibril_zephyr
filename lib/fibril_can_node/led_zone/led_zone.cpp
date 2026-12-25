/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 *
 * Zones of LEDs on the bus. Binds the schema's LedZone block type to
 * led_scene, one instance per zone, and draws them on led_tape's tapes from a
 * thread of its own.
 */

#define DT_DRV_COMPAT fibril_fcan_led_zone

#include <algorithm>
#include <atomic>
#include <chrono>

#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include <fibril_can_node/func.h>
#include <fibril_can_node/led_tape.hpp>
#include <led_scene/led_scene.hpp>

#include "schema_gen.hpp"

LOG_MODULE_REGISTER(fcan_led_zone, CONFIG_FIBRIL_CAN_NODE_LOG_LEVEL);

BUILD_ASSERT(
  DT_NUM_INST_STATUS_OKAY(DT_DRV_COMPAT) == 1, "exactly one enabled fibril,fcan-led-zone node");

static constexpr size_t zone_count = DT_INST_PROP(0, zones);
static constexpr size_t overlay_count = DT_INST_PROP(0, overlays);

BUILD_ASSERT(zone_count <= fcan_gen::ledzone::max_count,
             "more zones than CONFIG_FIBRIL_CAN_NODE_LED_ZONE_MAX");

/* A frame borrows two tables per layer while a cross-fade runs. */
BUILD_ASSERT(FIBRIL_LED_GAMUT_CACHE_SIZE >= 2 * MIN(led_scene::max_layers, overlay_count + 1),
             "the gamut cache is too small for a zone with every overlay");

using set_req = fcan_gen::ledzone::set_req;
using set_resp = fcan_gen::ledzone::set_resp;

/* The response's `result`. */
enum set_result : uint8_t {
  SET_DONE = 0,
  SET_BAD_VALUE = 1,
  SET_NO_OVERLAY = 2,
  SET_BUSY = 3,
};

/* Belongs to the thread that polls the node. */
static led_scene::scene_gate<zone_count, overlay_count> gate;

/* Belongs to the drawing thread. */
static led_scene::scene<zone_count, overlay_count> zones;

K_MSGQ_DEFINE(requests, sizeof(led_scene::request), CONFIG_FIBRIL_CAN_NODE_LED_ZONE_QUEUE, 4);

/* From the parameter handler to the drawing thread. */
static std::atomic<bool> layout_changed{true};

/* From the drawing thread to the tick. */
struct zone_report
{
  std::atomic<bool> synced;
  std::atomic<uint8_t> effect;
};

static struct zone_report reports[zone_count];

static K_THREAD_STACK_DEFINE(draw_stack, CONFIG_FIBRIL_CAN_NODE_LED_ZONE_STACK_SIZE);
static struct k_thread draw_thread;

namespace
{

class tape_canvas : public led_scene::canvas
{
public:
  void write(
    uint8_t tape, size_t first, const fibril::color::LinearRgb * colors, size_t count) override
  {
    led_tapes::write(tape, first, colors, count);
  }
};

}  // namespace

static led_scene::zone_layout read_layout(uint8_t inst)
{
  const fcan_gen::ledzone zone(inst);
  const auto tapes = zone.param_segment__tape();
  const auto firsts = zone.param_segment__first();
  const auto counts = zone.param_segment__count();
  const auto reverses = zone.param_segment__reverse();
  led_scene::zone_layout layout;

  BUILD_ASSERT(led_scene::max_segments == std::tuple_size<decltype(tapes)>::value,
               "type.yaml and led_scene disagree on the segments of a zone");

  layout.ring = zone.param_ring();

  if (counts[0] == 0U) {
    if (inst < led_tapes::count()) {
      layout.segments[0] = {inst, 0, (uint16_t)led_tapes::length(inst), false};
      layout.count = 1;
    }
    return layout;
  }

  for (size_t i = 0; (i < led_scene::max_segments) && (counts[i] != 0U); i++) {
    const size_t length = (tapes[i] < led_tapes::count()) ? led_tapes::length(tapes[i]) : 0U;

    if ((size_t)firsts[i] + counts[i] > length) {
      LOG_WRN(
        "zone %u: segment %u (tape %u, %u+%u) goes past the tape", inst, (unsigned)i, tapes[i],
        firsts[i], counts[i]);
    }
    if (firsts[i] >= length) {
      continue;
    }

    layout.segments[layout.count++] = {
      tapes[i], firsts[i], (uint16_t)std::min<size_t>(counts[i], length - firsts[i]),
      (bool)reverses[i]};
  }

  return layout;
}

static void draw_run(void *, void *, void *)
{
  tape_canvas canvas;
  int64_t next = k_uptime_get();
  int64_t last_running = next;
  bool dark = true;

  for (;;) {
    const auto now = std::chrono::milliseconds(k_uptime_get());
    struct led_scene::request req;

    /* The master is what keeps the zones showing something true. Without it
     * they go dark, and it sends them again. */
    if (fibril_fcan_node_state() == FCAN_STATE_RUNNING) {
      last_running = now.count();
      dark = false;
    } else if (!dark && ((now.count() - last_running) >= CONFIG_FIBRIL_CAN_NODE_LED_ZONE_HOLD_MS)) {
      zones.blackout(now);
      dark = true;
    }

    /* Read both flags: a resize also moves the segments. */
    const bool resized = led_tapes::refresh();

    if (layout_changed.exchange(false) || resized) {
      for (uint8_t i = 0; i < zone_count; i++) {
        zones.set_layout(i, read_layout(i));
      }
      led_tapes::clear();
    }

    while (k_msgq_get(&requests, &req, K_NO_WAIT) == 0) {
      zones.apply(req, now);
    }

    zones.draw(now, canvas);

    for (size_t i = 0; i < zone_count; i++) {
      reports[i].synced = zones.synced(i);
      reports[i].effect = (uint8_t)zones.effect(i);
    }

    next = std::max(next + CONFIG_FIBRIL_CAN_NODE_LED_ZONE_FRAME_MS, k_uptime_get() + 1);
    k_sleep(K_TIMEOUT_ABS_MS(next));
  }
}

static fcan_gen::svc_status set_zone(uint8_t inst, const set_req & req, set_resp & resp)
{
  struct led_scene::request out = {};

  BUILD_ASSERT(sizeof(req.param_ids) == sizeof(out.ids));
  BUILD_ASSERT(sizeof(req.param_values) == sizeof(out.values));

  out.zone = inst;
  out.layer = req.layer;
  out.mode = (led_scene::request_mode)req.mode;
  out.effect = req.effect;
  out.count = req.count;
  out.transition = req.transition;
  std::copy(std::begin(req.param_ids), std::end(req.param_ids), out.ids.begin());
  std::copy(std::begin(req.param_values), std::end(req.param_values), out.values.begin());

  resp.success = false;

  /* Before the gate, which counts an accepted request as carried out. Only
   * this thread puts, so the space cannot go away in between. */
  if (k_msgq_num_free_get(&requests) == 0U) {
    resp.result = SET_BUSY;
    return FCAN_SVC_OK;
  }

  switch (gate.admit(out)) {
    case led_scene::verdict::ok:
      break;
    case led_scene::verdict::no_overlay:
      resp.result = SET_NO_OVERLAY;
      return FCAN_SVC_OK;
    default:
      resp.result = SET_BAD_VALUE;
      return FCAN_SVC_OK;
  }

  (void)k_msgq_put(&requests, &out, K_NO_WAIT);
  resp.success = true;
  resp.result = SET_DONE;

  return FCAN_SVC_OK;
}

static int led_zone_func_start(void)
{
  for (uint8_t i = 0; i < zone_count; i++) {
    fcan_gen::ledzone zone(i);

    zone.on_set([i](const set_req & req, set_resp & resp, fcan_gen::call_handle) noexcept {
      return set_zone(i, req, resp);
    });
    zone.on_params_changed([](uint32_t) noexcept { layout_changed = true; });
  }

  k_tid_t tid = k_thread_create(
    &draw_thread, draw_stack, K_THREAD_STACK_SIZEOF(draw_stack), draw_run, nullptr, nullptr,
    nullptr, CONFIG_FIBRIL_CAN_NODE_LED_ZONE_PRIORITY, 0, K_NO_WAIT);

  (void)k_thread_name_set(tid, "led_draw");

  return 0;
}

static void led_zone_func_tick(void)
{
  /* The topic goes out every 200 ms; this only has to keep it fresh. */
  static uint32_t ticks;

  if ((++ticks % 50U) != 0U) {
    return;
  }

  for (uint8_t i = 0; i < zone_count; i++) {
    if (auto pub = fcan_gen::ledzone(i).publish_state()) {
      pub->synced = reports[i].synced;
      pub->effect = reports[i].effect;
    }
  }
}

FIBRIL_FCAN_FUNC_DEFINE(
  led_zones,
  .array = fcan_gen::ledzone::block_array_index,
  .count = (uint8_t)zone_count,
  .start = led_zone_func_start,
  .tick = led_zone_func_tick);
