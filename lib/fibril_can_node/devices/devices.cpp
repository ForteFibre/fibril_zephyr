/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 *
 * The device table: the schema's Devices block type, and the lookup that turns
 * a block type's (kind, ID) reference into a device (doc/adr/0027). The
 * fibril,fcan-devices node lists what the board can reach; the parameters say
 * what is connected there, and are applied to the drivers once, when the
 * connection settles.
 */

#define DT_DRV_COMPAT fibril_fcan_devices

#include <array>
#include <cstdint>

#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#if defined(CONFIG_FIBRIL_CAN_NODE_COMPOSITE_ENCODER)
#include <fibril_can_node/composite_encoder.hpp>
#endif
#include <fibril_can_node/device_table.hpp>
#include <fibril_can_node/func.h>

#if DT_INST_NODE_HAS_PROP(0, robomaster_motors)
#include <drivers/motor/robomaster.h>
#endif
#if DT_INST_NODE_HAS_PROP(0, amt21_bus)
#include <drivers/encoder/amt21.h>
#endif
#if DT_INST_NODE_HAS_PROP(0, actuator_cans)
#include <zephyr/drivers/can.h>
#endif

#include "schema_gen.hpp"

LOG_MODULE_REGISTER(fcan_devices, CONFIG_FIBRIL_CAN_NODE_LOG_LEVEL);

BUILD_ASSERT(
  DT_NUM_INST_STATUS_OKAY(DT_DRV_COMPAT) == 1,
  "exactly one enabled fibril,fcan-devices node; it lists every device the board reaches");

#define DEV_BY_IDX(node_id, prop, idx) DEVICE_DT_GET(DT_PHANDLE_BY_IDX(node_id, prop, idx)),

/* Each list ends in a nullptr, so a board without the property still gets an
 * array; the count leaves it out. */
#define DEV_LIST(prop)                                                                    \
  COND_CODE_1(                                                                            \
    DT_INST_NODE_HAS_PROP(0, prop), (DT_INST_FOREACH_PROP_ELEM(0, prop, DEV_BY_IDX)), ()) \
  nullptr

static const struct device * const rm_motors[] = {DEV_LIST(robomaster_motors)};
static const struct device * const rm_encoders[] = {DEV_LIST(robomaster_encoders)};
static const struct device * const qdec_ports[] = {DEV_LIST(qdec_ports)};
static const struct device * const actuator_cans[] = {DEV_LIST(actuator_cans)};

static constexpr uint8_t rm_count = ARRAY_SIZE(rm_motors) - 1U;
static constexpr uint8_t qdec_count = ARRAY_SIZE(qdec_ports) - 1U;

BUILD_ASSERT(
  ARRAY_SIZE(rm_encoders) == 1U || ARRAY_SIZE(rm_encoders) == ARRAY_SIZE(rm_motors),
  "fibril,fcan-devices: robomaster-encoders must follow robomaster-motors entry for entry");

/* robomaster/motor values. Never renumbered nor reused. */
enum rm_motor_name : uint8_t {
  RM_NONE = 0,
  RM_M3508 = 1,
  RM_M2006 = 2,
};

/* The current a duty of 1.0 commands: what CanMotorMbed's raw 10000 meant on
 * each ESC, so the gains tuned there carry over (doc/adr/0027). */
static constexpr float m3508_duty_full_scale_a = 10000.0F * 20.0F / 16384.0F;
static constexpr float m2006_duty_full_scale_a = 10.0F;

using rm_names = std::array<uint8_t, 8>;
using amt_addresses = std::array<uint8_t, 8>;
using amt_resolutions = std::array<uint8_t, 8>;
using amt_multiturns = std::array<bool, 8>;

/* The parameters as settle() read them, and what came of each entry. */
static bool settled;
static rm_names rm_seen;
static bool rm_ok[8];
static amt_addresses amt_seen_address;
static amt_resolutions amt_seen_resolution;
static amt_multiturns amt_seen_multiturn;
static amt_multiturns amt_seen_centered;
static const struct device * amt_dev[8];

static void settle_robomaster(void)
{
  for (uint8_t i = 0; i < rm_seen.size(); i++) {
    const uint8_t name = rm_seen[i];

    if (name == RM_NONE) {
      continue;
    }
    if ((name != RM_M3508) && (name != RM_M2006)) {
      LOG_ERR("robomaster/motor[%u]: no motor numbered %u", i, name);
      continue;
    }
    if (i >= rm_count) {
      LOG_ERR("robomaster/motor[%u]: the board reaches no ESC ID %u", i, i + 1U);
      continue;
    }

#if DT_INST_NODE_HAS_PROP(0, robomaster_motors)
    const int ret = robomaster_motor_set_model(
      rm_motors[i], (name == RM_M2006) ? ROBOMASTER_MODEL_C610 : ROBOMASTER_MODEL_C620);

    if (ret != 0) {
      LOG_ERR("robomaster/motor[%u]: setting the model failed (%d)", i, ret);
      continue;
    }
#endif
    rm_ok[i] = true;
  }
}

static void settle_amt21(void)
{
#if DT_INST_NODE_HAS_PROP(0, amt21_bus)
  const struct device * bus = DEVICE_DT_GET(DT_INST_PHANDLE(0, amt21_bus));
  uint8_t slot = 0;
#endif

  for (uint8_t i = 0; i < amt_seen_address.size(); i++) {
    const uint8_t address = amt_seen_address[i];

    if (address == device_table::none) {
      continue;
    }

#if DT_INST_NODE_HAS_PROP(0, amt21_bus)
    const struct device * dev = amt21_bus_slot(bus, slot);

    if (dev == nullptr) {
      LOG_ERR(
        "amt21/address[%u]: more entries than CONFIG_ENCODER_AMT21_RUNTIME_SLOTS (%u)", i,
        CONFIG_ENCODER_AMT21_RUNTIME_SLOTS);
      continue;
    }

    /* Refuses a bad address or resolution, centered on a multi-turn encoder,
     * and an address already polled. */
    const int ret = amt21_slot_assign(
      dev, address, amt_seen_resolution[i], amt_seen_multiturn[i], amt_seen_centered[i]);

    if (ret != 0) {
      LOG_ERR("amt21/address[%u]: 0x%02x refused (%d)", i, address, ret);
      continue;
    }

    slot++;
    amt_dev[i] = dev;
#else
    LOG_ERR("amt21/address[%u]: the board has no AMT21 bus", i);
#endif
  }
}

namespace device_table
{

/*
 * The actuator controllers' bitrate. Their drivers started them at boot, at
 * the devicetree's, and nothing is on them yet: the actuators are assigned
 * only after this. A controller that refuses the rate keeps the old one.
 */
static void settle_actuator_cans(uint32_t bitrate)
{
  for (uint8_t i = 0; actuator_cans[i] != nullptr; i++) {
#if DT_INST_NODE_HAS_PROP(0, actuator_cans)
    const struct device * dev = actuator_cans[i];
    int ret = can_stop(dev);

    if ((ret != 0) && (ret != -EALREADY)) {
      LOG_ERR("actuator_can/bitrate: %s did not stop (%d)", dev->name, ret);
      continue;
    }

    ret = can_set_bitrate(dev, bitrate);
    if (ret != 0) {
      LOG_ERR("actuator_can/bitrate: %u refused by %s (%d)", bitrate, dev->name, ret);
    }

    ret = can_start(dev);
    if ((ret != 0) && (ret != -EALREADY)) {
      LOG_ERR("actuator_can/bitrate: %s did not restart (%d)", dev->name, ret);
    } else {
      LOG_INF("%s at %u bit/s", dev->name, bitrate);
    }
#else
    ARG_UNUSED(bitrate);
#endif
  }
}

void settle()
{
  if (settled) {
    return;
  }
  settled = true;

  const fcan_gen::devices d(0);

  rm_seen = d.param_robomaster__motor();
  amt_seen_address = d.param_amt21__address();
  amt_seen_resolution = d.param_amt21__resolution();
  amt_seen_multiturn = d.param_amt21__multiturn();
  amt_seen_centered = d.param_amt21__centered();

  /* First, so the actuators the other tables name are spoken to at the
   * rate they listen at. */
  settle_actuator_cans(d.param_actuator_can__bitrate());
  settle_robomaster();
  settle_amt21();

#if defined(CONFIG_FIBRIL_CAN_NODE_COMPOSITE_ENCODER)
  /* Last: they are made of the encoders above. */
  composite_encoder::settle();
#endif
}

struct motor find_motor(uint8_t kind, uint8_t id)
{
  if (kind != MOTOR_ROBOMASTER) {
    LOG_ERR("no motor kind %u", kind);
    return {nullptr, 0.0F};
  }
  if ((id < 1U) || (id > rm_count) || !rm_ok[id - 1U]) {
    LOG_ERR("no RoboMaster motor on ESC ID %u in robomaster/motor", id);
    return {nullptr, 0.0F};
  }

  return {
    rm_motors[id - 1U],
    (rm_seen[id - 1U] == RM_M2006) ? m2006_duty_full_scale_a : m3508_duty_full_scale_a,
  };
}

const struct device * find_encoder(uint8_t kind, uint8_t id)
{
  switch (kind) {
  case ENCODER_ROBOMASTER_ROTOR:
    if ((id < 1U) || (id > rm_count) || (ARRAY_SIZE(rm_encoders) == 1U) || !rm_ok[id - 1U]) {
      LOG_ERR("no RoboMaster rotor on ESC ID %u in robomaster/motor", id);
      return nullptr;
    }
    return rm_encoders[id - 1U];
  case ENCODER_QDEC:
    if (id >= qdec_count) {
      LOG_ERR("the board has no quadrature input %u", id);
      return nullptr;
    }
    return qdec_ports[id];
  case ENCODER_AMT21:
    for (uint8_t i = 0; i < amt_seen_address.size(); i++) {
      if ((amt_seen_address[i] == id) && (amt_dev[i] != nullptr)) {
        return amt_dev[i];
      }
    }
    LOG_ERR("no AMT21 at 0x%02x in amt21/address", id);
    return nullptr;
  case ENCODER_COMPOSITE: {
#if defined(CONFIG_FIBRIL_CAN_NODE_COMPOSITE_ENCODER)
    const struct device * dev = composite_encoder::find(id);

    if (dev != nullptr) {
      return dev;
    }
#endif
    LOG_ERR("no usable composite encoder %u", id);
    return nullptr;
  }
  default:
    LOG_ERR("no encoder kind %u", kind);
    return nullptr;
  }
}

bool motor_unchanged(uint8_t kind, uint8_t id)
{
  if ((kind != MOTOR_ROBOMASTER) || (id < 1U) || (id > rm_seen.size())) {
    return true;
  }

  return fcan_gen::devices(0).param_robomaster__motor()[id - 1U] == rm_seen[id - 1U];
}

bool encoder_unchanged(uint8_t kind, uint8_t id)
{
  if (kind == ENCODER_ROBOMASTER_ROTOR) {
    return motor_unchanged(MOTOR_ROBOMASTER, id);
  }
#if defined(CONFIG_FIBRIL_CAN_NODE_COMPOSITE_ENCODER)
  if (kind == ENCODER_COMPOSITE) {
    return composite_encoder::unchanged(id);
  }
#endif
  if (kind != ENCODER_AMT21) {
    return true;
  }

  const fcan_gen::devices d(0);
  const amt_addresses address = d.param_amt21__address();
  const amt_resolutions resolution = d.param_amt21__resolution();
  const amt_multiturns multiturn = d.param_amt21__multiturn();
  const amt_multiturns centered = d.param_amt21__centered();

  for (uint8_t i = 0; i < address.size(); i++) {
    if (amt_seen_address[i] == id) {
      return (address[i] == id) && (resolution[i] == amt_seen_resolution[i]) &&
             (multiturn[i] == amt_seen_multiturn[i]) && (centered[i] == amt_seen_centered[i]);
    }
  }

  return true;
}

void add_motor_devices(uint8_t kind, uint8_t id, connection_group::device_set & set)
{
  if ((kind == MOTOR_ROBOMASTER) && (id != none)) {
    set.add(connection_group::device_class::ROBOMASTER, id);
  }
}

void add_encoder_devices(uint8_t kind, uint8_t id, connection_group::device_set & set)
{
  using connection_group::device_class;

  if (id == none) {
    return;
  }

  switch (kind) {
  case ENCODER_ROBOMASTER_ROTOR:
    set.add(device_class::ROBOMASTER, id);
    break;
  case ENCODER_QDEC:
    set.add(device_class::QDEC, id);
    break;
  case ENCODER_AMT21:
    set.add(device_class::AMT21, id);
    break;
  case ENCODER_COMPOSITE:
    set.add(device_class::COMPOSITE, id);
#if defined(CONFIG_FIBRIL_CAN_NODE_COMPOSITE_ENCODER)
    composite_encoder::add_input_devices(id, set);
#endif
    break;
  default:
    break;
  }
}

} /* namespace device_table */

static int devices_func_start(void)
{
  fcan_gen::devices::on_configure([](uint8_t, bool *) noexcept { device_table::settle(); });

  /* Called only for a value that differs from the stored one, once the
   * connection has settled: every such change would go unapplied. */
  fcan_gen::devices(0).on_param_set_configured(
    [](fcan_gen::devices::param_id, const uint8_t *, uint8_t) noexcept {
      LOG_WRN("the device table changes only with a restart; PARAM_SET refused");
      return false;
    });

  return 0;
}

FIBRIL_FCAN_FUNC_DEFINE(
  devices, .array = fcan_gen::devices::block_array_index, .count = 1,
  .start = devices_func_start);
