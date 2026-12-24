/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief The device table, for block types that refer to devices by kind
 *        and ID (doc/adr/0027-device-table-and-references.md).
 *
 * Call from the configure handlers only, which run on the thread that drives
 * fcan_poll. The table is not guarded against any other thread.
 */

#ifndef FIBRIL_CAN_NODE_DEVICE_TABLE_HPP_
#define FIBRIL_CAN_NODE_DEVICE_TABLE_HPP_

#include <cstdint>

#include <zephyr/device.h>

#include <fibril_can_node/connection_group.hpp>

/**
 * @addtogroup fibril_can_node
 * @{
 */

namespace device_table
{

/** A reference's kind or ID that names nothing: not connected. */
constexpr uint8_t none = 255;

/** motor/kind values. Never renumbered nor reused. */
enum motor_kind : uint8_t {
  MOTOR_ROBOMASTER = 1,
};

/** encoder/kind values. Never renumbered nor reused. */
enum encoder_kind : uint8_t {
  ENCODER_ROBOMASTER_ROTOR = 1,
  ENCODER_QDEC = 2,
  ENCODER_AMT21 = 3,
  /** A CompositeEncoder instance; the ID is its index. */
  ENCODER_COMPOSITE = 4,
};

/** A motor a reference resolved to. */
struct motor
{
  const struct device * dev;
  /** The current, in A, that a duty of 1.0 commands on it. */
  float duty_full_scale_a;
};

/**
 * Read the Devices parameters and apply them to the drivers, on the first
 * call only; later calls do nothing. Every configure handler that resolves
 * references calls it first, since the order the handlers run in is not
 * fixed.
 */
void settle();

/**
 * The motor (@p kind, @p id) names in the table as applied, or a null dev
 * when it names nothing usable. Logs why.
 */
struct motor find_motor(uint8_t kind, uint8_t id);

/** The encoder (@p kind, @p id) names, as find_motor(). */
const struct device * find_encoder(uint8_t kind, uint8_t id);

/**
 * Whether the parameters still say what was applied for the motor or
 * encoder (@p kind, @p id). False once the master has stored other values
 * for that entry, which take a restart to apply.
 */
bool motor_unchanged(uint8_t kind, uint8_t id);
bool encoder_unchanged(uint8_t kind, uint8_t id);

/**
 * Add the devices the motor or encoder (@p kind, @p id) reaches to @p set,
 * whether or not they are usable. A composite encoder reaches its inputs too,
 * both as applied and as the parameters say now. A reference that names
 * nothing adds nothing.
 */
void add_motor_devices(uint8_t kind, uint8_t id, connection_group::device_set & set);
void add_encoder_devices(uint8_t kind, uint8_t id, connection_group::device_set & set);

} /* namespace device_table */

/** @} */

#endif /* FIBRIL_CAN_NODE_DEVICE_TABLE_HPP_ */
