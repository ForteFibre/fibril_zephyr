/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief What the device table asks the CompositeEncoder block type for, so
 *        that a composite encoder is referred to like any other
 *        (doc/adr/0030-composite-encoder-block.md).
 *
 * For device_table only; block types go through device_table::find_encoder().
 * Call from the configure handlers only, as device_table.
 */

#ifndef FIBRIL_CAN_NODE_COMPOSITE_ENCODER_HPP_
#define FIBRIL_CAN_NODE_COMPOSITE_ENCODER_HPP_

#include <cstdint>

#include <zephyr/device.h>

/**
 * @addtogroup fibril_can_node
 * @{
 */

namespace composite_encoder
{

/**
 * Read the CompositeEncoder parameters and build the encoders. Called once, by
 * device_table::settle(), after the encoders they are made of are assigned.
 */
void settle();

/** Instance @p id's encoder, or nullptr when it has none. */
const struct device * find(uint8_t id);

/** Whether the parameters still say what was applied for instance @p id. */
bool unchanged(uint8_t id);

} /* namespace composite_encoder */

/** @} */

#endif /* FIBRIL_CAN_NODE_COMPOSITE_ENCODER_HPP_ */
