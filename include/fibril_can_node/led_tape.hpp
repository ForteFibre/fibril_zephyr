/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef FIBRIL_CAN_NODE_LED_TAPE_HPP_
#define FIBRIL_CAN_NODE_LED_TAPE_HPP_

/**
 * @file
 * @brief The tapes behind the schema's LedTape block type, as led_zone draws
 *        on them.
 *
 * Every function here belongs to the thread that draws, because the output
 * settings are read without a lock. Before the node is registered nothing but
 * count() may be called.
 */

#include <cstddef>
#include <cstdint>

#include <fibril/color/types.hpp>

namespace led_tapes
{

/** Tapes the devicetree lists. */
size_t count();

/** LEDs in use on a tape. */
size_t length(uint8_t tape);

/**
 * Take over the parameters changed since the last call.
 *
 * @return true if a length changed, or on the first call. The segments drawn
 *         on the tapes then have to be worked out again.
 */
bool refresh();

/** Turn every LED off. */
void clear();

/**
 * Set LEDs from linear sRGB colours, 0 to 1, after the tape's brightness and
 * colour balance. The range must be within length().
 */
void write(uint8_t tape, size_t first, const fibril::color::LinearRgb * colors, size_t count);

}  // namespace led_tapes

#endif /* FIBRIL_CAN_NODE_LED_TAPE_HPP_ */
