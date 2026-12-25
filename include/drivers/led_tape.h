/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef DRIVERS_LED_TAPE_H_
#define DRIVERS_LED_TAPE_H_

/**
 * @file
 * @brief Addressable LED tape driver class
 * @defgroup led_tape_interface LED tape driver class
 * @ingroup drivers
 * @{
 *
 * Zephyr's own led_strip class carries 8 bits per colour and blocks until the
 * tape has been sent. This class keeps 16 bits, so that dark colours can be
 * dithered over time, and sends in the background.
 */

#include <errno.h>
#include <stddef.h>
#include <stdint.h>

#include <zephyr/device.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Largest value led_tape_set_dither() accepts. */
#define LED_TAPE_MAX_DITHER_BITS 4

/**
 * @brief Colour of one LED.
 *
 * Each field is the LED's PWM duty, 0 for off and 65535 for fully on. That is
 * linear light, not sRGB: the driver applies no gamma.
 */
struct led_tape_rgb16
{
  uint16_t r;
  uint16_t g;
  uint16_t b;
};

/** @cond INTERNAL_HIDDEN */
struct led_tape_driver_api
{
  int (*write)(
    const struct device * dev, size_t first, const struct led_tape_rgb16 * colors, size_t count);
  int (*set_length)(const struct device * dev, size_t length);
  int (*set_dither)(const struct device * dev, uint8_t bits);
  size_t (*get_capacity)(const struct device * dev);
};
/** @endcond */

/**
 * @brief Set the colours of consecutive LEDs.
 *
 * Copies the colours and returns; the tape shows them from the next frame. A
 * frame being sent meanwhile may carry the old colours for some LEDs and the
 * new ones for others.
 *
 * @param dev LED tape device.
 * @param first Index of the first LED, 0 being the one nearest the board.
 * @param colors Colours to copy.
 * @param count Number of LEDs.
 *
 * @retval 0 on success.
 * @retval -EINVAL if the range goes past the length in use.
 */
static inline int led_tape_write(
  const struct device * dev, size_t first, const struct led_tape_rgb16 * colors, size_t count)
{
  const struct led_tape_driver_api * api = (const struct led_tape_driver_api *)dev->api;

  return api->write(dev, first, colors, count);
}

/**
 * @brief Set how many LEDs are in use.
 *
 * LEDs dropped from the end are turned off, and LEDs added start off. Starts
 * at the capacity.
 *
 * @param dev LED tape device.
 * @param length Number of LEDs.
 *
 * @retval 0 on success.
 * @retval -EINVAL if @p length is more than the capacity.
 */
static inline int led_tape_set_length(const struct device * dev, size_t length)
{
  const struct led_tape_driver_api * api = (const struct led_tape_driver_api *)dev->api;

  return api->set_length(dev, length);
}

/**
 * @brief Set how many bits below the LED's own 8 are shown by dithering.
 *
 * The driver then resends the tape continuously for as long as a colour falls
 * between two of the LED's steps, alternating between them over 2^bits frames.
 * More bits give finer steps and a slower, more visible flicker. Starts at 0,
 * which rounds.
 *
 * @param dev LED tape device.
 * @param bits 0 to @ref LED_TAPE_MAX_DITHER_BITS.
 *
 * @retval 0 on success.
 * @retval -EINVAL if @p bits is out of range.
 */
static inline int led_tape_set_dither(const struct device * dev, uint8_t bits)
{
  const struct led_tape_driver_api * api = (const struct led_tape_driver_api *)dev->api;

  return api->set_dither(dev, bits);
}

/** @brief Number of LEDs the driver has memory for. */
static inline size_t led_tape_get_capacity(const struct device * dev)
{
  const struct led_tape_driver_api * api = (const struct led_tape_driver_api *)dev->api;

  return api->get_capacity(dev);
}

#ifdef __cplusplus
}
#endif

/** @} */

#endif /* DRIVERS_LED_TAPE_H_ */
