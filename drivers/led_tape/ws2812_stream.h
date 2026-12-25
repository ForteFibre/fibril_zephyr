/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef DRIVERS_LED_TAPE_WS2812_STREAM_H_
#define DRIVERS_LED_TAPE_WS2812_STREAM_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <drivers/led_tape.h>

/* One WS2812 bit is three SPI bits, so one 8-bit colour is three SPI bytes. */
#define WS2812_BYTES_PER_LED 9

/**
 * The endless SPI byte stream of one tape, produced a piece at a time so that
 * only the piece being sent needs memory.
 *
 * It counts in slots, one LED or the same length of low level each. A frame is
 * `gap_slots` of low level, which latches the previous frame, then the LEDs.
 * Nothing here locks; the driver does.
 */
struct ws2812_stream
{
  struct led_tape_rgb16 * pixels;
  uint16_t capacity;
  uint16_t gap_slots;
  /* LEDs in use. */
  uint16_t length;
  /* LEDs that may still be lit from the last frame. */
  uint16_t lit_length;
  /* LEDs in the frame being produced. */
  uint16_t frame_length;
  /* Next slot of the frame; 0 between frames. */
  uint16_t slot;
  uint8_t dither_bits;
  uint8_t frame;
  /* A colour changed since the current frame started. */
  bool dirty;
  /* The current frame has a colour that dithering alternates. */
  bool varies;
};

void ws2812_stream_init(
  struct ws2812_stream * stream, struct led_tape_rgb16 * pixels, uint16_t capacity,
  uint16_t gap_slots);

int ws2812_stream_write(
  struct ws2812_stream * stream, size_t first, const struct led_tape_rgb16 * colors, size_t count);

int ws2812_stream_set_length(struct ws2812_stream * stream, size_t length);

int ws2812_stream_set_dither(struct ws2812_stream * stream, uint8_t bits);

/* Whether there is a frame to send or to finish. */
bool ws2812_stream_pending(const struct ws2812_stream * stream);

/**
 * Produce the next `slots` slots, WS2812_BYTES_PER_LED bytes each.
 *
 * Returns false if no frame touched them, in which case they are all low.
 */
bool ws2812_stream_fill(struct ws2812_stream * stream, uint8_t * out, size_t slots);

#endif /* DRIVERS_LED_TAPE_WS2812_STREAM_H_ */
