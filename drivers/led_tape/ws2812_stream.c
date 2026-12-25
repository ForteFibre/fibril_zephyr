/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

#include "ws2812_stream.h"

#include <errno.h>
#include <string.h>

#include <zephyr/sys/util.h>

/* A WS2812 bit is high for one SPI bit (0) or two (1) out of three. */
#define BIT3(n, i) ((((n) >> (i)) & 1U) ? 0x6U : 0x4U)
#define NIBBLE(n) ((BIT3(n, 3) << 9) | (BIT3(n, 2) << 6) | (BIT3(n, 1) << 3) | BIT3(n, 0))

static const uint16_t nibble_bits[16] = {
  NIBBLE(0),  NIBBLE(1),  NIBBLE(2),  NIBBLE(3), NIBBLE(4),  NIBBLE(5),
  NIBBLE(6),  NIBBLE(7),  NIBBLE(8),  NIBBLE(9), NIBBLE(10), NIBBLE(11),
  NIBBLE(12), NIBBLE(13), NIBBLE(14), NIBBLE(15),
};

/* Bit-reversed order spreads the brighter frames evenly over the cycle. */
static const uint8_t reverse4[16] = {0, 8, 4, 12, 2, 10, 6, 14, 1, 9, 5, 13, 3, 11, 7, 15};

static inline uint8_t * encode_byte(uint8_t * out, uint32_t value)
{
  const uint32_t bits = ((uint32_t)nibble_bits[value >> 4] << 12) | nibble_bits[value & 0xFU];

  out[0] = (uint8_t)(bits >> 16);
  out[1] = (uint8_t)(bits >> 8);
  out[2] = (uint8_t)bits;

  return out + 3;
}

/* Split a colour into the LED's step and `bits` bits below it, and round up in
 * as many of the 2^bits frames as the bits below say. With 0 bits this is
 * plain rounding.
 */
static inline uint32_t quantize(uint16_t value, uint8_t bits, uint8_t threshold, bool * varies)
{
  /* 65535 has to land on 255 exactly, hence the + value: x / 65535 is
   * x / 65536 * (1 + 1 / 65536 + ...), and 8.16 has room for the first term.
   */
  const uint32_t x = (uint32_t)value * 255U + (value >> 8);
  const uint32_t below = ((x & 0xFFFFU) + (1U << (15 - bits))) >> (16 - bits);

  if (below > 0U && below < (1U << bits)) {
    *varies = true;
  }

  return (x >> 16) + (below > threshold ? 1U : 0U);
}

void ws2812_stream_init(
  struct ws2812_stream * stream, struct led_tape_rgb16 * pixels, uint16_t capacity,
  uint16_t gap_slots)
{
  memset(pixels, 0, capacity * sizeof(*pixels));
  *stream = (struct ws2812_stream){
    .pixels = pixels,
    .capacity = capacity,
    .gap_slots = gap_slots,
    .length = capacity,
    /* Whatever the LEDs were showing before the board started. */
    .lit_length = capacity,
    .dirty = true,
  };
}

int ws2812_stream_write(
  struct ws2812_stream * stream, size_t first, const struct led_tape_rgb16 * colors, size_t count)
{
  if (first > stream->length || count > stream->length - first) {
    return -EINVAL;
  }

  memcpy(&stream->pixels[first], colors, count * sizeof(*colors));
  stream->dirty = true;

  return 0;
}

int ws2812_stream_set_length(struct ws2812_stream * stream, size_t length)
{
  if (length > stream->capacity) {
    return -EINVAL;
  }

  /* An LED keeps its colour until it is sent another, so the dropped ones go
   * out black once more. Leaving them black also gives added LEDs their start.
   */
  if (length < stream->length) {
    memset(
      &stream->pixels[length], 0, (stream->length - length) * sizeof(stream->pixels[0]));
    stream->lit_length = MAX(stream->lit_length, stream->length);
  }

  stream->length = (uint16_t)length;
  stream->dirty = true;

  return 0;
}

int ws2812_stream_set_dither(struct ws2812_stream * stream, uint8_t bits)
{
  if (bits > LED_TAPE_MAX_DITHER_BITS) {
    return -EINVAL;
  }

  stream->dither_bits = bits;
  stream->dirty = true;

  return 0;
}

bool ws2812_stream_pending(const struct ws2812_stream * stream)
{
  return stream->slot != 0U || stream->dirty || stream->varies;
}

bool ws2812_stream_fill(struct ws2812_stream * stream, uint8_t * out, size_t slots)
{
  const uint8_t bits = stream->dither_bits;
  const uint8_t mask = (uint8_t)((1U << bits) - 1U);
  bool active = false;

  while (slots > 0U) {
    if (stream->slot == 0U) {
      if (!ws2812_stream_pending(stream)) {
        memset(out, 0, slots * WS2812_BYTES_PER_LED);
        break;
      }

      stream->dirty = false;
      stream->varies = false;
      stream->frame_length = MAX(stream->length, stream->lit_length);
      stream->lit_length = stream->length;
      stream->frame++;
    }

    active = true;

    if (stream->slot < stream->gap_slots) {
      const size_t n = MIN(slots, (size_t)(stream->gap_slots - stream->slot));

      memset(out, 0, n * WS2812_BYTES_PER_LED);
      out += n * WS2812_BYTES_PER_LED;
      stream->slot += n;
      slots -= n;
    } else {
      const size_t first = stream->slot - stream->gap_slots;
      const size_t n = MIN(slots, stream->frame_length - first);
      bool varies = false;

      for (size_t i = first; i < first + n; i++) {
        const struct led_tape_rgb16 c = stream->pixels[i];
        /* Neighbouring LEDs alternate in different frames. */
        const uint8_t t = reverse4[(stream->frame + i * 5U) & mask] >> (4 - bits);

        out = encode_byte(out, quantize(c.g, bits, t, &varies));
        out = encode_byte(out, quantize(c.r, bits, t, &varies));
        out = encode_byte(out, quantize(c.b, bits, t, &varies));
      }

      stream->varies = stream->varies || varies;
      stream->slot += n;
      slots -= n;
    }

    if (stream->slot >= stream->gap_slots + stream->frame_length) {
      stream->slot = 0U;
    }
  }

  return active;
}
