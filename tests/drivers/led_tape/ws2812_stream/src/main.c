/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/ztest.h>

#include "ws2812_stream.h"

#define CAPACITY 20
#define GAP 3

static struct ws2812_stream stream;
static struct led_tape_rgb16 pixels[CAPACITY];

struct rgb8
{
  uint8_t r, g, b;
};

/* What an LED would read from its slot; fails on a pattern that is not a bit. */
static struct rgb8 decode(const uint8_t * slot)
{
  uint8_t value[3] = {0};

  for (int i = 0; i < 24; i++) {
    int symbol = 0;

    for (int k = 0; k < 3; k++) {
      const int bit = i * 3 + k;

      symbol = (symbol << 1) | ((slot[bit / 8] >> (7 - bit % 8)) & 1);
    }
    zassert_true(symbol == 4 || symbol == 6, "bit %d is %d", i, symbol);
    value[i / 8] = (uint8_t)((value[i / 8] << 1) | (symbol == 6));
  }

  return (struct rgb8){.r = value[1], .g = value[0], .b = value[2]};
}

static bool is_low(const uint8_t * out, size_t slots)
{
  for (size_t i = 0; i < slots * WS2812_BYTES_PER_LED; i++) {
    if (out[i] != 0U) {
      return false;
    }
  }
  return true;
}

/* Take one whole frame of `leds` LEDs, `piece` slots at a time. */
static void take_frame(struct rgb8 * out, size_t leds, size_t piece)
{
  static uint8_t buf[(GAP + CAPACITY) * WS2812_BYTES_PER_LED];
  const size_t total = GAP + leds;

  for (size_t done = 0; done < total; done += piece) {
    zassert_true(
      ws2812_stream_fill(&stream, &buf[done * WS2812_BYTES_PER_LED], MIN(piece, total - done)));
  }
  zassert_true(is_low(buf, GAP));
  for (size_t i = 0; i < leds; i++) {
    out[i] = decode(&buf[(GAP + i) * WS2812_BYTES_PER_LED]);
  }
}

static void before(void * fixture)
{
  struct rgb8 first[CAPACITY];

  ws2812_stream_init(&stream, pixels, CAPACITY, GAP);
  take_frame(first, CAPACITY, CAPACITY);
}

ZTEST(ws2812_stream, test_first_frame_turns_every_led_off)
{
  struct rgb8 out[CAPACITY];

  ws2812_stream_init(&stream, pixels, CAPACITY, GAP);
  take_frame(out, CAPACITY, CAPACITY);
  for (int i = 0; i < CAPACITY; i++) {
    zassert_equal(out[i].r + out[i].g + out[i].b, 0);
  }
  zassert_false(ws2812_stream_pending(&stream));
}

ZTEST(ws2812_stream, test_every_step_reaches_the_led_unchanged)
{
  for (int v = 0; v < 256; v++) {
    const struct led_tape_rgb16 c = {
      .r = (uint16_t)(v * 257), .g = (uint16_t)((255 - v) * 257), .b = (uint16_t)(v * 257)};
    struct rgb8 out[CAPACITY];

    for (uint8_t bits = 0; bits <= LED_TAPE_MAX_DITHER_BITS; bits++) {
      zassert_ok(ws2812_stream_set_dither(&stream, bits));
      zassert_ok(ws2812_stream_write(&stream, 7, &c, 1));
      take_frame(out, CAPACITY, CAPACITY);
      zassert_equal(out[7].r, v);
      zassert_equal(out[7].g, 255 - v);
      zassert_equal(out[7].b, v);
      zassert_equal(out[6].r + out[8].r, 0);
      zassert_false(ws2812_stream_pending(&stream), "an exact step was dithered");
    }
  }
}

ZTEST(ws2812_stream, test_pieces_of_any_size_make_the_same_frame)
{
  struct led_tape_rgb16 colors[CAPACITY];
  struct rgb8 whole[CAPACITY];
  struct rgb8 split[CAPACITY];

  for (int i = 0; i < CAPACITY; i++) {
    colors[i] = (struct led_tape_rgb16){(uint16_t)(i * 3001), (uint16_t)(i * 777), 65535};
  }
  zassert_ok(ws2812_stream_write(&stream, 0, colors, CAPACITY));
  take_frame(whole, CAPACITY, CAPACITY + GAP);
  for (size_t piece = 1; piece <= CAPACITY; piece++) {
    zassert_ok(ws2812_stream_write(&stream, 0, colors, CAPACITY));
    take_frame(split, CAPACITY, piece);
    zassert_mem_equal(split, whole, sizeof(whole), "piece %zu", piece);
  }
}

ZTEST(ws2812_stream, test_unchanged_colors_are_sent_once)
{
  static uint8_t buf[4 * WS2812_BYTES_PER_LED];
  const struct led_tape_rgb16 c = {65535, 0, 0};
  struct rgb8 out[CAPACITY];

  zassert_ok(ws2812_stream_write(&stream, 0, &c, 1));
  take_frame(out, CAPACITY, 5);
  zassert_false(ws2812_stream_pending(&stream));
  memset(buf, 0xFF, sizeof(buf));
  zassert_false(ws2812_stream_fill(&stream, buf, 4));
  zassert_true(is_low(buf, 4));
}

ZTEST(ws2812_stream, test_write_during_a_frame_sends_another)
{
  static uint8_t buf[(GAP + CAPACITY) * WS2812_BYTES_PER_LED];
  const struct led_tape_rgb16 red = {65535, 0, 0};
  const struct led_tape_rgb16 blue = {0, 0, 65535};
  struct rgb8 out[CAPACITY];

  zassert_ok(ws2812_stream_write(&stream, 0, &red, 1));
  zassert_true(ws2812_stream_fill(&stream, buf, GAP + 5));
  zassert_ok(ws2812_stream_write(&stream, 0, &blue, 1));
  zassert_true(ws2812_stream_fill(&stream, buf, CAPACITY - 5));
  zassert_true(ws2812_stream_pending(&stream));
  take_frame(out, CAPACITY, CAPACITY);
  zassert_equal(out[0].r, 0);
  zassert_equal(out[0].b, 255);
}

ZTEST(ws2812_stream, test_dithering_averages_to_the_color)
{
  /* 10 + n/16 steps, for every n. */
  for (int n = 0; n < 16; n++) {
    for (uint8_t bits = 1; bits <= LED_TAPE_MAX_DITHER_BITS; bits++) {
      const uint16_t value = (uint16_t)(((10 * 16 + n) * 65535 + 2040) / (16 * 255));
      struct led_tape_rgb16 colors[CAPACITY];
      const int frames = 1 << bits;
      int sum[CAPACITY] = {0};

      for (int i = 0; i < CAPACITY; i++) {
        colors[i] = (struct led_tape_rgb16){value, value, value};
      }
      zassert_ok(ws2812_stream_set_dither(&stream, bits));
      for (int f = 0; f < frames; f++) {
        struct rgb8 out[CAPACITY];

        /* An exact step would otherwise be sent only once. */
        zassert_ok(ws2812_stream_write(&stream, 0, colors, CAPACITY));
        take_frame(out, CAPACITY, 6);
        for (int i = 0; i < CAPACITY; i++) {
          zassert_true(out[i].r == 10 || out[i].r == 11);
          sum[i] += out[i].r;
        }
      }
      for (int i = 0; i < CAPACITY; i++) {
        /* Within half of the finest step the bits can show. */
        const int error = sum[i] * 16 - (10 * 16 + n) * frames;

        zassert_true(abs(error) <= 8, "n=%d bits=%d led=%d error=%d", n, bits, i, error);
      }
      /* Leave no alternating colour behind for the next round. */
      memset(colors, 0, sizeof(colors));
      zassert_ok(ws2812_stream_write(&stream, 0, colors, CAPACITY));
    }
  }
}

ZTEST(ws2812_stream, test_dithering_repeats_only_while_a_color_alternates)
{
  const struct led_tape_rgb16 between = {300, 0, 0};
  const struct led_tape_rgb16 off = {0, 0, 0};
  struct rgb8 out[CAPACITY];

  zassert_ok(ws2812_stream_set_dither(&stream, 2));
  zassert_ok(ws2812_stream_write(&stream, 3, &between, 1));
  for (int f = 0; f < 10; f++) {
    take_frame(out, CAPACITY, CAPACITY);
    zassert_true(ws2812_stream_pending(&stream));
  }
  zassert_ok(ws2812_stream_write(&stream, 3, &off, 1));
  take_frame(out, CAPACITY, CAPACITY);
  zassert_false(ws2812_stream_pending(&stream));
}

ZTEST(ws2812_stream, test_shortening_turns_the_dropped_leds_off_once)
{
  struct led_tape_rgb16 colors[CAPACITY];
  struct rgb8 out[CAPACITY];

  memset(colors, 0xFF, sizeof(colors));
  zassert_ok(ws2812_stream_write(&stream, 0, colors, CAPACITY));
  take_frame(out, CAPACITY, CAPACITY);

  zassert_ok(ws2812_stream_set_length(&stream, 5));
  take_frame(out, CAPACITY, CAPACITY);
  zassert_equal(out[4].r, 255);
  for (int i = 5; i < CAPACITY; i++) {
    zassert_equal(out[i].r, 0, "led %d", i);
  }

  zassert_ok(ws2812_stream_write(&stream, 0, colors, 5));
  take_frame(out, 5, 5);
  zassert_false(ws2812_stream_pending(&stream));

  zassert_ok(ws2812_stream_set_length(&stream, CAPACITY));
  take_frame(out, CAPACITY, CAPACITY);
  zassert_equal(out[4].r, 255);
  zassert_equal(out[5].r, 0);
}

ZTEST(ws2812_stream, test_out_of_range_arguments_change_nothing)
{
  const struct led_tape_rgb16 c[2] = {{1, 1, 1}, {1, 1, 1}};

  zassert_ok(ws2812_stream_set_length(&stream, 5));
  zassert_equal(ws2812_stream_write(&stream, 4, c, 2), -EINVAL);
  zassert_equal(ws2812_stream_write(&stream, 6, c, 0), -EINVAL);
  zassert_equal(ws2812_stream_write(&stream, 1, c, SIZE_MAX), -EINVAL);
  zassert_equal(pixels[4].r, 0);
  zassert_equal(ws2812_stream_set_length(&stream, CAPACITY + 1), -EINVAL);
  zassert_equal(stream.length, 5);
  zassert_equal(ws2812_stream_set_dither(&stream, 5), -EINVAL);
}

ZTEST_SUITE(ws2812_stream, NULL, NULL, before, NULL, NULL);
