/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

#include <limits>

#include <zephyr/ztest.h>

#include <led_scene/led_scene.hpp>

using namespace led_scene;
using fibril::led::Effect;
using fibril::led::Param;
using std::chrono::milliseconds;

namespace
{

constexpr size_t zones = 2;
constexpr size_t overlays = 2;
constexpr size_t tape_length = 40;

class tapes : public canvas
{
public:
  void write(
    uint8_t tape, size_t first, const fibril::color::LinearRgb * colors, size_t count) override
  {
    zassert_true((tape < 2U) && ((first + count) <= tape_length));
    for (size_t i = 0; i < count; i++) {
      led[tape][first + i] = colors[i];
    }
    writes++;
  }

  bool lit(uint8_t tape, size_t i) const
  {
    const auto & c = led[tape][i];
    return (c.r + c.g + c.b) > 0.001F;
  }

  size_t lit_count() const
  {
    size_t n = 0;
    for (uint8_t t = 0; t < 2U; t++) {
      for (size_t i = 0; i < tape_length; i++) {
        n += lit(t, i) ? 1U : 0U;
      }
    }
    return n;
  }

  fibril::color::LinearRgb led[2][tape_length] = {};
  size_t writes = 0;
};

struct fixture
{
  scene_gate<zones, overlays> gate;
  scene<zones, overlays> leds;
  tapes out;
  milliseconds now{1000};

  verdict send(request req)
  {
    const verdict v = gate.admit(req);
    if (v == verdict::ok) {
      leds.apply(req, now);
    }
    return v;
  }

  void draw(int ms = 0)
  {
    now += milliseconds(ms);
    leds.draw(now, out);
  }
};

request make(uint8_t zone, uint8_t layer, request_mode mode, Effect effect)
{
  request req{};
  req.zone = zone;
  req.layer = layer;
  req.mode = mode;
  req.effect = (uint8_t)effect;
  return req;
}

void add(request & req, Param id, float value)
{
  req.ids[req.count] = (uint16_t)id;
  req.values[req.count] = value;
  req.count++;
}

zone_layout line(uint8_t tape, uint16_t first, uint16_t count, bool reverse = false)
{
  zone_layout l;
  l.segments[0] = {tape, first, count, reverse};
  l.count = 1;
  return l;
}

}  // namespace

ZTEST_SUITE(led_scene, nullptr, nullptr, nullptr, nullptr, nullptr);

ZTEST(led_scene, test_zone_follows_its_segments_across_tapes_and_backwards)
{
  static fixture f;
  zone_layout l;
  l.segments[0] = {0, 30, 10, false};
  l.segments[1] = {1, 5, 20, true};
  l.count = 2;
  f.leds.set_layout(0, l);

  /* The first 20 of 30 LEDs: all of segment 0, then half of segment 1 from
   * its far end. */
  request req = make(0, 0, request_mode::restart, Effect::SOLID);
  add(req, Param::FILL, 20.0F / 30.0F);
  zassert_equal(f.send(req), verdict::ok);
  f.draw();

  for (size_t i = 0; i < tape_length; i++) {
    zassert_equal(f.out.lit(0, i), i >= 30U, "tape 0 led %zu", i);
    zassert_equal(f.out.lit(1, i), (i >= 15U) && (i < 25U), "tape 1 led %zu", i);
  }
}

ZTEST(led_scene, test_replace_restores_defaults_and_update_keeps_them)
{
  static fixture f;
  f.leds.set_layout(0, line(0, 0, 40));

  request req = make(0, 0, request_mode::restart, Effect::SOLID);
  add(req, Param::FILL, 0.5F);
  f.send(req);

  request hue = make(0, 0, request_mode::update, Effect::OFF);
  hue.effect = keep_effect;
  add(hue, Param::HUE, 120.0F);
  f.send(hue);
  f.draw();
  zassert_equal(f.out.lit_count(), 20U);
  zassert_equal(f.leds.effect(0), Effect::SOLID);
  zassert_true(f.out.led[0][0].g > f.out.led[0][0].r);

  f.send(make(0, 0, request_mode::replace, Effect::SOLID));
  f.draw();
  zassert_equal(f.out.lit_count(), 40U);
  zassert_true(f.out.led[0][0].r > f.out.led[0][0].g);
}

ZTEST(led_scene, test_transition_fades_out_and_then_stops_drawing)
{
  static fixture f;
  f.leds.set_layout(0, line(0, 0, 40));
  f.send(make(0, 0, request_mode::restart, Effect::SOLID));
  f.draw();
  const float full = f.out.led[0][0].r;

  request off = make(0, 0, request_mode::replace, Effect::OFF);
  off.transition = 1.0F;
  f.send(off);
  f.draw(500);
  zassert_true((f.out.led[0][0].r > 0.0F) && (f.out.led[0][0].r < full));

  f.draw(600);
  f.draw(20);
  zassert_equal(f.out.lit_count(), 0U);

  const size_t writes = f.out.writes;
  f.draw(20);
  zassert_equal(f.out.writes, writes);
}

ZTEST(led_scene, test_layer_covers_the_layer_below_only_where_it_is_filled)
{
  static fixture f;
  f.leds.set_layout(0, line(0, 0, 40));
  f.send(make(0, 0, request_mode::restart, Effect::SOLID));

  request top = make(0, 1, request_mode::replace, Effect::SOLID);
  add(top, Param::HUE, 240.0F);
  add(top, Param::FILL, 0.5F);
  zassert_equal(f.send(top), verdict::ok);
  f.draw();
  zassert_true(f.out.led[0][0].b > f.out.led[0][0].r);
  zassert_true(f.out.led[0][39].r > f.out.led[0][39].b);
}

ZTEST(led_scene, test_restart_returns_the_zones_overlays_to_the_pool)
{
  static fixture f;
  f.leds.set_layout(0, line(0, 0, 40));
  f.leds.set_layout(1, line(1, 0, 40));
  zassert_equal(f.send(make(0, 1, request_mode::replace, Effect::SOLID)), verdict::ok);
  zassert_equal(f.send(make(0, 2, request_mode::replace, Effect::SOLID)), verdict::ok);
  zassert_equal(f.send(make(1, 1, request_mode::replace, Effect::SOLID)), verdict::no_overlay);
  /* A layer that has one keeps it. */
  zassert_equal(f.send(make(0, 2, request_mode::update, Effect::RAINBOW)), verdict::ok);

  zassert_equal(f.send(make(0, 0, request_mode::restart, Effect::OFF)), verdict::ok);
  request top = make(1, 1, request_mode::update, Effect::SOLID);
  zassert_equal(f.send(top), verdict::ok);
  f.draw();
  for (size_t i = 0; i < tape_length; i++) {
    zassert_false(f.out.lit(0, i));
    zassert_true(f.out.lit(1, i));
  }
}

ZTEST(led_scene, test_bad_request_changes_nothing)
{
  static fixture f;
  f.leds.set_layout(0, line(0, 0, 40));
  f.send(make(0, 0, request_mode::restart, Effect::SOLID));

  request bad = make(0, 0, request_mode::replace, Effect::OFF);
  add(bad, Param::BRIGHTNESS, 1.5F);
  zassert_equal(f.send(bad), verdict::bad_value);

  bad = make(0, 0, request_mode::replace, Effect::OFF);
  bad.ids[0] = 0x7777;
  bad.count = 1;
  zassert_equal(f.send(bad), verdict::bad_value);

  bad = make(0, 0, request_mode::replace, Effect::OFF);
  bad.transition = std::numeric_limits<float>::quiet_NaN();
  zassert_equal(f.send(bad), verdict::bad_value);

  bad = make(0, 0, request_mode::replace, Effect::OFF);
  bad.count = max_request_params + 1U;
  zassert_equal(f.send(bad), verdict::bad_value);

  bad = make(0, 0, request_mode::replace, (Effect)7);
  zassert_equal(f.send(bad), verdict::bad_value);

  zassert_equal(f.send(make(0, 1, request_mode::restart, Effect::OFF)), verdict::bad_value);
  zassert_equal(f.send(make(zones, 0, request_mode::replace, Effect::OFF)), verdict::bad_value);

  f.draw();
  zassert_equal(f.out.lit_count(), 40U);
}

ZTEST(led_scene, test_blackout_turns_off_and_asks_for_a_restart)
{
  static fixture f;
  f.leds.set_layout(0, line(0, 0, 40));
  zassert_false(f.leds.synced(0));
  f.send(make(0, 0, request_mode::restart, Effect::RAINBOW));
  f.send(make(0, 1, request_mode::replace, Effect::SOLID));
  f.draw();
  zassert_true(f.leds.synced(0));
  zassert_equal(f.out.lit_count(), 40U);

  f.leds.blackout(f.now);
  f.draw(20);
  zassert_equal(f.out.lit_count(), 0U);
  zassert_false(f.leds.synced(0));
}
