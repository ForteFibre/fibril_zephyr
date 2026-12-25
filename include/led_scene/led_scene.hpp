/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef LED_SCENE_LED_SCENE_HPP_
#define LED_SCENE_LED_SCENE_HPP_

/**
 * @file
 * @brief Zones of LEDs drawn with fibril::led effects, laid over LED tapes.
 *
 * A zone is a run of LEDs an effect sees as one line. It is made of segments,
 * each a stretch of one tape, so a zone may cross tapes and may fold back.
 * Layer 0 of a zone fills it; the layers above are composited over it in
 * order, and draw from a pool the zones share.
 *
 * The work is split over two threads. scene_gate belongs to the one that
 * receives requests: it answers whether a request can be carried out and
 * assigns the overlays. scene belongs to the one that draws, and carries the
 * requests out in the order they were accepted. Neither touches the other's
 * data; a queue of request between them is the whole interface.
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include <fibril/color/types.hpp>
#include <fibril/led/effect.hpp>
#include <fibril/led/params.hpp>

namespace led_scene
{

/** Parameters one request carries. What a 64-byte fibril_can request holds. */
inline constexpr size_t max_request_params = 9;

/** Segments one zone is made of, at most. */
inline constexpr size_t max_segments = 8;

/** Layers of one zone, layer 0 included. */
inline constexpr size_t max_layers = 4;

/** request::effect that leaves the layer's effect as it is. */
inline constexpr uint8_t keep_effect = 0xFF;

/** What happens to the layer before the request's parameters are set. */
enum class request_mode : uint8_t {
  /** Nothing: only the parameters listed change. */
  update = 0,
  /** Every parameter goes back to its default. */
  replace = 1,
  /** As replace, and the zone's other layers are removed. Layer 0 only. */
  restart = 2,
};

struct request
{
  uint8_t zone;
  uint8_t layer;
  request_mode mode;
  /** fibril::led::Effect, or keep_effect. */
  uint8_t effect;
  /** Entries of ids and values in use. */
  uint8_t count;
  /** Pool entry that draws the layer. Set by scene_gate; unused on layer 0. */
  uint8_t overlay;
  /** Cross-fade from the present look, in seconds. 0 switches at once. */
  float transition;
  /** fibril::led::Param */
  std::array<uint16_t, max_request_params> ids;
  std::array<float, max_request_params> values;
};

enum class verdict : uint8_t {
  ok,
  /** A field is outside what the engine takes. Nothing was changed. */
  bad_value,
  /** Every overlay is in use by some zone. */
  no_overlay,
};

/** The receiving side: checks requests and hands out overlays. */
template <size_t Zones, size_t Overlays>
class scene_gate
{
public:
  /**
   * Check @p req and assign its overlay.
   *
   * On ok the request must reach scene::apply(), because the overlays are
   * already accounted for as if it had.
   */
  verdict admit(request & req)
  {
    if (!valid(req)) {
      return verdict::bad_value;
    }

    if (req.mode == request_mode::restart) {
      for (auto & owner : owners_) {
        if ((owner != nobody) && ((owner / max_layers) == req.zone)) {
          owner = nobody;
        }
      }
    }

    if (req.layer == 0U) {
      return verdict::ok;
    }

    const auto key = (uint8_t)(req.zone * max_layers + req.layer);
    auto entry = std::find(owners_.begin(), owners_.end(), key);

    if (entry == owners_.end()) {
      entry = std::find(owners_.begin(), owners_.end(), nobody);
    }
    if (entry == owners_.end()) {
      return verdict::no_overlay;
    }

    *entry = key;
    req.overlay = (uint8_t)(entry - owners_.begin());

    return verdict::ok;
  }

private:
  static constexpr uint8_t nobody = 0xFF;
  static_assert(Zones * max_layers < nobody, "a layer's key does not fit a byte");

  static bool valid(const request & req)
  {
    using fibril::led::EffectEngine;

    if ((req.zone >= Zones) || (req.layer >= max_layers) || (req.count > max_request_params)) {
      return false;
    }
    if (
      (req.mode > request_mode::restart) ||
      ((req.mode == request_mode::restart) && (req.layer != 0U))) {
      return false;
    }
    if (
      (req.effect != keep_effect) &&
      !fibril::led::is_valid_effect((fibril::led::Effect)req.effect)) {
      return false;
    }
    /* Written so that NaN fails. */
    if (!((req.transition >= 0.0F) && (req.transition <= EffectEngine::MAX_TRANSITION))) {
      return false;
    }

    /* The engine's own rules, not a copy of them. */
    fibril::led::EffectParams probe;

    for (size_t i = 0; i < req.count; i++) {
      if (
        probe.set((fibril::led::Param)req.ids[i], req.values[i]) != fibril::led::SetResult::OK) {
        return false;
      }
    }

    return true;
  }

  static constexpr std::array<uint8_t, Overlays> unowned()
  {
    std::array<uint8_t, Overlays> owners{};

    for (auto & owner : owners) {
      owner = nobody;
    }

    return owners;
  }

  /** zone * max_layers + layer of the layer each overlay draws. */
  std::array<uint8_t, Overlays> owners_ = unowned();
};

/** A stretch of one tape. */
struct segment
{
  uint8_t tape;
  uint16_t first;
  uint16_t count;
  /** The zone runs towards the board here. */
  bool reverse;
};

struct zone_layout
{
  std::array<segment, max_segments> segments{};
  uint8_t count = 0;
  /** The zone's two ends are next to each other. */
  bool ring = false;

  size_t size() const
  {
    size_t total = 0;

    for (uint8_t i = 0; i < count; i++) {
      total += segments[i].count;
    }

    return total;
  }
};

/** Where scene draws. Colours are linear sRGB, 0 to 1. */
class canvas
{
public:
  /** Set @p count LEDs of @p tape from @p first, away from the board. */
  virtual void write(
    uint8_t tape, size_t first, const fibril::color::LinearRgb * colors, size_t count) = 0;

protected:
  ~canvas() = default;
};

/** The drawing side. */
template <size_t Zones, size_t Overlays>
class scene
{
public:
  using time = fibril::led::Time;

  /**
   * Give a zone its LEDs. Takes effect at the next draw(); the LEDs the zone
   * had are the caller's to turn off.
   */
  void set_layout(size_t zone, const zone_layout & layout) { zones_[zone].layout = layout; }

  /** Carry out a request scene_gate accepted. */
  void apply(const request & req, time now)
  {
    auto & zone = zones_[req.zone];

    if (req.mode == request_mode::restart) {
      zone.overlays.fill(none);
      zone.synced = true;
    }

    auto & engine = (req.layer == 0U) ? zone.engine : overlays_[req.overlay];

    if ((req.layer != 0U) && (zone.overlays[req.layer - 1U] != req.overlay)) {
      /* Last drew some other layer. */
      engine.reset(now);
      zone.overlays[req.layer - 1U] = req.overlay;
    }

    (void)engine.begin_transition(req.transition, now);

    if (req.mode != request_mode::update) {
      for (const auto & spec : fibril::led::PARAM_SPECS) {
        (void)engine.set_param(spec.id, spec.def, now);
      }
    }
    for (size_t i = 0; i < req.count; i++) {
      (void)engine.set_param((fibril::led::Param)req.ids[i], req.values[i], now);
    }
    if (req.effect != keep_effect) {
      (void)engine.set_effect((fibril::led::Effect)req.effect, now);
    }
  }

  /** Turn every zone off at once and forget what was asked of it. */
  void blackout(time now)
  {
    for (auto & zone : zones_) {
      zone.engine.reset(now);
      zone.overlays.fill(none);
      zone.synced = false;
    }
  }

  /** Whether the zone was restarted since boot or the last blackout. */
  bool synced(size_t zone) const { return zones_[zone].synced; }

  /** Effect of the zone's layer 0. */
  fibril::led::Effect effect(size_t zone) const { return zones_[zone].engine.effect(); }

  /** Draw every zone as of @p now. */
  void draw(time now, canvas & out)
  {
    for (auto & zone : zones_) {
      const fibril::led::Layout layout{zone.layout.size(), zone.layout.ring};
      bool active = advance(zone.engine, now, layout);

      for (const uint8_t overlay : zone.overlays) {
        if (overlay != none) {
          active = advance(overlays_[overlay], now, layout) || active;
        }
      }

      if (active || zone.lit) {
        render(zone, layout, out);
      }
      /* One more frame after the last active one, to leave the LEDs off. */
      zone.lit = active;
    }
  }

private:
  using effect_engine = fibril::led::EffectEngine;

  static constexpr uint8_t none = 0xFF;
  static constexpr size_t drawn_layers = std::min(max_layers, Overlays + 1U);
  /** LEDs drawn at a time. Bounds the stack, not the zone. */
  static constexpr size_t chunk = 16;

  struct zone_state
  {
    effect_engine engine;
    zone_layout layout;
    /** overlays_ index of layers 1 and up. */
    std::array<uint8_t, max_layers - 1U> overlays{none, none, none};
    bool lit = false;
    bool synced = false;
  };

  static bool advance(effect_engine & layer, time now, const fibril::led::Layout & layout)
  {
    layer.update(now, layout);

    return (layer.effect() != fibril::led::Effect::OFF) || layer.in_transition();
  }

  void render(const zone_state & zone, const fibril::led::Layout & layout, canvas & out) const
  {
    std::array<fibril::led::Frame, drawn_layers> frames;
    size_t layers = 1;

    frames[0] = zone.engine.frame(layout);
    for (const uint8_t overlay : zone.overlays) {
      if (overlay != none) {
        frames[layers++] = overlays_[overlay].frame(layout);
      }
    }

    std::array<fibril::color::LinearRgb, chunk> colors;

    for (size_t first = 0; first < layout.size; first += chunk) {
      const size_t count = std::min(chunk, layout.size - first);

      frames[0].render(first, colors.data(), count);
      for (size_t i = 1; i < layers; i++) {
        frames[i].composite(first, colors.data(), count);
      }
      put(zone.layout, first, colors.data(), count, out);
    }
  }

  /** Write LEDs of the zone to the tapes under them. Reorders @p colors. */
  static void put(
    const zone_layout & layout, size_t first, fibril::color::LinearRgb * colors, size_t count,
    canvas & out)
  {
    for (uint8_t i = 0; (i < layout.count) && (count > 0U); i++) {
      const segment & seg = layout.segments[i];

      if (first >= seg.count) {
        first -= seg.count;
        continue;
      }

      const size_t here = std::min<size_t>(count, seg.count - first);

      if (seg.reverse) {
        std::reverse(colors, colors + here);
        out.write(seg.tape, seg.first + seg.count - first - here, colors, here);
      } else {
        out.write(seg.tape, seg.first + first, colors, here);
      }
      colors += here;
      count -= here;
      first = 0;
    }
  }

  std::array<zone_state, Zones> zones_;
  std::array<effect_engine, Overlays> overlays_;
};

}  // namespace led_scene

#endif /* LED_SCENE_LED_SCENE_HPP_ */
