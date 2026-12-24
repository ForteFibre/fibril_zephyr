/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Which instances have to stop together because their references reach
 *        the same device (doc/adr/0025-runtime-device-connection.md,
 *        decision 7).
 *
 * Works on references rather than on resolved devices, so an instance whose
 * reference is wrong still stops the ones it shares a device with.
 */

#ifndef FIBRIL_CAN_NODE_CONNECTION_GROUP_HPP_
#define FIBRIL_CAN_NODE_CONNECTION_GROUP_HPP_

#include <array>
#include <cstdint>

/**
 * @addtogroup fibril_can_node
 * @{
 */

namespace connection_group
{

/** What a device's number counts. */
enum class device_class : uint8_t {
  /** A RoboMaster motor and its rotor angle, by ESC ID. */
  ROBOMASTER,
  /** A quadrature input, by port. */
  QDEC,
  /** An AMT21, by node address. */
  AMT21,
  /** A CompositeEncoder instance, by index. */
  COMPOSITE,
};

/** The devices one instance's references reach. */
class device_set
{
public:
  /** Two motors and two composite encoders, as settled and as the parameters
   * say now, each encoder with two inputs under both. */
  static constexpr uint8_t capacity = 12;

  void add(device_class cls, uint8_t id)
  {
    const uint16_t key = (uint16_t)(((uint16_t)cls << 8) | id);

    if (!has(key) && (count_ < capacity)) {
      keys_[count_++] = key;
    }
  }

  bool shares(const device_set & other) const
  {
    for (uint8_t i = 0; i < count_; i++) {
      if (other.has(keys_[i])) {
        return true;
      }
    }

    return false;
  }

private:
  bool has(uint16_t key) const
  {
    for (uint8_t i = 0; i < count_; i++) {
      if (keys_[i] == key) {
        return true;
      }
    }

    return false;
  }

  std::array<uint16_t, capacity> keys_{};
  uint8_t count_ = 0;
};

/**
 * Stop every instance that shares a device with a stopped one, directly or
 * through others.
 *
 * @param sets     The devices of each instance.
 * @param stopped  In: the instances wrong by themselves. Out: with their
 *                 groups.
 * @param count    Instances in both arrays.
 * @param on_stop  Called as on_stop(stopped instance, the one it shares a
 *                 device with) for each instance added.
 */
template <typename F>
void spread(const device_set * sets, bool * stopped, uint8_t count, F && on_stop)
{
  /* Each pass that adds nothing is the last. */
  for (bool added = true; added;) {
    added = false;
    for (uint8_t i = 0; i < count; i++) {
      for (uint8_t j = 0; j < count; j++) {
        if (stopped[i] && !stopped[j] && sets[i].shares(sets[j])) {
          stopped[j] = true;
          added = true;
          on_stop(j, i);
        }
      }
    }
  }
}

} /* namespace connection_group */

/** @} */

#endif /* FIBRIL_CAN_NODE_CONNECTION_GROUP_HPP_ */
