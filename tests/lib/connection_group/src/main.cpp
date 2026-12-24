/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

#include <fibril_can_node/connection_group.hpp>

using connection_group::device_class;
using connection_group::device_set;

static device_set reaching(device_class cls, uint8_t id)
{
  device_set set;

  set.add(cls, id);
  return set;
}

static device_set reaching(device_class cls, uint8_t id, device_class cls2, uint8_t id2)
{
  device_set set = reaching(cls, id);

  set.add(cls2, id2);
  return set;
}

ZTEST(connection_group, test_same_number_of_another_class_is_not_shared)
{
  zassert_false(reaching(device_class::QDEC, 1).shares(reaching(device_class::ROBOMASTER, 1)));
  zassert_true(reaching(device_class::QDEC, 1).shares(reaching(device_class::QDEC, 1)));
}

ZTEST(connection_group, test_instances_without_devices_share_nothing)
{
  const device_set sets[2];
  bool stopped[2] = {true, false};

  connection_group::spread(sets, stopped, ARRAY_SIZE(sets), [](uint8_t, uint8_t) {});

  zassert_false(stopped[1]);
}

ZTEST(connection_group, test_stop_reaches_the_whole_chain_and_nothing_else)
{
  /* 3 - 1 - 0 are linked in an order one pass over the array cannot follow. */
  const device_set sets[] = {
    reaching(device_class::ROBOMASTER, 1, device_class::AMT21, 16),
    reaching(device_class::AMT21, 16, device_class::AMT21, 20),
    reaching(device_class::ROBOMASTER, 2, device_class::QDEC, 0),
    reaching(device_class::ROBOMASTER, 3, device_class::AMT21, 20),
  };
  bool stopped[ARRAY_SIZE(sets)] = {false, false, false, true};
  uint8_t added = 0;

  connection_group::spread(
    sets, stopped, ARRAY_SIZE(sets), [&added](uint8_t, uint8_t) { added++; });

  zassert_true(stopped[0]);
  zassert_true(stopped[1]);
  zassert_false(stopped[2]);
  zassert_true(stopped[3]);
  zassert_equal(added, 2);
}

ZTEST(connection_group, test_nothing_stops_without_a_wrong_instance)
{
  const device_set sets[] = {
    reaching(device_class::AMT21, 16),
    reaching(device_class::AMT21, 16),
  };
  bool stopped[ARRAY_SIZE(sets)] = {};

  connection_group::spread(sets, stopped, ARRAY_SIZE(sets), [](uint8_t, uint8_t) {});

  zassert_false(stopped[0]);
  zassert_false(stopped[1]);
}

ZTEST_SUITE(connection_group, NULL, NULL, NULL, NULL, NULL);
