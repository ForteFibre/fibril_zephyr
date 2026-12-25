# Copyright (c) 2026
# SPDX-License-Identifier: Apache-2.0

zephyr_library_sources_ifdef(CONFIG_FIBRIL_CAN_NODE_LED_ZONE led_zone.cpp)

set_property(GLOBAL APPEND PROPERTY fibril_can_node_type_schemas
             "${CMAKE_CURRENT_SOURCE_DIR}/type.yaml")

if(CONFIG_FIBRIL_CAN_NODE_LED_ZONE)
  fibril_can_node_instances(
    TYPE       LedZone
    COMPATIBLE "fibril,fcan-led-zone"
    MAX        ${CONFIG_FIBRIL_CAN_NODE_LED_ZONE_MAX})
endif()
