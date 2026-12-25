# Copyright (c) 2021 Nordic Semiconductor ASA
# SPDX-License-Identifier: Apache-2.0

# Out-of-tree drivers for custom classes
add_subdirectory_ifdef(CONFIG_BLINK blink)

# Out-of-tree drivers for existing driver classes
add_subdirectory_ifdef(CONFIG_SENSOR sensor)

# Out-of-tree drivers
add_subdirectory_ifdef(CONFIG_MOTOR motor)
add_subdirectory_ifdef(CONFIG_ENCODER encoder)
add_subdirectory_ifdef(CONFIG_IMU imu)
add_subdirectory_ifdef(CONFIG_LED_TAPE led_tape)
