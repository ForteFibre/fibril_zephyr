# Copyright (c) 2026
# SPDX-License-Identifier: Apache-2.0

zephyr_library()

zephyr_library_sources_ifdef(CONFIG_IMU_R6093U r6093u.c)
zephyr_library_sources_ifdef(CONFIG_IMU_WT901 wt901.c)
