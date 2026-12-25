# Copyright (c) 2026
# SPDX-License-Identifier: Apache-2.0

zephyr_library()

zephyr_library_sources(ws2812_stream.c)
zephyr_library_sources_ifdef(CONFIG_LED_TAPE_WS2812_STM32 ws2812_stm32_spi.c)
