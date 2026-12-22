# Copyright (c) 2026
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(encoder_vernier)

target_sources(app PRIVATE src/main.c src/math.c src/fake_encoder.c)
# vernier_math.h is internal to the drivers.
target_include_directories(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../../../../drivers/encoder)
