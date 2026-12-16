/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef WT901_EMUL_H_
#define WT901_EMUL_H_

#include <stdbool.h>
#include <stdint.h>

#define WT901_EMUL_ACCEL_X 0x34
#define WT901_EMUL_GYRO_X 0x37
#define WT901_EMUL_ROLL 0x3D
#define WT901_EMUL_PITCH 0x3E
#define WT901_EMUL_YAW 0x3F

void wt901_emul_set(uint8_t reg, int16_t value);
void wt901_emul_clear(void);
void wt901_emul_fail(bool fail);
uint32_t wt901_emul_reads(void);

#endif /* WT901_EMUL_H_ */
