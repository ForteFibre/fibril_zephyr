/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 *
 * The WT901's register file as the driver reads it: one register address
 * written, then a run of int16 registers read back, two bytes each.
 */

#define DT_DRV_COMPAT witmotion_wt901

#include <errno.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/emul.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/i2c_emul.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>

#include "wt901_emul.h"

#define REG_COUNT 0x40

static int16_t regs[REG_COUNT];
static bool failing;
static uint32_t reads;
static K_MUTEX_DEFINE(lock);

void wt901_emul_set(uint8_t reg, int16_t value)
{
	k_mutex_lock(&lock, K_FOREVER);
	regs[reg] = value;
	k_mutex_unlock(&lock);
}

void wt901_emul_clear(void)
{
	k_mutex_lock(&lock, K_FOREVER);
	memset(regs, 0, sizeof(regs));
	failing = false;
	k_mutex_unlock(&lock);
}

void wt901_emul_fail(bool fail)
{
	k_mutex_lock(&lock, K_FOREVER);
	failing = fail;
	k_mutex_unlock(&lock);
}

uint32_t wt901_emul_reads(void)
{
	return reads;
}

static int wt901_emul_transfer(const struct emul *target, struct i2c_msg *msgs, int num_msgs,
			       int addr)
{
	ARG_UNUSED(target);
	ARG_UNUSED(addr);

	if ((num_msgs != 2) || ((msgs[0].flags & I2C_MSG_READ) != 0U) || (msgs[0].len != 1U) ||
	    ((msgs[1].flags & I2C_MSG_READ) == 0U) || ((msgs[1].len % 2U) != 0U)) {
		return -EIO;
	}

	const uint8_t first = msgs[0].buf[0];

	if ((first + msgs[1].len / 2U) > REG_COUNT) {
		return -EIO;
	}

	k_mutex_lock(&lock, K_FOREVER);

	if (failing) {
		k_mutex_unlock(&lock);
		return -EIO;
	}

	for (uint32_t i = 0; i < msgs[1].len / 2U; i++) {
		sys_put_le16((uint16_t)regs[first + i], &msgs[1].buf[2U * i]);
	}
	reads++;

	k_mutex_unlock(&lock);

	return 0;
}

static const struct i2c_emul_api wt901_emul_api = {
	.transfer = wt901_emul_transfer,
};

static int wt901_emul_init(const struct emul *target, const struct device *parent)
{
	ARG_UNUSED(target);
	ARG_UNUSED(parent);

	return 0;
}

#define WT901_EMUL(n) EMUL_DT_INST_DEFINE(n, wt901_emul_init, NULL, NULL, &wt901_emul_api, NULL)

DT_INST_FOREACH_STATUS_OKAY(WT901_EMUL)
