/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT vnd_encoder

#include "fake_encoder.h"

static int fake_get_feedback(const struct device *dev, void *feedback)
{
	struct fake_encoder_data *data = dev->data;

	*(struct encoder_feedback *)feedback = data->feedback;
	return data->result;
}

static int fake_get_resolution(const struct device *dev, uint8_t *resolution)
{
	*resolution = FAKE_ENCODER_BITS;
	return 0;
}

static int fake_set_zero(const struct device *dev)
{
	struct fake_encoder_data *data = dev->data;

	data->set_zero_calls++;
	return 0;
}

static int fake_reset(const struct device *dev)
{
	struct fake_encoder_data *data = dev->data;

	data->reset_calls++;
	return 0;
}

static const struct encoder_driver_api fake_api = {
	.get_feedback = fake_get_feedback,
	.get_resolution = fake_get_resolution,
	.set_zero = fake_set_zero,
	.reset = fake_reset,
};

#define FAKE_ENCODER_DEFINE(inst)                                                                  \
	static struct fake_encoder_data fake_data_##inst;                                          \
	DEVICE_DT_INST_DEFINE(inst, NULL, NULL, &fake_data_##inst, NULL, POST_KERNEL,              \
			      CONFIG_ENCODER_INIT_PRIORITY, &fake_api);

DT_INST_FOREACH_STATUS_OKAY(FAKE_ENCODER_DEFINE)
