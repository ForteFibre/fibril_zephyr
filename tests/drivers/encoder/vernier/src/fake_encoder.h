/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef FAKE_ENCODER_H_
#define FAKE_ENCODER_H_

#include <drivers/encoder.h>

#define FAKE_ENCODER_BITS 14

struct fake_encoder_data {
	struct encoder_feedback feedback;
	/** What encoder_get_feedback() returns. */
	int result;
	int set_zero_calls;
	int reset_calls;
};

#endif
