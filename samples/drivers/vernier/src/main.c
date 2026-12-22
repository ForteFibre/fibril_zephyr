/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Follows one vernier encoder and logs its state twice a second.
 */

#include <inttypes.h>

#include <drivers/encoder.h>
#include <drivers/encoder/vernier.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(vernier_read, LOG_LEVEL_INF);

#define VERNIER_NODE DT_COMPAT_GET_ANY_STATUS_OKAY(fibril_vernier_encoder)

/* The driver evaluates a sample when it is read, so this is also how often the
 * two pinions are compared. */
#define READ_PERIOD    K_MSEC(1)
#define REPORT_SAMPLES 500U

static const struct device *const vernier = DEVICE_DT_GET(VERNIER_NODE);
static const struct device *const pinion_a =
	DEVICE_DT_GET(DT_PHANDLE_BY_IDX(VERNIER_NODE, inputs, 0));
static const struct device *const pinion_b =
	DEVICE_DT_GET(DT_PHANDLE_BY_IDX(VERNIER_NODE, inputs, 1));

/** @brief Gear counts, 65536 per revolution, in thousandths of a degree. */
static int64_t to_millidegrees(int64_t counts)
{
	return (counts * 360000) / 65536;
}

static void report(uint32_t failures)
{
	struct encoder_feedback fb;
	struct encoder_feedback a;
	struct encoder_feedback b;
	struct vernier_diagnostics diagnostics = {0};
	int ret = encoder_get_feedback(vernier, &fb);

	(void)encoder_get_feedback(pinion_a, &a);
	(void)encoder_get_feedback(pinion_b, &b);
	(void)vernier_get_diagnostics(vernier, &diagnostics);

	LOG_INF("ret=%d pos=%" PRId64 " mdeg=%" PRId64 " vel=%d epoch=%u a=%u b=%u "
		"mismatch=%d max=%u skew_us=%d rejects=%u/%u failures=%u errors=%u/%u",
		ret, fb.position, to_millidegrees(fb.position), fb.velocity, fb.position_epoch,
		a.single_turn, b.single_turn, diagnostics.mismatch_millitooth,
		diagnostics.max_mismatch_millitooth, diagnostics.skew_us,
		diagnostics.mismatch_rejects, diagnostics.revolution_rejects, failures,
		a.error_count, b.error_count);
}

int main(void)
{
	uint32_t failures = 0;
	uint32_t samples = 0;

	if (!device_is_ready(vernier)) {
		LOG_ERR("%s is not ready", vernier->name);
		return -ENODEV;
	}

	while (true) {
		struct encoder_feedback fb;

		if (encoder_get_feedback(vernier, &fb) != 0) {
			failures++;
		}

		if (++samples >= REPORT_SAMPLES) {
			samples = 0;
			report(failures);
		}

		k_sleep(READ_PERIOD);
	}

	return 0;
}
