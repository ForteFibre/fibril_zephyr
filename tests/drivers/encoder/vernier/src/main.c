/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 *
 * The driver on top of two encoders whose readings the test computes from the
 * position of a simulated gear.
 */

#include <math.h>
#include <string.h>

#include <drivers/encoder.h>
#include <drivers/encoder/vernier.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#include "fake_encoder.h"

#define PINION_A DEVICE_DT_GET(DT_NODELABEL(pinion_a))
#define PINION_B DEVICE_DT_GET(DT_NODELABEL(pinion_b))
#define VERNIER  DEVICE_DT_GET(DT_NODELABEL(vernier))
#define EVEN     DEVICE_DT_GET(DT_NODELABEL(vernier_even))
#define INVERTED DEVICE_DT_GET(DT_NODELABEL(vernier_inverted))
#define OFFSET   DEVICE_DT_GET(DT_NODELABEL(vernier_offset))

#define INPUT_SPAN      BIT(FAKE_ENCODER_BITS)
#define COUNTS_PER_REV  65536.0
#define CONFIRM_SAMPLES 5
#define SAMPLE_US       1000U
/** One input count is at most 0.0012 teeth, which is 1.5 counts of a 53 tooth gear. */
#define TOLERANCE       3

struct pinion {
	const struct device *dev;
	int teeth;
	/** Position the simulated encoder started counting revolutions from. */
	int64_t start_revolution;
	int64_t zero;
};

static struct pinion sim_a;
static struct pinion sim_b;
static uint32_t now;

static struct fake_encoder_data *fake(const struct pinion *pinion)
{
	return pinion->dev->data;
}

/** Let one pinion see the gear at @p teeth, moving at @p speed teeth/s. */
static void present(struct pinion *pinion, double teeth, double speed, uint32_t cycle)
{
	const int64_t counts =
		llround(teeth / pinion->teeth * INPUT_SPAN) + pinion->zero;
	struct encoder_feedback *fb = &fake(pinion)->feedback;

	fb->single_turn = (uint32_t)(counts & (INPUT_SPAN - 1));
	fb->position = counts - pinion->start_revolution * INPUT_SPAN;
	fb->velocity = (int32_t)lround(speed / pinion->teeth * INPUT_SPAN);
	fb->sample_interval_us = SAMPLE_US;
	fb->sample_cycle = cycle;
	fb->timestamp_ms = k_uptime_get();
	fb->valid_mask = ENCODER_FEEDBACK_POSITION | ENCODER_FEEDBACK_VELOCITY |
			 ENCODER_FEEDBACK_SINGLE_TURN;
	fb->online = true;
	fake(pinion)->result = 0;
}

static void place(double teeth)
{
	now += k_us_to_cyc_ceil32(SAMPLE_US);
	present(&sim_a, teeth, 0, now);
	present(&sim_b, teeth, 0, now);
}

/** Start both encoders as a power cycle at @p teeth would: within one revolution. */
static void power_up(double teeth)
{
	sim_a.start_revolution = (int64_t)floor(teeth / sim_a.teeth);
	sim_b.start_revolution = (int64_t)floor(teeth / sim_b.teeth);
	place(teeth);
}

static void forget(const struct device *dev)
{
	/* The only way to restart a device under test. */
	zassert_ok(encoder_reset(dev));
	zassert_ok(vernier_clear_diagnostics(dev));
}

static int settle(const struct device *dev, double teeth, struct encoder_feedback *fb)
{
	int ret = -ENODATA;

	for (int i = 0; i < CONFIRM_SAMPLES; ++i) {
		place(teeth);
		ret = encoder_get_feedback(dev, fb);
	}

	return ret;
}

static int64_t counts(double teeth, int gear_teeth)
{
	return llround(teeth / gear_teeth * COUNTS_PER_REV);
}

static void use_teeth(int a, int b)
{
	sim_a = (struct pinion){.dev = PINION_A, .teeth = a};
	sim_b = (struct pinion){.dev = PINION_B, .teeth = b};
}

static void before(void *fixture)
{
	ARG_UNUSED(fixture);

	use_teeth(17, 19);
	forget(VERNIER);
	forget(EVEN);
	forget(INVERTED);
	forget(OFFSET);
	fake(&sim_a)->set_zero_calls = 0;
	fake(&sim_b)->set_zero_calls = 0;
	fake(&sim_a)->reset_calls = 0;
	fake(&sim_b)->reset_calls = 0;
}

ZTEST(vernier, test_a_power_cycle_gives_the_same_position_anywhere_in_the_range)
{
	struct encoder_feedback fb;

	for (double teeth = -161.0; teeth < 161.0; teeth += 3.7) {
		forget(VERNIER);
		power_up(teeth);
		zassert_ok(settle(VERNIER, teeth, &fb));
		zassert_within(fb.position, counts(teeth, 53), TOLERANCE);
		zassert_true(fb.online);
		zassert_false(fb.stale);
	}
}

ZTEST(vernier, test_a_pair_with_a_common_factor_works_the_same_way)
{
	struct encoder_feedback fb;

	use_teeth(24, 26);

	for (double teeth = -155.0; teeth < 155.0; teeth += 3.7) {
		forget(EVEN);
		power_up(teeth);
		zassert_ok(settle(EVEN, teeth, &fb));
		zassert_within(fb.position, counts(teeth, 168), TOLERANCE);
	}
}

ZTEST(vernier, test_nothing_is_reported_until_enough_samples_agree)
{
	struct encoder_feedback fb;

	power_up(40.0);

	for (int i = 0; i < CONFIRM_SAMPLES - 1; ++i) {
		place(40.0);
		zassert_equal(encoder_get_feedback(VERNIER, &fb), -ENODATA);
		zassert_equal(fb.valid_mask, 0U);
	}

	place(40.0);
	zassert_ok(encoder_get_feedback(VERNIER, &fb));
}

ZTEST(vernier, test_reading_the_same_sample_again_does_not_count_as_another)
{
	struct encoder_feedback fb;

	power_up(40.0);

	for (int i = 0; i < CONFIRM_SAMPLES * 2; ++i) {
		zassert_equal(encoder_get_feedback(VERNIER, &fb), -ENODATA);
	}
}

ZTEST(vernier, test_the_position_goes_on_beyond_the_unique_range)
{
	struct encoder_feedback fb;
	uint32_t epoch;

	power_up(0.0);
	zassert_ok(settle(VERNIER, 0.0, &fb));
	epoch = fb.position_epoch;

	for (double teeth = 0.0; teeth < 1000.0; teeth += 2.3) {
		place(teeth);
		zassert_ok(encoder_get_feedback(VERNIER, &fb));
		zassert_within(fb.position, counts(teeth, 53), TOLERANCE);
	}

	zassert_equal(fb.position_epoch, epoch);
}

ZTEST(vernier, test_motion_while_nobody_reads_is_not_lost)
{
	struct encoder_feedback fb;

	power_up(0.0);
	zassert_ok(settle(VERNIER, 0.0, &fb));

	place(900.0);
	zassert_ok(encoder_get_feedback(VERNIER, &fb));
	zassert_within(fb.position, counts(900.0, 53), TOLERANCE);
}

ZTEST(vernier, test_the_delay_between_the_two_readings_is_taken_out)
{
	/* 400 rpm of the gear, with input B read 1 ms after input A: 0.35 teeth of
	 * motion, more than the mismatch the driver accepts. */
	const double speed = 400.0 / 60.0 * 53.0;
	struct vernier_diagnostics diagnostics;
	struct encoder_feedback fb;
	double teeth = 0.0;

	power_up(0.0);
	zassert_ok(settle(VERNIER, 0.0, &fb));

	for (int i = 0; i < 500; ++i) {
		teeth += speed * 2e-3;
		now += k_us_to_cyc_ceil32(2000U);
		present(&sim_a, teeth, speed, now);
		present(&sim_b, teeth + speed * 1e-3, speed, now + k_us_to_cyc_ceil32(1000U));

		zassert_ok(encoder_get_feedback(VERNIER, &fb));
		zassert_within(fb.position, counts(teeth, 53), TOLERANCE);
		zassert_equal(fb.sample_cycle, now);
	}

	zassert_within(fb.velocity, counts(speed, 53), 10);
	zassert_ok(vernier_get_diagnostics(VERNIER, &diagnostics));
	zassert_within(diagnostics.skew_us, 1000, 1);
	zassert_true(diagnostics.max_mismatch_millitooth < 10U);
}

ZTEST(vernier, test_input_b_read_before_input_a_is_corrected_too)
{
	const double speed = -353.0;
	struct encoder_feedback fb;

	power_up(20.0);
	zassert_ok(settle(VERNIER, 20.0, &fb));

	now += k_us_to_cyc_ceil32(3000U);
	present(&sim_a, 18.0, speed, now);
	present(&sim_b, 18.0 - speed * 1e-3, speed, now - k_us_to_cyc_ceil32(1000U));
	zassert_ok(encoder_get_feedback(VERNIER, &fb));
	zassert_within(fb.position, counts(18.0, 53), TOLERANCE);
}

ZTEST(vernier, test_backlash_is_split_between_the_two_pinions)
{
	struct encoder_feedback fb;
	struct vernier_diagnostics diagnostics;

	power_up(40.0);
	zassert_ok(settle(VERNIER, 40.0, &fb));

	now += k_us_to_cyc_ceil32(SAMPLE_US);
	present(&sim_a, 40.2, 0, now);
	present(&sim_b, 40.0, 0, now);
	zassert_ok(encoder_get_feedback(VERNIER, &fb));
	zassert_within(fb.position, counts(40.1, 53), TOLERANCE);
	zassert_ok(vernier_get_diagnostics(VERNIER, &diagnostics));
	zassert_within(diagnostics.mismatch_millitooth, 200, 2);
}

ZTEST(vernier, test_a_large_mismatch_is_dropped_then_takes_the_encoder_offline)
{
	struct encoder_feedback fb;
	struct vernier_diagnostics diagnostics;
	int64_t position;
	uint32_t epoch;

	power_up(40.0);
	zassert_ok(settle(VERNIER, 40.0, &fb));
	position = fb.position;
	epoch = fb.position_epoch;

	for (int i = 1; i <= CONFIRM_SAMPLES; ++i) {
		now += k_us_to_cyc_ceil32(SAMPLE_US);
		present(&sim_a, 40.4, 0, now);
		present(&sim_b, 40.0, 0, now);
		zassert_equal(encoder_get_feedback(VERNIER, &fb),
			      (i < CONFIRM_SAMPLES) ? -EAGAIN : -EIO);
		zassert_equal(fb.position, position);
		zassert_true(fb.stale);
	}

	zassert_ok(vernier_get_diagnostics(VERNIER, &diagnostics));
	zassert_equal(diagnostics.mismatch_rejects, CONFIRM_SAMPLES);

	/* Back within limits at the same place, there is nothing to rebuild. */
	place(40.0);
	zassert_ok(encoder_get_feedback(VERNIER, &fb));
	zassert_equal(fb.position, position);
	zassert_equal(fb.position_epoch, epoch);
}

ZTEST(vernier, test_a_single_wrong_revolution_never_reaches_the_position)
{
	struct encoder_feedback fb;
	struct vernier_diagnostics diagnostics;
	int64_t position;

	power_up(40.0);
	zassert_ok(settle(VERNIER, 40.0, &fb));
	position = fb.position;

	/* 0.9 teeth apart looks like -0.1 teeth in another revolution. */
	now += k_us_to_cyc_ceil32(SAMPLE_US);
	present(&sim_a, 40.0, 0, now);
	present(&sim_b, 39.1, 0, now);
	zassert_equal(encoder_get_feedback(VERNIER, &fb), -EAGAIN);
	zassert_equal(fb.position, position);
	zassert_ok(vernier_get_diagnostics(VERNIER, &diagnostics));
	zassert_equal(diagnostics.revolution_rejects, 1U);

	place(40.0);
	zassert_ok(encoder_get_feedback(VERNIER, &fb));
	zassert_equal(fb.position, position);
}

ZTEST(vernier, test_input_a_losing_a_revolution_rebuilds_the_position)
{
	struct encoder_feedback fb;
	uint32_t epoch;
	int ret = 0;

	power_up(40.0);
	zassert_ok(settle(VERNIER, 40.0, &fb));
	zassert_ok(encoder_set_position(VERNIER, 123));
	epoch = fb.position_epoch;

	/* The gear moved while input A was silent, and it came back one
	 * revolution short. */
	sim_a.start_revolution++;

	for (int i = 0; i < CONFIRM_SAMPLES; ++i) {
		zassert_equal(ret, (i == 0) ? 0 : -EAGAIN);
		place(60.0);
		ret = encoder_get_feedback(VERNIER, &fb);
	}

	zassert_ok(ret);
	zassert_within(fb.position, counts(60.0, 53), TOLERANCE);
	zassert_equal(fb.position_epoch, epoch + 1U);
}

ZTEST(vernier, test_a_stale_input_is_never_combined_with_a_fresh_one)
{
	struct encoder_feedback fb;
	int64_t position;

	power_up(40.0);
	zassert_ok(settle(VERNIER, 40.0, &fb));
	position = fb.position;

	now += k_us_to_cyc_ceil32(SAMPLE_US);
	present(&sim_a, 40.2, 0, now);
	fake(&sim_b)->result = -EAGAIN;
	zassert_equal(encoder_get_feedback(VERNIER, &fb), -EAGAIN);
	zassert_equal(fb.position, position);
	zassert_true(fb.online);

	fake(&sim_b)->result = -EIO;
	zassert_equal(encoder_get_feedback(VERNIER, &fb), -EIO);
	zassert_equal(fb.position, position);
	zassert_false(fb.online);

	place(41.0);
	zassert_ok(encoder_get_feedback(VERNIER, &fb));
	zassert_within(fb.position, counts(41.0, 53), TOLERANCE);
}

ZTEST(vernier, test_a_reading_without_a_velocity_is_waited_out)
{
	struct encoder_feedback fb;

	power_up(40.0);
	zassert_ok(settle(VERNIER, 40.0, &fb));

	place(41.0);
	fake(&sim_b)->feedback.valid_mask &= ~ENCODER_FEEDBACK_VELOCITY;
	zassert_equal(encoder_get_feedback(VERNIER, &fb), -EAGAIN);
	place(41.0);
	zassert_ok(encoder_get_feedback(VERNIER, &fb));
}

ZTEST(vernier, test_set_position_shifts_the_position_and_keeps_the_epoch)
{
	struct encoder_feedback fb;
	uint32_t epoch;

	zassert_equal(encoder_set_position(VERNIER, 0), -ENODATA);

	power_up(40.0);
	zassert_ok(settle(VERNIER, 40.0, &fb));
	epoch = fb.position_epoch;

	zassert_ok(encoder_set_position(VERNIER, 1000));
	place(50.0);
	zassert_ok(encoder_get_feedback(VERNIER, &fb));
	zassert_within(fb.position, 1000 + counts(10.0, 53), TOLERANCE);
	zassert_within(fb.single_turn, counts(50.0, 53), TOLERANCE);
	zassert_equal(fb.position_epoch, epoch);
	zassert_equal(encoder_set_position(VERNIER, INT64_MAX), -EINVAL);
}

ZTEST(vernier, test_invert_direction_flips_position_and_velocity)
{
	struct encoder_feedback fb;

	power_up(40.0);
	zassert_ok(settle(INVERTED, 40.0, &fb));
	zassert_within(fb.position, -counts(40.0, 53), TOLERANCE);

	now += k_us_to_cyc_ceil32(SAMPLE_US);
	present(&sim_a, 40.1, 100, now);
	present(&sim_b, 40.1, 100, now);
	zassert_ok(encoder_get_feedback(INVERTED, &fb));
	zassert_within(fb.velocity, -counts(100.0, 53), 10);
}

ZTEST(vernier, test_input_zero_counts_say_where_the_gear_is_at_zero)
{
	struct encoder_feedback fb;

	sim_a.zero = 3000;
	sim_b.zero = 12000;
	power_up(-70.0);
	zassert_ok(settle(OFFSET, -70.0, &fb));
	zassert_within(fb.position, counts(-70.0, 53), TOLERANCE);
}

ZTEST(vernier, test_set_zero_goes_to_both_inputs_unless_the_devicetree_has_a_zero)
{
	struct encoder_feedback fb;

	power_up(40.0);
	zassert_ok(settle(VERNIER, 40.0, &fb));

	zassert_ok(encoder_set_zero(VERNIER));
	zassert_equal(fake(&sim_a)->set_zero_calls, 1);
	zassert_equal(fake(&sim_b)->set_zero_calls, 1);
	zassert_equal(encoder_get_feedback(VERNIER, &fb), -ENODATA);

	zassert_equal(encoder_set_zero(OFFSET), -ENOTSUP);
	zassert_equal(fake(&sim_a)->set_zero_calls, 1);
}

ZTEST(vernier, test_the_position_has_16_bits_per_gear_revolution)
{
	uint8_t resolution = 0;

	zassert_ok(encoder_get_resolution(VERNIER, &resolution));
	zassert_equal(resolution, 16);
}

ZTEST(vernier, test_diagnostics_refuse_another_encoder)
{
	struct vernier_diagnostics diagnostics;

	zassert_equal(vernier_get_diagnostics(PINION_A, &diagnostics), -EINVAL);
	zassert_equal(vernier_get_diagnostics(VERNIER, NULL), -EINVAL);
	zassert_equal(vernier_clear_diagnostics(PINION_A), -EINVAL);
}

#if CONFIG_ENCODER_VERNIER_RUNTIME_SLOTS > 0

/* Slots keep their inputs until a restart, so each test has one of its own. */
enum {
	SLOT_WORKS,
	SLOT_REFUSED,
	SLOT_ZERO,
};

static struct vernier_slot_config slot_config(void)
{
	return (struct vernier_slot_config){
		.inputs = {PINION_A, PINION_B},
		.input_teeth = {17, 19},
		.gear_teeth = 53,
		.max_mismatch_millitooth = 250,
		.confirm_samples = CONFIRM_SAMPLES,
	};
}

ZTEST(vernier, test_a_slot_reads_like_a_devicetree_node_once_assigned)
{
	const struct device *slot = vernier_slot(SLOT_WORKS);
	const struct vernier_slot_config config = slot_config();
	struct encoder_feedback fb;
	struct encoder_feedback expected;

	zassert_not_null(slot);
	zassert_true(device_is_ready(slot));
	zassert_equal(settle(slot, 100.0, &fb), -ENODATA);
	zassert_false(fb.online);
	zassert_equal(encoder_set_position(slot, 0), -ENODATA);
	zassert_equal(encoder_set_zero(slot), -ENODATA);
	zassert_equal(encoder_reset(slot), -ENODATA);

	zassert_ok(vernier_slot_assign(slot, &config));
	power_up(100.0);
	zassert_ok(settle(slot, 100.0, &fb));
	zassert_within(fb.position, counts(100.0, 53), TOLERANCE);

	zassert_ok(settle(VERNIER, 100.0, &expected));
	zassert_equal(fb.position, expected.position);

	zassert_equal(vernier_slot_assign(slot, &config), -EALREADY);
}

ZTEST(vernier, test_a_refused_slot_can_still_be_assigned)
{
	const struct device *slot = vernier_slot(SLOT_REFUSED);
	struct vernier_slot_config config;

	config = slot_config();
	config.inputs[1] = config.inputs[0];
	zassert_equal(vernier_slot_assign(slot, &config), -EINVAL);

	config = slot_config();
	config.inputs[1] = NULL;
	zassert_equal(vernier_slot_assign(slot, &config), -EINVAL);

	config = slot_config();
	config.input_teeth[1] = 34;
	zassert_equal(vernier_slot_assign(slot, &config), -EINVAL);

	config = slot_config();
	config.gear_teeth = 0;
	zassert_equal(vernier_slot_assign(slot, &config), -EINVAL);

	config = slot_config();
	config.input_zero_counts[0] = INPUT_SPAN;
	zassert_equal(vernier_slot_assign(slot, &config), -EINVAL);

	config = slot_config();
	config.max_mismatch_millitooth = 501;
	zassert_equal(vernier_slot_assign(slot, &config), -EINVAL);

	config = slot_config();
	config.confirm_samples = 0;
	zassert_equal(vernier_slot_assign(slot, &config), -EINVAL);

	config = slot_config();
	zassert_equal(vernier_slot_assign(VERNIER, &config), -EINVAL);
	zassert_ok(vernier_slot_assign(slot, &config));
}

ZTEST(vernier, test_a_slot_takes_the_zero_of_its_inputs)
{
	const struct device *slot = vernier_slot(SLOT_ZERO);
	struct vernier_slot_config config = slot_config();
	struct encoder_feedback fb;

	config.input_zero_counts[0] = 3000;
	config.input_zero_counts[1] = 12000;
	zassert_ok(vernier_slot_assign(slot, &config));

	sim_a.zero = 3000;
	sim_b.zero = 12000;
	power_up(-40.0);
	zassert_ok(settle(slot, -40.0, &fb));
	zassert_within(fb.position, counts(-40.0, 53), TOLERANCE);
}

ZTEST(vernier, test_there_are_as_many_slots_as_configured)
{
	zassert_not_null(vernier_slot(CONFIG_ENCODER_VERNIER_RUNTIME_SLOTS - 1));
	zassert_is_null(vernier_slot(CONFIG_ENCODER_VERNIER_RUNTIME_SLOTS));
}

#endif /* CONFIG_ENCODER_VERNIER_RUNTIME_SLOTS > 0 */

ZTEST_SUITE(vernier, NULL, NULL, before, NULL, NULL);
