/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

#include <math.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/can.h>
#include <zephyr/drivers/can/can_fake.h>
#include <zephyr/fff.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/ztest.h>

#include <drivers/motor.h>
#include <drivers/motor/robomaster.h>

#define TEST_CAN_COUNT 2
#define TEST_CAN0_NODE DT_NODELABEL(test_can0)
#define TEST_CAN1_NODE DT_NODELABEL(test_can1)
#define TEST_MOTOR0_NODE DT_NODELABEL(motor0)
#define TEST_MOTOR1_NODE DT_NODELABEL(motor1)
#define TEST_MOTOR2_NODE DT_NODELABEL(motor2)
#define TEST_MOTOR3_NODE DT_NODELABEL(motor3)

static const struct device * const test_can_devs[TEST_CAN_COUNT] = {
	DEVICE_DT_GET(TEST_CAN0_NODE),
	DEVICE_DT_GET(TEST_CAN1_NODE),
};

static const struct device * const motor0 = DEVICE_DT_GET(TEST_MOTOR0_NODE);
static const struct device * const motor1 = DEVICE_DT_GET(TEST_MOTOR1_NODE);
static const struct device * const motor2 = DEVICE_DT_GET(TEST_MOTOR2_NODE);
static const struct device * const motor3 = DEVICE_DT_GET(TEST_MOTOR3_NODE);

/* motor0, motor1 and motor3 are C620s, motor2 a C610 (app.overlay). */
#define C620_CODES_PER_A (16384.0F / 20.0F)
#define C610_CODES_PER_A (10000.0F / 10.0F)
#define RAD_S_PER_RPM (2.0F * 3.14159265F / 60.0F)

struct captured_filter {
	can_rx_callback_t callback;
	void *user_data;
	struct can_filter filter;
	bool valid;
};

struct captured_tx {
	struct can_frame group0_frame;
	struct can_frame group1_frame;
	int group0_count;
	int group1_count;
};

static struct captured_filter captured_filters[TEST_CAN_COUNT];
static struct captured_tx captured_tx[TEST_CAN_COUNT];

/* Makes the controller take the frame and never report a completion, which is
 * what a bus nobody acknowledges looks like until it goes bus-off. */
static atomic_t send_swallows_completion;

DEFINE_FFF_GLOBALS;

static int test_can_index(const struct device *dev)
{
	for (int i = 0; i < TEST_CAN_COUNT; ++i) {
		if (test_can_devs[i] == dev) {
			return i;
		}
	}

	return -1;
}

static int test_fake_can_add_rx_filter(const struct device *dev, can_rx_callback_t callback,
				       void *user_data, const struct can_filter *filter)
{
	int idx = test_can_index(dev);

	if (idx < 0) {
		return -EINVAL;
	}

	captured_filters[idx].callback = callback;
	captured_filters[idx].user_data = user_data;
	captured_filters[idx].filter = *filter;
	captured_filters[idx].valid = true;

	return idx + 1;
}

static int test_fake_can_send(const struct device *dev, const struct can_frame *frame,
			      k_timeout_t timeout, can_tx_callback_t callback, void *user_data)
{
	int idx = test_can_index(dev);

	ARG_UNUSED(timeout);

	if (idx < 0) {
		return -EINVAL;
	}

	if (frame->id == 0x200) {
		captured_tx[idx].group0_frame = *frame;
		captured_tx[idx].group0_count++;
	} else if (frame->id == 0x1FF) {
		captured_tx[idx].group1_frame = *frame;
		captured_tx[idx].group1_count++;
	}

	if ((callback != NULL) && (atomic_get(&send_swallows_completion) == 0)) {
		callback(dev, 0, user_data);
	}

	return 0;
}

static int test_fake_can_start(const struct device *dev)
{
	ARG_UNUSED(dev);
	return 0;
}

static int robomaster_test_init(void)
{
	fake_can_add_rx_filter_fake.custom_fake = test_fake_can_add_rx_filter;
	fake_can_send_fake.custom_fake = test_fake_can_send;
	fake_can_start_fake.custom_fake = test_fake_can_start;

	return 0;
}

SYS_INIT(robomaster_test_init, PRE_KERNEL_1, 0);

static void reset_runtime_state(void)
{
	for (int i = 0; i < TEST_CAN_COUNT; ++i) {
		memset(&captured_tx[i], 0, sizeof(captured_tx[i]));
	}

	atomic_set(&send_swallows_completion, 0);
	fake_can_send_fake.custom_fake = test_fake_can_send;
	fake_can_start_fake.custom_fake = test_fake_can_start;
}

static void wait_for_tx_flush(void)
{
	k_msleep(2);
}

static int32_t wrapped_delta(uint16_t current, int32_t previous)
{
	int32_t delta = (int32_t)current - previous;

	if (delta > 4096) {
		delta -= 8192;
	} else if (delta < -4096) {
		delta += 8192;
	}

	return delta;
}

static void *robomaster_setup(void)
{
	zassert_true(device_is_ready(motor0), "motor0 not ready");
	zassert_true(device_is_ready(motor1), "motor1 not ready");
	zassert_true(device_is_ready(motor2), "motor2 not ready");
	zassert_true(device_is_ready(motor3), "motor3 not ready");

	for (int i = 0; i < TEST_CAN_COUNT; ++i) {
		zassert_true(captured_filters[i].valid, "missing captured filter %d", i);
		zassert_equal(captured_filters[i].filter.id, 0x200, "wrong filter id");
		zassert_equal(captured_filters[i].filter.mask, 0x7F0, "wrong filter mask");
	}

	return NULL;
}

static void robomaster_before(void *fixture)
{
	ARG_UNUSED(fixture);

	reset_runtime_state();
	zassert_ok(motor_disable(motor0));
	zassert_ok(motor_disable(motor1));
	zassert_ok(motor_disable(motor2));
	zassert_ok(motor_disable(motor3));
	wait_for_tx_flush();
	reset_runtime_state();
}

static void expect_be16_slot(const struct can_frame *frame, int slot, int16_t value)
{
	zassert_equal((int16_t)sys_get_be16(&frame->data[slot * 2]), value, "slot %d mismatch", slot);
}

static void inject_feedback(const struct device *can_dev, uint16_t can_id, uint16_t orientation,
			    int16_t velocity, int16_t current, uint8_t temperature)
{
	int idx = test_can_index(can_dev);
	struct can_frame frame = {
		.id = can_id,
		.dlc = can_bytes_to_dlc(8),
		.flags = 0,
	};

	zassert_true(idx >= 0, "invalid CAN device");
	zassert_true(captured_filters[idx].callback != NULL, "missing RX callback for CAN %d", idx);

	sys_put_be16(orientation, &frame.data[0]);
	sys_put_be16((uint16_t)velocity, &frame.data[2]);
	sys_put_be16((uint16_t)current, &frame.data[4]);
	frame.data[6] = temperature;
	frame.data[7] = 0;

	captured_filters[idx].callback(can_dev, &frame, captured_filters[idx].user_data);
}

ZTEST_SUITE(robomaster_motor, NULL, robomaster_setup, robomaster_before, NULL, NULL);

ZTEST(robomaster_motor, test_set_output_routes_to_expected_can_group)
{
	inject_feedback(test_can_devs[0], 0x201, 10, 0, 0, 20);
	inject_feedback(test_can_devs[0], 0x202, 20, 0, 0, 20);
	inject_feedback(test_can_devs[1], 0x205, 30, 0, 0, 20);
	zassert_ok(motor_enable(motor0));
	zassert_ok(motor_enable(motor1));
	zassert_ok(motor_enable(motor2));
	wait_for_tx_flush();
	reset_runtime_state();

	zassert_ok(motor_set_output(motor0, MOTOR_OUTPUT_MODE_CURRENT, 0.625F));
	zassert_ok(motor_set_output(motor1, MOTOR_OUTPUT_MODE_CURRENT, -1.25F));
	zassert_ok(motor_set_output(motor2, MOTOR_OUTPUT_MODE_CURRENT, 0.3F));
	wait_for_tx_flush();

	zassert_true(captured_tx[0].group0_count > 0, "expected at least one batched send on can0");
	zassert_true(captured_tx[1].group1_count > 0, "expected at least one send on can1");

	expect_be16_slot(&captured_tx[0].group0_frame, 0, 512);
	expect_be16_slot(&captured_tx[0].group0_frame, 1, -1024);
	expect_be16_slot(&captured_tx[0].group0_frame, 2, 0);
	expect_be16_slot(&captured_tx[0].group0_frame, 3, 0);

	expect_be16_slot(&captured_tx[1].group1_frame, 0, 300);
	expect_be16_slot(&captured_tx[1].group1_frame, 1, 0);
	expect_be16_slot(&captured_tx[1].group1_frame, 2, 0);
	expect_be16_slot(&captured_tx[1].group1_frame, 3, 0);
}

ZTEST(robomaster_motor, test_enable_uses_cached_output_and_disable_clears_slot)
{
	int previous_group0_count;

	inject_feedback(test_can_devs[0], 0x201, 10, 0, 0, 20);

	zassert_ok(motor_set_output(motor0, MOTOR_OUTPUT_MODE_CURRENT, 0.625F));
	wait_for_tx_flush();
	zassert_true(captured_tx[0].group0_count > 0, "disabled motor should still flush zeroed frame");
	expect_be16_slot(&captured_tx[0].group0_frame, 0, 0);

	previous_group0_count = captured_tx[0].group0_count;
	zassert_ok(motor_enable(motor0));
	wait_for_tx_flush();
	zassert_true(captured_tx[0].group0_count > previous_group0_count,
		     "enable should resend cached output");
	expect_be16_slot(&captured_tx[0].group0_frame, 0, 512);

	previous_group0_count = captured_tx[0].group0_count;
	zassert_ok(motor_disable(motor0));
	wait_for_tx_flush();
	zassert_true(captured_tx[0].group0_count > previous_group0_count,
		     "disable should send zero output");
	expect_be16_slot(&captured_tx[0].group0_frame, 0, 0);
}

ZTEST(robomaster_motor, test_rejects_unsupported_output_modes)
{
	zassert_equal(motor_set_output(motor0, MOTOR_OUTPUT_MODE_VELOCITY, 1), -ENOTSUP,
		      "velocity mode should be unsupported");
	zassert_equal(motor_set_output(motor0, MOTOR_OUTPUT_MODE_VOLTAGE, 1), -ENOTSUP,
		      "voltage mode should be unsupported");
	zassert_equal(motor_set_output(motor0, MOTOR_OUTPUT_MODE_TORQUE, 1), -ENOTSUP,
		      "torque needs a torque constant the driver does not have");
	zassert_equal(motor_set_output(motor0, MOTOR_OUTPUT_MODE_DUTY, 1), -ENOTSUP,
		      "duty mode should be unsupported");
}

ZTEST(robomaster_motor, test_rejects_a_non_finite_current)
{
	zassert_equal(motor_set_output(motor0, MOTOR_OUTPUT_MODE_CURRENT, NAN), -EINVAL);
	zassert_equal(motor_set_output(motor0, MOTOR_OUTPUT_MODE_CURRENT, INFINITY), -EINVAL);
}

ZTEST(robomaster_motor, test_set_output_clamps_to_max_current_ma_in_the_models_codes)
{
	inject_feedback(test_can_devs[0], 0x201, 10, 0, 0, 20);
	inject_feedback(test_can_devs[1], 0x205, 30, 0, 0, 20);
	zassert_ok(motor_enable(motor0));
	zassert_ok(motor_enable(motor2));

	/* 12000 mA on a C620 is 9830.4 codes; 8000 mA on a C610 is 8000. */
	zassert_ok(motor_set_output(motor0, MOTOR_OUTPUT_MODE_CURRENT, 100.0F));
	zassert_ok(motor_set_output(motor2, MOTOR_OUTPUT_MODE_CURRENT, -100.0F));
	wait_for_tx_flush();

	expect_be16_slot(&captured_tx[0].group0_frame, 0, 9830);
	expect_be16_slot(&captured_tx[1].group1_frame, 0, -8000);
}

ZTEST(robomaster_motor, test_set_model_switches_the_codes_and_keeps_max_current_ma)
{
	inject_feedback(test_can_devs[0], 0x201, 10, 0, 0, 20);
	zassert_ok(motor_enable(motor0));
	zassert_ok(robomaster_motor_set_model(motor0, ROBOMASTER_MODEL_C610));

	/* 5 A on a C610 is 5000 codes; 100 A stops at the C610's full scale,
	 * below the 12000 mA max-current-ma. */
	zassert_ok(motor_set_output(motor0, MOTOR_OUTPUT_MODE_CURRENT, 5.0F));
	wait_for_tx_flush();
	expect_be16_slot(&captured_tx[0].group0_frame, 0, 5000);

	zassert_ok(motor_set_output(motor0, MOTOR_OUTPUT_MODE_CURRENT, 100.0F));
	wait_for_tx_flush();
	expect_be16_slot(&captured_tx[0].group0_frame, 0, 10000);

	struct motor_feedback feedback;

	inject_feedback(test_can_devs[0], 0x201, 10, 0, 500, 0);
	zassert_ok(motor_get_feedback(motor0, &feedback));
	zassert_within(feedback.current, 500.0F / C610_CODES_PER_A, 1e-6F, "wrong C610 current");

	zassert_ok(robomaster_motor_set_model(motor0, ROBOMASTER_MODEL_C620));
}

ZTEST(robomaster_motor, test_set_model_drops_the_current_requested_under_the_old_model)
{
	inject_feedback(test_can_devs[0], 0x201, 10, 0, 0, 20);
	zassert_ok(motor_enable(motor0));
	zassert_ok(motor_set_output(motor0, MOTOR_OUTPUT_MODE_CURRENT, 5.0F));
	zassert_ok(robomaster_motor_set_model(motor0, ROBOMASTER_MODEL_C610));
	wait_for_tx_flush();

	expect_be16_slot(&captured_tx[0].group0_frame, 0, 0);

	zassert_ok(robomaster_motor_set_model(motor0, ROBOMASTER_MODEL_C620));
}

ZTEST(robomaster_motor, test_set_model_rejects_another_device_and_an_unknown_model)
{
	zassert_equal(robomaster_motor_set_model(test_can_devs[0], ROBOMASTER_MODEL_C610), -EINVAL);
	zassert_equal(robomaster_motor_set_model(motor0, (enum robomaster_model)7), -EINVAL);
}

ZTEST(robomaster_motor, test_get_info_reports_current_mode_and_rotor_counts)
{
	struct motor_info info;

	zassert_ok(motor_get_info(motor0, &info));
	zassert_equal(info.output_modes, MOTOR_OUTPUT_MODE_CURRENT);
	zassert_within(info.counts_per_rev, 8192.0F, 0.0F);
	zassert_within(info.zero_counts, 0.0F, 0.0F, "count 0 is the rotor's own zero");
}

ZTEST(robomaster_motor, test_get_feedback_reports_no_data_and_stale)
{
	struct motor_feedback feedback;

	zassert_equal(motor_get_feedback(motor1, &feedback), -ENODATA, "expected no data");

	inject_feedback(test_can_devs[0], 0x202, 120, 45, 67, 30);
	zassert_ok(motor_get_feedback(motor1, &feedback));
	zassert_false(feedback.stale, "feedback should be fresh");
	zassert_true(feedback.online, "feedback should be online");

	k_msleep(60);

	zassert_equal(motor_get_feedback(motor1, &feedback), -EAGAIN, "expected stale feedback");
	zassert_true(feedback.stale, "feedback should be stale");
}

ZTEST(robomaster_motor, test_feedback_decode_and_wraparound)
{
	struct motor_feedback feedback;
	struct motor_feedback previous;
	int64_t expected_position;

	if (motor_get_feedback(motor0, &previous) != -ENODATA) {
		expected_position = previous.position + wrapped_delta(8000, previous.orientation);
	} else {
		expected_position = 8000;
	}

	inject_feedback(test_can_devs[0], 0x201, 8000, 120, 230, 55);
	zassert_ok(motor_get_feedback(motor0, &feedback));
	zassert_equal(feedback.valid_mask,
		      MOTOR_FEEDBACK_CURRENT | MOTOR_FEEDBACK_VELOCITY |
			      MOTOR_FEEDBACK_POSITION | MOTOR_FEEDBACK_ORIENTATION |
			      MOTOR_FEEDBACK_TEMPERATURE,
		      "unexpected valid mask");
	zassert_within(feedback.current, 230.0F / C620_CODES_PER_A, 1e-6F, "wrong current");
	zassert_within(feedback.velocity, 120.0F * RAD_S_PER_RPM, 1e-4F, "wrong velocity");
	zassert_equal(feedback.orientation, 8000, "wrong orientation");
	zassert_equal(feedback.position, expected_position, "wrong initial position");
	zassert_within(feedback.temperature, 55.0F, 0.0F, "wrong temperature");

	inject_feedback(test_can_devs[0], 0x201, 10, -10, -20, 56);
	zassert_ok(motor_get_feedback(motor0, &feedback));
	zassert_equal(feedback.orientation, 10, "wrong updated orientation");
	zassert_equal(feedback.position, expected_position + 202, "wrong wrapped position");
	zassert_within(feedback.current, -20.0F / C620_CODES_PER_A, 1e-6F,
		       "wrong updated current");
	zassert_within(feedback.velocity, -10.0F * RAD_S_PER_RPM, 1e-4F, "wrong updated velocity");
	zassert_within(feedback.temperature, 56.0F, 0.0F, "wrong updated temperature");
}

ZTEST(robomaster_motor, test_feedback_is_routed_by_can_bus_and_motor_id)
{
	struct motor_feedback feedback1;
	struct motor_feedback feedback2;

	inject_feedback(test_can_devs[1], 0x205, 1024, 77, 88, 40);

	zassert_equal(motor_get_feedback(motor1, &feedback1), -ENODATA,
		      "motor1 should not receive can1 feedback");
	zassert_ok(motor_get_feedback(motor2, &feedback2));
	zassert_equal(feedback2.orientation, 1024, "wrong can1 orientation");
	zassert_within(feedback2.velocity, 77.0F * RAD_S_PER_RPM, 1e-4F, "wrong can1 velocity");
	zassert_within(feedback2.current, 88.0F / C610_CODES_PER_A, 1e-6F, "wrong can1 current");
	zassert_equal(feedback2.valid_mask & MOTOR_FEEDBACK_TEMPERATURE, 0U,
		      "a C610 reports no temperature");
}

ZTEST(robomaster_motor, test_feedback_autodetects_can_bus_and_flushes_cached_output)
{
	struct motor_feedback feedback;

	zassert_ok(motor_set_output(motor3, MOTOR_OUTPUT_MODE_CURRENT, 0.5F));
	zassert_equal(captured_tx[1].group0_count, 0,
		      "auto-detect motor should not transmit on can1 before feedback");

	zassert_ok(motor_enable(motor3));
	zassert_equal(captured_tx[1].group0_count, 0, "enable should remain cached before feedback");

	inject_feedback(test_can_devs[1], 0x203, 2048, 33, 44, 41);
	wait_for_tx_flush();

	zassert_true(captured_tx[1].group0_count > 0,
		     "feedback should flush cached output on detected bus");
	expect_be16_slot(&captured_tx[1].group0_frame, 2, 410);

	zassert_ok(motor_get_feedback(motor3, &feedback));
	zassert_equal(feedback.orientation, 2048, "wrong mechanical angle");
	zassert_equal(feedback.position, 2048, "wrong initial position");
	zassert_within(feedback.velocity, 33.0F * RAD_S_PER_RPM, 1e-4F, "wrong velocity");
	zassert_within(feedback.current, 44.0F / C620_CODES_PER_A, 1e-6F, "wrong current");
	zassert_within(feedback.temperature, 41.0F, 0.0F, "wrong temperature");

	reset_runtime_state();
	inject_feedback(test_can_devs[0], 0x203, 3000, 99, 100, 42);
	zassert_ok(motor_get_feedback(motor3, &feedback));
	zassert_equal(feedback.orientation, 2048, "feedback from a different bus should be ignored");

	zassert_ok(motor_set_output(motor3, MOTOR_OUTPUT_MODE_CURRENT, -0.25F));
	wait_for_tx_flush();
	zassert_true(captured_tx[1].group0_count > 0, "detected motor should transmit on can1");
	expect_be16_slot(&captured_tx[1].group0_frame, 2, -205);
}

/*
 * Frames only leave from the transmit work, so a send that waits for the wire
 * shows up as the work never coming back for the next tick, taking the rest of
 * the system workqueue with it. ztest runs a suite in test-name order, so this
 * name is what keeps a regression here from failing every other test too.
 */
ZTEST(robomaster_motor, test_transmit_work_keeps_running_when_a_completion_never_arrives)
{
	inject_feedback(test_can_devs[0], 0x201, 10, 0, 0, 20);
	zassert_ok(motor_enable(motor0));
	wait_for_tx_flush();

	reset_runtime_state();
	atomic_set(&send_swallows_completion, 1);
	k_msleep(10);

	zassert_true(captured_tx[0].group0_count > 1,
		     "the transmit work is still waiting for a completion the controller never "
		     "reports");
}
