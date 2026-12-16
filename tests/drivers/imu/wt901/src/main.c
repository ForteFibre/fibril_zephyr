/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 *
 * The driver polls every 5 ms (app.overlay), so after changing a register a
 * test sleeps WAIT_MS for at least one read to pick it up.
 */

#include <math.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#include <drivers/imu.h>

#include "wt901_emul.h"

#define GYRO DEVICE_DT_GET(DT_NODELABEL(gyro))

#define STALE_TIMEOUT_MS DT_PROP(DT_NODELABEL(gyro), stale_timeout_ms)
#define OFFLINE_TIMEOUT_MS DT_PROP(DT_NODELABEL(gyro), offline_timeout_ms)
#define WAIT_MS 15

#define PI_F 3.14159265358979f
#define DEG (PI_F / 180.0f)
#define G 9.80665f
#define TOL 1e-4f

/* 32768 is each register's full scale: 16 g, 2000 deg/s and 180 deg. */
#define RAW_PER_DEG (32768.0f / 180.0f)

static struct imu_feedback read_ok(void)
{
	struct imu_feedback fb;
	const int ret = imu_get_feedback(GYRO, &fb);

	zassert_ok(ret, "imu_get_feedback() returned %d", ret);
	zassert_true(fb.online);
	zassert_false(fb.stale);

	return fb;
}

static void set_yaw_and_wait(int16_t raw)
{
	wt901_emul_set(WT901_EMUL_YAW, raw);
	k_sleep(K_MSEC(WAIT_MS));
}

static void restart_yaw_at(int16_t raw)
{
	wt901_emul_set(WT901_EMUL_YAW, raw);
	zassert_ok(imu_reset(GYRO));
	k_sleep(K_MSEC(WAIT_MS));
}

static void before(void *fixture)
{
	ARG_UNUSED(fixture);

	wt901_emul_clear();
	k_sleep(K_MSEC(WAIT_MS));
}

ZTEST(imu_wt901, test_registers_convert_to_si_units)
{
	wt901_emul_set(WT901_EMUL_ACCEL_X + 0, 2048);   /* 1 g */
	wt901_emul_set(WT901_EMUL_ACCEL_X + 1, -4096);  /* -2 g */
	wt901_emul_set(WT901_EMUL_ACCEL_X + 2, 32767);
	wt901_emul_set(WT901_EMUL_GYRO_X + 0, 16384);   /* 1000 deg/s */
	wt901_emul_set(WT901_EMUL_GYRO_X + 1, -1638);
	wt901_emul_set(WT901_EMUL_GYRO_X + 2, 0);
	wt901_emul_set(WT901_EMUL_ROLL, 16384);         /* 90 deg */
	wt901_emul_set(WT901_EMUL_PITCH, -8192);        /* -45 deg */
	k_sleep(K_MSEC(WAIT_MS));

	const struct imu_feedback fb = read_ok();

	zassert_equal(fb.valid_mask, IMU_FEEDBACK_ACCEL | IMU_FEEDBACK_GYRO | IMU_FEEDBACK_ATTITUDE);
	zassert_within(fb.accel[0], G, TOL);
	zassert_within(fb.accel[1], -2.0f * G, TOL);
	zassert_within(fb.accel[2], 32767.0f / 32768.0f * 16.0f * G, 1e-3f);
	zassert_within(fb.gyro[0], 1000.0f * DEG, TOL);
	zassert_within(fb.gyro[1], -1638.0f / 32768.0f * 2000.0f * DEG, TOL);
	zassert_within(fb.gyro[2], 0.0f, TOL);
	zassert_within(fb.roll, 90.0f * DEG, TOL);
	zassert_within(fb.pitch, -45.0f * DEG, TOL);
}

ZTEST(imu_wt901, test_reset_makes_the_next_read_yaw_zero_and_advances_the_epoch)
{
	const uint32_t epoch = read_ok().yaw_epoch;

	restart_yaw_at((int16_t)(45.0f * RAW_PER_DEG));

	const struct imu_feedback fb = read_ok();

	zassert_within(fb.yaw, 0.0f, TOL);
	zassert_equal(fb.yaw_epoch, epoch + 1U);

	set_yaw_and_wait((int16_t)(55.0f * RAW_PER_DEG));
	zassert_within(read_ok().yaw, 10.0f * DEG, 1e-3f);
	zassert_equal(read_ok().yaw_epoch, epoch + 1U);
}

ZTEST(imu_wt901, test_yaw_continues_past_plus_180_degrees)
{
	restart_yaw_at((int16_t)(170.0f * RAW_PER_DEG));

	set_yaw_and_wait((int16_t)(179.0f * RAW_PER_DEG));
	set_yaw_and_wait((int16_t)(-171.0f * RAW_PER_DEG));
	zassert_within(read_ok().yaw, 19.0f * DEG, 1e-3f);

	/* A second turn the same way. */
	for (int deg = -90; deg <= 180; deg += 90) {
		set_yaw_and_wait((int16_t)((float)(deg == 180 ? 179 : deg) * RAW_PER_DEG));
	}
	set_yaw_and_wait((int16_t)(-170.0f * RAW_PER_DEG));
	zassert_within(read_ok().yaw, 380.0f * DEG, 1e-3f);
}

ZTEST(imu_wt901, test_yaw_continues_past_minus_180_degrees)
{
	restart_yaw_at((int16_t)(-170.0f * RAW_PER_DEG));

	set_yaw_and_wait((int16_t)(-179.0f * RAW_PER_DEG));
	set_yaw_and_wait((int16_t)(171.0f * RAW_PER_DEG));
	zassert_within(read_ok().yaw, -19.0f * DEG, 1e-3f);
}

ZTEST(imu_wt901, test_failed_reads_are_counted_and_go_stale_then_offline)
{
	struct imu_feedback fb = read_ok();
	const uint32_t errors = fb.error_count;

	wt901_emul_fail(true);

	k_sleep(K_MSEC(STALE_TIMEOUT_MS + WAIT_MS));
	zassert_equal(imu_get_feedback(GYRO, &fb), -EAGAIN);
	zassert_true(fb.online);
	zassert_true(fb.stale);
	zassert_true(fb.error_count > errors);

	k_sleep(K_MSEC(OFFLINE_TIMEOUT_MS));
	zassert_equal(imu_get_feedback(GYRO, &fb), -EIO);
	zassert_false(fb.online);

	wt901_emul_fail(false);
	k_sleep(K_MSEC(WAIT_MS));
	read_ok();
}

ZTEST(imu_wt901, test_reads_repeat_at_the_poll_period)
{
	const uint32_t first = wt901_emul_reads();

	k_sleep(K_MSEC(100));

	const uint32_t count = wt901_emul_reads() - first;

	/* 5 ms period: 20 reads in 100 ms, give or take the edges. */
	zassert_true((count >= 18U) && (count <= 22U), "%u reads in 100 ms", count);
}

ZTEST(imu_wt901, test_null_feedback_is_rejected)
{
	zassert_equal(imu_get_feedback(GYRO, NULL), -EINVAL);
}

ZTEST_SUITE(imu_wt901, NULL, NULL, before, NULL, NULL);
