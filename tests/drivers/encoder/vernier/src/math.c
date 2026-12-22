/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>

#include <zephyr/ztest.h>

#include "vernier_math.h"

/** Steps a tooth is divided into when a test walks the whole range. */
#define STEPS_PER_TOOTH 16

static int64_t wrap(int64_t value, int64_t modulus)
{
	return ((value % modulus) + modulus) % modulus;
}

/** Walk the unique range with B lagging by @p error and expect every position back. */
static void check_whole_range(uint32_t teeth_a, uint32_t teeth_b, uint32_t range, int64_t error)
{
	struct vernier_geometry geometry;

	zassert_ok(vernier_geometry_init(&geometry, teeth_a, teeth_b));
	zassert_equal(geometry.revolutions_a * teeth_a, range);

	for (int64_t step = 0; step < (int64_t)range * STEPS_PER_TOOTH; ++step) {
		const int64_t position = step * (VERNIER_TOOTH / STEPS_PER_TOOTH);
		const int64_t a = wrap(position, teeth_a * VERNIER_TOOTH);
		const int64_t b = wrap(position - error, teeth_b * VERNIER_TOOTH);
		struct vernier_solution solution;

		vernier_solve(&geometry, a, b, &solution);

		zassert_equal(solution.revolution_a * teeth_a * VERNIER_TOOTH + a, position,
			      "%u/%u at step %lld", teeth_a, teeth_b, (long long)step);
		zassert_equal(solution.mismatch, error);
	}
}

ZTEST(vernier_math, test_every_position_of_a_coprime_pair_is_recovered)
{
	check_whole_range(17, 19, 323, 0);
	check_whole_range(19, 17, 323, 0);
}

ZTEST(vernier_math, test_every_position_of_a_pair_with_a_common_factor_is_recovered)
{
	check_whole_range(24, 26, 312, 0);
	check_whole_range(20, 32, 160, 0);
}

ZTEST(vernier_math, test_a_disagreement_below_half_the_common_factor_is_recovered)
{
	check_whole_range(17, 19, 323, VERNIER_TOOTH * 49 / 100);
	check_whole_range(17, 19, 323, -VERNIER_TOOTH * 49 / 100);
	check_whole_range(24, 26, 312, VERNIER_TOOTH * 99 / 100);
	check_whole_range(24, 26, 312, -VERNIER_TOOTH * 99 / 100);
}

ZTEST(vernier_math, test_a_pair_without_extra_range_is_refused)
{
	struct vernier_geometry geometry;

	zassert_equal(vernier_geometry_init(&geometry, 17, 17), -EINVAL);
	zassert_equal(vernier_geometry_init(&geometry, 17, 34), -EINVAL);
	zassert_equal(vernier_geometry_init(&geometry, 34, 17), -EINVAL);
	zassert_equal(vernier_geometry_init(&geometry, 0, 17), -EINVAL);
	zassert_equal(vernier_geometry_init(&geometry, 17, 1), -EINVAL);
	zassert_equal(vernier_geometry_init(&geometry, 17, VERNIER_MAX_PINION_TEETH + 1), -EINVAL);
}

ZTEST_SUITE(vernier_math, NULL, NULL, NULL, NULL, NULL);
