/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

#include "vernier_math.h"

#include <errno.h>

static uint32_t vernier_gcd(uint32_t a, uint32_t b)
{
  while (b != 0U) {
    uint32_t r = a % b;

    a = b;
    b = r;
  }

  return a;
}

static int64_t vernier_floor_div(int64_t value, int64_t divisor)
{
  int64_t quotient = value / divisor;

  return ((value % divisor) < 0) ? (quotient - 1) : quotient;
}

int vernier_geometry_init(struct vernier_geometry * geometry, uint32_t teeth_a, uint32_t teeth_b)
{
  if (
    (teeth_a < 2U) || (teeth_b < 2U) || (teeth_a > VERNIER_MAX_PINION_TEETH) ||
    (teeth_b > VERNIER_MAX_PINION_TEETH) || ((teeth_a % teeth_b) == 0U) ||
    ((teeth_b % teeth_a) == 0U)) {
    return -EINVAL;
  }

  geometry->teeth_a = teeth_a;
  geometry->teeth_b = teeth_b;
  geometry->gcd = vernier_gcd(teeth_a, teeth_b);
  geometry->revolutions_a = teeth_b / geometry->gcd;

  const uint32_t step = teeth_a / geometry->gcd;

  /* The range is at most VERNIER_MAX_PINION_TEETH, so searching is cheap and
   * runs once. An inverse exists because the two quotients are coprime. */
  geometry->inverse = 1U;
  while (((step * geometry->inverse) % geometry->revolutions_a) != 1U) {
    geometry->inverse++;
  }

  return 0;
}

void vernier_solve(
  const struct vernier_geometry * geometry, int64_t a, int64_t b,
  struct vernier_solution * solution)
{
  /* With t = a + nA * rev, t = b (mod nB) requires a - b = m * gcd for an
   * integer m, and then rev = -m / (nA / gcd) (mod nB / gcd). */
  const int64_t step = (int64_t)geometry->gcd * VERNIER_TOOTH;
  const int64_t revolutions = (int64_t)geometry->revolutions_a;
  const int64_t diff = a - b;
  const int64_t m = vernier_floor_div(diff + (step / 2), step);
  int64_t rev = ((-m % revolutions) * (int64_t)geometry->inverse) % revolutions;

  if (rev < 0) {
    rev += revolutions;
  }

  solution->revolution_a = (uint32_t)rev;
  solution->mismatch = (int32_t)(diff - (m * step));
}
