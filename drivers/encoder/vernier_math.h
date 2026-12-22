/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef FIBRIL_ZEPHYR_DRIVERS_ENCODER_VERNIER_MATH_H_
#define FIBRIL_ZEPHYR_DRIVERS_ENCODER_VERNIER_MATH_H_

#include <stdint.h>

/**
 * @file
 * @brief Which revolution a pinion is in, from two pinions on one gear.
 *
 * Kept apart from the driver so that a test can reach it without a device.
 *
 * Two pinions with nA and nB teeth mesh with the same gear. Once the gear has
 * moved by t teeth, they read t mod nA and t mod nB. The difference of the two
 * readings is a whole multiple of gcd(nA, nB), and which multiple it is says
 * which revolution pinion A is in. The answer repeats every lcm(nA, nB) teeth.
 */

/** Fractional bits of a tooth position. */
#define VERNIER_TOOTH_BITS 16
/** One tooth. */
#define VERNIER_TOOTH (INT64_C(1) << VERNIER_TOOTH_BITS)

/** Most teeth a pinion may have, which keeps every product inside int64_t. */
#define VERNIER_MAX_PINION_TEETH 1024U

/** @brief Constants derived from the two tooth counts. */
struct vernier_geometry
{
  uint32_t teeth_a;
  uint32_t teeth_b;
  /** gcd(nA, nB). */
  uint32_t gcd;
  /** Revolutions of pinion A in the unique range, nB / gcd. */
  uint32_t revolutions_a;
  /** Inverse of nA / gcd modulo nB / gcd. */
  uint32_t inverse;
};

/** @brief What two readings say about the gear. */
struct vernier_solution
{
  /** Revolution pinion A is in, 0 to revolutions_a - 1. */
  uint32_t revolution_a;
  /**
   * @brief How much further reading A is than reading B, in 1/65536 teeth.
   *
   * Zero for a perfect mechanism. Backlash, eccentricity and a wrong zero
   * phase show up here. It never exceeds gcd / 2 teeth, because a larger
   * disagreement is indistinguishable from a smaller one in a neighbouring
   * revolution.
   */
  int32_t mismatch;
};

/**
 * @brief Derive the constants for a pair of pinions.
 *
 * @retval 0 Success.
 * @retval -EINVAL A tooth count is out of range, or one divides the other, in
 *         which case the second pinion adds nothing to the range of the first.
 */
int vernier_geometry_init(struct vernier_geometry * geometry, uint32_t teeth_a, uint32_t teeth_b);

/**
 * @brief Find the revolution pinion A is in.
 *
 * @param geometry Constants from vernier_geometry_init().
 * @param a Reading of pinion A in 1/65536 teeth, from 0 to below nA teeth.
 * @param b Reading of pinion B in 1/65536 teeth. Any value congruent modulo nB
 *        teeth gives the same answer, so a corrected reading need not be
 *        wrapped first.
 * @param solution Destination for the result.
 */
void vernier_solve(
  const struct vernier_geometry * geometry, int64_t a, int64_t b,
  struct vernier_solution * solution);

#endif
