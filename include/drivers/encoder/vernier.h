#ifndef FIBRIL_ZEPHYR_INCLUDE_DRIVERS_ENCODER_VERNIER_H_
#define FIBRIL_ZEPHYR_INCLUDE_DRIVERS_ENCODER_VERNIER_H_

#include <stdint.h>

#include <zephyr/device.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @file
 * @brief Diagnostics specific to the vernier encoder driver.
 *
 * The generic encoder class in @ref drivers/encoder.h says whether the position
 * can be used. The values here say how much margin the mechanism has left, which
 * is what bring-up and the choice of max-mismatch-millitooth need.
 *
 * @defgroup encoder_vernier Vernier encoder driver
 * @ingroup encoder_interface
 * @{
 */

/** @brief State of the comparison between the two pinions. */
struct vernier_diagnostics
{
  /**
   * @brief Latest disagreement of the two pinions, in thousandths of a gear tooth.
   *
   * Positive when input A reads further than input B. The skew between the two
   * readings is already taken out.
   */
  int32_t mismatch_millitooth;
  /**
   * @brief Largest magnitude of the disagreement since the last clear, in
   *        thousandths of a gear tooth.
   */
  uint32_t max_mismatch_millitooth;
  /** Time from the latest reading of input A to that of input B, in microseconds. */
  int32_t skew_us;
  /** Samples dropped because the disagreement exceeded max-mismatch-millitooth. */
  uint32_t mismatch_rejects;
  /**
   * @brief Samples dropped because they put pinion A in another revolution than
   *        the one its own motion leads to.
   */
  uint32_t revolution_rejects;
};

/**
 * @brief Read the diagnostics.
 *
 * All counters wrap around.
 *
 * @param dev Vernier encoder device.
 * @param diagnostics Destination.
 * @retval 0 Success.
 * @retval -EINVAL @p dev is not a vernier encoder, or @p diagnostics is NULL.
 */
int vernier_get_diagnostics(
  const struct device * dev, struct vernier_diagnostics * diagnostics);

/**
 * @brief Zero the diagnostics.
 *
 * @param dev Vernier encoder device.
 * @retval 0 Success.
 * @retval -EINVAL @p dev is not a vernier encoder.
 */
int vernier_clear_diagnostics(const struct device * dev);

/** @} */

#ifdef __cplusplus
}
#endif

#endif
