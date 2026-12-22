#ifndef FIBRIL_ZEPHYR_INCLUDE_DRIVERS_ENCODER_VERNIER_H_
#define FIBRIL_ZEPHYR_INCLUDE_DRIVERS_ENCODER_VERNIER_H_

#include <stdint.h>

#include <zephyr/device.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @file
 * @brief Diagnostics and run-time slots of the vernier encoder driver.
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

/** @brief What the devicetree properties of the same names say, for a run-time slot. */
struct vernier_slot_config
{
  /** Encoders on pinion A and pinion B. */
  const struct device * inputs[2];
  /** Teeth of pinion A and pinion B. */
  uint16_t input_teeth[2];
  /** Teeth of the gear whose position is reported. */
  uint16_t gear_teeth;
  /**
   * @brief Single-turn reading of each input while the gear is at its zero, in
   *        counts of that input.
   */
  uint32_t input_zero_counts[2];
  /** Largest disagreement accepted, in thousandths of a gear tooth, 1 to 500. */
  uint16_t max_mismatch_millitooth;
  /** Samples in a row that must agree before a position is established, 1 to 100. */
  uint8_t confirm_samples;
};

/**
 * @brief The run-time slot numbered @p index.
 *
 * A slot is an encoder-class device that reports no data (-ENODATA) until
 * vernier_slot_assign() gives it its inputs.
 *
 * @param index Slot number, from 0.
 * @return The slot's device, or NULL when @p index is not below
 *         ``CONFIG_ENCODER_VERNIER_RUNTIME_SLOTS``.
 */
const struct device * vernier_slot(uint8_t index);

/**
 * @brief Give a run-time slot its inputs and tooth counts.
 *
 * Once only: a slot keeps them until the board restarts. A refused call leaves
 * the slot unassigned.
 *
 * @param dev A slot from vernier_slot().
 * @param slot_config What to assign. Copied.
 * @retval 0 Success.
 * @retval -EINVAL @p dev is not a slot, a value is out of range, both inputs
 *         are the same encoder, or the tooth counts cannot form a vernier.
 * @retval -EALREADY The slot was assigned before.
 * @retval -ENODEV An input is not ready.
 * @retval negative_errno An input has no single-turn position.
 */
int vernier_slot_assign(const struct device * dev, const struct vernier_slot_config * slot_config);

/** @} */

#ifdef __cplusplus
}
#endif

#endif
