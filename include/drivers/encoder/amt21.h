#ifndef FIBRIL_ZEPHYR_INCLUDE_DRIVERS_ENCODER_AMT21_H_
#define FIBRIL_ZEPHYR_INCLUDE_DRIVERS_ENCODER_AMT21_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <zephyr/device.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @file
 * @brief Diagnostics specific to the Same Sky (CUI Devices) AMT21x driver.
 *
 * The generic encoder class in @ref drivers/encoder.h reports only an aggregate
 * error count, because the ways a transaction can fail depend entirely on the
 * transport. The counters here name the failure modes of the AMT21 RS485
 * protocol, so they live in this driver-specific header rather than in the class
 * API.
 *
 * Statistics are only recorded when ``CONFIG_ENCODER_AMT21_STATS`` is
 * enabled. The types and functions below are always declared, so callers do not
 * need to guard their code; the accessors return @c -ENOTSUP instead.
 *
 * All counters are 32-bit and wrap around. Compare successive readings rather
 * than treating them as absolute totals.
 *
 * @defgroup encoder_amt21 AMT21x driver
 * @ingroup encoder_interface
 * @{
 */

/**
 * @brief Reason a transaction failed.
 */
enum amt21_error_cause {
  /** No response, or a response that stopped part way through. */
  AMT21_ERROR_TIMEOUT,
  /** The two check bits of the response did not match its data. */
  AMT21_ERROR_CHECKSUM,
  /** More bytes arrived than the transaction expected. */
  AMT21_ERROR_DESYNC,
  /** The echoed command byte was missing or did not match what was sent. */
  AMT21_ERROR_ECHO,
  /** The UART rejected a transmit or receive request. */
  AMT21_ERROR_BUS,
  /** Number of causes, for sizing arrays. */
  AMT21_ERROR_CAUSE_COUNT,
};

/**
 * @brief Per-encoder transaction statistics.
 *
 * These count events that belong to a single encoder, so a failing encoder can
 * be told apart from a failing bus.
 */
struct amt21_stats
{
  /** Transactions attempted, including retries. */
  uint32_t transactions;
  /** Transactions that produced a valid reading. */
  uint32_t successes;
  /** Failed transactions, indexed by @ref amt21_error_cause. */
  uint32_t errors[AMT21_ERROR_CAUSE_COUNT];
  /** Transactions that were retried. */
  uint32_t retries;
  /** Consecutive failures as of the most recent transaction. */
  uint32_t consecutive_errors;
  /** Largest number of consecutive failures observed. */
  uint32_t max_consecutive_errors;
  /** Cause of the most recent failure. */
  enum amt21_error_cause last_error;
  /** Timestamp of the most recent failure in milliseconds. */
  int64_t last_error_timestamp_ms;
};

/**
 * @brief Per-bus statistics.
 *
 * These count events that belong to the UART rather than to any one encoder.
 * Attributing them to an encoder would be misleading, since a single overrun
 * disturbs every transaction on the bus.
 */
struct amt21_bus_stats
{
  /** Scans of every encoder on the bus that ran to completion. */
  uint32_t scans;
  /** Poll interval boundaries dropped because a scan was still running. */
  uint32_t scans_skipped;
  /** Times reception was restarted after being stopped or resynchronised. */
  uint32_t rx_restarts;
  /** UART framing and parity errors reported by the driver. */
  uint32_t framing_errors;
  /** UART overrun errors reported by the driver. */
  uint32_t overrun_errors;
  /** Received bytes that did not belong to any transaction. */
  uint32_t stray_bytes;
  /** Wall time of the most recent completed scan, in microseconds. Includes
   *  time the poll thread spent preempted. Compare it with poll-interval-us:
   *  scans_skipped only says that a scan overran, not by how much. */
  uint32_t last_scan_us;
  /** Longest completed scan since the statistics were last cleared, in
   *  microseconds. */
  uint32_t max_scan_us;
};

/**
 * @brief One recorded transaction failure.
 *
 * The raw bytes are the useful part: they are what distinguishes a framing
 * desync from a checksum failure or a stray echo byte.
 */
struct amt21_error_record
{
  /** Timestamp of the failure in milliseconds. */
  int64_t timestamp_ms;
  /** RS485 node address of the encoder. */
  uint8_t node_addr;
  /** Command byte that was sent. */
  uint8_t command;
  /** Number of valid bytes in @ref amt21_error_record.rx_bytes. */
  uint8_t rx_len;
  /** Bytes that were received, truncated to the size of this field. */
  uint8_t rx_bytes[4];
  /** Reason the transaction failed. */
  enum amt21_error_cause cause;
};

/**
 * @brief Read the transaction statistics of an AMT21 encoder.
 *
 * @param dev AMT21 encoder device instance.
 * @param stats Destination for the statistics.
 * @retval 0 Success.
 * @retval -EINVAL @p dev is not an AMT21 encoder, or @p stats is NULL.
 * @retval -ENOTSUP ``CONFIG_ENCODER_AMT21_STATS`` is disabled.
 */
int amt21_get_stats(const struct device * dev, struct amt21_stats * stats);

/**
 * @brief Reset the transaction statistics of an AMT21 encoder.
 *
 * @param dev AMT21 encoder device instance.
 * @retval 0 Success.
 * @retval -EINVAL @p dev is not an AMT21 encoder.
 * @retval -ENOTSUP ``CONFIG_ENCODER_AMT21_STATS`` is disabled.
 */
int amt21_clear_stats(const struct device * dev);

/**
 * @brief Read back recorded transaction failures for an AMT21 encoder.
 *
 * Records are returned newest first. The log holds
 * ``CONFIG_ENCODER_AMT21_ERROR_LOG_SIZE`` entries and overwrites the
 * oldest one when full.
 *
 * @param dev AMT21 encoder device instance.
 * @param buf Destination array.
 * @param count Number of entries @p buf can hold.
 * @retval non-negative Number of records written to @p buf.
 * @retval -EINVAL @p dev is not an AMT21 encoder, or @p buf is NULL.
 * @retval -ENOTSUP The error log is disabled.
 */
int amt21_get_error_log(
  const struct device * dev, struct amt21_error_record * buf, size_t count);

/**
 * @brief Read the statistics of an AMT21 bus.
 *
 * @param bus_dev AMT21 bus device instance, the parent of the encoder nodes.
 * @param stats Destination for the statistics.
 * @retval 0 Success.
 * @retval -EINVAL @p bus_dev is not an AMT21 bus, or @p stats is NULL.
 * @retval -ENOTSUP ``CONFIG_ENCODER_AMT21_STATS`` is disabled.
 */
int amt21_bus_get_stats(const struct device * bus_dev, struct amt21_bus_stats * stats);

/**
 * @brief Reset the statistics of an AMT21 bus.
 *
 * @param bus_dev AMT21 bus device instance.
 * @retval 0 Success.
 * @retval -EINVAL @p bus_dev is not an AMT21 bus.
 * @retval -ENOTSUP ``CONFIG_ENCODER_AMT21_STATS`` is disabled.
 */
int amt21_bus_clear_stats(const struct device * bus_dev);

/**
 * @brief One of the bus's encoders whose address is set at run time.
 *
 * Each bus has ``CONFIG_ENCODER_AMT21_RUNTIME_SLOTS`` of them besides its
 * devicetree child nodes. A slot is an encoder-class device that reports no
 * data (-ENODATA) until amt21_slot_assign() gives it an address.
 *
 * @param bus_dev AMT21 bus device instance.
 * @param index Slot number, from 0.
 * @return The slot's device, or NULL when @p bus_dev is not an AMT21 bus or
 *         @p index is not below ``CONFIG_ENCODER_AMT21_RUNTIME_SLOTS``.
 */
const struct device * amt21_bus_slot(const struct device * bus_dev, uint8_t index);

/**
 * @brief Give a run-time slot its encoder, and start polling it.
 *
 * Once only: a slot keeps its address until the board restarts. The bus
 * starts polling the slot on its next scan; the turns counter is not polled
 * on every scan (no ``poll-turns``).
 *
 * @param dev A slot from amt21_bus_slot().
 * @param node_addr The encoder's node address, a multiple of 4 up to 0xFC.
 * @param resolution Single-turn resolution in bits, 12 or 14.
 * @param multiturn Whether the encoder counts turns.
 * @param centered Start between minus and plus half a revolution of the zero
 *        point, as the ``centered`` property. Single-turn only.
 * @retval 0 Success.
 * @retval -EINVAL @p dev is not a slot, or an argument is out of range, or
 *         both @p multiturn and @p centered are set.
 * @retval -EALREADY The slot was assigned before.
 * @retval -EADDRINUSE Another encoder on the bus has @p node_addr.
 * @retval -ENOMEM The bus has no room left in its poll list.
 */
int amt21_slot_assign(
  const struct device * dev, uint8_t node_addr, uint8_t resolution, bool multiturn,
  bool centered);

/** @} */

#ifdef __cplusplus
}
#endif

#endif
