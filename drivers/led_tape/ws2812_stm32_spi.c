/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 *
 * WS2812 tape on the MOSI pin of an STM32 SPI.
 *
 * A circular DMA runs over a buffer of two halves, and each half is refilled
 * while the other is being sent. A refill that comes late repeats the previous
 * piece's colours for one frame; it does not stretch the bit timing, which a
 * transfer restarted from software would.
 */

#define DT_DRV_COMPAT fibril_stm32_ws2812_spi

#include <errno.h>

#include <drivers/led_tape.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/clock_control/stm32_clock_control.h>
#include <zephyr/drivers/dma.h>
#include <zephyr/drivers/dma/dma_stm32.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include <stm32_ll_spi.h>

#include "ws2812_stream.h"

LOG_MODULE_REGISTER(led_tape_ws2812, CONFIG_LED_TAPE_LOG_LEVEL);

/* The WS2812 wants a high level of 0.4 us for a 0 and 0.8 us for a 1, within
 * 0.15 us. One and two SPI bits meet both between these rates.
 */
#define SPI_HZ_MIN 2200000U
#define SPI_HZ_MAX 3000000U

#define HALF_SLOTS CONFIG_LED_TAPE_WS2812_STM32_HALF_LEDS
#define HALF_BYTES (HALF_SLOTS * WS2812_BYTES_PER_LED)

struct ws2812_config
{
  const struct pinctrl_dev_config * pincfg;
  struct stm32_pclken pclken;
  SPI_TypeDef * spi;
  const struct device * dma;
  uint32_t dma_channel;
  uint32_t dma_slot;
  uint32_t dma_channel_config;
  struct led_tape_rgb16 * pixels;
  uint16_t chain_length;
  uint16_t reset_us;
};

struct ws2812_data
{
  struct k_spinlock lock;
  struct ws2812_stream stream;
  bool running;
  /* The half filled last had nothing of a frame in it. */
  bool idle;
  uint8_t buffer[2][HALF_BYTES];
};

static void ws2812_dma_callback(
  const struct device * dma, void * user_data, uint32_t channel, int status)
{
  const struct device * dev = user_data;
  const struct ws2812_config * config = dev->config;
  struct ws2812_data * data = dev->data;
  k_spinlock_key_t key;
  bool active;

  /* Behind a DMAMUX these are the DMA controller and the mux's channel, a pair
   * that does not name a channel of either.
   */
  ARG_UNUSED(dma);
  ARG_UNUSED(channel);

  key = k_spin_lock(&data->lock);

  if (!data->running) {
    k_spin_unlock(&data->lock, key);
    return;
  }

  if (status < 0) {
    /* The DMA has stopped itself. The next write starts it again. */
    data->running = false;
    data->stream.slot = 0U;
    data->stream.dirty = true;
    k_spin_unlock(&data->lock, key);
    LOG_ERR("%s: DMA error (%d)", dev->name, status);
    return;
  }

  active = ws2812_stream_fill(
    &data->stream, data->buffer[(status == DMA_STATUS_BLOCK) ? 0 : 1], HALF_SLOTS);

  /* With this half idle and the one before it idle and being sent now, the last
   * frame is out and the line is low.
   */
  if (!active && data->idle) {
    (void)dma_stop(config->dma, config->dma_channel);
    data->running = false;
  }
  data->idle = !active;

  k_spin_unlock(&data->lock, key);
}

/* Call with the lock held. */
static int ws2812_kick(const struct device * dev)
{
  const struct ws2812_config * config = dev->config;
  struct ws2812_data * data = dev->data;
  int ret;

  if (data->running || !ws2812_stream_pending(&data->stream)) {
    return 0;
  }

  struct dma_block_config block = {
    .source_address = (uint32_t)data->buffer,
    .dest_address = LL_SPI_DMA_GetRegAddr(config->spi),
    .block_size = sizeof(data->buffer),
    .source_addr_adj = DMA_ADDR_ADJ_INCREMENT,
    .dest_addr_adj = DMA_ADDR_ADJ_NO_CHANGE,
    .source_reload_en = 1U,
    .dest_reload_en = 1U,
  };
  struct dma_config dma_cfg = {
    .dma_slot = config->dma_slot,
    .channel_direction = MEMORY_TO_PERIPHERAL,
    .channel_priority = STM32_DMA_CONFIG_PRIORITY(config->dma_channel_config),
    .source_data_size = 1U,
    .dest_data_size = 1U,
    .source_burst_length = 1U,
    .dest_burst_length = 1U,
    .block_count = 1U,
    .head_block = &block,
    .dma_callback = ws2812_dma_callback,
    .user_data = (void *)dev,
  };

  ret = dma_config(config->dma, config->dma_channel, &dma_cfg);
  if (ret < 0) {
    return ret;
  }

  (void)ws2812_stream_fill(&data->stream, data->buffer[0], HALF_SLOTS);
  data->idle = !ws2812_stream_fill(&data->stream, data->buffer[1], HALF_SLOTS);

  ret = dma_start(config->dma, config->dma_channel);
  data->running = (ret == 0);

  return ret;
}

static int ws2812_write(
  const struct device * dev, size_t first, const struct led_tape_rgb16 * colors, size_t count)
{
  struct ws2812_data * data = dev->data;
  k_spinlock_key_t key = k_spin_lock(&data->lock);
  int ret = ws2812_stream_write(&data->stream, first, colors, count);

  if (ret == 0) {
    ret = ws2812_kick(dev);
  }

  k_spin_unlock(&data->lock, key);

  return ret;
}

static int ws2812_set_length(const struct device * dev, size_t length)
{
  struct ws2812_data * data = dev->data;
  k_spinlock_key_t key = k_spin_lock(&data->lock);
  int ret = ws2812_stream_set_length(&data->stream, length);

  if (ret == 0) {
    ret = ws2812_kick(dev);
  }

  k_spin_unlock(&data->lock, key);

  return ret;
}

static int ws2812_set_dither(const struct device * dev, uint8_t bits)
{
  struct ws2812_data * data = dev->data;
  k_spinlock_key_t key = k_spin_lock(&data->lock);
  int ret = ws2812_stream_set_dither(&data->stream, bits);

  if (ret == 0) {
    ret = ws2812_kick(dev);
  }

  k_spin_unlock(&data->lock, key);

  return ret;
}

static size_t ws2812_get_capacity(const struct device * dev)
{
  const struct ws2812_config * config = dev->config;

  return config->chain_length;
}

static const struct led_tape_driver_api ws2812_api = {
  .write = ws2812_write,
  .set_length = ws2812_set_length,
  .set_dither = ws2812_set_dither,
  .get_capacity = ws2812_get_capacity,
};

static int ws2812_init(const struct device * dev)
{
  const struct ws2812_config * config = dev->config;
  struct ws2812_data * data = dev->data;
  const struct device * clock = DEVICE_DT_GET(STM32_CLOCK_CONTROL_NODE);
  uint32_t source_hz;
  uint32_t spi_hz = 0U;
  uint32_t br;
  k_spinlock_key_t key;
  int ret;

  if (!device_is_ready(config->dma)) {
    LOG_ERR("%s: DMA not ready", dev->name);
    return -ENODEV;
  }

  ret = clock_control_on(clock, (clock_control_subsys_t)&config->pclken);
  if (ret < 0) {
    LOG_ERR("%s: could not enable the SPI clock (%d)", dev->name, ret);
    return ret;
  }

  ret = clock_control_get_rate(clock, (clock_control_subsys_t)&config->pclken, &source_hz);
  if (ret < 0) {
    LOG_ERR("%s: could not read the SPI clock rate (%d)", dev->name, ret);
    return ret;
  }

  /* CR1.BR divides by 2^(BR + 1). */
  for (br = 0U; br < 8U; br++) {
    spi_hz = source_hz >> (br + 1U);
    if (spi_hz <= SPI_HZ_MAX) {
      break;
    }
  }
  if (br == 8U || spi_hz < SPI_HZ_MIN) {
    LOG_ERR(
      "%s: no divider of %u Hz gives %u to %u Hz", dev->name, source_hz, SPI_HZ_MIN, SPI_HZ_MAX);
    return -EINVAL;
  }

  LL_SPI_Disable(config->spi);
  LL_SPI_SetMode(config->spi, LL_SPI_MODE_MASTER);
  LL_SPI_SetNSSMode(config->spi, LL_SPI_NSS_SOFT);
  LL_SPI_SetTransferDirection(config->spi, LL_SPI_HALF_DUPLEX_TX);
  LL_SPI_SetDataWidth(config->spi, LL_SPI_DATAWIDTH_8BIT);
  LL_SPI_SetTransferBitOrder(config->spi, LL_SPI_MSB_FIRST);
  LL_SPI_SetClockPolarity(config->spi, LL_SPI_POLARITY_LOW);
  LL_SPI_SetClockPhase(config->spi, LL_SPI_PHASE_2EDGE);
  LL_SPI_SetBaudRatePrescaler(config->spi, br << SPI_CR1_BR_Pos);
  LL_SPI_EnableDMAReq_TX(config->spi);
  LL_SPI_Enable(config->spi);

  /* After the SPI drives its output, so that the tape never sees the pin as an
   * undriven alternate function.
   */
  ret = pinctrl_apply_state(config->pincfg, PINCTRL_STATE_DEFAULT);
  if (ret < 0) {
    LOG_ERR("%s: could not apply pinctrl state (%d)", dev->name, ret);
    return ret;
  }

  ws2812_stream_init(
    &data->stream, config->pixels, config->chain_length,
    (uint16_t)DIV_ROUND_UP(
      (uint64_t)config->reset_us * spi_hz, 8ULL * WS2812_BYTES_PER_LED * USEC_PER_SEC));

  /* Turns off whatever the tape kept from before a reset. */
  key = k_spin_lock(&data->lock);
  ret = ws2812_kick(dev);
  k_spin_unlock(&data->lock, key);
  if (ret < 0) {
    LOG_ERR("%s: could not start the DMA (%d)", dev->name, ret);
  }

  return ret;
}

#define WS2812_INIT(inst)                                                                \
  BUILD_ASSERT(                                                                          \
    IN_RANGE(DT_INST_PROP(inst, chain_length), 1, 4096), "chain-length out of range");   \
  BUILD_ASSERT(IN_RANGE(DT_INST_PROP(inst, reset_us), 50, 10000), "reset-us out of range"); \
                                                                                         \
  PINCTRL_DT_INST_DEFINE(inst);                                                          \
                                                                                         \
  static struct led_tape_rgb16 ws2812_pixels_##inst[DT_INST_PROP(inst, chain_length)];   \
                                                                                         \
  static const struct ws2812_config ws2812_config_##inst = {                             \
    .pincfg = PINCTRL_DT_INST_DEV_CONFIG_GET(inst),                                      \
    .pclken = STM32_CLOCK_INFO(0, DT_DRV_INST(inst)),                                    \
    .spi = (SPI_TypeDef *)DT_INST_REG_ADDR(inst),                                        \
    .dma = DEVICE_DT_GET(DT_INST_DMAS_CTLR_BY_NAME(inst, tx)),                           \
    .dma_channel = DT_INST_DMAS_CELL_BY_NAME(inst, tx, channel),                         \
    .dma_slot = DT_INST_DMAS_CELL_BY_NAME(inst, tx, slot),                               \
    .dma_channel_config = DT_INST_DMAS_CELL_BY_NAME(inst, tx, channel_config),           \
    .pixels = ws2812_pixels_##inst,                                                      \
    .chain_length = DT_INST_PROP(inst, chain_length),                                    \
    .reset_us = DT_INST_PROP(inst, reset_us),                                            \
  };                                                                                     \
                                                                                         \
  static struct ws2812_data ws2812_data_##inst;                                          \
                                                                                         \
  DEVICE_DT_INST_DEFINE(                                                                 \
    inst, ws2812_init, NULL, &ws2812_data_##inst, &ws2812_config_##inst, POST_KERNEL,    \
    CONFIG_LED_TAPE_INIT_PRIORITY, &ws2812_api);

DT_INST_FOREACH_STATUS_OKAY(WS2812_INIT)
