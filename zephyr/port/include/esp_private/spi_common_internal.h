/*
 * SPDX-FileCopyrightText: 2024-2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Minimal stub for Zephyr to satisfy esp_psram_impl_quad.c include.
 * The full ESP-IDF SPI driver is not used in Zephyr.
 * When CONFIG_SPIRAM_OCCUPY_NO_HOST is defined, spicommon_periph_claim()
 * is not called, so we only need the type definitions.
 */

#pragma once

#include <stdint.h>
#include "soc/soc_caps.h"
#include "hal/spi_types.h"
#include "soc/spi_reg.h"
#include "soc/spi_pins.h"

#if SOC_PAU_SUPPORTED
#include "soc/regdma.h"
#include "soc/retention_periph_defs.h"

typedef struct {
	const periph_retention_module_t module_id;
	const regdma_entries_config_t *entry_array;
	uint32_t array_size;
} spi_reg_retention_info_t;

extern const spi_reg_retention_info_t spi_reg_retention_info[SOC_SPI_PERIPH_NUM - 1];
#endif
