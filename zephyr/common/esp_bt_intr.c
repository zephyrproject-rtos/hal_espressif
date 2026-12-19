/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) Co., Ltd.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <zephyr/kernel.h>
#include <zephyr/irq.h>
#include <zephyr/devicetree.h>
#include <zephyr/sys/util.h>
#include <soc/soc_caps.h>
#include <esp_attr.h>
#include <esp_cpu.h>
#include <esp_rom_sys.h>

#include "esp_bt_intr.h"

#define BT_INTC_NODE DT_NODELABEL(intc)

/* CPU line of the Bluetooth controller; level 3 on Xtensa */
#if defined(CONFIG_SOC_SERIES_ESP32S3)
#define BT_INTR_LINE 23
#else
#define BT_INTR_LINE 22
#endif

/* Priority of the line on SoCs that set it per line, as the controller asks for level 3 */
#define BT_INTR_PRIORITY 3

/* Line a freed source is routed to: the intmux key line, which never takes a source */
#define BT_INTR_UNROUTED DT_IRQ(DT_NODELABEL(intmux), irq)

#define BT_RESERVED_LINE_BIT(node_id, prop, idx) BIT(DT_PROP_BY_IDX(node_id, prop, idx)) |
BUILD_ASSERT(((DT_FOREACH_PROP_ELEM(BT_INTC_NODE, reserved_lines, BT_RESERVED_LINE_BIT) 0U) &
	      BIT(BT_INTR_LINE)) != 0U,
	     "the Bluetooth CPU line must be listed in the intc reserved-lines");

/* Sources the controllers allocate at once: 3 on esp32s31 (BT_MAC, LP_TIMER, BT_MAC_INT1) */
#define BT_INTR_MAX_SOURCES 4

struct bt_intr {
	intr_handler_t handler;
	void *arg;
	int source;
	int core;
	bool enabled;
};

/* In DRAM: the ISR reads it with the flash cache possibly off */
static DRAM_ATTR struct bt_intr bt_intr[BT_INTR_MAX_SOURCES];
static bool bt_intr_connected;

/* Protects bt_intr[] and the routes; not irq_lock(), the SMP global lock */
static struct k_spinlock bt_intr_lock;

static inline uint32_t bt_intr_status_base(void)
{
#if DT_REG_HAS_IDX(BT_INTC_NODE, 3)
	if (esp_cpu_get_core_id() != 0) {
		return DT_REG_ADDR_BY_IDX(BT_INTC_NODE, 3);
	}
#endif
	return DT_REG_ADDR_BY_IDX(BT_INTC_NODE, 1);
}

static void IRAM_ATTR bt_intr_isr(const void *unused)
{
	int core = esp_cpu_get_core_id();
	uint32_t base = bt_intr_status_base();

	ARG_UNUSED(unused);

	for (size_t i = 0; i < ARRAY_SIZE(bt_intr); i++) {
		const struct bt_intr *e = &bt_intr[i];

		if ((e->handler == NULL) || !e->enabled) {
			continue;
		}
		/* STATUS shows every source; only take those routed to this core */
		if (e->core != core) {
			continue;
		}
		if ((sys_read32(base + ((uint32_t)e->source / 32U) * 4U) &
		     BIT((uint32_t)e->source % 32U)) != 0U) {
			e->handler(e->arg);
		}
	}
}

int esp_bt_intr_alloc(int source, intr_handler_t handler, void *arg, void **handle)
{
	k_spinlock_key_t key;
	struct bt_intr *e = NULL;

	if ((handler == NULL) || (handle == NULL)) {
		return -EINVAL;
	}

	key = k_spin_lock(&bt_intr_lock);
	for (size_t i = 0; i < ARRAY_SIZE(bt_intr); i++) {
		if (bt_intr[i].handler == NULL) {
			e = &bt_intr[i];
			break;
		}
	}
	if (e == NULL) {
		k_spin_unlock(&bt_intr_lock, key);
		__ASSERT(false, "esp_bt_intr: no free slot for source %d", source);
		return -ENOMEM;
	}

	if (!bt_intr_connected) {
#if SOC_CPU_HAS_FLEXIBLE_INTC
		esp_cpu_intr_set_priority(BT_INTR_LINE, BT_INTR_PRIORITY);
		esp_cpu_intr_set_type(BT_INTR_LINE, ESP_CPU_INTR_TYPE_LEVEL);
#endif
		/* Priority 0 keeps the line priority set above */
		IRQ_CONNECT(BT_INTR_LINE, 0, bt_intr_isr, NULL, 0);
		bt_intr_connected = true;
	}

	/* Unrouted until esp_bt_intr_enable(), so it cannot hold the shared line */
	e->source = source;
	e->core = esp_cpu_get_core_id();
	e->arg = arg;
	e->enabled = false;
	e->handler = handler;
	esp_rom_route_intr_matrix(e->core, source, BT_INTR_UNROUTED);
	k_spin_unlock(&bt_intr_lock, key);

	*handle = e;

	return 0;
}

void esp_bt_intr_free(void *handle)
{
	struct bt_intr *e = handle;
	k_spinlock_key_t key;

	if (e == NULL) {
		return;
	}

	esp_bt_intr_disable(e);

	key = k_spin_lock(&bt_intr_lock);
	e->handler = NULL;
	k_spin_unlock(&bt_intr_lock, key);
}

void IRAM_ATTR esp_bt_intr_enable(void *handle)
{
	struct bt_intr *e = handle;
	k_spinlock_key_t key;
	int core;

	if (e == NULL) {
		return;
	}

	key = k_spin_lock(&bt_intr_lock);
	/* Under SMP the source moves to this core, where irq_enable() unmasks the line */
	core = esp_cpu_get_core_id();
	if (e->core != core) {
		esp_rom_route_intr_matrix(e->core, e->source, BT_INTR_UNROUTED);
		e->core = core;
	}
	esp_rom_route_intr_matrix(e->core, e->source, BT_INTR_LINE);
	e->enabled = true;
	irq_enable(BT_INTR_LINE);
	k_spin_unlock(&bt_intr_lock, key);
}

void IRAM_ATTR esp_bt_intr_disable(void *handle)
{
	struct bt_intr *e = handle;
	bool any = false;
	k_spinlock_key_t key;

	if (e == NULL) {
		return;
	}

	key = k_spin_lock(&bt_intr_lock);
	/*
	 * Unroute the source: left on the line, a disabled source that still
	 * asserts is skipped by the ISR and keeps the line pending.
	 */
	esp_rom_route_intr_matrix(e->core, e->source, BT_INTR_UNROUTED);
	e->enabled = false;
	for (size_t i = 0; i < ARRAY_SIZE(bt_intr); i++) {
		any = any || ((bt_intr[i].handler != NULL) && bt_intr[i].enabled);
	}
	if (!any) {
		irq_disable(BT_INTR_LINE);
	}
	k_spin_unlock(&bt_intr_lock, key);
}
