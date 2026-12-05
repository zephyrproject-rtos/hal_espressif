/*
 * SPDX-FileCopyrightText: 2022-2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <string.h>
#include <stdio.h>
/* Zephyr: soc_caps.h must be included before os_mbuf.h to define SOC_ESP_NIMBLE_CONTROLLER */
#include "soc/soc_caps.h"
#include "os/os_mbuf.h"
#include "esp_hci_transport.h"
#include "esp_hci_internal.h"
#include "esp_hci_driver.h"
#include "esp_bt.h"
#include <zephyr/kernel.h>

typedef struct {
    hci_driver_forward_fn *forward_cb;
    const esp_vhci_host_callback_t *host_recv_cb;
} hci_driver_vhci_env_t;

static hci_driver_vhci_env_t s_hci_driver_vhci_env;

static inline void hci_driver_vhci_notify_send_available(void)
{
    const esp_vhci_host_callback_t *host_recv_cb = s_hci_driver_vhci_env.host_recv_cb;
    if (host_recv_cb && host_recv_cb->notify_host_send_available) {
        host_recv_cb->notify_host_send_available();
    }
}

#define HCI_DRIVER_VHCI_C2H_HEAP_SIZE 2048
#define HCI_DRIVER_VHCI_C2H_ALLOC_WAIT_MS 100

K_HEAP_DEFINE(hci_driver_vhci_c2h_heap, HCI_DRIVER_VHCI_C2H_HEAP_SIZE);

static uint8_t *
hci_driver_vhci_c2h_alloc(uint16_t len, bool *from_pool)
{
    uint8_t *buf;

    *from_pool = true;
    buf = k_heap_alloc(&hci_driver_vhci_c2h_heap, len, K_NO_WAIT);
    if (buf != NULL) {
        return buf;
    }

    buf = k_malloc(len);
    if (buf != NULL) {
        *from_pool = false;
        return buf;
    }

    if (k_can_yield()) {
        buf = k_heap_alloc(&hci_driver_vhci_c2h_heap, len,
                           K_MSEC(HCI_DRIVER_VHCI_C2H_ALLOC_WAIT_MS));
    }

    return buf;
}

static void
hci_driver_vhci_c2h_free(uint8_t *buf, bool from_pool)
{
    if (from_pool) {
        k_heap_free(&hci_driver_vhci_c2h_heap, buf);
    } else {
        k_free(buf);
    }
}

static int
hci_driver_vhci_controller_tx(hci_driver_data_type_t data_type, uint8_t *data, uint32_t length)
{
    int rc;
    bool from_pool;
    uint16_t buf_len = length + 1;
    uint8_t *buf = hci_driver_vhci_c2h_alloc(buf_len, &from_pool);
    struct os_mbuf *om;

    if (data_type == HCI_DRIVER_TYPE_ACL) {
        om = (struct os_mbuf *)data;
        if (buf != NULL) {
            buf[0] = HCI_DRIVER_TYPE_ACL;
            os_mbuf_copydata(om, 0, length, &buf[1]);
        }
        os_mbuf_free_chain(om);
    } else if (data_type == HCI_DRIVER_TYPE_EVT) {
        if (buf != NULL) {
            buf[0] = HCI_DRIVER_TYPE_EVT;
            memcpy(&buf[1], data, length);
        }
        r_ble_hci_trans_buf_free(data);
    } else if (data_type == HCI_DRIVER_TYPE_ISO) {
        if (buf != NULL) {
            buf[0] = HCI_DRIVER_TYPE_ISO;
            memcpy(&buf[1], data, length);
        }
        k_free(data);
    }

    if (buf == NULL) {
        printk("vhci: no memory for HCI packet type %u, %u bytes dropped\n",
               (unsigned int)data_type, (unsigned int)length);
        return -ENOMEM;
    }

    rc = s_hci_driver_vhci_env.forward_cb(data_type, buf, buf_len, HCI_DRIVER_DIR_C2H);
    hci_driver_vhci_c2h_free(buf, from_pool);

    return rc;
}

#define HCI_DRIVER_VHCI_ACL_ALLOC_RETRIES 50
#define HCI_DRIVER_VHCI_ACL_ALLOC_WAIT_MS 2

static struct os_mbuf *
hci_driver_vhci_acl_alloc(uint32_t length)
{
    struct os_mbuf *om = NULL;

    for (int i = 0; i < HCI_DRIVER_VHCI_ACL_ALLOC_RETRIES; i++) {
        om = os_msys_get_pkthdr(length, ESP_HCI_INTERNAL_ACL_MBUF_LEADINGSPCAE);
        if ((om != NULL) || !k_can_yield()) {
            break;
        }
        k_msleep(HCI_DRIVER_VHCI_ACL_ALLOC_WAIT_MS);
    }

    return om;
}

static int
hci_driver_vhci_host_tx(hci_driver_data_type_t data_type, uint8_t *data, uint32_t length)
{
    int rc = -ENOMEM;
    uint8_t *cmd;
    struct os_mbuf *om;

    if (data_type == HCI_DRIVER_TYPE_ACL) {
        om = hci_driver_vhci_acl_alloc(length);
        if (om == NULL) {
            printk("vhci: no mbuf for ACL data, %u bytes dropped\n", (unsigned int)length);
            goto out;
        }
        if (os_mbuf_append(om, &data[1], length - 1) != 0) {
            os_mbuf_free_chain(om);
            printk("vhci: ACL append failed, %u bytes dropped\n", (unsigned int)length);
            goto out;
        }
        data = (uint8_t *)om;
    } else if (data_type == HCI_DRIVER_TYPE_CMD) {
        cmd = r_ble_hci_trans_buf_alloc(ESP_HCI_INTERNAL_BUF_CMD);
        if (cmd == NULL) {
            printk("vhci: no buffer for HCI command, dropped\n");
            goto out;
        }
        memcpy(cmd, data + 1, length - 1);
        data = cmd;
    }

    rc = s_hci_driver_vhci_env.forward_cb(data_type, data, length, HCI_DRIVER_DIR_H2C);

out:
    hci_driver_vhci_notify_send_available();

    return rc;
}

static int
hci_driver_vhci_tx(hci_driver_data_type_t data_type, uint8_t *data, uint32_t length,
                   hci_driver_direction_t dir)
{
    int rc;

    if (dir == HCI_DRIVER_DIR_C2H) {
        rc = hci_driver_vhci_controller_tx(data_type, data, length);
    } else {
        rc = hci_driver_vhci_host_tx(data_type, data, length);
    }
    return rc;
}

static int
hci_driver_vhci_init(hci_driver_forward_fn *cb)
{
    memset(&s_hci_driver_vhci_env, 0, sizeof(hci_driver_vhci_env_t));
    s_hci_driver_vhci_env.forward_cb = cb;
    return 0;
}

static void
hci_driver_vhci_deinit(void)
{
    memset(&s_hci_driver_vhci_env, 0, sizeof(hci_driver_vhci_env_t));
}

hci_driver_ops_t hci_driver_vhci_ops = {
    .hci_driver_tx = hci_driver_vhci_tx,
    .hci_driver_init = hci_driver_vhci_init,
    .hci_driver_deinit = hci_driver_vhci_deinit,
};

/* Special APIs declared in the `esp_bt.h'. */
static int
hci_driver_vhci_host_recv_cb(hci_trans_pkt_ind_t type, uint8_t *data, uint16_t len)
{
    static const esp_vhci_host_callback_t *host_recv_cb;

    host_recv_cb = s_hci_driver_vhci_env.host_recv_cb;
    if (host_recv_cb) {
        return host_recv_cb->notify_host_recv(data, len);
    }

    return -1;
}

esp_err_t
esp_vhci_host_register_callback(const esp_vhci_host_callback_t *callback)
{
    if (esp_bt_controller_get_status() != ESP_BT_CONTROLLER_STATUS_ENABLED) {
        return ESP_FAIL;
    }

    s_hci_driver_vhci_env.host_recv_cb = callback;
    if(hci_transport_host_callback_register(hci_driver_vhci_host_recv_cb)) {
        s_hci_driver_vhci_env.host_recv_cb = NULL;
        return ESP_FAIL;
    }

    hci_driver_vhci_notify_send_available();

    return ESP_OK;
}

void
esp_vhci_host_send_packet(uint8_t *data, uint16_t len)
{
    if (esp_bt_controller_get_status() != ESP_BT_CONTROLLER_STATUS_ENABLED) {
        return;
    }

    hci_driver_vhci_tx(data[0], data, len, HCI_DRIVER_DIR_H2C);
}

bool
esp_vhci_host_check_send_available(void)
{
    return true;
}
