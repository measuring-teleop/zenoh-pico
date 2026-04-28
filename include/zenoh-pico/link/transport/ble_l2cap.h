//
// Copyright (c) 2026 ZettaScale Technology
//
// This program and the accompanying materials are made available under the
// terms of the Eclipse Public License 2.0 which is available at
// http://www.eclipse.org/legal/epl-2.0, or the Apache License, Version 2.0
// which is available at https://www.apache.org/licenses/LICENSE-2.0.
//
// SPDX-License-Identifier: EPL-2.0 OR Apache-2.0
//

#ifndef ZENOH_PICO_LINK_TRANSPORT_BLE_L2CAP_H
#define ZENOH_PICO_LINK_TRANSPORT_BLE_L2CAP_H

#include <stddef.h>
#include <stdint.h>

#include "zenoh-pico/config.h"

#if Z_FEATURE_LINK_BLE_L2CAP == 1

#include "zenoh-pico/collections/string.h"
#include "zenoh-pico/system/platform.h"

#ifdef __cplusplus
extern "C" {
#endif

// ---------------------------------------------------------------------------
// Schema & Config Keys
// ---------------------------------------------------------------------------

// Locator schema: "ble/AA:BB:CC:DD:EE:FF#psm=128&mtu=512"
// BLE_L2CAP_SCHEMA defined in link/endpoint.h

// Config key IDs (used in _z_str_intmap)
#define BLE_L2CAP_CONFIG_PSM_KEY       0x01
#define BLE_L2CAP_CONFIG_PSM_STR       "psm"
#define BLE_L2CAP_CONFIG_MTU_KEY       0x02
#define BLE_L2CAP_CONFIG_MTU_STR       "mtu"
#define BLE_L2CAP_CONFIG_ADDR_TYPE_KEY 0x03
#define BLE_L2CAP_CONFIG_ADDR_TYPE_STR "addr_type"
#define BLE_L2CAP_CONFIG_TOUT_KEY      0x04
#define BLE_L2CAP_CONFIG_TOUT_STR      "tout"

// Defaults
#define BLE_L2CAP_DEFAULT_PSM          0x0080   // First dynamic LE PSM
#define BLE_L2CAP_DEFAULT_MTU          512      // ESP32 max practical SDU
#define BLE_L2CAP_DEFAULT_TOUT_MS      10000
#define BLE_L2CAP_RUNTIME_RCVTIMEO_MS  100

// Address types
#define _Z_BLE_ADDR_TYPE_PUBLIC  0
#define _Z_BLE_ADDR_TYPE_RANDOM  1

// ---------------------------------------------------------------------------
// Socket Structure
// ---------------------------------------------------------------------------

#ifdef ZENOH_ESPIDF
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#endif
#ifdef ZENOH_ZEPHYR
#include <zephyr/kernel.h>
#endif

typedef struct {
    _z_sys_net_socket_t _sock;   // Platform socket (fd on Linux, unused on ESP32/Zephyr)
    char *_remote_addr;          // Remote BLE address string (heap-allocated)
    uint16_t _psm;               // Negotiated PSM
    uint16_t _mtu;               // Negotiated MTU (min of our/peer)
#ifdef ZENOH_ESPIDF
    void *_chan;                  // struct ble_l2cap_chan* (opaque to avoid NimBLE header dep)
    QueueHandle_t _rx_queue;     // FreeRTOS queue: incoming os_mbuf* SDUs
    SemaphoreHandle_t _tx_sem;   // Signaled on TX_UNSTALLED event
    SemaphoreHandle_t _conn_sem; // Signaled on COC_CONNECTED/COC_ACCEPT
    volatile uint16_t _conn_handle; // GAP connection handle
    volatile int _conn_status;   // 0 = success, nonzero = error from COC_CONNECTED
    volatile bool _connected;    // L2CAP channel is open
#endif
#ifdef ZENOH_ZEPHYR
    void *_chan;                 // struct bt_l2cap_le_chan* (opaque to avoid Zephyr BT header dep)
    void *_conn;                 // struct bt_conn* (Zephyr GAP connection ref-counted handle)
    struct k_msgq *_rx_queue;    // Zephyr message queue: incoming struct net_buf* SDUs
    struct k_sem *_tx_sem;       // Signaled on bt_l2cap_chan_ops.sent (or chan->status TX cleared)
    struct k_sem *_conn_sem;     // Signaled on l2cap connected/disconnected
    volatile int _conn_status;   // 0 = success, nonzero = error
    volatile bool _connected;    // L2CAP channel is open
#endif
} _z_ble_l2cap_socket_t;

// ---------------------------------------------------------------------------
// Platform-Specific Low-Level API
// ---------------------------------------------------------------------------
// Each platform (ESP-IDF, Linux) implements these functions.
// They are called by the link manager layer.

z_result_t _z_open_ble_l2cap(_z_ble_l2cap_socket_t *sock, const char *addr,
                              uint8_t addr_type, uint16_t psm, uint16_t mtu,
                              uint32_t tout_ms);

z_result_t _z_listen_ble_l2cap(_z_ble_l2cap_socket_t *sock, uint16_t psm,
                                uint16_t mtu, uint32_t tout_ms);

void _z_close_ble_l2cap(_z_ble_l2cap_socket_t *sock);

size_t _z_read_ble_l2cap(const _z_ble_l2cap_socket_t sock, uint8_t *ptr, size_t len);

size_t _z_send_ble_l2cap(const _z_ble_l2cap_socket_t sock, const uint8_t *ptr, size_t len);

// Per-socket read for transport read task (uses fd directly on Linux,
// global socket pointer on ESP-IDF)
size_t _z_ble_l2cap_read_socket(const _z_sys_net_socket_t socket, uint8_t *ptr, size_t len);

#ifdef ZENOH_ESPIDF
// Set the active BLE socket for _z_ble_l2cap_read_socket (ESP-IDF only,
// BLE is single-connection)
void _z_ble_l2cap_set_active_socket(_z_ble_l2cap_socket_t *sock);
#endif

#ifdef __cplusplus
}
#endif

#endif /* Z_FEATURE_LINK_BLE_L2CAP == 1 */

#endif /* ZENOH_PICO_LINK_TRANSPORT_BLE_L2CAP_H */
