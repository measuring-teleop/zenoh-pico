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

#include "zenoh-pico/link/transport/ble_l2cap.h"

#if Z_FEATURE_LINK_BLE_L2CAP == 1 && defined(ZENOH_ESPIDF)

#include <string.h>
#include <unistd.h>

#include <esp_log.h>
#include <esp_vfs_eventfd.h>
#include <host/ble_gap.h>
#include <host/ble_l2cap.h>
#include <nimble/nimble_port.h>
#include <os/os_mbuf.h>

#include "zenoh-pico/utils/logging.h"

static const char *TAG = "zenoh_ble_l2cap";

// Number of receive buffers to pre-arm on COC_ACCEPT.
// Each ble_l2cap_recv_ready() grants 1 L2CAP credit to the remote peer.
// WARNING: NimBLE may suppress FC Credit PDUs when many buffers are pre-armed.
// Use 1 for stop-and-wait (reliable FC Credit replenishment per PDU).
#define BLE_L2CAP_INITIAL_CREDITS 1

// ---------------------------------------------------------------------------
// os_mbuf helpers
// ---------------------------------------------------------------------------

static struct os_mbuf *_z_alloc_sdu_rx(uint16_t mtu) {
    struct os_mbuf *sdu = os_msys_get_pkthdr(mtu, 0);
    return sdu;  // NULL if pool exhausted
}

// ---------------------------------------------------------------------------
// BLE address parsing: "AA:BB:CC:DD:EE:FF" -> ble_addr_t
// ---------------------------------------------------------------------------

static z_result_t _z_parse_ble_addr(const char *str, ble_addr_t *out, uint8_t addr_type) {
    unsigned int b[6];
    if (sscanf(str, "%02x:%02x:%02x:%02x:%02x:%02x",
               &b[5], &b[4], &b[3], &b[2], &b[1], &b[0]) != 6) {
        // Try uppercase
        if (sscanf(str, "%02X:%02X:%02X:%02X:%02X:%02X",
                   &b[5], &b[4], &b[3], &b[2], &b[1], &b[0]) != 6) {
            return _Z_ERR_GENERIC;
        }
    }
    for (int i = 0; i < 6; i++) {
        out->val[i] = (uint8_t)b[i];
    }
    out->type = (addr_type == _Z_BLE_ADDR_TYPE_RANDOM)
                    ? BLE_ADDR_RANDOM
                    : BLE_ADDR_PUBLIC;
    return _Z_RES_OK;
}

// ---------------------------------------------------------------------------
// L2CAP event callback (runs on NimBLE host task)
// ---------------------------------------------------------------------------

static int _z_l2cap_event_cb(struct ble_l2cap_event *event, void *arg) {
    _z_ble_l2cap_socket_t *sock = (_z_ble_l2cap_socket_t *)arg;

    switch (event->type) {
        case BLE_L2CAP_EVENT_COC_CONNECTED: {
            sock->_conn_status = event->connect.status;
            if (event->connect.status == 0) {
                sock->_chan = event->connect.chan;
                sock->_conn_handle = event->connect.conn_handle;
                sock->_connected = true;

                struct ble_l2cap_chan_info info;
                if (ble_l2cap_get_chan_info(event->connect.chan, &info) == 0) {
                    uint16_t peer_mtu = info.peer_coc_mtu;
                    uint16_t our_mtu = info.our_coc_mtu;
                    sock->_mtu = (peer_mtu < our_mtu) ? peer_mtu : our_mtu;
                    ESP_LOGI(TAG, "COC_CONNECTED mtu=%u (our=%u peer=%u)",
                             sock->_mtu, our_mtu, peer_mtu);
                }
            } else {
                ESP_LOGE(TAG, "COC_CONNECTED failed: status=%d",
                         event->connect.status);
            }
            xSemaphoreGive(sock->_conn_sem);
            return 0;
        }

        case BLE_L2CAP_EVENT_COC_DISCONNECTED: {
            ESP_LOGW(TAG, "COC_DISCONNECTED conn_handle=%u",
                     sock->_conn_handle);
            sock->_connected = false;
            sock->_chan = NULL;
            // Unblock any waiting read/write
            xSemaphoreGive(sock->_tx_sem);
            // Send NULL to unblock read queue and signal eventfd
            void *null_ptr = NULL;
            xQueueSend(sock->_rx_queue, &null_ptr, 0);
            uint64_t val = 1;
            write(sock->_sock._fd, &val, sizeof(val));
            return 0;
        }

        case BLE_L2CAP_EVENT_COC_ACCEPT: {
            ESP_LOGI(TAG, "COC_ACCEPT peer_sdu_size=%u",
                     event->accept.peer_sdu_size);
            // Pre-arm multiple receive buffers to grant initial credits.
            // Each ble_l2cap_recv_ready() call grants 1 credit to the peer.
            int armed = 0;
            for (int i = 0; i < BLE_L2CAP_INITIAL_CREDITS; i++) {
                struct os_mbuf *sdu_rx = _z_alloc_sdu_rx(sock->_mtu);
                if (sdu_rx == NULL) {
                    if (armed == 0) {
                        ESP_LOGE(TAG, "COC_ACCEPT: mbuf alloc failed");
                        return BLE_HS_ENOMEM;
                    }
                    break;
                }
                int rc = ble_l2cap_recv_ready(event->accept.chan, sdu_rx);
                if (rc != 0) {
                    os_mbuf_free_chain(sdu_rx);
                    break;
                }
                armed++;
            }
            ESP_LOGI(TAG, "COC_ACCEPT: armed %d initial credits", armed);
            return 0;
        }

        case BLE_L2CAP_EVENT_COC_DATA_RECEIVED: {
            static int rx_count = 0;
            rx_count++;
            struct os_mbuf *sdu = event->receive.sdu_rx;
            uint16_t sdu_len = OS_MBUF_PKTLEN(sdu);
            UBaseType_t q_depth = uxQueueMessagesWaiting(sock->_rx_queue);
            ESP_LOGI(TAG, "COC_RX #%d len=%u q_depth=%u",
                     rx_count, sdu_len, (unsigned)q_depth);
            // Enqueue the mbuf pointer; reader will free it after copying
            if (xQueueSend(sock->_rx_queue, &sdu, 0) != pdTRUE) {
                ESP_LOGW(TAG, "RX queue full, dropping SDU #%d", rx_count);
                os_mbuf_free_chain(sdu);
                // Re-arm receive buffer
                struct os_mbuf *next = _z_alloc_sdu_rx(sock->_mtu);
                if (next != NULL) {
                    int rc = ble_l2cap_recv_ready(event->receive.chan, next);
                    ESP_LOGI(TAG, "re-arm after drop #%d: rc=%d", rx_count, rc);
                    if (rc != 0) os_mbuf_free_chain(next);
                }
                return 0;
            }
            // Signal eventfd so select() wakes up the peer read task
            uint64_t val = 1;
            write(sock->_sock._fd, &val, sizeof(val));
            // Re-arm receive buffer for next SDU
            struct os_mbuf *next = _z_alloc_sdu_rx(sock->_mtu);
            if (next != NULL) {
                int rc = ble_l2cap_recv_ready(event->receive.chan, next);
                ESP_LOGI(TAG, "re-arm #%d: rc=%d", rx_count, rc);
                if (rc != 0) {
                    ESP_LOGE(TAG, "recv_ready FAILED #%d: rc=%d", rx_count, rc);
                    os_mbuf_free_chain(next);
                }
            } else {
                ESP_LOGE(TAG, "mbuf alloc FAILED in re-arm #%d", rx_count);
            }
            return 0;
        }

        case BLE_L2CAP_EVENT_COC_TX_UNSTALLED: {
            xSemaphoreGive(sock->_tx_sem);
            return 0;
        }

        default:
            return 0;
    }
}

// ---------------------------------------------------------------------------
// GAP event callback (for client-initiated connections)
// ---------------------------------------------------------------------------

static int _z_gap_event_cb(struct ble_gap_event *event, void *arg) {
    _z_ble_l2cap_socket_t *sock = (_z_ble_l2cap_socket_t *)arg;

    switch (event->type) {
        case BLE_GAP_EVENT_CONNECT:
            if (event->connect.status == 0) {
                sock->_conn_handle = event->connect.conn_handle;
                ESP_LOGI(TAG, "GAP connected, conn_handle=%u",
                         event->connect.conn_handle);
                // Now open L2CAP channel
                struct os_mbuf *sdu_rx = _z_alloc_sdu_rx(sock->_mtu);
                if (sdu_rx == NULL) {
                    ESP_LOGE(TAG, "mbuf alloc failed for L2CAP connect");
                    sock->_conn_status = BLE_HS_ENOMEM;
                    xSemaphoreGive(sock->_conn_sem);
                    return 0;
                }
                int rc = ble_l2cap_connect(event->connect.conn_handle,
                                           sock->_psm, sock->_mtu,
                                           sdu_rx, _z_l2cap_event_cb, sock);
                if (rc != 0) {
                    ESP_LOGE(TAG, "ble_l2cap_connect failed: %d", rc);
                    os_mbuf_free_chain(sdu_rx);
                    sock->_conn_status = rc;
                    xSemaphoreGive(sock->_conn_sem);
                }
            } else {
                ESP_LOGE(TAG, "GAP connect failed: %d", event->connect.status);
                sock->_conn_status = event->connect.status;
                xSemaphoreGive(sock->_conn_sem);
            }
            return 0;

        case BLE_GAP_EVENT_DISCONNECT:
            ESP_LOGI(TAG, "GAP disconnected reason=%d",
                     event->disconnect.reason);
            sock->_connected = false;
            sock->_chan = NULL;
            xSemaphoreGive(sock->_tx_sem);
            void *null_ptr = NULL;
            xQueueSend(sock->_rx_queue, &null_ptr, 0);
            uint64_t disc_val = 1;
            write(sock->_sock._fd, &disc_val, sizeof(disc_val));
            return 0;

        default:
            return 0;
    }
}

// ---------------------------------------------------------------------------
// FreeRTOS resource init/cleanup
// ---------------------------------------------------------------------------

static void _z_ensure_eventfd_vfs(void) {
    static bool registered = false;
    if (!registered) {
        esp_vfs_eventfd_config_t config = ESP_VFS_EVENTD_CONFIG_DEFAULT();
        config.max_fds = 2;
        esp_vfs_eventfd_register(&config);
        registered = true;
    }
}

static z_result_t _z_ble_l2cap_init_resources(_z_ble_l2cap_socket_t *sock) {
    sock->_rx_queue = xQueueCreate(8, sizeof(struct os_mbuf *));
    if (sock->_rx_queue == NULL) return _Z_ERR_SYSTEM_OUT_OF_MEMORY;

    sock->_tx_sem = xSemaphoreCreateBinary();
    if (sock->_tx_sem == NULL) {
        vQueueDelete(sock->_rx_queue);
        return _Z_ERR_SYSTEM_OUT_OF_MEMORY;
    }

    sock->_conn_sem = xSemaphoreCreateBinary();
    if (sock->_conn_sem == NULL) {
        vQueueDelete(sock->_rx_queue);
        vSemaphoreDelete(sock->_tx_sem);
        return _Z_ERR_SYSTEM_OUT_OF_MEMORY;
    }

    // Create eventfd so peer-mode select() can monitor BLE readability
    _z_ensure_eventfd_vfs();
    int efd = eventfd(0, 0);
    if (efd < 0) {
        ESP_LOGE(TAG, "eventfd() failed");
        vQueueDelete(sock->_rx_queue);
        vSemaphoreDelete(sock->_tx_sem);
        vSemaphoreDelete(sock->_conn_sem);
        return _Z_ERR_SYSTEM_OUT_OF_MEMORY;
    }
    sock->_sock._fd = efd;

    sock->_chan = NULL;
    sock->_conn_handle = 0;
    sock->_conn_status = -1;
    sock->_connected = false;
    return _Z_RES_OK;
}

static void _z_ble_l2cap_free_resources(_z_ble_l2cap_socket_t *sock) {
    // Drain RX queue
    if (sock->_rx_queue != NULL) {
        struct os_mbuf *mbuf;
        while (xQueueReceive(sock->_rx_queue, &mbuf, 0) == pdTRUE) {
            if (mbuf != NULL) os_mbuf_free_chain(mbuf);
        }
        vQueueDelete(sock->_rx_queue);
        sock->_rx_queue = NULL;
    }
    if (sock->_tx_sem != NULL) {
        vSemaphoreDelete(sock->_tx_sem);
        sock->_tx_sem = NULL;
    }
    if (sock->_conn_sem != NULL) {
        vSemaphoreDelete(sock->_conn_sem);
        sock->_conn_sem = NULL;
    }
}

// ---------------------------------------------------------------------------
// Public API: open (client/central)
// ---------------------------------------------------------------------------

z_result_t _z_open_ble_l2cap(_z_ble_l2cap_socket_t *sock, const char *addr,
                              uint8_t addr_type, uint16_t psm, uint16_t mtu,
                              uint32_t tout_ms) {
    sock->_psm = psm;
    sock->_mtu = mtu;

    z_result_t ret = _z_ble_l2cap_init_resources(sock);
    if (ret != _Z_RES_OK) return ret;

    // Parse BLE address
    ble_addr_t peer_addr;
    ret = _z_parse_ble_addr(addr, &peer_addr, addr_type);
    if (ret != _Z_RES_OK) {
        ESP_LOGE(TAG, "Invalid BLE address: %s", addr);
        _z_ble_l2cap_free_resources(sock);
        return ret;
    }

    // Initiate GAP connection
    uint8_t own_addr_type;
    ble_hs_id_infer_auto(0, &own_addr_type);

    struct ble_gap_conn_params conn_params = {
        .scan_itvl = 0x0010,
        .scan_window = 0x0010,
        .itvl_min = 6,    // 7.5ms
        .itvl_max = 12,   // 15ms
        .latency = 0,
        .supervision_timeout = 400,  // 4s
        .min_ce_len = 0,
        .max_ce_len = 0,
    };

    int rc = ble_gap_connect(own_addr_type, &peer_addr,
                             tout_ms, &conn_params,
                             _z_gap_event_cb, sock);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_gap_connect failed: %d", rc);
        _z_ble_l2cap_free_resources(sock);
        return _Z_ERR_GENERIC;
    }

    // Block until COC_CONNECTED or timeout
    TickType_t ticks = pdMS_TO_TICKS(tout_ms + 5000);  // Extra margin for GAP + L2CAP
    if (xSemaphoreTake(sock->_conn_sem, ticks) != pdTRUE) {
        ESP_LOGE(TAG, "Connection timed out");
        ble_gap_terminate(sock->_conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        _z_ble_l2cap_free_resources(sock);
        return _Z_ERR_GENERIC;
    }

    if (sock->_conn_status != 0 || !sock->_connected) {
        ESP_LOGE(TAG, "Connection failed: status=%d", sock->_conn_status);
        _z_ble_l2cap_free_resources(sock);
        return _Z_ERR_GENERIC;
    }

    sock->_remote_addr = z_malloc(strlen(addr) + 1);
    if (sock->_remote_addr != NULL) {
        strcpy(sock->_remote_addr, addr);
    }

    _z_ble_l2cap_set_active_socket(sock);
    ESP_LOGI(TAG, "BLE L2CAP open OK: addr=%s psm=%u mtu=%u",
             addr, sock->_psm, sock->_mtu);
    return _Z_RES_OK;
}

// ---------------------------------------------------------------------------
// Public API: listen (server/peripheral)
// ---------------------------------------------------------------------------

z_result_t _z_listen_ble_l2cap(_z_ble_l2cap_socket_t *sock, uint16_t psm,
                                uint16_t mtu, uint32_t tout_ms) {
    sock->_psm = psm;
    sock->_mtu = mtu;

    z_result_t ret = _z_ble_l2cap_init_resources(sock);
    if (ret != _Z_RES_OK) return ret;

    // Register L2CAP CoC server
    int rc = ble_l2cap_create_server(psm, mtu, _z_l2cap_event_cb, sock);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_l2cap_create_server failed: %d", rc);
        _z_ble_l2cap_free_resources(sock);
        return _Z_ERR_GENERIC;
    }

    ESP_LOGI(TAG, "L2CAP server listening on PSM=%u MTU=%u", psm, mtu);

    // Block until a client connects
    TickType_t ticks = (tout_ms == 0) ? portMAX_DELAY : pdMS_TO_TICKS(tout_ms);
    if (xSemaphoreTake(sock->_conn_sem, ticks) != pdTRUE) {
        ESP_LOGE(TAG, "Listen timed out");
        // Note: ble_l2cap_remove_server() not available in all NimBLE versions.
        // Server registration persists until reboot — acceptable for single-use.
        _z_ble_l2cap_free_resources(sock);
        return _Z_ERR_GENERIC;
    }

    if (sock->_conn_status != 0 || !sock->_connected) {
        ESP_LOGE(TAG, "Accept failed: status=%d", sock->_conn_status);
        _z_ble_l2cap_free_resources(sock);
        return _Z_ERR_GENERIC;
    }

    _z_ble_l2cap_set_active_socket(sock);
    ESP_LOGI(TAG, "BLE L2CAP listen OK: psm=%u mtu=%u", psm, sock->_mtu);
    return _Z_RES_OK;
}

// ---------------------------------------------------------------------------
// Public API: close
// ---------------------------------------------------------------------------

void _z_close_ble_l2cap(_z_ble_l2cap_socket_t *sock) {
    if (sock->_chan != NULL) {
        ble_l2cap_disconnect((struct ble_l2cap_chan *)sock->_chan);
        sock->_chan = NULL;
    }
    if (sock->_connected && sock->_conn_handle != 0) {
        ble_gap_terminate(sock->_conn_handle, BLE_ERR_REM_USER_CONN_TERM);
    }
    sock->_connected = false;
    _z_ble_l2cap_free_resources(sock);
    // Close eventfd (set to -1 to prevent double-close from _z_socket_close)
    if (sock->_sock._fd >= 0) {
        close(sock->_sock._fd);
        sock->_sock._fd = -1;
    }
    if (sock->_remote_addr != NULL) {
        z_free(sock->_remote_addr);
        sock->_remote_addr = NULL;
    }
}

// ---------------------------------------------------------------------------
// Public API: read (blocking via FreeRTOS queue)
// ---------------------------------------------------------------------------

size_t _z_read_ble_l2cap(const _z_ble_l2cap_socket_t sock, uint8_t *ptr, size_t len) {
    struct os_mbuf *sdu = NULL;

    // Block briefly waiting for next SDU. Don't use portMAX_DELAY — the
    // cooperative executor running read+keep_alive+lease tasks would be
    // starved, causing keep_alive_task to skip its scheduled wake-ups while
    // recv blocks on an idle channel. Returning SIZE_MAX (queue empty) every
    // BLE_L2CAP_RUNTIME_RCVTIMEO_MS lets the executor run the keep_alive task
    // on its lease/EXPIRE_FACTOR cadence.
    if (xQueueReceive(sock._rx_queue, &sdu, pdMS_TO_TICKS(BLE_L2CAP_RUNTIME_RCVTIMEO_MS)) != pdTRUE) {
        return SIZE_MAX;
    }

    // NULL sentinel means disconnected
    if (sdu == NULL) {
        return SIZE_MAX;
    }

    uint16_t sdu_len = OS_MBUF_PKTLEN(sdu);
    size_t to_copy = (sdu_len < len) ? sdu_len : len;
    os_mbuf_copydata(sdu, 0, (int)to_copy, ptr);
    os_mbuf_free_chain(sdu);

    return to_copy;
}

// ---------------------------------------------------------------------------
// Public API: send (with TX stall handling)
// ---------------------------------------------------------------------------

size_t _z_send_ble_l2cap(const _z_ble_l2cap_socket_t sock, const uint8_t *ptr, size_t len) {
    static int tx_count = 0;
    tx_count++;

    if (!sock._connected || sock._chan == NULL) {
        ESP_LOGW(TAG, "send #%d: not connected", tx_count);
        return SIZE_MAX;
    }

    struct os_mbuf *sdu = os_msys_get_pkthdr(len, 0);
    if (sdu == NULL) {
        ESP_LOGE(TAG, "send #%d: mbuf alloc failed", tx_count);
        return SIZE_MAX;
    }

    if (os_mbuf_append(sdu, ptr, (uint16_t)len) != 0) {
        ESP_LOGE(TAG, "send #%d: mbuf append failed", tx_count);
        os_mbuf_free_chain(sdu);
        return SIZE_MAX;
    }

    int rc = ble_l2cap_send((struct ble_l2cap_chan *)sock._chan, sdu);
    if (rc == BLE_HS_ESTALLED) {
        ESP_LOGW(TAG, "send #%d: ESTALLED len=%u", tx_count, (unsigned)len);
        if (xSemaphoreTake(sock._tx_sem, pdMS_TO_TICKS(5000)) != pdTRUE) {
            ESP_LOGE(TAG, "send #%d: TX unstall timeout after 5s", tx_count);
            return SIZE_MAX;
        }
        ESP_LOGI(TAG, "send #%d: TX unstalled", tx_count);
        return len;
    } else if (rc != 0) {
        ESP_LOGE(TAG, "send #%d: ble_l2cap_send failed rc=%d len=%u",
                 tx_count, rc, (unsigned)len);
        os_mbuf_free_chain(sdu);
        return SIZE_MAX;
    }

    ESP_LOGD(TAG, "send #%d: OK len=%u", tx_count, (unsigned)len);
    return len;
}

// ---------------------------------------------------------------------------
// Per-socket read for transport read task
// ---------------------------------------------------------------------------
// The peer-mode read task uses select() on _sock._fd (an eventfd).
// The NimBLE callback signals the eventfd when data arrives.
// This function drains the eventfd, reads one SDU from the queue,
// and re-signals if more items remain.

static _z_ble_l2cap_socket_t *_z_active_ble_sock = NULL;

void _z_ble_l2cap_set_active_socket(_z_ble_l2cap_socket_t *sock) { _z_active_ble_sock = sock; }

size_t _z_ble_l2cap_read_socket(const _z_sys_net_socket_t socket, uint8_t *ptr, size_t len) {
    if (_z_active_ble_sock == NULL || !_z_active_ble_sock->_connected) {
        ESP_LOGW(TAG, "read_socket: inactive or disconnected");
        return SIZE_MAX;
    }

    // Drain eventfd signal (non-blocking, OK if EAGAIN)
    uint64_t val;
    read(socket._fd, &val, sizeof(val));

    // Read one SDU from queue (short timeout as safety net)
    struct os_mbuf *sdu = NULL;
    if (xQueueReceive(_z_active_ble_sock->_rx_queue, &sdu, pdMS_TO_TICKS(100)) != pdTRUE) {
        ESP_LOGW(TAG, "read_socket: queue empty after eventfd signal");
        return SIZE_MAX;
    }

    // NULL sentinel means disconnected
    if (sdu == NULL) {
        return SIZE_MAX;
    }

    uint16_t sdu_len = OS_MBUF_PKTLEN(sdu);
    size_t to_copy = (sdu_len < len) ? sdu_len : len;
    os_mbuf_copydata(sdu, 0, (int)to_copy, ptr);
    os_mbuf_free_chain(sdu);

    // If queue has more items, re-signal eventfd so select() returns again
    if (uxQueueMessagesWaiting(_z_active_ble_sock->_rx_queue) > 0) {
        uint64_t sig = 1;
        write(socket._fd, &sig, sizeof(sig));
    }

    return to_copy;
}

#endif /* Z_FEATURE_LINK_BLE_L2CAP == 1 && defined(ZENOH_ESPIDF) */
