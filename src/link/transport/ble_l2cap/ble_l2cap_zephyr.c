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

// PHASE 1 SKELETON — bead future-of-work-fvz
//
// Zephyr BLE L2CAP CoC transport. Replaces the ESP-IDF + NimBLE port for
// production use on ESP32 (NimBLE confirmed broken at 30-77s, see
// ble-l2cap-root-cause-2026-04-28.md). Same 5-function API as the Linux,
// macOS, and ESP-IDF ports.
//
// State-machine layout mirrors ble_l2cap_espidf.c:
//   - L2CAP channel-ops callbacks (connected, disconnected, recv, sent,
//     alloc_buf) post events via k_msgq / k_sem.
//   - GAP connection callbacks signal _conn_sem on connect / disconnect.
//   - Public API blocks on _conn_sem (open/listen) or k_msgq (read).
//
// Phase 1 lays down the structure with TODO blocks. Phase 2 fills in the
// open/listen/send/read/close bodies. Phase 3 validates on hardware.

#include "zenoh-pico/link/transport/ble_l2cap.h"

#if Z_FEATURE_LINK_BLE_L2CAP == 1 && defined(ZENOH_ZEPHYR)

#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/l2cap.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/net_buf.h>

#include "zenoh-pico/utils/logging.h"

LOG_MODULE_REGISTER(zenoh_ble_l2cap, LOG_LEVEL_INF);

// ---------------------------------------------------------------------------
// Compile-time config
// ---------------------------------------------------------------------------

// Number of receive net_bufs in the rx pool. Each buffer holds one SDU up to
// BLE_L2CAP_DEFAULT_MTU. Mirrors BLE_L2CAP_INITIAL_CREDITS in espidf port.
#ifndef CONFIG_ZENOH_BLE_L2CAP_RX_POOL_COUNT
#define CONFIG_ZENOH_BLE_L2CAP_RX_POOL_COUNT 8
#endif

// Depth of the rx message queue (decoupled from net_buf pool — queue holds
// pointers, pool holds the actual buffers).
#ifndef CONFIG_ZENOH_BLE_L2CAP_RX_QUEUE_DEPTH
#define CONFIG_ZENOH_BLE_L2CAP_RX_QUEUE_DEPTH 8
#endif

// ---------------------------------------------------------------------------
// Static state — Zephyr requires net_buf pools and message queues to be
// declared at file scope.  BLE L2CAP is single-connection so a single
// instance of each is sufficient.
// ---------------------------------------------------------------------------

NET_BUF_POOL_DEFINE(_zb_rx_pool, CONFIG_ZENOH_BLE_L2CAP_RX_POOL_COUNT,
                    BT_L2CAP_BUF_SIZE(BLE_L2CAP_DEFAULT_MTU),
                    CONFIG_BT_L2CAP_USER_DATA_BUF_SIZE, NULL);

K_MSGQ_DEFINE(_zb_rx_msgq, sizeof(struct net_buf *),
              CONFIG_ZENOH_BLE_L2CAP_RX_QUEUE_DEPTH, sizeof(void *));

K_SEM_DEFINE(_zb_tx_sem, 0, 1);
K_SEM_DEFINE(_zb_conn_sem, 0, 1);

static struct bt_l2cap_le_chan _zb_le_chan;

// Active socket pointer — used by the GAP/L2CAP callbacks (which run on
// Zephyr's BT system workqueue) to find the current zenoh-pico socket
// without passing user_data through every callback.  BLE L2CAP is
// single-connection so a single global is acceptable; the espidf port uses
// the same pattern.
static _z_ble_l2cap_socket_t *_zb_active_sock = NULL;

// Target name for central-mode scanning ("zenoh-ble" by convention).
// Set by _z_open_ble_l2cap before bt_le_scan_start.
static char _zb_target_name[32] = "zenoh-ble";

// Server registration (peripheral mode).  Registered once in _z_listen and
// kept alive — Zephyr does not expose an unregister API and a server can
// only be registered once per PSM.
static struct bt_l2cap_server _zb_l2cap_server;
static bool _zb_l2cap_server_registered = false;

// ---------------------------------------------------------------------------
// L2CAP channel ops callbacks
// ---------------------------------------------------------------------------

static struct net_buf *_zb_chan_alloc_buf(struct bt_l2cap_chan *chan)
{
    return net_buf_alloc(&_zb_rx_pool, K_FOREVER);
}

static int _zb_chan_recv(struct bt_l2cap_chan *chan, struct net_buf *buf)
{
    // TODO Phase 2: take a reference on buf so it survives past this callback,
    // then enqueue the pointer into _zb_rx_msgq.  Drop the SDU and log a
    // warning if the queue is full (cf. xQueueSend / drop in espidf port).
    // Caller (Zephyr BT stack) frees buf if we return non-zero.
    ARG_UNUSED(chan);
    ARG_UNUSED(buf);
    return 0;
}

static void _zb_chan_sent(struct bt_l2cap_chan *chan)
{
    // TODO Phase 2: signal _zb_tx_sem so backpressured _z_send_ble_l2cap can
    // continue.  Mirrors BLE_L2CAP_EVENT_COC_TX_UNSTALLED in espidf port.
    ARG_UNUSED(chan);
    k_sem_give(&_zb_tx_sem);
}

static void _zb_chan_connected(struct bt_l2cap_chan *chan)
{
    // TODO Phase 2: capture negotiated MTU into _zb_active_sock->_mtu via
    // bt_l2cap_chan_get_mtu() (or read from struct bt_l2cap_le_chan).
    // Mark _connected=true and signal _zb_conn_sem.
    ARG_UNUSED(chan);
    if (_zb_active_sock != NULL) {
        _zb_active_sock->_connected = true;
        _zb_active_sock->_conn_status = 0;
        _zb_active_sock->_chan = (void *)chan;
    }
    k_sem_give(&_zb_conn_sem);
}

static void _zb_chan_disconnected(struct bt_l2cap_chan *chan)
{
    // TODO Phase 2: post a NULL sentinel to _zb_rx_msgq so blocked readers
    // unblock and observe SIZE_MAX (cf. NULL-pointer pattern in espidf port).
    ARG_UNUSED(chan);
    if (_zb_active_sock != NULL) {
        _zb_active_sock->_connected = false;
        _zb_active_sock->_chan = NULL;
    }
    struct net_buf *sentinel = NULL;
    k_msgq_put(&_zb_rx_msgq, &sentinel, K_NO_WAIT);
    k_sem_give(&_zb_tx_sem);     // unblock any waiting send
    k_sem_give(&_zb_conn_sem);   // unblock open/listen if still waiting
}

static const struct bt_l2cap_chan_ops _zb_chan_ops = {
    .alloc_buf    = _zb_chan_alloc_buf,
    .recv         = _zb_chan_recv,
    .sent         = _zb_chan_sent,
    .connected    = _zb_chan_connected,
    .disconnected = _zb_chan_disconnected,
};

// ---------------------------------------------------------------------------
// L2CAP server accept callback (peripheral mode)
// ---------------------------------------------------------------------------

static int _zb_l2cap_accept(struct bt_conn *conn,
                            struct bt_l2cap_server *server,
                            struct bt_l2cap_chan **chan)
{
    // TODO Phase 2: bind _zb_le_chan to ops, set rx.mtu, return its
    // bt_l2cap_chan pointer.  Equivalent of BLE_L2CAP_EVENT_COC_ACCEPT in
    // espidf — but Zephyr handles credit replenishment automatically via
    // alloc_buf, so no manual recv-ready pre-arming.
    ARG_UNUSED(conn);
    ARG_UNUSED(server);
    if (_zb_le_chan.chan.conn != NULL) {
        return -ENOMEM;
    }
    _zb_le_chan.chan.ops = &_zb_chan_ops;
    _zb_le_chan.rx.mtu = (_zb_active_sock != NULL && _zb_active_sock->_mtu > 0)
                            ? _zb_active_sock->_mtu
                            : BLE_L2CAP_DEFAULT_MTU;
    *chan = &_zb_le_chan.chan;
    return 0;
}

// ---------------------------------------------------------------------------
// GAP connection callbacks (central mode)
// ---------------------------------------------------------------------------

static void _zb_gap_connected(struct bt_conn *conn, uint8_t err)
{
    // TODO Phase 2: in central mode after bt_conn_le_create succeeds, this
    // fires when the peer accepts the GAP connection.  Then issue
    // bt_l2cap_chan_connect to bring up the L2CAP CoC channel.  In peripheral
    // mode this is informational.
    ARG_UNUSED(conn);
    if (err) {
        if (_zb_active_sock != NULL) {
            _zb_active_sock->_conn_status = (int)err;
        }
        k_sem_give(&_zb_conn_sem);
        return;
    }
    if (_zb_active_sock != NULL) {
        _zb_active_sock->_conn = (void *)conn;
    }
}

static void _zb_gap_disconnected(struct bt_conn *conn, uint8_t reason)
{
    // TODO Phase 2: drop _conn ref, mark socket disconnected, signal sems.
    ARG_UNUSED(conn);
    ARG_UNUSED(reason);
    if (_zb_active_sock != NULL) {
        _zb_active_sock->_connected = false;
        _zb_active_sock->_conn = NULL;
    }
    struct net_buf *sentinel = NULL;
    k_msgq_put(&_zb_rx_msgq, &sentinel, K_NO_WAIT);
    k_sem_give(&_zb_tx_sem);
    k_sem_give(&_zb_conn_sem);
}

BT_CONN_CB_DEFINE(_zb_gap_cb) = {
    .connected    = _zb_gap_connected,
    .disconnected = _zb_gap_disconnected,
};

// ---------------------------------------------------------------------------
// Scan callback for central-mode discovery by name
// ---------------------------------------------------------------------------

static bool _zb_match_local_name(struct bt_data *data, void *user_data)
{
    // TODO Phase 2: parse AD elements, look for BT_DATA_NAME_COMPLETE, compare
    // to _zb_target_name.  Set *user_data to true on match to signal caller.
    ARG_UNUSED(data);
    ARG_UNUSED(user_data);
    return true;  // keep parsing
}

static void _zb_scan_recv(const struct bt_le_scan_recv_info *info,
                          struct net_buf_simple *buf)
{
    // TODO Phase 2: bt_data_parse(buf, _zb_match_local_name, ...) — if the
    // advertisement's local name matches _zb_target_name, stop scanning and
    // bt_conn_le_create() to connect.
    ARG_UNUSED(info);
    ARG_UNUSED(buf);
}

static struct bt_le_scan_cb _zb_scan_cb = {
    .recv = _zb_scan_recv,
};

// ---------------------------------------------------------------------------
// Resource init / free
// ---------------------------------------------------------------------------

static z_result_t _zb_init_resources(_z_ble_l2cap_socket_t *sock)
{
    sock->_chan = NULL;
    sock->_conn = NULL;
    sock->_rx_queue = &_zb_rx_msgq;
    sock->_tx_sem = &_zb_tx_sem;
    sock->_conn_sem = &_zb_conn_sem;
    sock->_conn_status = -1;
    sock->_connected = false;
    k_sem_reset(&_zb_tx_sem);
    k_sem_reset(&_zb_conn_sem);
    k_msgq_purge(&_zb_rx_msgq);
    _zb_active_sock = sock;
    return _Z_RES_OK;
}

static void _zb_free_resources(_z_ble_l2cap_socket_t *sock)
{
    // Drain rx queue, freeing any leaked net_bufs
    struct net_buf *buf;
    while (k_msgq_get(&_zb_rx_msgq, &buf, K_NO_WAIT) == 0) {
        if (buf != NULL) {
            net_buf_unref(buf);
        }
    }
    if (sock->_remote_addr != NULL) {
        z_free(sock->_remote_addr);
        sock->_remote_addr = NULL;
    }
    sock->_chan = NULL;
    sock->_conn = NULL;
    sock->_connected = false;
    if (_zb_active_sock == sock) {
        _zb_active_sock = NULL;
    }
}

// ---------------------------------------------------------------------------
// Public API: open (central / client)
// ---------------------------------------------------------------------------

z_result_t _z_open_ble_l2cap(_z_ble_l2cap_socket_t *sock, const char *addr,
                              uint8_t addr_type, uint16_t psm, uint16_t mtu,
                              uint32_t tout_ms)
{
    // TODO Phase 2:
    //   1. bt_enable(NULL) if not already enabled
    //   2. _zb_init_resources(sock)
    //   3. bt_le_scan_cb_register(&_zb_scan_cb), bt_le_scan_start(...)
    //   4. wait on _zb_conn_sem with tout_ms — scan callback issues
    //      bt_conn_le_create() on name match, _zb_gap_connected fires
    //   5. once GAP up, bt_l2cap_chan_connect(_zb_le_chan, conn, psm)
    //   6. wait again for _zb_chan_connected → _connected=true, _mtu set
    //   7. on success copy addr into sock->_remote_addr
    //
    // Failure paths must clean up via _zb_free_resources + bt_conn_disconnect.
    ARG_UNUSED(sock);
    ARG_UNUSED(addr);
    ARG_UNUSED(addr_type);
    ARG_UNUSED(psm);
    ARG_UNUSED(mtu);
    ARG_UNUSED(tout_ms);
    LOG_ERR("_z_open_ble_l2cap not yet implemented (Phase 2)");
    return _Z_ERR_GENERIC;
}

// ---------------------------------------------------------------------------
// Public API: listen (peripheral / server)
// ---------------------------------------------------------------------------

z_result_t _z_listen_ble_l2cap(_z_ble_l2cap_socket_t *sock, uint16_t psm,
                                uint16_t mtu, uint32_t tout_ms)
{
    // TODO Phase 2:
    //   1. bt_enable(NULL) if not already enabled
    //   2. _zb_init_resources(sock)
    //   3. configure _zb_l2cap_server (psm, sec_level=BT_SECURITY_L1, accept
    //      callback) and bt_l2cap_server_register if not already registered
    //   4. set device name via bt_set_name("zenoh-ble")
    //   5. start advertising: bt_le_adv_start with adv data containing
    //      ServiceUUID 0xFFFA + scan response containing local name
    //   6. wait on _zb_conn_sem until _zb_chan_connected fires (a central
    //      connected and L2CAP CoC came up)
    //
    // Failure paths must clean up via _zb_free_resources + bt_le_adv_stop.
    ARG_UNUSED(sock);
    ARG_UNUSED(psm);
    ARG_UNUSED(mtu);
    ARG_UNUSED(tout_ms);
    LOG_ERR("_z_listen_ble_l2cap not yet implemented (Phase 2)");
    return _Z_ERR_GENERIC;
}

// ---------------------------------------------------------------------------
// Public API: close
// ---------------------------------------------------------------------------

void _z_close_ble_l2cap(_z_ble_l2cap_socket_t *sock)
{
    // TODO Phase 2:
    //   1. bt_l2cap_chan_disconnect(sock->_chan) if non-NULL
    //   2. bt_conn_disconnect(sock->_conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN)
    //   3. bt_le_adv_stop() if peripheral mode
    //   4. _zb_free_resources(sock)
    if (sock == NULL) return;
    _zb_free_resources(sock);
}

// ---------------------------------------------------------------------------
// Public API: read (blocking via Zephyr message queue)
// ---------------------------------------------------------------------------

size_t _z_read_ble_l2cap(const _z_ble_l2cap_socket_t sock, uint8_t *ptr, size_t len)
{
    // TODO Phase 2:
    //   1. k_msgq_get(_zb_rx_msgq, &buf, K_MSEC(BLE_L2CAP_RUNTIME_RCVTIMEO_MS))
    //   2. if NULL sentinel → return SIZE_MAX (disconnected)
    //   3. memcpy buf->data into ptr (clipped to len)
    //   4. net_buf_unref(buf)
    //
    // Same short-timeout discipline as ble_l2cap_linux.c — never block longer
    // than BLE_L2CAP_RUNTIME_RCVTIMEO_MS so the cooperative scheduler can run
    // keep_alive_task on idle channels.
    ARG_UNUSED(sock);
    ARG_UNUSED(ptr);
    ARG_UNUSED(len);
    return SIZE_MAX;
}

// ---------------------------------------------------------------------------
// Public API: send
// ---------------------------------------------------------------------------

size_t _z_send_ble_l2cap(const _z_ble_l2cap_socket_t sock, const uint8_t *ptr, size_t len)
{
    // TODO Phase 2:
    //   1. allocate tx net_buf via bt_l2cap_create_pdu_timeout (handles
    //      BT_L2CAP_CHAN_SEND_RESERVE headroom that the standalone Zephyr
    //      acceptor app got wrong — see firmware/zephyr-ble-acceptor/README)
    //   2. net_buf_add_mem(tx, ptr, len)
    //   3. bt_l2cap_chan_send((struct bt_l2cap_chan *)sock._chan, tx)
    //   4. on -EAGAIN, k_sem_take(_zb_tx_sem, K_MSEC(5000)) and retry once
    //   5. on other error, net_buf_unref + return SIZE_MAX
    ARG_UNUSED(sock);
    ARG_UNUSED(ptr);
    ARG_UNUSED(len);
    return SIZE_MAX;
}

// ---------------------------------------------------------------------------
// Per-socket read for transport read task
// ---------------------------------------------------------------------------

size_t _z_ble_l2cap_read_socket(const _z_sys_net_socket_t socket, uint8_t *ptr, size_t len)
{
    // TODO Phase 2: Zephyr does not have eventfd.  zenoh-pico's Zephyr
    // networking layer (tcp_zephyr.c, etc.) uses Zephyr's BSD-socket polling
    // — this entry point is read by the unicast-link read task.  Two options:
    //   a) on Zephyr, treat _z_read_ble_l2cap as authoritative and have this
    //      function delegate to it (drop the eventfd indirection).
    //   b) wire a k_poll_signal into _zb_chan_recv and have the read task
    //      poll on that signal.
    // Path (a) is simpler and matches the embedded-target use case where
    // BLE is the only link active.  Verify in Phase 2 whether the unicast-
    // link layer requires a real fd or accepts a synthetic socket struct.
    ARG_UNUSED(socket);
    ARG_UNUSED(ptr);
    ARG_UNUSED(len);
    return SIZE_MAX;
}

#endif /* Z_FEATURE_LINK_BLE_L2CAP == 1 && defined(ZENOH_ZEPHYR) */
