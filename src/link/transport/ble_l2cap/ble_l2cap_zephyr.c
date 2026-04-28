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

// Zephyr BLE L2CAP CoC transport.  Replaces the ESP-IDF + NimBLE port for
// production use on ESP32 — NimBLE confirmed broken at 30-77s session
// lifetime, see ble-l2cap-root-cause-2026-04-28.md.  Same 5-function API as
// the Linux, macOS, and ESP-IDF ports.
//
// Bead future-of-work-fvz, Phase 2 (open/listen/send/read/close + supporting
// state machine).  Hardware validation deferred to Phase 3.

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
#include <zephyr/sys/util.h>

#include "zenoh-pico/utils/logging.h"

LOG_MODULE_REGISTER(zenoh_ble_l2cap, LOG_LEVEL_INF);

// ---------------------------------------------------------------------------
// Compile-time config
// ---------------------------------------------------------------------------

#ifndef CONFIG_ZENOH_BLE_L2CAP_RX_POOL_COUNT
#define CONFIG_ZENOH_BLE_L2CAP_RX_POOL_COUNT 8
#endif

#ifndef CONFIG_ZENOH_BLE_L2CAP_TX_POOL_COUNT
#define CONFIG_ZENOH_BLE_L2CAP_TX_POOL_COUNT 4
#endif

#ifndef CONFIG_ZENOH_BLE_L2CAP_RX_QUEUE_DEPTH
#define CONFIG_ZENOH_BLE_L2CAP_RX_QUEUE_DEPTH 8
#endif

#define _ZB_TARGET_NAME_DEFAULT "zenoh-ble"

// ---------------------------------------------------------------------------
// Static state — Zephyr requires net_buf pools and message queues to be
// declared at file scope.  BLE L2CAP is single-connection so a single
// instance of each is sufficient.
// ---------------------------------------------------------------------------

NET_BUF_POOL_DEFINE(_zb_rx_pool, CONFIG_ZENOH_BLE_L2CAP_RX_POOL_COUNT,
                    BT_L2CAP_SDU_BUF_SIZE(BLE_L2CAP_DEFAULT_MTU), 0, NULL);

NET_BUF_POOL_DEFINE(_zb_tx_pool, CONFIG_ZENOH_BLE_L2CAP_TX_POOL_COUNT,
                    BT_L2CAP_SDU_BUF_SIZE(BLE_L2CAP_DEFAULT_MTU), 0, NULL);

// Advertising data + scan response — file-scope const arrays so the
// BT_DATA_BYTES compound-literal initializers are accepted as constant
// expressions (gcc rejects them inside function-scope static const arrays).
static const struct bt_data _zb_ad[] = {
    BT_DATA_BYTES(BT_DATA_FLAGS, BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR),
    BT_DATA_BYTES(BT_DATA_UUID16_ALL, 0xFA, 0xFF),  // 0xFFFA, little-endian
};
static const struct bt_data _zb_sd[] = {
    BT_DATA(BT_DATA_NAME_COMPLETE, _ZB_TARGET_NAME_DEFAULT,
            sizeof(_ZB_TARGET_NAME_DEFAULT) - 1),
};

K_MSGQ_DEFINE(_zb_rx_msgq, sizeof(struct net_buf *),
              CONFIG_ZENOH_BLE_L2CAP_RX_QUEUE_DEPTH, sizeof(void *));

K_SEM_DEFINE(_zb_tx_sem, 0, 1);
K_SEM_DEFINE(_zb_conn_sem, 0, 1);

static struct bt_l2cap_le_chan _zb_le_chan;

// Active socket pointer — used by GAP/L2CAP callbacks (which run on Zephyr's
// BT system workqueue) to find the current zenoh-pico socket without passing
// user_data through every callback.  BLE L2CAP is single-connection so a
// single global is acceptable; the espidf port uses the same pattern.
static _z_ble_l2cap_socket_t *_zb_active_sock = NULL;

// Target advertisement local name for central-mode scanning.
static char _zb_target_name[32] = _ZB_TARGET_NAME_DEFAULT;

static struct bt_l2cap_server _zb_l2cap_server;
static bool _zb_l2cap_server_registered = false;

static bool _zb_bt_enabled = false;
static bool _zb_scan_active = false;
static bool _zb_adv_active = false;
static bool _zb_scan_cb_registered = false;

// ---------------------------------------------------------------------------
// Forward decls
// ---------------------------------------------------------------------------

static const struct bt_l2cap_chan_ops _zb_chan_ops;

// ---------------------------------------------------------------------------
// L2CAP channel ops callbacks
// ---------------------------------------------------------------------------

static struct net_buf *_zb_chan_alloc_buf(struct bt_l2cap_chan *chan) {
    ARG_UNUSED(chan);
    return net_buf_alloc(&_zb_rx_pool, K_FOREVER);
}

static int _zb_chan_recv(struct bt_l2cap_chan *chan, struct net_buf *buf) {
    ARG_UNUSED(chan);
    // Take a reference so the buffer survives past this callback; reader
    // unrefs after copying out.
    struct net_buf *kept = net_buf_ref(buf);
    if (k_msgq_put(&_zb_rx_msgq, &kept, K_NO_WAIT) != 0) {
        net_buf_unref(kept);
        LOG_WRN("rx queue full, dropping SDU len=%u", buf->len);
    }
    return 0;
}

static void _zb_chan_sent(struct bt_l2cap_chan *chan) {
    ARG_UNUSED(chan);
    k_sem_give(&_zb_tx_sem);
}

static void _zb_chan_connected(struct bt_l2cap_chan *chan) {
    struct bt_l2cap_le_chan *le = CONTAINER_OF(chan, struct bt_l2cap_le_chan, chan);
    uint16_t our_mtu = le->rx.mtu;
    uint16_t peer_mtu = le->tx.mtu;
    uint16_t mtu = (peer_mtu < our_mtu) ? peer_mtu : our_mtu;

    if (_zb_active_sock != NULL) {
        _zb_active_sock->_mtu = mtu;
        _zb_active_sock->_connected = true;
        _zb_active_sock->_conn_status = 0;
        _zb_active_sock->_chan = (void *)chan;
    }
    LOG_INF("CoC connected mtu=%u (rx=%u tx=%u)", mtu, our_mtu, peer_mtu);
    k_sem_give(&_zb_conn_sem);
}

static void _zb_chan_disconnected(struct bt_l2cap_chan *chan) {
    ARG_UNUSED(chan);
    if (_zb_active_sock != NULL) {
        _zb_active_sock->_connected = false;
        _zb_active_sock->_chan = NULL;
    }
    // Sentinel NULL pointer wakes any blocked reader (mirrors espidf port).
    struct net_buf *sentinel = NULL;
    k_msgq_put(&_zb_rx_msgq, &sentinel, K_NO_WAIT);
    k_sem_give(&_zb_tx_sem);
    k_sem_give(&_zb_conn_sem);
    LOG_INF("CoC disconnected");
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
                            struct bt_l2cap_chan **chan) {
    ARG_UNUSED(server);
    if (_zb_le_chan.chan.conn != NULL) {
        return -ENOMEM;
    }
    _zb_le_chan.chan.ops = &_zb_chan_ops;
    _zb_le_chan.rx.mtu = (_zb_active_sock != NULL && _zb_active_sock->_mtu > 0)
                            ? _zb_active_sock->_mtu
                            : BLE_L2CAP_DEFAULT_MTU;
    if (_zb_active_sock != NULL) {
        _zb_active_sock->_conn = (void *)conn;
    }
    *chan = &_zb_le_chan.chan;
    LOG_INF("L2CAP accept on PSM 0x%04x", _zb_l2cap_server.psm);
    return 0;
}

// ---------------------------------------------------------------------------
// GAP connection callbacks
// ---------------------------------------------------------------------------

static void _zb_gap_connected(struct bt_conn *conn, uint8_t err) {
    if (err) {
        LOG_ERR("GAP connect failed: 0x%02x", err);
        if (_zb_active_sock != NULL) {
            _zb_active_sock->_conn_status = (int)err;
        }
        k_sem_give(&_zb_conn_sem);
        return;
    }

    // Central role only: kick off L2CAP CoC connection now that GAP is up.
    // (Peripheral role: chan_connected fires automatically via accept cb.)
    struct bt_conn_info info;
    if (bt_conn_get_info(conn, &info) == 0 && info.role == BT_CONN_ROLE_CENTRAL) {
        if (_zb_active_sock == NULL) return;
        if (_zb_active_sock->_conn == NULL) {
            _zb_active_sock->_conn = (void *)conn;
        }
        uint16_t psm = _zb_active_sock->_psm;
        uint16_t mtu = _zb_active_sock->_mtu ? _zb_active_sock->_mtu
                                              : BLE_L2CAP_DEFAULT_MTU;

        _zb_le_chan.chan.ops = &_zb_chan_ops;
        _zb_le_chan.rx.mtu = mtu;

        int rc = bt_l2cap_chan_connect(conn, &_zb_le_chan.chan, psm);
        if (rc) {
            LOG_ERR("bt_l2cap_chan_connect failed: %d", rc);
            _zb_active_sock->_conn_status = rc;
            k_sem_give(&_zb_conn_sem);
        }
        // Success path: _zb_chan_connected fires later and signals sem.
    }
}

static void _zb_gap_disconnected(struct bt_conn *conn, uint8_t reason) {
    ARG_UNUSED(conn);
    LOG_INF("GAP disconnected reason=0x%02x", reason);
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
// Scan-by-name (central mode)
// ---------------------------------------------------------------------------

struct _zb_scan_match_ctx {
    bool matched;
};

static bool _zb_match_local_name(struct bt_data *data, void *user_data) {
    struct _zb_scan_match_ctx *ctx = (struct _zb_scan_match_ctx *)user_data;
    if (data->type != BT_DATA_NAME_COMPLETE && data->type != BT_DATA_NAME_SHORTENED) {
        return true;  // keep parsing
    }
    size_t target_len = strlen(_zb_target_name);
    if ((size_t)data->data_len == target_len &&
        memcmp(data->data, _zb_target_name, target_len) == 0) {
        ctx->matched = true;
        return false;
    }
    return true;
}

static void _zb_scan_recv(const struct bt_le_scan_recv_info *info,
                          struct net_buf_simple *buf) {
    if (_zb_active_sock == NULL || _zb_active_sock->_conn != NULL) {
        return;  // not scanning, or already connecting/connected
    }

    struct _zb_scan_match_ctx ctx = {.matched = false};
    bt_data_parse(buf, _zb_match_local_name, &ctx);
    if (!ctx.matched) return;

    bt_le_scan_stop();
    _zb_scan_active = false;

    struct bt_conn *conn = NULL;
    int err = bt_conn_le_create(info->addr, BT_CONN_LE_CREATE_CONN,
                                BT_LE_CONN_PARAM_DEFAULT, &conn);
    if (err) {
        LOG_ERR("bt_conn_le_create failed: %d", err);
        if (_zb_active_sock != NULL) {
            _zb_active_sock->_conn_status = err;
        }
        k_sem_give(&_zb_conn_sem);
        return;
    }
    // bt_conn_le_create returns a new ref; stored on socket and unrefed in close.
    if (_zb_active_sock != NULL) {
        _zb_active_sock->_conn = (void *)conn;
    } else {
        bt_conn_unref(conn);
    }
}

static struct bt_le_scan_cb _zb_scan_cb = {
    .recv = _zb_scan_recv,
};

// ---------------------------------------------------------------------------
// Resource init / free
// ---------------------------------------------------------------------------

static z_result_t _zb_init_resources(_z_ble_l2cap_socket_t *sock) {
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

static void _zb_free_resources(_z_ble_l2cap_socket_t *sock) {
    struct net_buf *buf;
    while (k_msgq_get(&_zb_rx_msgq, &buf, K_NO_WAIT) == 0) {
        if (buf != NULL) net_buf_unref(buf);
    }
    if (sock->_remote_addr != NULL) {
        z_free(sock->_remote_addr);
        sock->_remote_addr = NULL;
    }
    sock->_chan = NULL;
    sock->_conn = NULL;
    sock->_connected = false;
    if (_zb_active_sock == sock) _zb_active_sock = NULL;
}

static z_result_t _zb_ensure_bt_enabled(void) {
    if (_zb_bt_enabled) return _Z_RES_OK;
    int err = bt_enable(NULL);
    if (err) {
        LOG_ERR("bt_enable failed: %d", err);
        return _Z_ERR_GENERIC;
    }
    _zb_bt_enabled = true;
    return _Z_RES_OK;
}

// ---------------------------------------------------------------------------
// Public API: open (central / client)
// ---------------------------------------------------------------------------

z_result_t _z_open_ble_l2cap(_z_ble_l2cap_socket_t *sock, const char *addr,
                              uint8_t addr_type, uint16_t psm, uint16_t mtu,
                              uint32_t tout_ms) {
    ARG_UNUSED(addr_type);
    if (sock == NULL || addr == NULL) return _Z_ERR_GENERIC;

    if (_zb_ensure_bt_enabled() != _Z_RES_OK) return _Z_ERR_GENERIC;

    sock->_psm = psm;
    sock->_mtu = (mtu == 0) ? BLE_L2CAP_DEFAULT_MTU : mtu;

    z_result_t ret = _zb_init_resources(sock);
    if (ret != _Z_RES_OK) return ret;

    // Address arg may be a BD address ("AA:BB:CC:DD:EE:FF") or a name
    // ("zenoh-ble").  Zephyr's CBCentralManager-style scan-by-name flow
    // matches the macOS port's convention; if the arg looks like a BD
    // address (contains ':'), fall back to the default name "zenoh-ble"
    // for the match — the BD is stored as remote_addr but unused.
    if (strchr(addr, ':') == NULL && addr[0] != '\0') {
        strncpy(_zb_target_name, addr, sizeof(_zb_target_name) - 1);
        _zb_target_name[sizeof(_zb_target_name) - 1] = '\0';
    } else {
        strcpy(_zb_target_name, _ZB_TARGET_NAME_DEFAULT);
    }

    if (!_zb_scan_cb_registered) {
        bt_le_scan_cb_register(&_zb_scan_cb);
        _zb_scan_cb_registered = true;
    }

    struct bt_le_scan_param scan_param = {
        .type     = BT_LE_SCAN_TYPE_ACTIVE,
        .options  = BT_LE_SCAN_OPT_NONE,
        .interval = BT_GAP_SCAN_FAST_INTERVAL,
        .window   = BT_GAP_SCAN_FAST_WINDOW,
    };
    int err = bt_le_scan_start(&scan_param, NULL);
    if (err) {
        LOG_ERR("bt_le_scan_start failed: %d", err);
        _zb_free_resources(sock);
        return _Z_ERR_GENERIC;
    }
    _zb_scan_active = true;

    // Wait for the chained scan→GAP→L2CAP CoC bring-up.  Add a generous
    // margin on top of tout_ms to cover scan-discovery + GAP + L2CAP
    // negotiation.
    k_timeout_t total = K_MSEC((uint32_t)tout_ms + 5000);
    if (k_sem_take(&_zb_conn_sem, total) != 0) {
        LOG_ERR("connection timeout");
        if (_zb_scan_active) bt_le_scan_stop();
        _zb_scan_active = false;
        _zb_free_resources(sock);
        return _Z_ERR_GENERIC;
    }
    if (_zb_scan_active) {
        bt_le_scan_stop();
        _zb_scan_active = false;
    }
    if (sock->_conn_status != 0 || !sock->_connected) {
        LOG_ERR("open failed status=%d", sock->_conn_status);
        _zb_free_resources(sock);
        return _Z_ERR_GENERIC;
    }

    sock->_remote_addr = z_malloc(strlen(addr) + 1);
    if (sock->_remote_addr != NULL) strcpy(sock->_remote_addr, addr);

    LOG_INF("BLE L2CAP open OK target=%s psm=%u mtu=%u",
            _zb_target_name, sock->_psm, sock->_mtu);
    return _Z_RES_OK;
}

// ---------------------------------------------------------------------------
// Public API: listen (peripheral / server)
// ---------------------------------------------------------------------------

z_result_t _z_listen_ble_l2cap(_z_ble_l2cap_socket_t *sock, uint16_t psm,
                                uint16_t mtu, uint32_t tout_ms) {
    if (sock == NULL) return _Z_ERR_GENERIC;
    if (_zb_ensure_bt_enabled() != _Z_RES_OK) return _Z_ERR_GENERIC;

    sock->_psm = psm;
    sock->_mtu = (mtu == 0) ? BLE_L2CAP_DEFAULT_MTU : mtu;

    z_result_t ret = _zb_init_resources(sock);
    if (ret != _Z_RES_OK) return ret;

    if (!_zb_l2cap_server_registered) {
        _zb_l2cap_server.psm       = psm;
        _zb_l2cap_server.sec_level = BT_SECURITY_L1;
        _zb_l2cap_server.accept    = _zb_l2cap_accept;
        int err = bt_l2cap_server_register(&_zb_l2cap_server);
        if (err) {
            LOG_ERR("bt_l2cap_server_register failed: %d", err);
            _zb_free_resources(sock);
            return _Z_ERR_GENERIC;
        }
        _zb_l2cap_server_registered = true;
    }

    bt_set_name(_ZB_TARGET_NAME_DEFAULT);

    int err = bt_le_adv_start(BT_LE_ADV_CONN_FAST_1, _zb_ad, ARRAY_SIZE(_zb_ad),
                              _zb_sd, ARRAY_SIZE(_zb_sd));
    if (err) {
        LOG_ERR("bt_le_adv_start failed: %d", err);
        _zb_free_resources(sock);
        return _Z_ERR_GENERIC;
    }
    _zb_adv_active = true;
    LOG_INF("BLE L2CAP listening psm=%u mtu=%u", psm, sock->_mtu);

    k_timeout_t timeout = (tout_ms == 0) ? K_FOREVER : K_MSEC(tout_ms);
    if (k_sem_take(&_zb_conn_sem, timeout) != 0) {
        LOG_ERR("listen timeout");
        bt_le_adv_stop();
        _zb_adv_active = false;
        _zb_free_resources(sock);
        return _Z_ERR_GENERIC;
    }
    if (sock->_conn_status != 0 || !sock->_connected) {
        LOG_ERR("accept failed status=%d", sock->_conn_status);
        if (_zb_adv_active) {
            bt_le_adv_stop();
            _zb_adv_active = false;
        }
        _zb_free_resources(sock);
        return _Z_ERR_GENERIC;
    }

    // Single-connection model: stop advertising once a peer is connected.
    bt_le_adv_stop();
    _zb_adv_active = false;

    LOG_INF("BLE L2CAP listen OK psm=%u mtu=%u", psm, sock->_mtu);
    return _Z_RES_OK;
}

// ---------------------------------------------------------------------------
// Public API: close
// ---------------------------------------------------------------------------

void _z_close_ble_l2cap(_z_ble_l2cap_socket_t *sock) {
    if (sock == NULL) return;

    if (sock->_chan != NULL) {
        bt_l2cap_chan_disconnect((struct bt_l2cap_chan *)sock->_chan);
    }
    if (sock->_conn != NULL) {
        struct bt_conn *conn = (struct bt_conn *)sock->_conn;
        bt_conn_disconnect(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
        bt_conn_unref(conn);
    }
    if (_zb_adv_active) {
        bt_le_adv_stop();
        _zb_adv_active = false;
    }
    if (_zb_scan_active) {
        bt_le_scan_stop();
        _zb_scan_active = false;
    }
    _zb_free_resources(sock);
}

// ---------------------------------------------------------------------------
// Public API: read (blocking via Zephyr message queue)
// ---------------------------------------------------------------------------

size_t _z_read_ble_l2cap(const _z_ble_l2cap_socket_t sock, uint8_t *ptr, size_t len) {
    ARG_UNUSED(sock);
    struct net_buf *buf = NULL;
    if (k_msgq_get(&_zb_rx_msgq, &buf, K_MSEC(BLE_L2CAP_RUNTIME_RCVTIMEO_MS)) != 0) {
        return SIZE_MAX;  // timeout — keep keep_alive task scheduled
    }
    if (buf == NULL) {
        return SIZE_MAX;  // sentinel = peer disconnected
    }
    size_t to_copy = (buf->len < len) ? buf->len : len;
    memcpy(ptr, buf->data, to_copy);
    net_buf_unref(buf);
    return to_copy;
}

// ---------------------------------------------------------------------------
// Public API: send
// ---------------------------------------------------------------------------

size_t _z_send_ble_l2cap(const _z_ble_l2cap_socket_t sock, const uint8_t *ptr, size_t len) {
    if (!sock._connected || sock._chan == NULL) {
        LOG_WRN("send: not connected");
        return SIZE_MAX;
    }
    if (len > sock._mtu) {
        LOG_ERR("send: len %u > mtu %u", (unsigned)len, sock._mtu);
        return SIZE_MAX;
    }

    // Allocate a tx buffer and reserve the L2CAP SDU send headroom that
    // bt_l2cap_chan_send needs for credit-based flow control framing.
    // (Zephyr v4.2 has no bt_l2cap_create_pdu_timeout; the documented pattern
    // is net_buf_alloc + net_buf_reserve.)
    struct net_buf *tx = net_buf_alloc(&_zb_tx_pool, K_MSEC(1000));
    if (tx == NULL) {
        LOG_ERR("send: tx pdu alloc failed");
        return SIZE_MAX;
    }
    net_buf_reserve(tx, BT_L2CAP_SDU_CHAN_SEND_RESERVE);
    if (net_buf_tailroom(tx) < len) {
        LOG_ERR("send: tx tailroom %u < len %u",
                (unsigned)net_buf_tailroom(tx), (unsigned)len);
        net_buf_unref(tx);
        return SIZE_MAX;
    }
    net_buf_add_mem(tx, ptr, len);

    int rc = bt_l2cap_chan_send((struct bt_l2cap_chan *)sock._chan, tx);
    if (rc < 0) {
        if (rc == -EAGAIN) {
            // Backpressured — wait for sent callback and retry once.
            if (k_sem_take((struct k_sem *)sock._tx_sem, K_MSEC(5000)) != 0) {
                LOG_ERR("send: tx unstall timeout");
                net_buf_unref(tx);
                return SIZE_MAX;
            }
            rc = bt_l2cap_chan_send((struct bt_l2cap_chan *)sock._chan, tx);
            if (rc < 0) {
                LOG_ERR("send: retry failed: %d", rc);
                net_buf_unref(tx);
                return SIZE_MAX;
            }
        } else {
            LOG_ERR("send: bt_l2cap_chan_send failed: %d", rc);
            net_buf_unref(tx);
            return SIZE_MAX;
        }
    }
    // bt_l2cap_chan_send takes ownership on success — do NOT unref here.
    return len;
}

// ---------------------------------------------------------------------------
// Per-socket read for transport read task
// ---------------------------------------------------------------------------

size_t _z_ble_l2cap_read_socket(const _z_sys_net_socket_t socket, uint8_t *ptr, size_t len) {
    ARG_UNUSED(socket);
    if (_zb_active_sock == NULL) return SIZE_MAX;
    return _z_read_ble_l2cap(*_zb_active_sock, ptr, len);
}

#endif /* Z_FEATURE_LINK_BLE_L2CAP == 1 && defined(ZENOH_ZEPHYR) */
