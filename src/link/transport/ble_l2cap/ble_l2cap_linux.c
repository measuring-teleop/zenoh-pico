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

#include "zenoh-pico/config.h"

#if Z_FEATURE_LINK_BLE_L2CAP == 1 && defined(ZENOH_LINUX)

#include <errno.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <sys/socket.h>

// BlueZ headers
#include <bluetooth/bluetooth.h>
#include <bluetooth/l2cap.h>

// Socket options for LE MTU (kernel 4.9+)
#ifndef BT_RCVMTU
#define BT_RCVMTU 13
#endif
#ifndef BT_SNDMTU
#define BT_SNDMTU 14
#endif

// BLE address types
#ifndef BDADDR_LE_PUBLIC
#define BDADDR_LE_PUBLIC 0x01
#endif
#ifndef BDADDR_LE_RANDOM
#define BDADDR_LE_RANDOM 0x02
#endif

#include "zenoh-pico/link/transport/ble_l2cap.h"
#include "zenoh-pico/utils/logging.h"

// ---------------------------------------------------------------------------
// Active fd tracking (BLE is single-connection)
// ---------------------------------------------------------------------------
// The zenoh-pico link API passes socket structs by value/const, so we can't
// update the fd through the API after open. Use a static global instead.
// BLE L2CAP is inherently single-connection, so this is safe.

static volatile int _ble_active_fd = -1;

// ---------------------------------------------------------------------------
// Workaround: kernel >= 6.10 L2CAP CoC credit replenishment bug
// ---------------------------------------------------------------------------
// l2cap_chan_rx_avail() early-returns when rx_avail == previous rx_avail,
// preventing credit recalculation after recv(). Toggling SO_RCVBUF forces
// a different rx_avail on the next recv() → bypasses the check → re-issues
// credits. See kernel commit ce60b9231b66 and fix-l2cap-credits.patch.

static int _ble_rcvbuf_toggle = 0;
#define _BLE_RCVBUF_BASE 131072

static void _z_ble_poke_rcvbuf(int fd) {
    _ble_rcvbuf_toggle ^= 1;
    int rcvbuf = _BLE_RCVBUF_BASE + (_ble_rcvbuf_toggle * 2);
    setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));
}

// ---------------------------------------------------------------------------
// Helper: Set socket timeout
// ---------------------------------------------------------------------------

static void _z_ble_set_timeout(int fd, uint32_t tout_ms) {
    if (tout_ms == 0) {
        return;
    }

    struct timeval tv;
    tv.tv_sec = (time_t)(tout_ms / 1000);
    tv.tv_usec = (suseconds_t)((tout_ms % 1000) * 1000);

    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

z_result_t _z_open_ble_l2cap(_z_ble_l2cap_socket_t *sock, const char *addr,
                              uint8_t addr_type, uint16_t psm, uint16_t mtu,
                              uint32_t tout_ms) {
    if (sock == NULL || addr == NULL) {
        return _Z_ERR_GENERIC;
    }

    int fd = socket(PF_BLUETOOTH, SOCK_SEQPACKET, BTPROTO_L2CAP);
    if (fd < 0) {
        _Z_ERROR("BLE L2CAP socket() failed: %s", strerror(errno));
        return _Z_ERR_TRANSPORT_OPEN_FAILED;
    }

    _z_ble_set_timeout(fd, tout_ms);

    // Bind with LE address type FIRST — sets L2CAP_MODE_LE_FLOWCTL.
    // BT_RCVMTU setsockopt requires this mode, which the kernel only
    // activates after bind() with a LE address type.
    struct sockaddr_l2 local_addr;
    memset(&local_addr, 0, sizeof(local_addr));
    local_addr.l2_family = AF_BLUETOOTH;
    local_addr.l2_bdaddr_type = BDADDR_LE_PUBLIC;
    bacpy(&local_addr.l2_bdaddr, BDADDR_ANY);

    if (bind(fd, (struct sockaddr *)&local_addr, sizeof(local_addr)) < 0) {
        _Z_ERROR("BLE L2CAP bind() failed: %s", strerror(errno));
    }

    // Request large IMTU to maximize initial L2CAP credits.
    // Kernel >= 6.10 has a credit replenishment bug in l2cap_chan_rx_avail():
    // the rx_avail == rx_avail early-return prevents credit recalculation when
    // integer rounding produces the same value after recv(). Credits exhaust
    // after ~65 SDUs with rcvbuf=128KB. Fix: patched bluetooth.ko (see
    // kernel-patch/fix-l2cap-credits.patch). Increasing rcvbuf beyond 128KB
    // causes shorter sessions (BLE link drops at ~10s with 7MB rcvbuf).
    uint16_t imtu = 65535;
    if (setsockopt(fd, SOL_BLUETOOTH, BT_RCVMTU, &imtu, sizeof(imtu)) < 0) {
        if (setsockopt(fd, SOL_BLUETOOTH, BT_RCVMTU, &mtu, sizeof(mtu)) < 0) {
            _Z_ERROR("BLE L2CAP setsockopt(BT_RCVMTU) failed: %s", strerror(errno));
        }
    }

    // Increase receive buffer to support the large IMTU.
    // NOTE: values >> 128KB cause shorter BLE sessions (suspected Intel
    // controller issue with large initial L2CAP credit counts).
    int rcvbuf = 131072;
    setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));

    struct sockaddr_l2 remote_addr;
    memset(&remote_addr, 0, sizeof(remote_addr));
    remote_addr.l2_family = AF_BLUETOOTH;
    remote_addr.l2_psm = htobs(psm);
    remote_addr.l2_cid = 0;
    remote_addr.l2_bdaddr_type = (addr_type == _Z_BLE_ADDR_TYPE_RANDOM)
                                     ? BDADDR_LE_RANDOM
                                     : BDADDR_LE_PUBLIC;

    if (str2ba(addr, &remote_addr.l2_bdaddr) != 0) {
        _Z_ERROR("BLE L2CAP: invalid address '%s'", addr);
        close(fd);
        return _Z_ERR_TRANSPORT_OPEN_FAILED;
    }

    if (connect(fd, (struct sockaddr *)&remote_addr, sizeof(remote_addr)) < 0) {
        _Z_ERROR("BLE L2CAP connect() failed: %s", strerror(errno));
        close(fd);
        return _Z_ERR_TRANSPORT_OPEN_FAILED;
    }

    // Connect succeeded — override SO_RCVTIMEO only so the cooperative
    // executor running read+keep_alive+lease tasks isn't blocked in recv()
    // for the full connect timeout when idle. Keep SO_SNDTIMEO at the
    // connection timeout because send() may legitimately block waiting for
    // L2CAP send credits to arrive from the peer (low publish rates can take
    // many seconds before a credit PDU arrives).
    {
        struct timeval tv;
        tv.tv_sec = (time_t)(BLE_L2CAP_RUNTIME_RCVTIMEO_MS / 1000);
        tv.tv_usec = (suseconds_t)((BLE_L2CAP_RUNTIME_RCVTIMEO_MS % 1000) * 1000);
        setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    }

    // Query negotiated send MTU
    uint16_t snd_mtu = 0;
    socklen_t optlen = sizeof(snd_mtu);
    if (getsockopt(fd, SOL_BLUETOOTH, BT_SNDMTU, &snd_mtu, &optlen) == 0) {
        sock->_mtu = (snd_mtu < mtu) ? snd_mtu : mtu;
    } else {
        sock->_mtu = mtu;
    }

    _ble_active_fd = fd;
    sock->_sock._fd = fd;
    sock->_psm = psm;

    _Z_INFO("BLE L2CAP open: addr=%s psm=%u mtu=%u", addr, psm, sock->_mtu);

    return _Z_RES_OK;
}

z_result_t _z_listen_ble_l2cap(_z_ble_l2cap_socket_t *sock, uint16_t psm,
                                uint16_t mtu, uint32_t tout_ms) {
    if (sock == NULL) {
        return _Z_ERR_GENERIC;
    }

    int listen_fd = socket(PF_BLUETOOTH, SOCK_SEQPACKET, BTPROTO_L2CAP);
    if (listen_fd < 0) {
        _Z_ERROR("BLE L2CAP socket() failed: %s", strerror(errno));
        return _Z_ERR_TRANSPORT_OPEN_FAILED;
    }

    if (setsockopt(listen_fd, SOL_BLUETOOTH, BT_RCVMTU, &mtu, sizeof(mtu)) < 0) {
        _Z_ERROR("BLE L2CAP setsockopt(BT_RCVMTU) failed: %s", strerror(errno));
    }

    _z_ble_set_timeout(listen_fd, tout_ms);

    struct sockaddr_l2 local_addr;
    memset(&local_addr, 0, sizeof(local_addr));
    local_addr.l2_family = AF_BLUETOOTH;
    local_addr.l2_psm = htobs(psm);
    local_addr.l2_cid = 0;
    bacpy(&local_addr.l2_bdaddr, BDADDR_ANY);
    local_addr.l2_bdaddr_type = BDADDR_LE_PUBLIC;

    if (bind(listen_fd, (struct sockaddr *)&local_addr, sizeof(local_addr)) < 0) {
        _Z_ERROR("BLE L2CAP bind() failed: %s", strerror(errno));
        close(listen_fd);
        return _Z_ERR_TRANSPORT_OPEN_FAILED;
    }

    if (listen(listen_fd, 1) < 0) {
        _Z_ERROR("BLE L2CAP listen() failed: %s", strerror(errno));
        close(listen_fd);
        return _Z_ERR_TRANSPORT_OPEN_FAILED;
    }

    _Z_INFO("BLE L2CAP listening: psm=%u mtu=%u", psm, mtu);

    struct sockaddr_l2 peer_addr;
    memset(&peer_addr, 0, sizeof(peer_addr));
    socklen_t peer_len = sizeof(peer_addr);
    int client_fd = accept(listen_fd, (struct sockaddr *)&peer_addr, &peer_len);
    if (client_fd < 0) {
        _Z_ERROR("BLE L2CAP accept() failed: %s", strerror(errno));
        close(listen_fd);
        return _Z_ERR_TRANSPORT_OPEN_FAILED;
    }

    close(listen_fd);

    uint16_t snd_mtu = 0;
    socklen_t optlen = sizeof(snd_mtu);
    if (getsockopt(client_fd, SOL_BLUETOOTH, BT_SNDMTU, &snd_mtu, &optlen) == 0) {
        sock->_mtu = (snd_mtu < mtu) ? snd_mtu : mtu;
    } else {
        sock->_mtu = mtu;
    }

    sock->_sock._fd = client_fd;
    sock->_psm = psm;
    _ble_active_fd = client_fd;

    char addr_str[18];
    ba2str(&peer_addr.l2_bdaddr, addr_str);
    sock->_remote_addr = strdup(addr_str);

    _Z_INFO("BLE L2CAP accepted: peer=%s psm=%u mtu=%u",
            addr_str, psm, sock->_mtu);

    return _Z_RES_OK;
}

void _z_close_ble_l2cap(_z_ble_l2cap_socket_t *sock) {
    if (_ble_active_fd >= 0) {
        close(_ble_active_fd);
        _ble_active_fd = -1;
    }
    if (sock != NULL) {
        sock->_sock._fd = -1;
        if (sock->_remote_addr != NULL) {
            free(sock->_remote_addr);
            sock->_remote_addr = NULL;
        }
    }
    _Z_INFO("BLE L2CAP closed");
}

size_t _z_read_ble_l2cap(const _z_ble_l2cap_socket_t sock, uint8_t *ptr,
                          size_t len) {
    (void)sock;
    int fd = _ble_active_fd;
    if (fd < 0) {
        return SIZE_MAX;
    }

    ssize_t rb = recv(fd, ptr, len, 0);
    if (rb <= 0) {
        return SIZE_MAX;
    }
    _z_ble_poke_rcvbuf(fd);
    return (size_t)rb;
}

size_t _z_ble_l2cap_read_socket(const _z_sys_net_socket_t socket, uint8_t *ptr,
                                 size_t len) {
    (void)socket;
    int fd = _ble_active_fd;
    if (fd < 0) {
        return SIZE_MAX;
    }

    ssize_t rb = recv(fd, ptr, len, 0);
    if (rb <= 0) {
        return SIZE_MAX;
    }
    _z_ble_poke_rcvbuf(fd);
    return (size_t)rb;
}

size_t _z_send_ble_l2cap(const _z_ble_l2cap_socket_t sock, const uint8_t *ptr,
                          size_t len) {
    static int tx_count = 0;
    tx_count++;
    (void)sock;
    int fd = _ble_active_fd;
    if (fd < 0) {
        _Z_ERROR("BLE L2CAP send() failed: no active channel");
        return SIZE_MAX;
    }

    // First try non-blocking to detect if kernel wants to block (credits=0)
    ssize_t wb = send(fd, ptr, len, MSG_DONTWAIT);
    if (wb < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
        _Z_INFO("BLE L2CAP send #%d: WOULD BLOCK (credits=0?), retrying blocking",
                tx_count);
        struct timespec t0, t1;
        clock_gettime(CLOCK_MONOTONIC, &t0);
        wb = send(fd, ptr, len, 0);  // Blocking retry
        clock_gettime(CLOCK_MONOTONIC, &t1);
        long ms = (t1.tv_sec - t0.tv_sec) * 1000 + (t1.tv_nsec - t0.tv_nsec) / 1000000;
        if (wb < 0) {
            _Z_ERROR("BLE L2CAP send #%d failed after %ldms block: %s",
                     tx_count, ms, strerror(errno));
            return SIZE_MAX;
        }
        _Z_INFO("BLE L2CAP send #%d: unblocked after %ldms, %zd bytes",
                tx_count, ms, wb);
        return (size_t)wb;
    }
    if (wb < 0) {
        _Z_ERROR("BLE L2CAP send #%d failed: %s", tx_count, strerror(errno));
        return SIZE_MAX;
    }
    return (size_t)wb;
}

#endif /* Z_FEATURE_LINK_BLE_L2CAP == 1 && defined(ZENOH_LINUX) */
