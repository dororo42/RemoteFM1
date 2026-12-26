/* SPDX-License-Identifier: GPL-3.0-only
 * Copyright (C) 2026 RemoteFM1 contributors */
/* libremotefm1's Linux back end: BLE-MIDI over BlueZ (the system bus; org.bluez, 5.46 or later for
 * AcquireWrite / AcquireNotify). RemoteFM1's Bluetooth unit is a GATT server with the MIDI service
 * (03b80e5a-ede8-4b33-a751-6ce34ec4c700) and its MIDI characteristic (7772e5db-3868-4112-a1a9-f2669d106bf3): a
 * BLE-MIDI packet goes out as one ATT write command, the unit's packets come as notifications. The link is an
 * RFM_LINK_SX one: the session takes it as Bluetooth from the unit's HELLO_R and paces its frames for it.
 *
 * A thread of the back end's own owns the bus connection and the two pipes BlueZ hands out (packet mode: one
 * write is one ATT packet, one read is one notification), and reconnects on its own when the unit goes away; the
 * session's thread adds the link while the connection is up (pump), gives the session what the unit sent (pump)
 * and sleeps in wait() until something arrives. libdbus-1.so.3 is loaded when the back end is made: nothing of it
 * is linked.
 *
 * SAFETY: nothing goes on the air unless cfg.allow_devices is set (fm1remote's --device): new() refuses otherwise.
 * The unit is found among the devices BlueZ already knows (paired ones; nothing here pairs or scans), by
 * cfg.address or, without one, as the one paired device with the MIDI service. */
#ifndef RFM_BLE_H
#define RFM_BLE_H
#include <stddef.h>
#include <stdint.h>
#include "session.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int allow_devices;               /* 1: the unit may be connected to (fm1remote's --device) */
    const char *address;             /* the unit's address (AA:BB:CC:DD:EE:FF, any case); NULL: the one paired MIDI device */
    const char *name_filter;         /* without an address: only devices whose name contains this (any case) */
    const char *adapter;             /* hci0: a name, or a path (/org/bluez/hci0); NULL: hci0 */
    uint32_t connect_timeout_ms;     /* the device's Connect call (its services are found meanwhile); 0: 20000 */
    uint32_t retry_ms;               /* a failed connection, or a lost one, tried again after; 0: 5000 */
    uint32_t max_packet;             /* the most octets in a packet to the unit, below the ATT payload; 0: the MTU's */
    void (*log)(void *ctx, const char *msg);
    void *log_ctx;
} rfm_ble_cfg_t;

typedef struct {
    uint32_t attempts, connects, drops;              /* connections tried, made, lost */
    uint32_t links;                                  /* times the link went into the session */
    uint32_t rx_packets, rx_bytes, rx_bad, rx_dropped;   /* notifications, their octets, without a header, lost (a full queue) */
    uint32_t tx_packets, tx_bytes, tx_failed;        /* BLE-MIDI packets written, the SysEx octets in them, writes refused */
} rfm_ble_stats_t;

typedef struct rfm_ble rfm_ble_t;
rfm_ble_t *rfm_ble_new(const rfm_ble_cfg_t *cfg, char *err, size_t errn);
void rfm_ble_attach(rfm_ble_t *b, rfm_session_t *s);   /* the session the link goes to; connecting starts */
void rfm_ble_rescan(rfm_ble_t *b);                      /* the session's rescan callback (its thread): try now, if down */
void rfm_ble_pump(rfm_ble_t *b, uint32_t now_ms);       /* the link as it is, and the unit's input -> the session */
void rfm_ble_wait(rfm_ble_t *b, uint32_t timeout_ms);   /* sleeps until input arrives, the link changes, or the timeout */
void rfm_ble_stats(rfm_ble_t *b, rfm_ble_stats_t *st);
void rfm_ble_free(rfm_ble_t *b);                        /* stops the thread and closes everything (after the session stopped) */

#ifdef __cplusplus
}
#endif
#endif
