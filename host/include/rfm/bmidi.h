/* SPDX-License-Identifier: MPL-2.0
 * Copyright (C) 2026 RemoteFM1 contributors */
/* libremotefm1: BLE-MIDI packets (MIDI Association, "Specification for MIDI over Bluetooth Low Energy" 1.0) as
 * RemoteFM1's units take and give them (fm1-base bt/ble/ble_midi.c). Portable C99, no OS calls.
 *
 * A packet: a header octet 10hhhhhh (timestamp bits 12..7), then, for each message, a timestamp octet 1lllllll
 * (bits 6..0) and the message. A status octet never comes without a timestamp octet before it, F0 and F7 included.
 * A SysEx goes on over packets: the next packet's octets after its header at once (a host may put a timestamp
 * octet there), and the closing F7 after a timestamp octet of its own. Inside the MIDI stream the header and the
 * timestamp octets are gone; what tells a timestamp octet from a channel status octet (the same 0x80..0xBF) is
 * position: a timestamp octet follows the header, a data octet or the end of a message, a status octet a
 * timestamp octet. */
#ifndef RFM_BMIDI_H
#define RFM_BMIDI_H
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t after_ts;                                    /* the last octet taken was a timestamp octet */
} bmidi_rx_t;

void bmidi_rx_init(bmidi_rx_t *r);
/* one packet's payload (the characteristic's value, n >= 1) to its MIDI octets in out (outn octets): their number
 * (0: none, e.g. a header alone), -1 without a valid header (a unit ignores such a packet too) */
int bmidi_rx_feed(bmidi_rx_t *r, const uint8_t *p, uint32_t n, uint8_t *out, uint32_t outn);

/* one SysEx message (F0 ... F7) as packets of at most cap octets each (the ATT payload, the MTU - 3; at least 8):
 * pkt(ctx, data, len) sends one. ts_ms is now: its low 13 bits are the timestamps. Returns the packets sent, 0 on a
 * bad argument or when pkt refused one. */
uint32_t bmidi_pack(const uint8_t *msg, uint32_t n, uint32_t cap, uint32_t ts_ms,
                    int (*pkt)(void *ctx, const uint8_t *data, uint32_t len), void *ctx);

#ifdef __cplusplus
}
#endif
#endif
