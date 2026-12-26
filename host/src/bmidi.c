/* SPDX-License-Identifier: MPL-2.0
 * Copyright (C) 2026 RemoteFM1 contributors */
/* BLE-MIDI packets to and from a MIDI octet stream (include/rfm/bmidi.h). */
#include <string.h>

#include "rfm/bmidi.h"

#define BM_MAX_CAP 512u                                 /* the most a packet may hold anywhere (ATT's maximum) */

void bmidi_rx_init(bmidi_rx_t *r)
{
    r->after_ts = 0;
}

int bmidi_rx_feed(bmidi_rx_t *r, const uint8_t *p, uint32_t n, uint8_t *out, uint32_t outn)
{
    uint32_t i, k = 0;
    if (n < 1u || (p[0] & 0xC0u) != 0x80u)
        return -1;
    r->after_ts = 0;                                    /* the header is not counted: an octet with bit 7 set */
    for (i = 1; i < n; i++) {                           /* right after it is a timestamp octet */
        const uint8_t b = p[i];
        if ((b & 0x80u) && !r->after_ts) {              /* a timestamp octet: dropped */
            r->after_ts = 1;
            continue;
        }
        r->after_ts = 0;                                /* a status octet (after a timestamp octet) or a data octet */
        if (k < outn)
            out[k++] = b;
    }
    return (int)k;
}

uint32_t bmidi_pack(const uint8_t *msg, uint32_t n, uint32_t cap, uint32_t ts_ms,
                    int (*pkt)(void *ctx, const uint8_t *data, uint32_t len), void *ctx)
{
    uint8_t buf[BM_MAX_CAP];
    const uint32_t ts = ts_ms & 0x1FFFu;
    const uint8_t hi = (uint8_t)(0x80u | (ts >> 7)), lo = (uint8_t)(0x80u | (ts & 0x7Fu));
    const uint32_t data = n - 1u;                       /* F0 and the body: the octets before the closing F7 */
    uint32_t i = 0, sent = 0;
    int closed = 0;
    if (!msg || !pkt || n < 2u || msg[0] != 0xF0u || msg[n - 1] != 0xF7u)
        return 0;
    if (cap > BM_MAX_CAP)
        cap = BM_MAX_CAP;
    if (cap < 8u)
        return 0;
    while (i < data) {
        uint32_t k = 0, rem, take;
        buf[k++] = hi;
        buf[k++] = lo;
        rem = data - i;                                 /* data octets not sent yet */
        if (rem <= cap - 4u) {
            /* The rest of the data plus the closing timestamp octet and F7
             * all fit in this packet. */
            memcpy(buf + k, msg + i, rem);
            k += rem;
            i += rem;
            buf[k++] = lo;
            buf[k++] = 0xF7u;
            closed = 1;
        } else {
            /* No room for the closing timestamp octet and F7: carry at most
             * cap - 2 data octets, leaving the rest for following packets. */
            take = rem < cap - 2u ? rem : cap - 2u;
            memcpy(buf + k, msg + i, take);
            k += take;
            i += take;
        }
        if (!pkt(ctx, buf, k))
            return 0;
        sent++;
    }
    /* All data octets went out without room for the closing timestamp octet
     * and F7 in the last packet: emit a closing packet of its own. */
    if (!closed) {
        uint8_t tail[4];
        tail[0] = hi;
        tail[1] = lo;
        tail[2] = lo;
        tail[3] = 0xF7u;
        if (!pkt(ctx, tail, sizeof tail))
            return 0;
        sent++;
    }
    return sent;
}
