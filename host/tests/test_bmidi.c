/* SPDX-License-Identifier: MPL-2.0
 * Copyright (C) 2026 RemoteFM1 contributors */
/* BLE-MIDI packets (rfm/bmidi.h): the unit's packets to MIDI octets (a panel message, running status, real time
 * between, a SysEx over packets as the unit sends it and as a host that timestamps every packet sends it); a
 * SysEx to packets of a given size, their form, and what the unit's decoder rule reads back from them. */
#include <string.h>

#include "check.h"
#include "rfm/bmidi.h"

static uint8_t got[8192];
static uint32_t got_n, got_packets, got_biggest, pkt_len[1024], pkt_n;

static void got_reset(void)
{
    got_n = got_packets = got_biggest = pkt_n = 0;
}

static int take(void *ctx, const uint8_t *p, uint32_t n)
{
    (void)ctx;
    if (got_n + n > sizeof got)
        return 0;
    memcpy(got + got_n, p, n);
    got_n += n;
    got_packets++;
    if (pkt_n < 1024)
        pkt_len[pkt_n++] = n;
    if (n > got_biggest)
        got_biggest = n;
    return 1;
}

/* p's MIDI octets, one packet (its payload as the characteristic gave it) */
static uint32_t feed1(bmidi_rx_t *r, const uint8_t *p, uint32_t n)
{
    uint8_t out[600];
    const int k = bmidi_rx_feed(r, p, n, out, sizeof out);
    CHECK(k >= 0);
    if (k > 0) {
        CHECK(bmidi_rx_feed(r, p, n, got + got_n, 0) == 0);     /* no room: nothing written, no overrun */
        if (got_n + (uint32_t)k <= sizeof got) {
            memcpy(got + got_n, out, (size_t)k);
            got_n += (uint32_t)k;
        }
    }
    return k > 0 ? (uint32_t)k : 0;
}

static int same(const uint8_t *p, uint32_t n)
{
    return got_n == n && memcmp(got, p, n) == 0;
}

/* what the unit's decoder (fm1-base ble_midi_dec) hands on for a packet it gets: its octets with the header and
 * the timestamp octets dropped, by its own rule (a bit-7 octet is a timestamp octet unless one was just taken) */
static uint32_t unit_reads(const uint8_t *p, uint32_t n, uint8_t *out)
{
    uint32_t i, k = 0;
    int after_ts = 0;
    if (n < 1u || (p[0] & 0xC0u) != 0x80u)
        return 0;
    for (i = 1; i < n; i++) {
        if (!(p[i] & 0x80u)) {
            out[k++] = p[i];
            after_ts = 0;
        } else if (!after_ts) {
            after_ts = 1;
        } else {
            out[k++] = p[i];
            after_ts = 0;
        }
    }
    return k;
}

/* the packets bmidi_pack's rule makes of d data octets */
static uint32_t expect_packets(uint32_t d, uint32_t cap)
{
    uint32_t p = 0;
    for (;;) {
        p++;
        if (d <= cap - 4u)
            return p;
        d -= d < cap - 2u ? d : cap - 2u;
    }
}

static void test_rx(void)
{
    bmidi_rx_t r;
    bmidi_rx_init(&r);
    got_reset();
    {
        const uint8_t p[] = {0x80, 0x80, 0x9F, 0x53, 0x64};            /* key 0 down, velocity 100 */
        CHECK(feed1(&r, p, sizeof p) == 3);
        CHECK(same(p + 2, 3));
    }
    got_reset();
    {
        const uint8_t p[] = {0x80, 0x80, 0x8F, 0x53, 0x00};            /* key 0 up */
        CHECK(feed1(&r, p, sizeof p) == 3);
        CHECK(same(p + 2, 3));
    }
    got_reset();
    {
        /* two matrix buttons, the second by running status after its own timestamp octet */
        const uint8_t p[] = {0x80, 0x80, 0x9E, 0x05, 0x7F, 0x80, 0x05, 0x00};
        const uint8_t m[] = {0x9E, 0x05, 0x7F, 0x05, 0x00};
        CHECK(feed1(&r, p, sizeof p) == 5);
        CHECK(same(m, sizeof m));
    }
    got_reset();
    {
        const uint8_t p[] = {0x80, 0x80, 0xF8, 0x80, 0xF8};            /* clock, twice */
        const uint8_t m[] = {0xF8, 0xF8};
        CHECK(feed1(&r, p, sizeof p) == 2);
        CHECK(same(m, sizeof m));
    }
    got_reset();
    {
        /* MASTER: CC 7 / 27 on channel 15 */
        const uint8_t p[] = {0x80, 0x80, 0xBE, 0x07, 0x20, 0x80, 0xBE, 0x27, 0x08};
        const uint8_t m[] = {0xBE, 0x07, 0x20, 0xBE, 0x27, 0x08};
        CHECK(feed1(&r, p, sizeof p) == 6);
        CHECK(same(m, sizeof m));
    }
    got_reset();
    {
        /* a SysEx over three packets as the unit sends it: the next one's octets after its header at once */
        const uint8_t a[] = {0x80, 0x80, 0xF0, 0x7D, 0x52, 0x46, 0x01, 0x02};
        const uint8_t b[] = {0x80, 0x03, 0x04, 0x05};
        const uint8_t c[] = {0x80, 0x80, 0xF7};
        const uint8_t m[] = {0xF0, 0x7D, 0x52, 0x46, 0x01, 0x02, 0x03, 0x04, 0x05, 0xF7};
        CHECK(feed1(&r, a, sizeof a) == 6);
        CHECK(feed1(&r, b, sizeof b) == 3);
        CHECK(feed1(&r, c, sizeof c) == 1);
        CHECK(same(m, sizeof m));
    }
    got_reset();
    {
        /* the same from a host that timestamps every packet, and timestamps a data byte that is 0x8x-like */
        const uint8_t a[] = {0x81, 0x84, 0xF0, 0x7D};
        const uint8_t b[] = {0x81, 0x85, 0x52, 0x46, 0x7E};
        const uint8_t c[] = {0x81, 0x86, 0xF7};
        const uint8_t m[] = {0xF0, 0x7D, 0x52, 0x46, 0x7E, 0xF7};
        CHECK(feed1(&r, a, sizeof a) == 2);
        CHECK(feed1(&r, b, sizeof b) == 3);
        CHECK(feed1(&r, c, sizeof c) == 1);
        CHECK(same(m, sizeof m));
    }
    got_reset();
    {
        const uint8_t bad[] = {0x00, 0x80, 0x9F, 0x53, 0x64};
        const uint8_t bad2[] = {0xC0, 0x80};
        const uint8_t alone[] = {0x80};
        uint8_t out[8];
        CHECK(bmidi_rx_feed(&r, bad, sizeof bad, out, sizeof out) == -1);
        CHECK(bmidi_rx_feed(&r, bad2, sizeof bad2, out, sizeof out) == -1);
        CHECK(bmidi_rx_feed(&r, alone, 1, out, sizeof out) == 0);
        CHECK(bmidi_rx_feed(&r, alone, 0, out, sizeof out) == -1);
        CHECK(got_n == 0);
    }
}

static void test_pack(void)
{
    static const uint8_t hi_0x1234 = 0xA4, lo_0x1234 = 0xB4;          /* ts 0x1234: 0x24 | 0x80, 0x34 | 0x80 */
    uint8_t msg[2048], out[2048];
    uint32_t n, cap, len, p;
    got_reset();
    {
        const uint8_t m[] = {0xF0, 0x01, 0x02, 0xF7};
        const uint8_t want[] = {0xA4, 0xB4, 0xF0, 0x01, 0x02, 0xB4, 0xF7};
        CHECK(bmidi_pack(m, sizeof m, 20, 0x1234, take, NULL) == 1);
        CHECK(same(want, sizeof want));
    }
    got_reset();
    {
        const uint8_t m[] = {0xF0, 0xF7};                             /* an empty SysEx */
        const uint8_t want[] = {0x80, 0x80, 0xF0, 0x80, 0xF7};
        CHECK(bmidi_pack(m, sizeof m, 20, 0, take, NULL) == 1);
        CHECK(same(want, sizeof want));
    }
    got_reset();
    {
        const uint8_t m[] = {0xF0, 0x01, 0xF7};                       /* one packet at the smallest size */
        CHECK(bmidi_pack(m, sizeof m, 8, 1, take, NULL) == 1);
        CHECK(got_n == 6 && got[0] == 0x80 && got[1] == 0x81 && got[5] == 0xF7);
    }
    got_reset();
    {
        const uint8_t m[] = {0xF0, 0x01, 0xF7};
        CHECK(bmidi_pack(m, sizeof m, 7, 1, take, NULL) == 0);        /* too small a packet */
        CHECK(got_n == 0);
    }
    got_reset();
    {
        const uint8_t a[] = {0xF0, 0x01, 0x02};                       /* not a whole SysEx */
        const uint8_t b[] = {0x01, 0x02, 0xF7};
        CHECK(bmidi_pack(a, sizeof a, 20, 0, take, NULL) == 0);
        CHECK(bmidi_pack(b, sizeof b, 20, 0, take, NULL) == 0);
        CHECK(bmidi_pack(a, sizeof a, 20, 0, NULL, NULL) == 0);
        CHECK(got_n == 0);
    }
    got_reset();
    {
        /* 60 octets before F7 in packets of 8: ten of a header, a timestamp and six octets, then F7's own packet
         * (three octets: header, timestamp, F7 -- the unit's rule takes F7 as data because a timestamp was just
         * taken) */
        static uint8_t m[61];
        for (n = 1; n < 60; n++)
            m[n] = (uint8_t)((n * 7u) & 0x7Fu);
        m[0] = 0xF0;
        m[60] = 0xF7;
        CHECK(bmidi_pack(m, sizeof m, 8, 0, take, NULL) == 11);
        CHECK(got_packets == 11 && got_biggest == 8 && got_n == 10u * 8u + 3u);
        CHECK(pkt_len[0] == 8 && pkt_len[9] == 8 && pkt_len[10] == 3);
        CHECK(got[80] == 0x80 && got[81] == 0x80 && got[82] == 0xF7);
    }
    /* every size: the packets carry the message back through the unit's decoder rule, whole */
    for (len = 2; len <= 700; len += 7) {
        for (cap = 8; cap <= 64; cap += 5) {
            msg[0] = 0xF0;
            for (n = 1; n < len - 1; n++)
                msg[n] = (uint8_t)((n * 5u + cap) & 0x7Fu);          /* data octets: bit 7 clear */
            msg[len - 1] = 0xF7;
            got_reset();
            p = bmidi_pack(msg, len, cap, 0x0ABC, take, NULL);
            CHECKF(p == expect_packets(len - 1, cap), "len %u cap %u: %u packets, %u expected\n", len, cap, p,
                   expect_packets(len - 1, cap));
            CHECKF(got_biggest <= cap, "len %u cap %u: a packet of %u\n", len, cap, got_biggest);
            CHECK(got[0] == 0x95 && got[1] == 0xBC && got[2] == 0xF0);  /* ts 0x0ABC */
            {
                uint32_t at = 0, k = 0, q;
                for (q = 0; q < pkt_n; q++) {
                    k += unit_reads(got + at, pkt_len[q], out + k);
                    at += pkt_len[q];
                }
                CHECKF(k == len && memcmp(out, msg, len) == 0, "len %u cap %u: %u octets read back\n", len, cap, k);
            }
            /* what this side reads back from them too (a unit is not the only receiver) */
            {
                static uint8_t buf[8192], back[2048];
                static uint32_t lens[1024];
                const uint32_t np = pkt_n, total = got_n;
                bmidi_rx_t r;
                uint32_t off = 0, q;
                CHECK(total <= sizeof buf);
                memcpy(buf, got, total);
                memcpy(lens, pkt_len, np * sizeof lens[0]);
                got_reset();
                bmidi_rx_init(&r);
                for (q = 0; q < np; q++) {
                    const int k = bmidi_rx_feed(&r, buf + off, lens[q], back, sizeof back);
                    CHECKF(k >= 0, "len %u cap %u: packet %u has no valid header\n", len, cap, q);
                    if (k > 0 && got_n + (uint32_t)k <= sizeof got) {
                        memcpy(got + got_n, back, (size_t)k);
                        got_n += (uint32_t)k;
                    }
                    off += lens[q];
                }
                CHECK(same(msg, len));
            }
        }
    }
    /* a long SysEx, more octets than a packet at any size: several, each opening with its timestamps */
    got_reset();
    {
        const uint8_t m[] = {0xF0, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D,
                             0x0E, 0x0F, 0x10, 0x11, 0x12, 0xF7};
        CHECK(bmidi_pack(m, sizeof m, 12, 0x1234, take, NULL) == 3);
        CHECK(got_n == 26);
        CHECK(got[0] == hi_0x1234 && got[1] == lo_0x1234 && got[2] == 0xF0);
        CHECK(got[12] == hi_0x1234 && got[13] == lo_0x1234);
        CHECK(got[23] == hi_0x1234 && got[24] == lo_0x1234 && got[25] == 0xF7);
    }
}

int main(void)
{
    test_rx();
    test_pack();
    return check_done("bmidi");
}
