/* SPDX-License-Identifier: GPL-3.0-only
 * Copyright (C) 2026 RemoteFM1 contributors */
/* The Linux host glue over BlueZ's GATT API (rfm/ble.h). The back end's own thread: the bus connection and the two
 * pipes AcquireNotify and AcquireWrite return, a connection made again when it is lost. The session's thread: the
 * link, the notifications in the queue -> MIDI octets -> the session, and the session's SysEx -> BLE-MIDI packets
 * (bmidi.c) -> one write each. Shared through one mutex: the queue, the descriptors, the state and the counters.
 *
 * BlueZ's pipes are in packet mode (pipe2(O_DIRECT)): one read returns one notification, and one write is one ATT
 * write command (bluetoothd reads the pipe in 512-octet packets and sends each as it is); when the device goes
 * away bluetoothd closes its end, so the descriptors read EOF and fail to write. */
#include <errno.h>
#include <poll.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "dbus_dl.h"
#include "rfm/bmidi.h"
#include "rfm/ble.h"

#define BLE_SVC_UUID "03b80e5a-ede8-4b33-a751-6ce34ec4c700"   /* the MIDI service */
#define BLE_CHRC_UUID "7772e5db-3868-4112-a1a9-f2669d106bf3"  /* its MIDI characteristic */
#define BLE_GATT_UUID "00001801-0000-1000-8000-00805f9b34fb"  /* Generic Attribute: ConnectProfile's */
#define BLE_PATH_MAX 128
#define BLE_NAME_MAX 64
#define BLE_ADDR_MAX 24
#define BLE_PKT_MAX 512u                /* the most one notification holds (ATT's 512 - 3) */
#define BLE_QUEUE_BYTES (64u * 1024u)
#define BLE_N_DEV 32
#define BLE_N_CHRC 64
#define BLE_POLL_MS 200
#define BLE_CALL_MS 10000

#define BLE_CF_WRITE_NR 1u
#define BLE_CF_NOTIFY 2u

struct rfm_ble {
    rfm_ble_cfg_t cfg;
    rfm_session_t *s;                   /* the session's thread */
    DBusConnection *bus;                /* made by new(), this back end's thread's from attach() on */
    pthread_t thread;
    int thread_on;
    pthread_mutex_t mu;
    pthread_cond_t cv;                  /* signalled under mu: input, a state change, quit */
    /* under mu */
    int fd_n, fd_w;                     /* AcquireNotify's, AcquireWrite's; -1 closed */
    uint32_t mtu, payload;              /* the ATT MTU, the octets a packet to the unit may hold */
    int connected;                      /* 0: down, 1: the two pipes are open */
    uint32_t gen;                       /* counts the state's changes */
    int fault;                          /* a write failed: the thread drops the link */
    int quit, kick;                     /* from the session's thread: stop; try a connection now */
    uint8_t *queue;                     /* notifications as [len lo, len hi, len octets] records */
    uint32_t queue_len;
    rfm_ble_stats_t st;
    /* this back end's thread's own */
    uint64_t next_try_ms;
    char addr[BLE_ADDR_MAX], name[BLE_NAME_MAX];
    /* the session's thread's own */
    int link;                           /* the session's link id, -1 none */
    uint32_t now_ms;                    /* the session's clock (the packets' timestamps) */
    bmidi_rx_t rx;
};

/* ---------------------------------------------------------------- helpers ---- */
static uint64_t now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000u + (uint64_t)ts.tv_nsec / 1000000u;
}

static void say(char *err, size_t errn, const char *fmt, ...)
{
    va_list ap;
    if (!err || !errn)
        return;
    va_start(ap, fmt);
    vsnprintf(err, errn, fmt, ap);
    va_end(ap);
}

static void blog(rfm_ble_t *b, const char *fmt, ...)
{
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    if (b->cfg.log)
        b->cfg.log(b->cfg.log_ctx, buf);
    else
        fprintf(stderr, "ble: %s\n", buf);
}

static int lc(int c)
{
    return c >= 'A' && c <= 'Z' ? c + ('a' - 'A') : c;
}

static int ci_eq(const char *a, const char *b)
{
    while (*a && *b && lc((unsigned char)*a) == lc((unsigned char)*b)) {
        a++;
        b++;
    }
    return *a == '\0' && *b == '\0';
}

static int ci_contains(const char *h, const char *n)
{
    size_t hn = strlen(h), nn = strlen(n), i, j;
    if (nn > hn)
        return 0;
    for (i = 0; i + nn <= hn; i++) {
        for (j = 0; j < nn && lc((unsigned char)h[i + j]) == lc((unsigned char)n[j]); j++) {
        }
        if (j == nn)
            return 1;
    }
    return 0;
}

/* AA:BB:CC:DD:EE:FF as BlueZ writes it, against one as a user might (any case, : - or _ apart) */
static int addr_eq(const char *a, const char *b)
{
    for (;;) {
        while (*a == ':' || *a == '-' || *a == '_')
            a++;
        while (*b == ':' || *b == '-' || *b == '_')
            b++;
        if (!*a || !*b)
            return *a == '\0' && *b == '\0';
        if (lc((unsigned char)*a) != lc((unsigned char)*b))
            return 0;
        a++;
        b++;
    }
}

static int under(const char *path, const char *parent)
{
    const size_t n = strlen(parent);
    return strncmp(path, parent, n) == 0 && path[n] == '/';
}

/* "hci0" or a path: the adapter's path */
static void adapter_path(const char *adapter, char *out, size_t n)
{
    if (!adapter || !*adapter)
        adapter = "hci0";
    if (adapter[0] == '/')
        say(out, n, "%s", adapter);
    else
        say(out, n, "/org/bluez/%s", adapter);
}

static void copy_str(char *out, size_t n, const char *s)
{
    size_t k = strlen(s);
    if (k >= n)
        k = n - 1;
    memcpy(out, s, k);
    out[k] = '\0';
}

/* asleep until until_ms (the monotonic clock), quit or kick; mu held */
static void wait_until(rfm_ble_t *b, uint64_t until_ms)
{
    struct timespec ts;
    ts.tv_sec = (time_t)(until_ms / 1000u);
    ts.tv_nsec = (long)((until_ms % 1000u) * 1000000L);
    while (!b->quit && !b->kick) {
        if (pthread_cond_timedwait(&b->cv, &b->mu, &ts) != 0 || now_ms() >= until_ms)
            break;
    }
}

/* ---------------------------------------------------------------- D-Bus ---- */
typedef struct {
    char name[96], text[192];           /* an error's name (org.bluez.Error.Failed) and its text */
} dberr_t;

/* org.bluez's reply to member on path, or NULL with the reason in e */
static DBusMessage *call(rfm_ble_t *b, const char *path, const char *iface, const char *member,
                         void (*append)(DBusMessageIter *), int timeout_ms, dberr_t *e)
{
    DBusMessage *m = rfm_dbus.dbus_message_new_method_call("org.bluez", path, iface, member), *r;
    DBusError err;
    DBusMessageIter it;
    e->name[0] = e->text[0] = '\0';
    if (!m) {
        copy_str(e->text, sizeof e->text, "out of memory");
        return NULL;
    }
    if (append && rfm_dbus.dbus_message_iter_init_append(m, &it))
        append(&it);
    rfm_dbus.dbus_error_init(&err);
    r = rfm_dbus.dbus_connection_send_with_reply_and_block(b->bus, m, timeout_ms, &err);
    rfm_dbus.dbus_message_unref(m);
    if (!r) {
        copy_str(e->name, sizeof e->name, err.name ? err.name : "no reply");
        copy_str(e->text, sizeof e->text, err.message ? err.message : "no reply");
        rfm_dbus.dbus_error_free(&err);
        return NULL;
    }
    if (rfm_dbus.dbus_message_get_type(r) == DBUS_MESSAGE_TYPE_ERROR) {
        const char *s = rfm_dbus.dbus_message_get_error_name(r);
        copy_str(e->name, sizeof e->name, s ? s : "error");
        if (rfm_dbus.dbus_message_iter_init(r, &it) && rfm_dbus.dbus_message_iter_get_arg_type(&it) == DBUS_TYPE_STRING &&
            rfm_dbus.dbus_message_iter_get_basic(&it, &s) && s)
            copy_str(e->text, sizeof e->text, s);
        if (!e->text[0])
            copy_str(e->text, sizeof e->text, e->name);
        rfm_dbus.dbus_message_unref(r);
        return NULL;
    }
    return r;
}

static void append_empty_dict(DBusMessageIter *it)
{
    DBusMessageIter d;                  /* AcquireNotify / AcquireWrite's options: none there are for these */
    if (rfm_dbus.dbus_message_iter_open_container(it, DBUS_TYPE_ARRAY, "{sv}", &d))
        rfm_dbus.dbus_message_iter_close_container(it, &d);
}

static void append_gatt_uuid(DBusMessageIter *it)
{
    const char *u = BLE_GATT_UUID;
    rfm_dbus.dbus_message_iter_append_basic(it, DBUS_TYPE_STRING, &u);
}

static int it_str(DBusMessageIter *it, char *out, size_t n)      /* a string or an object path, copied */
{
    const char *s = NULL;
    const int t = rfm_dbus.dbus_message_iter_get_arg_type(it);
    if ((t != DBUS_TYPE_STRING && t != DBUS_TYPE_OBJECT_PATH) || !rfm_dbus.dbus_message_iter_get_basic(it, &s) || !s)
        return 0;
    copy_str(out, n, s);
    return 1;
}

static int it_bool(DBusMessageIter *it, int *out)
{
    dbus_bool_t v = 0;
    if (rfm_dbus.dbus_message_iter_get_arg_type(it) != DBUS_TYPE_BOOLEAN || !rfm_dbus.dbus_message_iter_get_basic(it, &v))
        return 0;
    *out = v != 0;
    return 1;
}

/* AcquireNotify / AcquireWrite on the MIDI characteristic: its pipe's descriptor and the ATT MTU */
static int acquire(rfm_ble_t *b, const char *chrc, const char *member, int *fd_out, uint32_t *mtu_out, dberr_t *e)
{
    DBusMessage *r = call(b, chrc, "org.bluez.GattCharacteristic1", member, append_empty_dict, BLE_CALL_MS, e);
    DBusMessageIter it;
    int ok, idx = -1, n = 8, fds[8];
    dbus_bool_t got;
    uint16_t mtu = 0;
    if (!r)
        return -1;
    got = rfm_dbus.dbus_message_iter_init(r, &it);
    ok = got && rfm_dbus.dbus_message_iter_get_arg_type(&it) == DBUS_TYPE_UNIX_FD &&
         rfm_dbus.dbus_message_iter_get_basic(&it, &idx);
    got = ok && rfm_dbus.dbus_message_iter_next(&it);
    ok = got && rfm_dbus.dbus_message_iter_get_arg_type(&it) == DBUS_TYPE_UINT16 &&
         rfm_dbus.dbus_message_iter_get_basic(&it, &mtu);
    rfm_dbus.dbus_message_get_unix_fds(r, fds, &n);             /* n: how many the message carries (at most 8) */
    rfm_dbus.dbus_message_unref(r);
    if (!ok) {
        say(e->text, sizeof e->text, "%s: a reply without its descriptor", member);
        copy_str(e->name, sizeof e->name, "bad reply");
        return -1;
    }
    /* libdbus gives the descriptor's place in the message's list, or (one build) the descriptor itself */
    *fd_out = idx >= 0 && idx < n ? fds[idx] : idx;
    *mtu_out = mtu;
    return 0;
}

/* what GetManagedObjects shows: the devices (by adapter) and the GATT characteristics */
typedef struct {
    char path[BLE_PATH_MAX], uuid[40], service[BLE_PATH_MAX];
    unsigned flags;                     /* BLE_CF_* */
} chrc_t;

typedef struct {
    char path[BLE_PATH_MAX], addr[BLE_ADDR_MAX], name[BLE_NAME_MAX], adapter[BLE_PATH_MAX];
    int paired, connected, midi;        /* midi: the MIDI service is among its UUIDs */
} bdev_t;

typedef struct {
    chrc_t c[BLE_N_CHRC];
    bdev_t d[BLE_N_DEV];
    uint32_t nc, nd;
} om_t;

static void om_device(om_t *om, const char *path, DBusMessageIter *props)  /* org.bluez.Device1's a{sv} */
{
    bdev_t *d;
    DBusMessageIter e;
    if (om->nd == BLE_N_DEV || rfm_dbus.dbus_message_iter_get_arg_type(props) != DBUS_TYPE_ARRAY)
        return;
    d = &om->d[om->nd++];
    copy_str(d->path, sizeof d->path, path);
    rfm_dbus.dbus_message_iter_recurse(props, &e);
    while (rfm_dbus.dbus_message_iter_get_arg_type(&e) == DBUS_TYPE_DICT_ENTRY) {
        DBusMessageIter kv, v;
        char key[BLE_NAME_MAX] = "";
        rfm_dbus.dbus_message_iter_recurse(&e, &kv);
        it_str(&kv, key, sizeof key);
        if (rfm_dbus.dbus_message_iter_next(&kv) && rfm_dbus.dbus_message_iter_recurse(&kv, &v)) {
            if (!strcmp(key, "Address"))
                it_str(&v, d->addr, sizeof d->addr);
            else if (!strcmp(key, "Name"))
                it_str(&v, d->name, sizeof d->name);
            else if (!strcmp(key, "Paired"))
                it_bool(&v, &d->paired);
            else if (!strcmp(key, "Connected"))
                it_bool(&v, &d->connected);
            else if (!strcmp(key, "Adapter"))
                it_str(&v, d->adapter, sizeof d->adapter);
            else if (!strcmp(key, "UUIDs") && rfm_dbus.dbus_message_iter_get_arg_type(&v) == DBUS_TYPE_ARRAY) {
                DBusMessageIter u;
                rfm_dbus.dbus_message_iter_recurse(&v, &u);
                while (rfm_dbus.dbus_message_iter_get_arg_type(&u) == DBUS_TYPE_STRING) {
                    char uuid[40] = "";
                    if (!it_str(&u, uuid, sizeof uuid))
                        break;
                    if (ci_eq(uuid, BLE_SVC_UUID))
                        d->midi = 1;
                    rfm_dbus.dbus_message_iter_next(&u);
                }
            }
        }
        rfm_dbus.dbus_message_iter_next(&e);
    }
}

static void om_chrc(om_t *om, const char *path, DBusMessageIter *props)    /* org.bluez.GattCharacteristic1's a{sv} */
{
    chrc_t *c;
    DBusMessageIter e;
    if (om->nc == BLE_N_CHRC || rfm_dbus.dbus_message_iter_get_arg_type(props) != DBUS_TYPE_ARRAY)
        return;
    c = &om->c[om->nc++];
    copy_str(c->path, sizeof c->path, path);
    rfm_dbus.dbus_message_iter_recurse(props, &e);
    while (rfm_dbus.dbus_message_iter_get_arg_type(&e) == DBUS_TYPE_DICT_ENTRY) {
        DBusMessageIter kv, v;
        char key[BLE_NAME_MAX] = "";
        rfm_dbus.dbus_message_iter_recurse(&e, &kv);
        it_str(&kv, key, sizeof key);
        if (rfm_dbus.dbus_message_iter_next(&kv) && rfm_dbus.dbus_message_iter_recurse(&kv, &v)) {
            if (!strcmp(key, "UUID"))
                it_str(&v, c->uuid, sizeof c->uuid);
            else if (!strcmp(key, "Service"))
                it_str(&v, c->service, sizeof c->service);
            else if (!strcmp(key, "Flags") && rfm_dbus.dbus_message_iter_get_arg_type(&v) == DBUS_TYPE_ARRAY) {
                DBusMessageIter f;
                rfm_dbus.dbus_message_iter_recurse(&v, &f);
                while (rfm_dbus.dbus_message_iter_get_arg_type(&f) == DBUS_TYPE_STRING) {
                    char flag[40] = "";
                    if (!it_str(&f, flag, sizeof flag))
                        break;
                    if (!strcmp(flag, "write-without-response"))
                        c->flags |= BLE_CF_WRITE_NR;
                    else if (!strcmp(flag, "notify"))
                        c->flags |= BLE_CF_NOTIFY;
                    rfm_dbus.dbus_message_iter_next(&f);
                }
            }
        }
        rfm_dbus.dbus_message_iter_next(&e);
    }
}

/* a{oa{sv}}: every object, with its interfaces' properties */
static void om_scan(DBusMessage *r, om_t *om)
{
    DBusMessageIter top, obj;
    om->nc = om->nd = 0;
    if (!rfm_dbus.dbus_message_iter_init(r, &top) || rfm_dbus.dbus_message_iter_get_arg_type(&top) != DBUS_TYPE_ARRAY)
        return;
    rfm_dbus.dbus_message_iter_recurse(&top, &obj);
    while (rfm_dbus.dbus_message_iter_get_arg_type(&obj) == DBUS_TYPE_DICT_ENTRY) {
        DBusMessageIter f, ifaces;
        char path[BLE_PATH_MAX] = "";
        rfm_dbus.dbus_message_iter_recurse(&obj, &f);
        it_str(&f, path, sizeof path);
        if (rfm_dbus.dbus_message_iter_next(&f) && rfm_dbus.dbus_message_iter_get_arg_type(&f) == DBUS_TYPE_ARRAY &&
            rfm_dbus.dbus_message_iter_recurse(&f, &ifaces)) {
            while (rfm_dbus.dbus_message_iter_get_arg_type(&ifaces) == DBUS_TYPE_DICT_ENTRY) {
                DBusMessageIter g, props;
                char iface[BLE_NAME_MAX] = "";
                int have = 0;
                rfm_dbus.dbus_message_iter_recurse(&ifaces, &g);
                it_str(&g, iface, sizeof iface);
                if (rfm_dbus.dbus_message_iter_next(&g) && rfm_dbus.dbus_message_iter_get_arg_type(&g) == DBUS_TYPE_ARRAY)
                    have = rfm_dbus.dbus_message_iter_recurse(&g, &props);
                if (have && !strcmp(iface, "org.bluez.Device1"))
                    om_device(om, path, &props);
                else if (have && !strcmp(iface, "org.bluez.GattCharacteristic1"))
                    om_chrc(om, path, &props);
                rfm_dbus.dbus_message_iter_next(&ifaces);
            }
        }
        rfm_dbus.dbus_message_iter_next(&obj);
    }
}

static const chrc_t *om_midi_chrc(const om_t *om, const char *dev_path)
{
    uint32_t i;
    for (i = 0; i < om->nc; i++)
        if (ci_eq(om->c[i].uuid, BLE_CHRC_UUID) && under(om->c[i].path, dev_path))
            return &om->c[i];
    return NULL;
}

/* the unit among om's devices: by address, or the one paired device with the MIDI service */
static const bdev_t *pick_device(rfm_ble_t *b, const om_t *om, const char *adapter, char *why, size_t whyn)
{
    uint32_t i, n = 0;
    const bdev_t *found = NULL;
    if (b->cfg.address) {
        for (i = 0; i < om->nd; i++)
            if (addr_eq(om->d[i].addr, b->cfg.address))
                return &om->d[i];
        say(why, whyn, "%s is not known to %s (pair it first)", b->cfg.address, adapter);
        return NULL;
    }
    for (i = 0; i < om->nd; i++) {
        const bdev_t *d = &om->d[i];
        if (strcmp(d->adapter, adapter) != 0 || !d->paired)
            continue;
        if (!d->midi && !om_midi_chrc(om, d->path))
            continue;
        if (b->cfg.name_filter && !ci_contains(d->name, b->cfg.name_filter))
            continue;
        found = d;
        n++;
    }
    if (n == 0) {
        say(why, whyn, "no paired MIDI device on %s", adapter);
        return NULL;
    }
    if (n > 1) {
        say(why, whyn, "%u paired MIDI devices on %s (%s, %s, ...): give the unit's address", n, adapter, found->name,
            found->addr);
        return NULL;
    }
    return found;
}

/* ---------------------------------------------------------------- the back end's thread ---- */
static void queue_clear_locked(rfm_ble_t *b)
{
    b->queue_len = 0;
}

/* the pipes closed, the session's thread told (gen), a new attempt after retry_ms */
static void drop(rfm_ble_t *b, const char *why)
{
    int was;
    pthread_mutex_lock(&b->mu);
    was = b->connected;
    if (was) {
        if (b->fd_n >= 0)
            close(b->fd_n);
        if (b->fd_w >= 0)
            close(b->fd_w);
        b->fd_n = b->fd_w = -1;
        b->connected = 0;
        b->fault = 0;
        b->gen++;
        b->st.drops++;
        queue_clear_locked(b);
    }
    b->next_try_ms = now_ms() + b->cfg.retry_ms;
    pthread_cond_broadcast(&b->cv);
    pthread_mutex_unlock(&b->mu);
    if (was)
        blog(b, "link down (%s %s): %s", b->addr[0] ? b->addr : "?", b->name, why);
}

static void queue_push(rfm_ble_t *b, const uint8_t *p, uint32_t n)
{
    pthread_mutex_lock(&b->mu);
    if (b->connected && b->queue_len + 2u + n <= BLE_QUEUE_BYTES) {
        b->queue[b->queue_len] = (uint8_t)n;
        b->queue[b->queue_len + 1u] = (uint8_t)(n >> 8);
        memcpy(b->queue + b->queue_len + 2u, p, n);
        b->queue_len += 2u + n;
        b->st.rx_packets++;
        b->st.rx_bytes += n;
        pthread_cond_broadcast(&b->cv);
    } else if (b->connected) {
        b->st.rx_dropped++;
    }
    pthread_mutex_unlock(&b->mu);
}

/* the unit connected, the MIDI characteristic's two pipes open: 0, else -1 with the reason */
static int connect_now(rfm_ble_t *b, char *why, size_t whyn)
{
    om_t om;
    const bdev_t *d;
    const chrc_t *c;
    DBusMessage *r;
    dberr_t e;
    char adapter[BLE_PATH_MAX] = "", dev_path[BLE_PATH_MAX] = "";
    int connected, fd_n = -1, fd_w = -1;
    uint32_t mtu_n = 0, mtu_w = 0, mtu, payload;
    const int tmo = (int)b->cfg.connect_timeout_ms;

    adapter_path(b->cfg.adapter, adapter, sizeof adapter);
    r = call(b, "/", "org.freedesktop.DBus.ObjectManager", "GetManagedObjects", NULL, BLE_CALL_MS, &e);
    if (!r) {
        say(why, whyn, "GetManagedObjects: %s %s", e.name, e.text);
        return -1;
    }
    om_scan(r, &om);
    rfm_dbus.dbus_message_unref(r);
    d = pick_device(b, &om, adapter, why, whyn);
    if (!d)
        return -1;
    copy_str(b->addr, sizeof b->addr, d->addr);         /* d is om's, and om is filled anew below */
    copy_str(b->name, sizeof b->name, d->name);
    copy_str(dev_path, sizeof dev_path, d->path);
    connected = d->connected;
    if (!connected) {
        r = call(b, d->path, "org.bluez.Device1", "Connect", NULL, tmo, &e);
        if (r) {
            rfm_dbus.dbus_message_unref(r);
        } else if (strcmp(e.name, "org.bluez.Error.AlreadyConnected") != 0) {
            /* a dual-mode unit without an A2DP/HFP side refuses Connect on some stacks: its GATT side alone */
            dberr_t e2;
            r = call(b, d->path, "org.bluez.Device1", "ConnectProfile", append_gatt_uuid, tmo, &e2);
            if (r) {
                rfm_dbus.dbus_message_unref(r);
            } else {
                say(why, whyn, "Connect %s: %s %s (GATT alone: %s)", b->addr, e.name, e.text, e2.text);
                return -1;
            }
        }
        r = call(b, "/", "org.freedesktop.DBus.ObjectManager", "GetManagedObjects", NULL, BLE_CALL_MS, &e);
        if (!r) {
            say(why, whyn, "GetManagedObjects: %s %s", e.name, e.text);
            return -1;
        }
        om_scan(r, &om);                /* the services found on connecting */
        rfm_dbus.dbus_message_unref(r);
    }
    c = om_midi_chrc(&om, dev_path);
    if (!c) {
        say(why, whyn, "%s has no MIDI characteristic (is it in RemoteFM1's Bluetooth mode?)", b->addr);
        return -1;
    }
    if (c->flags != (BLE_CF_WRITE_NR | BLE_CF_NOTIFY)) {
        say(why, whyn, "%s: the MIDI characteristic is not notify + write-without-response (flags 0x%x)", b->addr,
            c->flags);
        return -1;
    }
    if (acquire(b, c->path, "AcquireNotify", &fd_n, &mtu_n, &e)) {
        say(why, whyn, "AcquireNotify: %s %s", e.name, e.text);
        return -1;
    }
    if (acquire(b, c->path, "AcquireWrite", &fd_w, &mtu_w, &e)) {
        close(fd_n);
        say(why, whyn, "AcquireWrite: %s %s", e.name, e.text);
        return -1;
    }
    mtu = mtu_n < mtu_w ? mtu_n : mtu_w;
    if (mtu < 8u) {
        close(fd_n);
        close(fd_w);
        say(why, whyn, "an ATT MTU of %u", mtu);
        return -1;
    }
    payload = mtu - 3u;                 /* the ATT header */
    if (b->cfg.max_packet >= 8u && payload > b->cfg.max_packet)
        payload = b->cfg.max_packet;
    if (payload > BLE_PKT_MAX)
        payload = BLE_PKT_MAX;
    pthread_mutex_lock(&b->mu);
    b->fd_n = fd_n;
    b->fd_w = fd_w;
    b->mtu = mtu;
    b->payload = payload;
    b->fault = 0;
    b->connected = 1;
    b->gen++;
    b->st.connects++;
    queue_clear_locked(b);
    pthread_cond_broadcast(&b->cv);
    pthread_mutex_unlock(&b->mu);
    blog(b, "link up: %s %s (ATT MTU %u, %u-octet packets)", b->addr, b->name, mtu, payload);
    return 0;
}

static void *link_main(void *p)
{
    rfm_ble_t *b = p;
    for (;;) {
        uint64_t now = now_ms();
        int up, fault, fd;
        pthread_mutex_lock(&b->mu);
        if (b->quit) {
            pthread_mutex_unlock(&b->mu);
            break;
        }
        up = b->connected;
        if (!up && !b->kick && now < b->next_try_ms) {
            wait_until(b, b->next_try_ms);          /* until kick, quit or the time */
            pthread_mutex_unlock(&b->mu);
            continue;
        }
        b->kick = 0;
        fd = b->fd_n;
        if (!up)
            b->st.attempts++;
        pthread_mutex_unlock(&b->mu);
        if (!up) {
            char why[256] = "";
            if (connect_now(b, why, sizeof why)) {
                pthread_mutex_lock(&b->mu);
                b->next_try_ms = now_ms() + b->cfg.retry_ms;
                pthread_mutex_unlock(&b->mu);
                if (why[0])
                    blog(b, "%s; again in %u ms", why, (unsigned)b->cfg.retry_ms);
            }
            continue;
        }
        {
            struct pollfd pf;
            int rc, revents;
            pf.fd = fd;
            pf.events = POLLIN;
            pf.revents = 0;
            rc = poll(&pf, 1, BLE_POLL_MS);
            revents = pf.revents;
            pthread_mutex_lock(&b->mu);
            fault = b->fault;
            pthread_mutex_unlock(&b->mu);
            if (rc < 0) {
                if (errno == EINTR)
                    continue;
                drop(b, strerror(errno));
                continue;
            }
            if (fault) {
                drop(b, "a write to it failed");
                continue;
            }
            if (rc > 0 && (revents & (POLLHUP | POLLERR | POLLNVAL))) {
                drop(b, "bluetoothd closed the pipes");
                continue;
            }
            if (rc > 0 && (revents & POLLIN)) {
                for (;;) {              /* one read a notification, until none is left */
                    uint8_t buf[BLE_PKT_MAX];
                    ssize_t n = read(fd, buf, sizeof buf);
                    if (n > 0) {
                        queue_push(b, buf, (uint32_t)n);
                        continue;
                    }
                    if (n == 0) {
                        drop(b, "the notification pipe's end");
                        break;
                    }
                    if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
                        drop(b, strerror(errno));
                        break;
                    }
                    break;
                }
            }
        }
    }
    return NULL;
}

/* ---------------------------------------------------------------- the session's thread ---- */
struct wpkt {
    int fd;
    int failed;
};

static int write_packet(void *ctx, const uint8_t *data, uint32_t len)
{
    struct wpkt *w = ctx;
    uint32_t tries;
    for (tries = 0;; tries++) {         /* bluetoothd's end full for a moment: a few ms, not a lost link */
        const ssize_t n = write(w->fd, data, len);
        if (n == (ssize_t)len)
            return 1;
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK) && tries < 50) {
            struct timespec ts = {0, 2000000L};
            nanosleep(&ts, NULL);
            continue;
        }
        return 0;
    }
}

static int link_write(void *ctx, const uint8_t *p, uint32_t n)
{
    rfm_ble_t *b = ctx;
    struct wpkt w;
    uint32_t sent, payload;
    pthread_mutex_lock(&b->mu);
    w.failed = !b->connected || b->fd_w < 0;
    w.fd = b->fd_w;
    payload = b->payload;
    pthread_mutex_unlock(&b->mu);
    if (w.failed)
        return -1;
    sent = bmidi_pack(p, n, payload, b->now_ms, write_packet, &w);
    pthread_mutex_lock(&b->mu);
    if (sent) {
        b->st.tx_packets += sent;
        b->st.tx_bytes += n;
    } else {
        b->st.tx_failed++;              /* a packet refused: the link is not to be trusted any more */
        b->fault = 1;
    }
    pthread_mutex_unlock(&b->mu);
    return sent ? 0 : -1;
}

static void queue_take_locked(rfm_ble_t *b, uint8_t *out, uint32_t outn, uint32_t *len)   /* the first record */
{
    uint32_t n = (uint32_t)b->queue[0] | ((uint32_t)b->queue[1] << 8), total = 2u + n;
    if (n > outn)
        n = outn;
    memcpy(out, b->queue + 2u, n);
    memmove(b->queue, b->queue + total, b->queue_len - total);
    b->queue_len -= total;
    *len = n;
}

/* ---------------------------------------------------------------- the API ---- */
rfm_ble_t *rfm_ble_new(const rfm_ble_cfg_t *cfg, char *err, size_t errn)
{
    rfm_ble_t *b;
    DBusError e;
    DBusConnection *bus;
    pthread_condattr_t ca;
    if (err && errn)
        err[0] = '\0';
    if (!cfg->allow_devices) {
        say(err, errn, "BLE-MIDI on the real unit needs --device (cfg.allow_devices)");
        return NULL;
    }
    b = (rfm_ble_t *)calloc(1, sizeof *b);
    if (!b) {
        say(err, errn, "out of memory");
        return NULL;
    }
    b->cfg = *cfg;
    if (!b->cfg.connect_timeout_ms)
        b->cfg.connect_timeout_ms = 20000;
    if (!b->cfg.retry_ms)
        b->cfg.retry_ms = 5000;
    b->fd_n = b->fd_w = -1;
    b->link = -1;
    b->queue = (uint8_t *)malloc(BLE_QUEUE_BYTES);
    if (!b->queue) {
        say(err, errn, "out of memory");
        free(b);
        return NULL;
    }
    if (rfm_dbus_load(err, errn)) {
        free(b->queue);
        free(b);
        return NULL;
    }
    rfm_dbus.dbus_error_init(&e);
    bus = rfm_dbus.dbus_bus_get_private(DBUS_BUS_SYSTEM, &e);
    if (!bus) {
        say(err, errn, "the system bus: %s", e.message ? e.message : "no connection");
        rfm_dbus.dbus_error_free(&e);
        free(b->queue);
        free(b);
        return NULL;
    }
    rfm_dbus.dbus_connection_set_exit_on_disconnect(bus, 0);
    b->bus = bus;
    pthread_condattr_init(&ca);
    pthread_condattr_setclock(&ca, CLOCK_MONOTONIC);
    pthread_mutex_init(&b->mu, NULL);
    pthread_cond_init(&b->cv, &ca);
    pthread_condattr_destroy(&ca);
    return b;
}

void rfm_ble_attach(rfm_ble_t *b, rfm_session_t *s)
{
    if (!b)
        return;
    b->s = s;
    b->next_try_ms = 0;
    b->thread_on = pthread_create(&b->thread, NULL, link_main, b) == 0;
    if (!b->thread_on)
        blog(b, "no thread for the link");
}

void rfm_ble_rescan(rfm_ble_t *b)
{
    if (!b)
        return;
    pthread_mutex_lock(&b->mu);
    if (!b->connected) {                /* down: now; up: the unit has the link, it is not answering HELLO */
        b->kick = 1;
        pthread_cond_broadcast(&b->cv);
    }
    pthread_mutex_unlock(&b->mu);
}

void rfm_ble_pump(rfm_ble_t *b, uint32_t now_ms)
{
    uint8_t rec[BLE_PKT_MAX + 2], midi[BLE_PKT_MAX];
    int up;
    if (!b || !b->s)
        return;
    b->now_ms = now_ms;
    pthread_mutex_lock(&b->mu);
    up = b->connected;
    pthread_mutex_unlock(&b->mu);
    if (up && b->link < 0) {
        b->link = rfm_session_add_link(b->s, RFM_LINK_SX, link_write, b, "ble midi");
        if (b->link >= 0) {
            bmidi_rx_init(&b->rx);
            pthread_mutex_lock(&b->mu);
            b->st.links++;
            pthread_mutex_unlock(&b->mu);
        }
    } else if (!up && b->link >= 0) {
        rfm_session_remove_link(b->s, b->link, now_ms);
        b->link = -1;
    }
    pthread_mutex_lock(&b->mu);
    if (b->link < 0)
        queue_clear_locked(b);
    while (b->link >= 0 && b->queue_len >= 2u) {
        uint32_t len;
        queue_take_locked(b, rec, BLE_PKT_MAX, &len);
        pthread_mutex_unlock(&b->mu);
        {
            const int k = len ? bmidi_rx_feed(&b->rx, rec, len, midi, sizeof midi) : -1;
            if (k < 0) {
                pthread_mutex_lock(&b->mu);
                b->st.rx_bad++;
            } else {
                if (k > 0)
                    rfm_session_rx(b->s, b->link, midi, (uint32_t)k, now_ms);
                pthread_mutex_lock(&b->mu);
            }
        }
    }
    pthread_mutex_unlock(&b->mu);
}

void rfm_ble_wait(rfm_ble_t *b, uint32_t timeout_ms)
{
    uint64_t until;
    struct timespec ts;
    if (!b)
        return;
    pthread_mutex_lock(&b->mu);
    clock_gettime(CLOCK_MONOTONIC, &ts);
    until = (uint64_t)ts.tv_sec * 1000u + (uint64_t)ts.tv_nsec / 1000000u + timeout_ms;
    ts.tv_sec = (time_t)(until / 1000u);
    ts.tv_nsec = (long)((until % 1000u) * 1000000L);
    while (b->queue_len == 0 && !b->quit) {
        if (pthread_cond_timedwait(&b->cv, &b->mu, &ts) != 0)
            break;
    }
    pthread_mutex_unlock(&b->mu);
}

void rfm_ble_stats(rfm_ble_t *b, rfm_ble_stats_t *st)
{
    if (!b)
        return;
    pthread_mutex_lock(&b->mu);
    *st = b->st;
    pthread_mutex_unlock(&b->mu);
}

void rfm_ble_free(rfm_ble_t *b)
{
    if (!b)
        return;
    pthread_mutex_lock(&b->mu);
    b->quit = 1;
    pthread_cond_broadcast(&b->cv);
    pthread_mutex_unlock(&b->mu);
    if (b->thread_on)
        pthread_join(b->thread, NULL);
    if (b->fd_n >= 0)
        close(b->fd_n);
    if (b->fd_w >= 0)
        close(b->fd_w);
    if (b->bus) {
        rfm_dbus.dbus_connection_close(b->bus);
        rfm_dbus.dbus_connection_unref(b->bus);
    }
    pthread_cond_destroy(&b->cv);
    pthread_mutex_destroy(&b->mu);
    free(b->queue);
    free(b);
}
