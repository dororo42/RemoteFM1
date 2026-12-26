/* SPDX-License-Identifier: GPL-3.0-only
 * Copyright (C) 2026 RemoteFM1 contributors */
/* libdbus-1 loaded at run time (dlopen): a back end that uses it links nothing but libc, so one build runs on
 * every system that has libdbus-1.so.3 (BlueZ's bus). The declarations are libdbus' public API (dbus/dbus.h); its
 * handles stay opaque here, and its two caller-allocated structs get room for any ABI: DBusError begins with the
 * name and the message a caller reads. The functions are a struct of pointers, filled through the same memory as
 * an array of void * (dlsym's; a union's other member is how C reads it back): rfm_dbus_load, once, before any
 * use of rfm_dbus.<libdbus name>(...). */
#ifndef RFM_DBUS_DL_H
#define RFM_DBUS_DL_H
#include <stddef.h>

typedef void DBusConnection;
typedef void DBusMessage;
typedef unsigned int dbus_bool_t;                    /* libdbus' dbus_bool_t: a 32-bit unsigned int */

typedef struct {
    const char *name;                                /* DBusError's two public fields, then room for the rest */
    const char *message;
    char rest[128];
} DBusError;

typedef struct {
    void *slot[8];                                   /* libdbus': two pointers and six 32-bit words */
} DBusMessageIter;

enum { DBUS_BUS_SYSTEM = 0 };
enum { DBUS_TYPE_INVALID = '\0', DBUS_TYPE_BOOLEAN = 'b', DBUS_TYPE_UINT32 = 'u', DBUS_TYPE_UINT16 = 'q',
       DBUS_TYPE_UNIX_FD = 'h', DBUS_TYPE_STRING = 's', DBUS_TYPE_OBJECT_PATH = 'o', DBUS_TYPE_ARRAY = 'a',
       DBUS_TYPE_VARIANT = 'v', DBUS_TYPE_DICT_ENTRY = 'e' };
enum { DBUS_MESSAGE_TYPE_ERROR = 3 };

#define RFM_DBUS_FUNCS(X)                                                                                           \
    X(dbus_error_init, void, (DBusError *))                                                                         \
    X(dbus_error_free, void, (DBusError *))                                                                         \
    X(dbus_bus_get_private, DBusConnection *, (int, DBusError *))                                                    \
    X(dbus_connection_set_exit_on_disconnect, dbus_bool_t, (DBusConnection *, dbus_bool_t))                          \
    X(dbus_connection_close, void, (DBusConnection *))                                                              \
    X(dbus_connection_unref, void, (DBusConnection *))                                                              \
    X(dbus_message_new_method_call, DBusMessage *, (const char *, const char *, const char *, const char *))        \
    X(dbus_message_unref, void, (DBusMessage *))                                                                    \
    X(dbus_message_get_type, int, (DBusMessage *))                                                                  \
    X(dbus_message_get_error_name, const char *, (DBusMessage *))                                                   \
    X(dbus_message_get_unix_fds, int, (DBusMessage *, int *, int *))                                                 \
    X(dbus_connection_send_with_reply_and_block, DBusMessage *, (DBusConnection *, DBusMessage *, int, DBusError *)) \
    X(dbus_message_iter_init, dbus_bool_t, (DBusMessage *, DBusMessageIter *))                                       \
    X(dbus_message_iter_get_arg_type, int, (DBusMessageIter *))                                                     \
    X(dbus_message_iter_get_element_type, int, (DBusMessageIter *))                                                  \
    X(dbus_message_iter_get_basic, dbus_bool_t, (DBusMessageIter *, void *))                                         \
    X(dbus_message_iter_next, dbus_bool_t, (DBusMessageIter *))                                                     \
    X(dbus_message_iter_recurse, dbus_bool_t, (DBusMessageIter *, DBusMessageIter *))                               \
    X(dbus_message_iter_init_append, dbus_bool_t, (DBusMessage *, DBusMessageIter *))                               \
    X(dbus_message_iter_append_basic, dbus_bool_t, (DBusMessageIter *, int, const void *))                          \
    X(dbus_message_iter_open_container, dbus_bool_t, (DBusMessageIter *, int, const char *, DBusMessageIter *))     \
    X(dbus_message_iter_close_container, dbus_bool_t, (DBusMessageIter *, DBusMessageIter *))

#define RFM_DBUS_FIELD(name, ret, args) ret (*name) args;
typedef struct {
    RFM_DBUS_FUNCS(RFM_DBUS_FIELD)
} rfm_dbus_t;                                       /* libdbus' functions, in RFM_DBUS_FUNCS's order */
#undef RFM_DBUS_FIELD

enum {
    RFM_DBUS_N = 0
#define RFM_DBUS_COUNT(name, ret, args) + 1
    RFM_DBUS_FUNCS(RFM_DBUS_COUNT)
#undef RFM_DBUS_COUNT
};

typedef union {
    rfm_dbus_t f;
    void *slot[RFM_DBUS_N];                         /* what dlsym gives, in that order */
} rfm_dbus_tab_t;
extern rfm_dbus_tab_t rfm_dbus_tab;
#define rfm_dbus (rfm_dbus_tab.f)

/* libdbus-1.so.3 with every function above: 0, else -1 with the reason in err */
int rfm_dbus_load(char *err, size_t errn);

#endif
