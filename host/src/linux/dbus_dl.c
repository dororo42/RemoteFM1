/* SPDX-License-Identifier: GPL-3.0-only
 * Copyright (C) 2026 RemoteFM1 contributors */
/* libdbus-1.so.3 at run time (dbus_dl.h). */
#include <dlfcn.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdint.h>

#include "dbus_dl.h"

rfm_dbus_tab_t rfm_dbus_tab;

static void say(char *err, size_t errn, const char *fmt, ...)
{
    va_list ap;
    if (!err || !errn)
        return;
    va_start(ap, fmt);
    vsnprintf(err, errn, fmt, ap);
    va_end(ap);
}

static const char *const rfm_dbus_names[RFM_DBUS_N] = {
#define RFM_DBUS_NAME(name, ret, args) #name,
    RFM_DBUS_FUNCS(RFM_DBUS_NAME)
#undef RFM_DBUS_NAME
};

int rfm_dbus_load(char *err, size_t errn)
{
    static void *lib;                                /* left where it is: libdbus keeps state of its own */
    uint32_t i;
    if (err && errn)
        err[0] = '\0';
    if (lib)
        return 0;
    lib = dlopen("libdbus-1.so.3", RTLD_NOW | RTLD_LOCAL);
    if (!lib) {
        const char *why = dlerror();
        say(err, errn, "libdbus-1.so.3: %s", why ? why : "not loadable");
        return -1;
    }
    for (i = 0; i < RFM_DBUS_N; i++) {
        rfm_dbus_tab.slot[i] = dlsym(lib, rfm_dbus_names[i]);
        if (!rfm_dbus_tab.slot[i]) {
            say(err, errn, "libdbus-1.so.3 has no %s", rfm_dbus_names[i]);
            return -1;
        }
    }
    return 0;
}
