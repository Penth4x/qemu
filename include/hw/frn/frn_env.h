/*
 * frn_env.h -- every FRN_* environment variable is read ONCE.
 *
 * The emulator's knobs are environment variables, and many are consulted on hot paths (every
 * guest instruction). getenv() is a linear scan with strncmp over the whole environment: two
 * uncached per-instruction lookups (FRN_DUMP_MSG, FRN_TCB_DUMP) were 44% of a traced boot.
 * The environment does not change while the emulator runs, so each call site caches its result.
 *
 * Include this LAST in every target/frn and hw/frn source (after qemu/osdep.h and the system
 * headers that declare getenv). getenv("LITERAL") then reads the environment once per call
 * site; frn_getenv_named(name) is the cached form for a name built at run time.
 */
#ifndef HW_FRN_ENV_H
#define HW_FRN_ENV_H

#include <stdlib.h>
#include <string.h>

/* Per call site: the first call reads the environment, later calls return the cached value.
 * Two threads racing on the first call both store the same value. */
#define getenv(name) (__extension__({                                           \
    static char *frn_env_val_;                                                  \
    static int frn_env_done_;                                                   \
    if (!__atomic_load_n(&frn_env_done_, __ATOMIC_ACQUIRE)) {                   \
        frn_env_val_ = (getenv)(name);                                          \
        __atomic_store_n(&frn_env_done_, 1, __ATOMIC_RELEASE);                  \
    }                                                                           \
    frn_env_val_; }))

/* A name built at run time (e.g. "FRN_DSP_%c"): cached by name. Small fixed table; a name that
 * does not fit is read directly (correct, just uncached). Not thread-safe: vCPU thread only. */
static inline char *frn_getenv_named(const char *name)
{
    static struct { char name[32]; char *val; } tab[32];
    static int n;
    for (int i = 0; i < n; i++) {
        if (strcmp(tab[i].name, name) == 0) {
            return tab[i].val;
        }
    }
    char *v = (getenv)(name);
    if (n < 32 && strlen(name) < sizeof tab[0].name) {
        strcpy(tab[n].name, name);
        tab[n].val = v;
        n++;
    }
    return v;
}

#endif
