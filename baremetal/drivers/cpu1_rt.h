/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Persistent CPU1 worker launcher for Xtensa dual-core targets (ESP32-S3 and classic ESP32). */
#ifndef EBM_CPU1_RT_H
#define EBM_CPU1_RT_H

#include "ebm_types.h"

typedef void (*ebm_cpu1_fn_t)(void);

/* Launch fn on CPU1 with dedicated _stack1_top. Returns 1 if CPU1 acknowledged entry. */
int ebm_cpu1_start(ebm_cpu1_fn_t fn);

/* Park CPU1 cleanly under RUNSTALL and clear boot vector. */
void ebm_cpu1_stop(void);

/* Read CPU1 heartbeat counter (incremented once at entry and optionally by worker). */
u32 ebm_cpu1_started_flag(void);

#endif
