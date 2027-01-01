/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Freestanding exact-width types and memory barriers for host and bare-metal builds. */
#ifndef EBM_TYPES_H
#define EBM_TYPES_H

#if defined(EBM_HOST)
#include <stdint.h>
#include <stddef.h>
typedef uint8_t  u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int8_t   i8;
typedef int16_t  i16;
typedef int32_t  i32;
typedef int64_t  i64;
typedef uintptr_t uptr;
#else
#include "ebm.h"
typedef unsigned short     u16;
typedef unsigned long long u64;
typedef signed char        i8;
typedef signed short       i16;
typedef signed int         i32;
typedef signed long long   i64;
typedef unsigned int       uptr;

typedef u8   uint8_t;
typedef u16  uint16_t;
typedef u32  uint32_t;
typedef u64  uint64_t;
typedef i8   int8_t;
typedef i16  int16_t;
typedef i32  int32_t;
typedef i64  int64_t;
typedef u32  size_t;
typedef uptr uintptr_t;

#ifndef NULL
#define NULL ((void *)0)
#endif
#endif

#ifndef EBM_REG
#define EBM_REG(a) (*(volatile u32 *)(uptr)(a))
#endif

#ifndef EBM_BIT
#define EBM_BIT(k) (1u << (k))
#endif

static inline void ebm_memw(void)
{
#if defined(EBM_HOST)
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
#elif defined(__riscv)
    __asm__ volatile ("fence iorw, iorw" ::: "memory");
#else
    __asm__ volatile ("memw" ::: "memory");
#endif
}

static inline void ebm_compiler_barrier(void)
{
    __asm__ volatile ("" ::: "memory");
}

#endif
