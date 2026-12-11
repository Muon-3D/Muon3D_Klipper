// Host-build stand-in for src/compiler.h (unlock_retract firmware sim)
#ifndef __COMPILER_H
#define __COMPILER_H
#include <stddef.h> // offsetof
#define likely(x)       __builtin_expect(!!(x), 1)
#define unlikely(x)     __builtin_expect(!!(x), 0)
#ifndef __always_inline
#define __always_inline inline __attribute__((always_inline))
#endif
#define __noreturn __attribute__((noreturn))
#define container_of(ptr, type, member) ({                      \
        const typeof( ((type *)0)->member ) *__mptr = (ptr);    \
        (type *)( (char *)__mptr - offsetof(type,member) );})
#define DIV_ROUND_UP(n,d) (((n) + (d) - 1) / (d))
#endif
