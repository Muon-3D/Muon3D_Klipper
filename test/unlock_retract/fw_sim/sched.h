// Host-build stand-in for src/sched.h
#ifndef __SCHED_H
#define __SCHED_H
#include <stdint.h>
#include "compiler.h"
#define DECL_INIT(FUNC)
#define DECL_TASK(FUNC)
#define DECL_SHUTDOWN(FUNC)
struct timer {
    struct timer *next;
    uint_fast8_t (*func)(struct timer*);
    uint32_t waketime;
};
enum { SF_DONE=0, SF_RESCHEDULE=1 };
struct task_wake {
    uint8_t wake;
};
void sched_add_timer(struct timer*);
void sched_del_timer(struct timer *del);
void sched_wake_task(struct task_wake *w);
uint8_t sched_check_wake(struct task_wake *w);
#endif
