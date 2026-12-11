#ifndef __STEPPER_H
#define __STEPPER_H

#include <stdint.h> // uint8_t

struct timer;
uint_fast8_t stepper_event(struct timer *t);

struct stepper;
struct stepper *stepper_oid_lookup(uint8_t oid);

// A firmware-owned move on an idle stepper (see stepper.c)
struct stepper_inject_seg {
    uint32_t interval;
    uint16_t count;
    int16_t add;
};

struct stepper_inject {
    const struct stepper_inject_seg *segs;
    uint32_t saved_next_step_time, saved_waketime, saved_position;
    uint32_t steps_done;
    uint16_t nsegs, pos;
    uint8_t status;
};

enum { SI_IDLE, SI_RUNNING, SI_DONE, SI_ABORTED };

int stepper_inject_start(struct stepper *s, struct stepper_inject *si
                         , uint8_t dir, uint32_t start_time);
void stepper_inject_end(struct stepper *s, struct stepper_inject *si);

#endif // stepper.h
