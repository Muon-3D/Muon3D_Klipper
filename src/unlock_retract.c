// Umbilical unlock retract run by the toolhead MCU itself (KAN-9622)
//
// Copyright (C) 2026  Muon3D
//
// This file may be distributed under the terms of the GNU GPLv3 license.
//
// The M1's unlock button frees the umbilical, and unplugging the umbilical
// powers the toolhead off.  The host's own retract starts ~0.3 s after the
// press (button debounce plus the host's move lead), so a quick user could
// unplug before it finished.  Here the toolhead watches the button and
// starts the extruder retract itself, a few ms after the press.
//
// Everything is configured by the host at runtime: the button pin, the
// extruder stepper's oid, its enable pin's digital_out oid, the direction
// and the speed profile, as interval/count/add segments the host has
// already computed.  An MCU that is not sent config_unlock_retract (the
// main MCU) never runs any of it.
//
// It moves only while the host has armed it, at most once per arm, and
// only on a fresh press (the button must first read released while
// armed).  The move runs on the stepper's own timer (stepper_inject_* in
// stepper.c) and only if the stepper has no steps running or queued; a
// host command that schedules the stepper ends it at once.  The host
// learns the outcome from unlock_retract_event and unlock_retract_query.

#include "basecmd.h" // oid_alloc
#include "board/gpio.h" // struct gpio_in
#include "board/irq.h" // irq_disable
#include "board/misc.h" // timer_read_time
#include "command.h" // DECL_COMMAND
#include "gpiocmds.h" // digital_out_override
#include "sched.h" // struct timer
#include "stepper.h" // stepper_inject_start

struct unlock_retract {
    struct timer time;
    struct stepper *stepper;
    struct stepper_inject inject;
    struct gpio_in pin;
    uint32_t sample_ticks, start_delay, clock, steps;
    uint8_t flags, invert, dir, enable_oid, enable_value;
    uint8_t debounce, press_count, seq, status;
    uint16_t loaded;
    struct stepper_inject_seg segs[0];
};

enum {
    UF_HAVE_ENABLE=1<<0, UF_ARMED=1<<1, UF_SEEN_RELEASE=1<<2,
    UF_TRIGGER=1<<3, UF_RUNNING=1<<4, UF_FINISH=1<<5, UF_REPORT=1<<6
};

// Reported status (klippy/extras/unlock_retract.py has the same values)
enum { US_NONE, US_RUNNING, US_DONE, US_ABORTED, US_BUSY };

// Fits oid_alloc's 16-bit size; klippy's profile is a few hundred
#define MAX_SEGMENTS 4096

static struct task_wake unlock_retract_wake;

void command_config_unlock_retract(uint32_t *args);

// Button sampling and move completion check, every sample_ticks
static uint_fast8_t
unlock_retract_event(struct timer *t)
{
    struct unlock_retract *u = container_of(t, struct unlock_retract, time);
    uint8_t flags = u->flags;
    if (flags & UF_RUNNING) {
        // A second press during the move does nothing; wait for its end
        if (u->inject.status != SI_RUNNING && !(flags & UF_FINISH)) {
            u->flags = flags | UF_FINISH;
            sched_wake_task(&unlock_retract_wake);
        }
    } else if ((flags & (UF_ARMED | UF_TRIGGER)) == UF_ARMED) {
        uint8_t pressed = !!gpio_in_read(u->pin) ^ u->invert;
        if (!pressed) {
            u->flags = flags | UF_SEEN_RELEASE;
            u->press_count = 0;
        } else if (flags & UF_SEEN_RELEASE
                   && ++u->press_count >= u->debounce) {
            // Start the move from the task, not from this timer
            u->clock = u->time.waketime;
            u->flags = flags | UF_TRIGGER;
            sched_wake_task(&unlock_retract_wake);
        }
    }
    u->time.waketime += u->sample_ticks;
    return SF_RESCHEDULE;
}

// Start the retract after a press (irqs disabled)
static void
unlock_retract_start(struct unlock_retract *u)
{
    // One move per arm: the host re-arms after it has seen the outcome
    u->flags &= ~(UF_TRIGGER | UF_ARMED | UF_SEEN_RELEASE);
    u->press_count = 0;
    u->seq++;
    u->steps = 0;
    uint32_t start = timer_read_time() + u->start_delay;
    if (stepper_inject_start(u->stepper, &u->inject, u->dir, start)) {
        // The host has steps running or queued for the extruder
        u->status = US_BUSY;
    } else {
        // The driver may be disabled; the first step is start_delay away
        if (u->flags & UF_HAVE_ENABLE)
            digital_out_override(u->enable_oid, u->enable_value);
        u->status = US_RUNNING;
        u->flags |= UF_RUNNING;
    }
    u->flags |= UF_REPORT;
}

// The move has ended, completed or cut short (irqs disabled)
static void
unlock_retract_finish(struct unlock_retract *u)
{
    stepper_inject_end(u->stepper, &u->inject);
    if (u->flags & UF_HAVE_ENABLE)
        // Back to whatever the host last set the enable pin to
        digital_out_restore(u->enable_oid);
    u->steps = u->inject.steps_done;
    u->status = u->inject.status == SI_DONE ? US_DONE : US_ABORTED;
    u->flags = (u->flags & ~(UF_RUNNING | UF_FINISH)) | UF_REPORT;
}

void
unlock_retract_task(void)
{
    if (!sched_check_wake(&unlock_retract_wake))
        return;
    uint8_t oid;
    struct unlock_retract *u;
    foreach_oid(oid, u, command_config_unlock_retract) {
        irq_disable();
        if (u->flags & UF_TRIGGER)
            unlock_retract_start(u);
        if (u->flags & UF_FINISH)
            unlock_retract_finish(u);
        uint8_t report = u->flags & UF_REPORT;
        u->flags &= ~UF_REPORT;
        uint8_t seq = u->seq, status = u->status;
        uint32_t steps = u->steps, clock = u->clock;
        irq_enable();
        if (report)
            sendf("unlock_retract_event oid=%c seq=%c status=%c steps=%u"
                  " clock=%u", oid, seq, status, steps, clock);
    }
}
DECL_TASK(unlock_retract_task);

void
command_config_unlock_retract(uint32_t *args)
{
    uint16_t count = args[12];
    if (!count || count > MAX_SEGMENTS)
        shutdown("Invalid unlock_retract segment_count");
    struct unlock_retract *u = oid_alloc(
        args[0], command_config_unlock_retract
        , sizeof(*u) + count * sizeof(u->segs[0]));
    u->stepper = stepper_oid_lookup(args[1]);
    u->pin = gpio_in_setup(args[2], args[3]);
    u->invert = !!args[4];
    u->dir = !!args[5];
    if (args[6]) {
        digital_out_check_oid(args[7]);
        u->flags = UF_HAVE_ENABLE;
        u->enable_oid = args[7];
        u->enable_value = !!args[8];
    }
    u->sample_ticks = args[9];
    if (!u->sample_ticks)
        shutdown("Invalid unlock_retract sample_ticks");
    u->debounce = args[10] ? args[10] : 1;
    u->start_delay = args[11];
    u->inject.segs = u->segs;
    u->inject.nsegs = count;
    // Disarmed until the host arms it
    u->time.func = unlock_retract_event;
    u->time.waketime = timer_read_time() + u->sample_ticks;
    sched_add_timer(&u->time);
}
DECL_COMMAND(command_config_unlock_retract,
             "config_unlock_retract oid=%c stepper_oid=%c button_pin=%u"
             " pull_up=%c invert=%c dir=%c has_enable=%c enable_oid=%c"
             " enable_value=%c sample_ticks=%u debounce_count=%c"
             " start_delay_ticks=%u segment_count=%hu");

void
command_unlock_retract_set_segment(uint32_t *args)
{
    struct unlock_retract *u = oid_lookup(
        args[0], command_config_unlock_retract);
    uint16_t index = args[1];
    // In order; a segment already loaded may be sent again
    if (index > u->loaded || index >= u->inject.nsegs || !args[3])
        shutdown("Invalid unlock_retract segment");
    if (u->flags & UF_RUNNING)
        shutdown("unlock_retract segment changed during the move");
    struct stepper_inject_seg *seg = &u->segs[index];
    seg->interval = args[2];
    seg->count = args[3];
    seg->add = args[4];
    if (index == u->loaded)
        u->loaded++;
}
DECL_COMMAND(command_unlock_retract_set_segment,
             "unlock_retract_set_segment oid=%c index=%hu interval=%u"
             " count=%hu add=%hi");

void
command_unlock_retract_arm(uint32_t *args)
{
    struct unlock_retract *u = oid_lookup(
        args[0], command_config_unlock_retract);
    if (u->loaded != u->inject.nsegs)
        shutdown("unlock_retract armed before its segments were loaded");
    irq_disable();
    if (args[1]) {
        if (!(u->flags & UF_ARMED)) {
            // Only a press that starts after this counts
            u->flags = (u->flags & ~UF_SEEN_RELEASE) | UF_ARMED;
            u->press_count = 0;
        }
    } else {
        u->flags &= ~(UF_ARMED | UF_TRIGGER);
        if (u->flags & UF_RUNNING)
            // Stop now; the timer then reports it as aborted
            stepper_inject_end(u->stepper, &u->inject);
    }
    irq_enable();
}
DECL_COMMAND(command_unlock_retract_arm,
             "unlock_retract_arm oid=%c enable=%c");

// The host reconnected to an MCU it did not reset (its config CRC
// matched): back to the state after config, disarmed with no press
void
command_unlock_retract_reset(uint32_t *args)
{
    struct unlock_retract *u = oid_lookup(
        args[0], command_config_unlock_retract);
    irq_disable();
    if (u->flags & UF_RUNNING) {
        stepper_inject_end(u->stepper, &u->inject);
        if (u->flags & UF_HAVE_ENABLE)
            digital_out_restore(u->enable_oid);
    }
    u->flags &= UF_HAVE_ENABLE;
    u->press_count = u->seq = 0;
    u->status = US_NONE;
    u->steps = u->clock = 0;
    irq_enable();
}
DECL_COMMAND(command_unlock_retract_reset, "unlock_retract_reset oid=%c");

void
command_unlock_retract_query(uint32_t *args)
{
    uint8_t oid = args[0];
    struct unlock_retract *u = oid_lookup(oid, command_config_unlock_retract);
    irq_disable();
    uint8_t seq = u->seq, status = u->status;
    uint8_t armed = !!(u->flags & UF_ARMED);
    uint32_t steps = u->steps, clock = u->clock;
    irq_enable();
    sendf("unlock_retract_state oid=%c seq=%c status=%c steps=%u clock=%u"
          " armed=%c", oid, seq, status, steps, clock, armed);
}
DECL_COMMAND(command_unlock_retract_query, "unlock_retract_query oid=%c");

void
unlock_retract_shutdown(void)
{
    // stepper.c stops the step stream and gpiocmds.c returns the enable pin
    // to its default; just forget the arm and any pending start
    uint8_t i;
    struct unlock_retract *u;
    foreach_oid(i, u, command_config_unlock_retract) {
        u->flags &= UF_HAVE_ENABLE;
    }
}
DECL_SHUTDOWN(unlock_retract_shutdown);
