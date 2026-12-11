// Host simulation of src/stepper.c + src/unlock_retract.c (KAN-9622)
//
// Built and run by test/unlock_retract/test_fw_sim.py, which writes
// autoconf.h (full or edge step path) and segs.h (the host's profile).
// The real firmware sources run against a simulated clock, timer list and
// pins.  Each scenario prints PASS or FAIL lines; any FAIL exits 1.

#include <setjmp.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "autoconf.h"
#include "basecmd.h"
#include "board/gpio.h"
#include "board/misc.h"
#include "command.h"
#include "gpiocmds.h"
#include "sched.h"
#include "stepper.h"
#include "trsync.h"
#include "segs.h"

// Firmware entry points under test
void command_config_stepper(uint32_t *args);
void command_queue_step(uint32_t *args);
void command_set_next_step_dir(uint32_t *args);
void command_reset_step_clock(uint32_t *args);
void command_stepper_get_position(uint32_t *args);
void stepper_shutdown(void);
void command_config_unlock_retract(uint32_t *args);
void command_unlock_retract_set_segment(uint32_t *args);
void command_unlock_retract_arm(uint32_t *args);
void command_unlock_retract_query(uint32_t *args);
void command_unlock_retract_reset(uint32_t *args);
void unlock_retract_task(void);
void unlock_retract_shutdown(void);

enum { STEP_PIN=19, DIR_PIN=18, ENABLE_PIN=16, BUTTON_PIN=3 };
enum { ST_OID=0, EN_OID=1, UR_OID=2 };
#define MS 12000
#define SAMPLE_TICKS (1 * MS)
#define DEBOUNCE 5
#define START_DELAY (1 * MS)

static int failures;
static const char *scenario;

static void
check(int ok, const char *what)
{
    printf("%s %s: %s\n", ok ? "PASS" : "FAIL", scenario, what);
    if (!ok)
        failures++;
}

/****************************************************************
 * Simulated hardware
 ****************************************************************/

uint32_t sim_now;
static uint8_t pin_level[32], input_level[32];
static int both_edge;
static uint8_t enable_host_state;   // the digital_out's own state

#define MAX_STEPS 240000
static uint32_t step_time[MAX_STEPS];
static uint8_t step_dir[MAX_STEPS], step_enabled[MAX_STEPS];
static int nsteps;

struct gpio_out
gpio_out_setup(uint8_t pin, uint8_t val)
{
    pin_level[pin] = !!val;
    return (struct gpio_out){ .pin = pin };
}

void
gpio_out_write(struct gpio_out g, uint8_t val)
{
    val = !!val;
    if (g.pin == STEP_PIN && val != pin_level[g.pin]
        && (both_edge || val) && nsteps < MAX_STEPS) {
        step_time[nsteps] = sim_now;
        step_dir[nsteps] = pin_level[DIR_PIN];
        step_enabled[nsteps] = pin_level[ENABLE_PIN];
        nsteps++;
    }
    pin_level[g.pin] = val;
}

void
gpio_out_toggle_noirq(struct gpio_out g)
{
    gpio_out_write(g, !pin_level[g.pin]);
}

struct gpio_in
gpio_in_setup(uint8_t pin, int8_t pull_up)
{
    return (struct gpio_in){ .pin = pin };
}

uint8_t
gpio_in_read(struct gpio_in g)
{
    return input_level[g.pin];
}

// The extruder enable pin's digital_out (gpiocmds.c)
void
digital_out_check_oid(uint8_t oid)
{
    if (oid != EN_OID)
        sim_shutdown("not a digital_out oid");
}

void
digital_out_override(uint8_t oid, uint8_t value)
{
    pin_level[ENABLE_PIN] = !!value;
}

void
digital_out_restore(uint8_t oid)
{
    pin_level[ENABLE_PIN] = enable_host_state;
}

/****************************************************************
 * Simulated basecmd: oids and move queues
 ****************************************************************/

static void *oid_ptr[8], *oid_type[8];

void *
oid_alloc(uint8_t oid, void *type, uint16_t size)
{
    oid_ptr[oid] = calloc(1, size);
    oid_type[oid] = type;
    return oid_ptr[oid];
}

void *
oid_lookup(uint8_t oid, void *type)
{
    if (oid >= 8 || oid_type[oid] != type)
        sim_shutdown("Invalid oid type");
    return oid_ptr[oid];
}

void *
oid_next(uint8_t *i, void *type)
{
    uint8_t oid = *i;
    for (;;) {
        oid++;
        if (oid >= 8)
            return NULL;
        if (oid_type[oid] == type) {
            *i = oid;
            return oid_ptr[oid];
        }
    }
}

void *move_alloc(void) { return calloc(1, 64); }
void move_free(void *m) { free(m); }
void move_queue_setup(struct move_queue_head *mh, int size)
{
    mh->first = mh->last = NULL;
}
int move_queue_empty(struct move_queue_head *mh) { return !mh->first; }
struct move_node *move_queue_first(struct move_queue_head *mh)
{
    return mh->first;
}
int
move_queue_push(struct move_node *m, struct move_queue_head *mh)
{
    m->next = NULL;
    if (mh->first)
        mh->last->next = m;
    else
        mh->first = m;
    mh->last = m;
    return 0;
}
struct move_node *
move_queue_pop(struct move_queue_head *mh)
{
    struct move_node *m = mh->first;
    mh->first = m->next;
    return m;
}
void
move_queue_clear(struct move_queue_head *mh)
{
    while (mh->first)
        move_free(move_queue_pop(mh));
}

struct trsync *trsync_oid_lookup(uint8_t oid) { return NULL; }
void trsync_add_signal(struct trsync *ts, struct trsync_signal *tss
                       , trsync_callback_t func) {}

/****************************************************************
 * Simulated scheduler and messages
 ****************************************************************/

#define MAX_TIMERS 8
static struct timer *timers[MAX_TIMERS];
static int ntimers, late_events;
static jmp_buf shutdown_jmp;
static const char *shutdown_msg;

void
sim_shutdown(const char *msg)
{
    shutdown_msg = msg;
    longjmp(shutdown_jmp, 1);
}

void
sched_add_timer(struct timer *t)
{
    int i;
    for (i = 0; i < ntimers; i++)
        if (timers[i] == t)
            sim_shutdown("timer added twice");
    timers[ntimers++] = t;
}

void
sched_del_timer(struct timer *t)
{
    int i;
    for (i = 0; i < ntimers; i++)
        if (timers[i] == t) {
            timers[i] = timers[--ntimers];
            return;
        }
}

void sched_wake_task(struct task_wake *w) { w->wake = 1; }
uint8_t
sched_check_wake(struct task_wake *w)
{
    uint8_t v = w->wake;
    w->wake = 0;
    return v;
}

// Run timers (and the task after each) until 'until'
static void
run_until(uint32_t until)
{
    for (;;) {
        int i, best = -1;
        for (i = 0; i < ntimers; i++)
            if (best < 0 || timer_is_before(timers[i]->waketime
                                            , timers[best]->waketime))
                best = i;
        if (best < 0 || timer_is_before(until, timers[best]->waketime))
            break;
        struct timer *t = timers[best];
        timers[best] = timers[--ntimers];
        if (timer_is_before(t->waketime, sim_now))
            late_events++;
        else
            sim_now = t->waketime;
        uint_fast8_t ret;
        if (CONFIG_INLINE_STEPPER_HACK && !t->func)
            ret = stepper_event(t);
        else
            ret = t->func(t);
        if (ret == SF_RESCHEDULE)
            timers[ntimers++] = t;
        unlock_retract_task();
    }
    sim_now = until;
    unlock_retract_task();
}

struct msg {
    char name[32];
    int32_t v[8];
    int count;
};
static struct msg last_event, last_state, last_position;
static int nevents;

void
sim_sendf(const char *fmt, ...)
{
    struct msg m;
    memset(&m, 0, sizeof(m));
    sscanf(fmt, "%31s", m.name);
    va_list ap;
    va_start(ap, fmt);
    const char *p;
    for (p = fmt; *p; p++)
        if (*p == '%' && m.count < 8)
            m.v[m.count++] = va_arg(ap, int32_t);
    va_end(ap);
    if (!strcmp(m.name, "unlock_retract_event")) {
        last_event = m;
        nevents++;
    } else if (!strcmp(m.name, "unlock_retract_state")) {
        last_state = m;
    } else if (!strcmp(m.name, "stepper_position")) {
        last_position = m;
    }
}
// Message fields: event/state oid=0 seq=1 status=2 steps=3 clock=4
enum { F_SEQ=1, F_STATUS=2, F_STEPS=3, F_CLOCK=4, F_ARMED=5 };
enum { US_NONE, US_RUNNING, US_DONE, US_ABORTED, US_BUSY };

/****************************************************************
 * Setup and host actions
 ****************************************************************/

static void
setup(void)
{
    int i;
    for (i = 0; i < 8; i++) {
        free(oid_ptr[i]);
        oid_ptr[i] = oid_type[i] = NULL;
    }
    ntimers = late_events = nsteps = nevents = 0;
    memset(pin_level, 0, sizeof(pin_level));
    memset(input_level, 0, sizeof(input_level));
    memset(&last_event, 0, sizeof(last_event));
    input_level[BUTTON_PIN] = 1;       // released (active low)
    enable_host_state = 0;             // host has the driver disabled
    sim_now = 1000;
    uint32_t cs[] = { ST_OID, STEP_PIN, DIR_PIN
                      , both_edge ? 0xffffffff : 0, both_edge ? 0 : 24 };
    command_config_stepper(cs);
    uint32_t cu[] = { UR_OID, ST_OID, BUTTON_PIN, 0, 1, 1, 1, EN_OID, 1
                      , SAMPLE_TICKS, DEBOUNCE, START_DELAY, SEG_COUNT };
    command_config_unlock_retract(cu);
    for (i = 0; i < SEG_COUNT; i++) {
        uint32_t ss[] = { UR_OID, i, SEGS[i][0], SEGS[i][1]
                          , (uint32_t)SEGS[i][2] };
        command_unlock_retract_set_segment(ss);
    }
}

static void
arm(int enable)
{
    uint32_t a[] = { UR_OID, enable };
    command_unlock_retract_arm(a);
}

static void
press(int pressed)
{
    input_level[BUTTON_PIN] = !pressed;
}

static int32_t
host_position(void)
{
    uint32_t a[] = { ST_OID };
    command_stepper_get_position(a);
    return last_position.v[1];
}

static void
query(void)
{
    uint32_t a[] = { UR_OID };
    command_unlock_retract_query(a);
}

// A host move: count steps 'interval' apart, the first 'first' after the
// host's last step clock
static void
host_move(uint32_t dir, uint32_t first, uint32_t interval, uint32_t count)
{
    uint32_t d[] = { ST_OID, dir };
    command_set_next_step_dir(d);
    uint32_t q1[] = { ST_OID, first, 1, 0 };
    command_queue_step(q1);
    if (count > 1) {
        uint32_t q[] = { ST_OID, interval, count - 1, 0 };
        command_queue_step(q);
    }
}

static void
reset_clock(uint32_t clock)
{
    uint32_t r[] = { ST_OID, clock };
    command_reset_step_clock(r);
}

static int
steps_after(uint32_t t)
{
    int i, n = 0;
    for (i = 0; i < nsteps; i++)
        if (!timer_is_before(step_time[i], t))
            n++;
    return n;
}

/****************************************************************
 * Scenarios
 ****************************************************************/

static void
test_full_retract(void)
{
    setup();
    int32_t pos0 = host_position();
    run_until(sim_now + 100 * MS);
    arm(1);
    run_until(sim_now + 10 * MS);
    uint32_t t_press = sim_now;
    press(1);
    run_until(sim_now + 100 * MS);
    // A second press mid-move does nothing
    press(0);
    run_until(sim_now + 20 * MS);
    press(1);
    run_until(sim_now + 1200 * MS);
    check(nsteps == PLAN_STEPS, "takes every planned step");
    check(late_events == 0, "no timer ran late");
    double latency = (double)(step_time[0] - t_press) / MS;
    printf("INFO %s: press to first step %.2f ms, move %.1f ms\n"
           , scenario, latency
           , (double)(step_time[nsteps - 1] - step_time[0]) / MS);
    check(latency > 0 && latency < 10., "first step within 10 ms");
    int i, dir_ok = 1, en_ok = 1;
    double worst = 0.;
    for (i = 0; i < nsteps && i < PLAN_STEPS; i++) {
        dir_ok &= step_dir[i] == 1;
        en_ok &= step_enabled[i] == 1;
        double want = IDEAL[i] - IDEAL[0];
        double got = (double)(step_time[i] - step_time[0]);
        double err = got > want ? got - want : want - got;
        if (err > worst)
            worst = err;
    }
    printf("INFO %s: worst step time error %.1f us\n", scenario
           , worst / 12.);
    check(worst <= 2 * MAX_ERR_TICKS + 2, "step times follow the profile");
    check(dir_ok, "every step in the retract direction");
    check(en_ok, "driver enabled for every step");
    check(pin_level[ENABLE_PIN] == 0, "enable pin back to the host's off");
    check(pin_level[DIR_PIN] == 0, "dir pin back to the host's direction");
    check(nevents >= 1 && last_event.v[F_STATUS] == US_DONE
          && last_event.v[F_STEPS] == PLAN_STEPS
          && last_event.v[F_SEQ] == 1, "reports done, once per press");
    check(host_position() == pos0, "host position unchanged");
    query();
    check(last_state.v[F_ARMED] == 0, "disarmed after the press");
    // Not re-armed: another press does nothing
    press(0);
    run_until(sim_now + 20 * MS);
    press(1);
    run_until(sim_now + 300 * MS);
    check(nsteps == PLAN_STEPS, "no move until re-armed");
}

static void
test_not_armed(void)
{
    setup();
    run_until(sim_now + 50 * MS);
    press(1);
    run_until(sim_now + 300 * MS);
    check(nsteps == 0 && nevents == 0, "no move while disarmed");
    // Held through the arm: needs a release first
    arm(1);
    run_until(sim_now + 300 * MS);
    check(nsteps == 0, "a press held through the arm does nothing");
    press(0);
    run_until(sim_now + 10 * MS);
    press(1);
    run_until(sim_now + 1200 * MS);
    check(nsteps == PLAN_STEPS, "a fresh press after the arm moves");
    // A bounce shorter than the debounce does nothing
    arm(1);
    press(0);
    run_until(sim_now + 10 * MS);
    int before = nsteps;
    press(1);
    run_until(sim_now + 2 * MS);
    press(0);
    run_until(sim_now + 100 * MS);
    check(nsteps == before, "a 2 ms bounce does nothing");
}

static void
test_busy(void)
{
    setup();
    reset_clock(sim_now + 50 * MS);
    host_move(0, 1000, 2 * MS, 200);   // steps queued for ~0.4 s
    arm(1);
    run_until(sim_now + 20 * MS);
    press(1);
    run_until(sim_now + 1200 * MS);
    check(nsteps == 200, "only the host's steps run");
    check(last_event.v[F_STATUS] == US_BUSY && last_event.v[F_STEPS] == 0
          , "reports busy");
    int i, en = 0;
    for (i = 0; i < nsteps; i++)
        en |= step_enabled[i];
    check(!en, "enable pin left to the host");
}

// The host's own sequence, with or without a press in the middle; returns
// the time of the host's second move's first step
static uint32_t
collision_run(int with_press, int32_t *pos, uint32_t *t_cmd)
{
    setup();
    uint32_t base = sim_now + 20 * MS;
    reset_clock(base);
    host_move(0, 1000, MS, 10);
    run_until(sim_now + 100 * MS);
    uint32_t host_last = base + 1000 + 9 * MS;
    arm(1);
    run_until(sim_now + 10 * MS);
    if (with_press)
        press(1);
    run_until(sim_now + 60 * MS);
    *t_cmd = sim_now;
    // Host schedules its next move 100 ms ahead, from its last step clock
    uint32_t first = sim_now + 100 * MS - host_last;
    host_move(1, first, MS, 5);
    run_until(sim_now + 1200 * MS);
    *pos = host_position();
    return host_last + first;
}

static void
test_collision(void)
{
    int32_t pos_ctl, pos;
    uint32_t t_cmd;
    collision_run(0, &pos_ctl, &t_cmd);
    int ctl_steps = nsteps;
    uint32_t t_host = collision_run(1, &pos, &t_cmd);
    int injected = nsteps - ctl_steps;
    check(injected > 0 && injected < PLAN_STEPS
          , "the retract had started and was cut short");
    check(last_event.v[F_STATUS] == US_ABORTED
          && last_event.v[F_STEPS] == (uint32_t)injected
          , "reports aborted with the steps taken");
    int i, overlap = 0, host_ok = 1, k = 0;
    for (i = 0; i < nsteps; i++) {
        if (timer_is_before(t_cmd, step_time[i])
            && timer_is_before(step_time[i], t_host))
            overlap++;
        if (!timer_is_before(step_time[i], t_host)) {
            host_ok &= step_time[i] == t_host + k * MS && step_dir[i] == 1;
            k++;
        }
    }
    check(overlap == 0, "no retract step after the host's command");
    check(k == 5 && host_ok, "host's move runs on its own clock and dir");
    check(pos == pos_ctl, "host position as if no retract ran");
}

static void
test_reset_clock_mid_move(void)
{
    setup();
    arm(1);
    run_until(sim_now + 10 * MS);
    press(1);
    run_until(sim_now + 50 * MS);
    int before = nsteps;
    reset_clock(sim_now + 100 * MS);   // must not shut down
    run_until(sim_now + 500 * MS);
    check(before > 0 && nsteps == before, "reset_step_clock ends it");
    check(last_event.v[F_STATUS] == US_ABORTED, "reports aborted");
}

static void
test_disarm_mid_move(void)
{
    setup();
    arm(1);
    run_until(sim_now + 10 * MS);
    press(1);
    run_until(sim_now + 50 * MS);
    int before = nsteps;
    arm(0);
    run_until(sim_now + 500 * MS);
    check(before > 0 && nsteps == before, "disarm stops the move at once");
    check(last_event.v[F_STATUS] == US_ABORTED, "reports aborted");
    check(pin_level[ENABLE_PIN] == 0, "enable pin back to the host's off");
    check(pin_level[DIR_PIN] == 0, "dir pin back");
}

static void
test_shutdown_mid_move(void)
{
    setup();
    arm(1);
    run_until(sim_now + 10 * MS);
    press(1);
    run_until(sim_now + 50 * MS);
    int before = nsteps;
    // sched's shutdown drops every timer, then the shutdown handlers run
    ntimers = 0;
    stepper_shutdown();
    unlock_retract_shutdown();
    run_until(sim_now + 500 * MS);
    check(before > 0 && nsteps == before, "no step after a shutdown");
    check(both_edge || pin_level[STEP_PIN] == 0, "step pin unstepped");
    query();
    check(last_state.v[F_ARMED] == 0, "disarmed by the shutdown");
}

// A CRC-matched reconnect: segments sent again must be harmless, and
// unlock_retract_reset starts the press count over, disarmed
static void
test_resend_and_reset(void)
{
    setup();
    int i;
    for (i = 0; i < SEG_COUNT; i++) {
        uint32_t ss[] = { UR_OID, i, SEGS[i][0], SEGS[i][1]
                          , (uint32_t)SEGS[i][2] };
        command_unlock_retract_set_segment(ss);
    }
    check(1, "segments sent again do not shut down");
    arm(1);
    run_until(sim_now + 10 * MS);
    press(1);
    run_until(sim_now + 1200 * MS);
    check(nsteps == PLAN_STEPS, "the profile is unchanged by the resend");
    arm(1);
    uint32_t r[] = { UR_OID };
    command_unlock_retract_reset(r);
    query();
    check(last_state.v[F_SEQ] == 0 && last_state.v[F_STATUS] == US_NONE
          && last_state.v[F_ARMED] == 0, "reset: seq 0, no press, disarmed");
    press(0);
    run_until(sim_now + 10 * MS);
    press(1);
    run_until(sim_now + 300 * MS);
    check(nsteps == PLAN_STEPS, "no move after reset until armed");
    // Reset mid-move stops it and puts the pins back
    arm(1);
    press(0);
    run_until(sim_now + 10 * MS);
    press(1);
    run_until(sim_now + 50 * MS);
    int before = nsteps;
    command_unlock_retract_reset(r);
    run_until(sim_now + 500 * MS);
    check(before > PLAN_STEPS && nsteps == before, "reset stops a move");
    check(pin_level[ENABLE_PIN] == 0 && pin_level[DIR_PIN] == 0
          , "reset puts enable and dir back");
}

int
main(void)
{
    both_edge = CONFIG_WANT_STEPPER_OPTIMIZED_BOTH_EDGE;
    struct {
        const char *name;
        void (*func)(void);
    } tests[] = {
        { "full_retract", test_full_retract },
        { "not_armed", test_not_armed },
        { "busy", test_busy },
        { "collision", test_collision },
        { "reset_clock_mid_move", test_reset_clock_mid_move },
        { "disarm_mid_move", test_disarm_mid_move },
        { "shutdown_mid_move", test_shutdown_mid_move },
        { "resend_and_reset", test_resend_and_reset },
    };
    unsigned i;
    for (i = 0; i < sizeof(tests) / sizeof(tests[0]); i++) {
        scenario = tests[i].name;
        if (setjmp(shutdown_jmp)) {
            check(0, shutdown_msg);
            continue;
        }
        tests[i].func();
    }
    printf("%s: %d failures\n", both_edge ? "edge path" : "full path"
           , failures);
    return failures ? 1 : 0;
}
