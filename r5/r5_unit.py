"""Round-5 repros for PR #86 at 47971b0c, against the PR's own unit rig.

    python r5/r5_unit.py
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'test', 'contact_guard'))
import test_contact_guard as T  # noqa: E402
from test_contact_guard import Rig, replay_motion, SPS, ZERO, PRESS  # noqa


def say(tag, what, detail):
    print("%-8s %s\n         %s" % (tag, what, detail))


def feed_fn(r, duration, load_of_t):
    """Feed samples whose load is a function of sample time."""
    rows = []
    for i in range(int(round(duration * SPS))):
        rows.append([r.t, None, int(round(ZERO + r.drift
                                          + PRESS * load_of_t(r.t))), None])
        r.n += 1
    cb = r.printer.probe.load_cell.clients[0]
    for i in range(0, len(rows), 40):
        cb({'data': rows[i:i + 40], 'errors': 0, 'overflows': 0})


def latched_tension(z):
    r = Rig(z=z)
    trapq = replay_motion(r)
    r.feed(0, 0.5)
    for load, d in ((240000, .1), (480000, .1), (717295, .1)):
        r.feed(load, d)
    assert r.status()['contact']
    return r, trapq


def case_queued_lift_then_xy():
    # Latched tension offset at Z 21.6.  A UI "Z+5 then XY" or PARK_PRINTER
    # (G0 Z140, then G0 X135 Y63 with no M400): the XY move is checked as it
    # enters the queue, before the lift has run or been sampled.
    r, trapq = latched_tension(21.6)
    r.feed(717295, 0.3)
    r.move(50, 50, 26.6)                          # G1 Z+5 (Z-only)
    r.printer.toolhead.print_time = r.t + 0.5     # lift queued, not run
    res = r.refused(60, 50, 26.6)
    say('USABILITY' if res else 'OK',
        "R5-2 latched at Z 21.6, Z+5 queued, then XY before it executes",
        "refused=%r waits=%d" % (res, r.printer.toolhead.waits))


def case_unlock_thumb_varies():
    # The unlock lift with the person's thumb force on the toolhead changing
    # during the 1.2 mm lift (finger lifting off the button)
    r, trapq = latched_tension(21.6)
    r.feed(717295 + 120000, 0.3)                  # G4 P300, thumb on
    t0 = r.t
    trapq.add_move(t0, 0.24, dz=1.2)
    feed_fn(r, 0.24, lambda t: 717295 + (120000 if t < t0 + 0.12 else 0))
    trapq.add_move(r.t, 0.24, dz=-1.2)
    r.feed(717295, 0.24)
    res = r.refused(60, 50, 21.6)
    say('SAFE' if res else 'UNSAFE?',
        "R5-1b unlock lift while the thumb comes off the button mid-lift",
        "contact=%s refused=%r" % (r.status()['contact'], res))


def case_unlock_with_real_touch():
    # Nozzle resting on the plate (paper test) at Z 0.3 pressing 300000, then
    # the unlock retract adds a 400000 tension offset.  The macro lifts 1.2
    # and comes back down onto the plate.
    r = Rig(z=0.3)
    trapq = replay_motion(r, pos=(50., 50., 0.3))
    r.feed(0, 0.5)
    r.feed(300000, 0.5)
    r.feed(700000, 0.6)
    assert r.status()['contact']
    t0 = r.t
    stiff = 20e6                                   # counts / mm
    def load(t):
        z = trapq.position(t)[2]
        return 400000 + max(0., 300000 - (z - 0.3) * stiff)
    trapq.add_move(t0, 0.24, dz=1.2)
    feed_fn(r, 0.24, load)
    mid = (r.status()['contact'], r.status()['load'])
    trapq.add_move(r.t, 0.24, dz=-1.2)
    feed_fn(r, 0.3, load)
    res = r.refused(60, 50, 0.3)
    say('SAFE' if res else 'UNSAFE',
        "R5-1c unlock lift and return with a real 300000 touch under it",
        "at the top contact,load=%r; back on the plate contact=%s load=%d"
        " refused=%r" % (mid, r.status()['contact'], r.status()['load'], res))


def case_stuck_sensor():
    # (i) A latched touch at Z 0.5, then the ADC freezes on one raw value
    # (the stream keeps arriving).  A real 1 mm lift and a descent 2 mm
    # back into the plate: nothing changes in the reading.
    r = Rig(z=0.5)
    trapq = replay_motion(r, pos=(50., 50., 0.5))
    r.feed(0, 0.5)
    r.feed(200000, 0.3)
    assert r.status()['contact']
    trapq.add_move(r.t, 0.2, dz=1.0)
    r.feed(200000, 0.25)
    after_lift = r.status()['contact']
    trapq.add_move(r.t, 0.4, dz=-2.0)
    r.feed(200000, 0.5)
    res = r.refused(60, 50, -0.5)
    say('UNSAFE' if res is None else 'SAFE',
        "R5-4a ADC frozen at 200000 while latched; real lift, then 2 mm into"
        " the plate",
        "latched after lift=%s; XY at the end refused=%r active=%s" % (
            after_lift, res, r.status()['active']))
    # (ii) frozen from the start at the zero: never sees anything
    r = Rig(z=0.5)
    replay_motion(r, pos=(50., 50., 0.5))
    r.feed(0, 5.)
    say('INFO', "R5-4b ADC frozen at the zero, 5 s of identical counts",
        "active=%s (identical raw counts are treated as live data)"
        % r.status()['active'])


def case_restart_pressing():
    r = Rig(z=0.5)
    replay_motion(r, pos=(50., 50., 0.5))
    r.feed(300000, 1.)                             # first sample = zero
    res = r.refused(60, 50, 0.5)
    first = (r.status()['contact'], res)
    # G28: the macro's AXIS_PROTECTED_MOVE Z+10 (an upward homing move)
    r.printer.homing_override.in_script = False
    r.homing_move('z', travel=-10.)
    r.feed(0, 0.2)                                 # clear of the plate
    lz = r.status()
    r.move(50, 50, 10.5)
    r.feed(200000, 0.05)                           # a later real touch
    res2 = r.refused(60, 50, 10.5)
    say('OPEN' if first[1] is None else 'SAFE',
        "R5-3 klippy starts pressing 300000 (restart after a crash)",
        "before G28 contact=%s XY refused=%r; after the G28 lift %r;"
        " a later 200000 touch refused=%r" % (first[0], first[1], lz, res2))


for case in (case_queued_lift_then_xy, case_unlock_thumb_varies,
             case_unlock_with_real_touch, case_stuck_sensor,
             case_restart_pressing):
    try:
        case()
    except Exception as e:  # noqa
        import traceback
        print("ERROR in", case.__name__)
        traceback.print_exc()
