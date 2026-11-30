"""Round-4 repros for PR #86 at 1d446a95, against the PR's own unit rig.

    python r4/r4_unit.py

Each case prints UNSAFE / SAFE (or STUCK / OK) with the evidence.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'test', 'contact_guard'))
import test_contact_guard as T  # noqa: E402
from test_contact_guard import Rig, Cmd, CommandError, replay_motion  # noqa


def say(tag, what, detail):
    print("%-7s %s\n        %s" % (tag, what, detail))


def case_stream_loss_while_latched():
    r = Rig(z=0.5)
    r.in_contact()
    r.feed(200000, 1.)
    assert r.refused(60, 50, 0.5) == T.REFUSAL
    # toolhead MCU (non_critical) drops, or the ADC stops: no samples
    r.printer.reactor.now += 1.01
    res = r.refused(60, 50, 0.5)
    say('UNSAFE' if res is None else 'SAFE',
        "R4-1a latched 200000, stream silent 1.01 s, XY at Z 0.5",
        "refused=%r status=%r" % (res, r.status()))


def case_sync_on_lagging_stream():
    # Nozzle clear at Z 2.  A descent onto the plate is queued, then an XY
    # move.  The stream is alive but lags (samples arrive, but their
    # timestamps never reach the end of the queued descent).
    r = Rig(z=2.)
    r.feed(0, 0.5)
    th = r.printer.toolhead
    th.print_time = r.t + 0.3     # the queued descent ends 0.3 s ahead
    def lagging():
        r.feed(0, 0.001)          # 1 ms of data per 5 ms of wall time
    r.printer.reactor.on_pause.append(lagging)
    res = r.refused(60, 50, 2.)
    r.printer.reactor.on_pause.remove(lagging)
    say('UNSAFE' if res is None else 'SAFE',
        "R4-1b sync gives up on a lagging stream and decides on stale data",
        "refused=%r data_time=%.3f target>=%.3f active=%r" % (
            res, r.guard.data_time, th.print_time, r.status()['active']))


def case_holdoff_blind_above_sync_z():
    # PROBE triggers on something 20 mm tall (a print left on the bed); the
    # stock PROBE leaves the nozzle on it.  XY issued within 0.5 s.
    r = Rig(z=20.)
    r.feed(0, 0.5)
    r.printer.probe.trigger_time = r.t
    r.feed(300000, 0.2)            # pressing after the trigger
    res = r.refused(60, 50, 20.)
    say('UNSAFE' if res is None else 'SAFE',
        "R4-2 XY 0.2 s after a probe trigger at Z 20, nozzle still on it",
        "refused=%r status=%r" % (res, r.status()))
    r2 = Rig(z=20.)
    r2.feed(0, 0.5)
    r2.printer.probe.trigger_time = r2.t
    r2.feed(300000, 0.51)          # just past hold-off, inside on_time
    res = r2.refused(60, 50, 20.)
    say('UNSAFE' if res is None else 'SAFE',
        "R4-2b XY 10 ms after the hold-off ends (on_time not yet met)",
        "refused=%r status=%r" % (res, r2.status()))


def rezero(r):
    try:
        r.guard.cmd_SET_CONTACT_GUARD(Cmd(REZERO=1))
    except CommandError as err:
        return str(err)
    return None


def case_rezero_on_object():
    r = Rig(z=30.)
    r.home_z()                     # G28: trusted
    r.feed(0, 0.5)
    r.feed(400000, 1.)             # jogged down onto a 30 mm part
    assert r.status()['contact']
    err = rezero(r)
    res = r.refused(60, 50, 30.)
    say('UNSAFE' if err is None and res is None else 'SAFE',
        "R4-3a REZERO while pressing 400000 on a part at Z 30",
        "rezero_err=%r then XY refused=%r status=%r" % (err, res, r.status()))
    # at the plateau / near the rail: REZERO has no range check
    r = Rig(z=30.)
    r.printer.probe.reference_max = T.ZERO - 1830000
    r.home_z()
    r.feed(0, 0.5)
    r.feed(1829000, 1.)            # flat at the preload plateau
    err = rezero(r)
    say('UNSAFE' if err is None else 'SAFE',
        "R4-3b REZERO on a reading at reference_max (cell reads flat)",
        "rezero_err=%r status=%r" % (err, r.status()))


def case_false_latch_unhomed_g28():
    # Pressing-direction drift past the budget latches contact with nothing
    # touching (documented: "a 1 mm Z lift clears that").  Then the motors
    # go off (idle_timeout / M84): Z is unhomed, so G1 Z is refused by
    # klippy.  The G28 macro's own lift is AXIS_PROTECTED_MOVE (a
    # HomingMove: samples ignored, so no clearance evidence), then _HOME_X
    # issues G1 Y10 / G1 X-3 as ordinary moves.
    r = Rig(z=20.)
    trapq = replay_motion(r)
    r.feed(0, 1.)
    for _ in range(40):
        r.feed(0, 0.5, drift=-9000.)       # raw down: pressing on the M1
        if r.status()['contact']:
            break
    latched = r.status()['contact']
    r.printer.toolhead.homed_axes = ''     # M84
    r.z_motor(False)
    # G28: SKP Z=100 SET_HOMED=Z, AXIS_PROTECTED_MOVE Z DIST=10 (up)
    r.set_position()
    r.printer.toolhead.position[2] = 100.
    hm = T.FakeHomingMove('z', -10.)
    r.printer.send_event("homing:homing_move_begin", hm)
    trapq.add_move(r.t, 1., dz=10.)
    r.feed(0, 1., drift=-9000.)
    r.printer.send_event("homing:homing_move_end", hm)
    r.printer.toolhead.position[2] = 110.
    # CLEAR_HOMED=Z, _HOME_Y (homing moves) ... then _HOME_X: SET_HOMED=Z
    r.printer.toolhead.homed_axes = 'xyz'
    r.guard.last_position = [50., 50., 110., 0.]  # reset_last_position
    r.feed(0, 0.1, drift=-9000.)
    res = r.refused(50, 60, 110.)          # _HOME_X: G1 Y10
    say('STUCK' if latched and res == T.REFUSAL else 'OK',
        "R4-4 false (drift) latch, motors off, then G28",
        "latched=%r; G28's _HOME_X G1 Y10 refused=%r; status=%r" % (
            latched, res, r.status()))


def case_restart_pressed():
    # FIRMWARE_RESTART / RESTART with the nozzle pressing (after M112 on a
    # crash): the first sample becomes the zero
    r = Rig(z=0.5)
    r.feed(300000, 1.)
    say('UNSAFE' if not r.status()['contact'] else 'SAFE',
        "R4-5 guard starts while pressing 300000",
        "status=%r refused=%r" % (r.status(), r.refused(60, 50, 0.5)))


def case_rezero_vs_clearance():
    # For REZERO's documented purpose (a steady offset that does not
    # follow Z), the 1 mm lift already clears it with better evidence
    r = Rig(z=20.)
    trapq = replay_motion(r)
    r.feed(0, 0.5)
    r.feed(300000, 0.5)
    trapq.add_move(r.t, 0.5, dz=1.05)
    r.feed(300000, 0.6)
    say('INFO', "steady 300000 offset, 1.05 mm Z lift",
        "status=%r" % (r.status(),))


def case_m1_g28_never_rezeroes():
    # On hardware the stream never stops.  Inside homing_override every
    # sample is ignored (recent cleared), and the probe tares (a reactor
    # pause, samples flow) before its homing move begins: no candidate.
    r = Rig(z=20.)
    r.feed(0, 0.5)
    r.feed(300000, 0.05)                  # an offset that latched
    assert r.status()['contact']
    ho = r.printer.homing_override
    ho.in_script = True
    r.set_position()                      # SKP Z=max
    r.feed(300000, 0.04)                  # LOAD_CELL_TARE / probe tare
    r.homing_move('z', 5.)                # PROBE, 5 mm down, triggers
    r.feed(300000, 0.6)
    ho.in_script = False
    r.feed(300000, 0.1)
    say('NOREZERO' if r.status()['contact'] else 'REZEROED',
        "R4-6 M1-shape Z home with samples flowing through the override",
        "pending=%r status=%r" % (r.guard.pending_zero, r.status()))


def case_own_refusal_inside_macro():
    # gcode.py:226 sends gcode:command_error at every _process_commands
    # level, so a refusal inside a macro (a UI jog macro) is seen twice;
    # only the first is recognised as the guard's own
    for depth in (1, 2):
        r = Rig(z=20.)
        r.home_z()
        r.feed(0, 0.5)
        r.feed(200000, 0.5)
        assert r.refused(60, 50, 20.) == T.REFUSAL
        for _ in range(depth):
            r.printer.send_event("gcode:command_error")
        say('INFO', "R4-7 refusal at macro depth %d, then REZERO" % depth,
            "rezero_err=%r" % (rezero(r),))


if __name__ == '__main__':
    for name, fn in sorted(globals().items()):
        if name.startswith('case_'):
            try:
                fn()
            except Exception as e:  # noqa
                say('ERROR', name, repr(e))
