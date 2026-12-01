"""The zero after an XY move: settle first, and judge MCUTARE on its own zero.

Measured on bradawl (B1, 2026-12-01): an X/Y move shifts the load cell's zero
by up to ~900k counts, with the sign set by the move's direction (friction
hysteresis in the hot end's mount), and the zero then creeps back over
seconds: 20-130k at 100 ms after the move, 10-40k at 500 ms.

Two faults followed, and both are fixed here:

1. The host tare was taken the moment the travel ended, so the zero crept
   during the descent: toward a press after a -X move (a mid-air trigger)
   or away from it after a +X move (a wrong-way abort).  Now, after X/Y
   travel of more than tare_settle_travel, the probe waits
   tare_settle_time BEFORE it measures the zero, and nothing waits between
   the zero and the descent.  Repeat samples at one point pay nothing.

2. Under MCUTARE the MCU zeroes on the first sample of the descent, but the
   host's load watch (ZLoadBackstop) judged the descent against
   _approx_tare, which note_baseline() lets move by only 100k a tap.  After
   a long move that zero was 500k+ off, past the 2.5 x trigger ceiling,
   and the mesh was aborted with the nozzle millimetres above the bed.  Now
   the watch takes its reference from the descent's own first samples, the
   zero the MCU took.  A real press past the ceiling is still caught.

This drives the real LoadCellProbingMove and the real ZLoadBackstop in the
simulated world of test_z_descent.py, with the MCU's auto-offset modelled:
under MCUTARE the simulated trigger zeroes on the first descent sample.

    python3 test/load_cell_probe/test_settle_and_descent_reference.py

Needs numpy.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import test_z_descent as zl  # noqa: E402
import test_mcutare_stale_zero as ms  # noqa: E402

zb = zl.zb
tg = zl.tg
CEILING = 'safety ceiling'
WRONG = 'wrong way'


class AutoOffsetPhoming(zl.Phoming):
    """As zl.Phoming, but under MCUTARE the MCU's zero is the first sample
    of the descent (sos_filter.c auto_offset), not the host's tare."""

    def probing_move(self, endstop, pos, speed):
        if not getattr(self.m._z_watch, '_ref_from_descent', False):
            return zl.Phoming.probing_move(self, endstop, pos, speed)
        saved = self.m._tare_counts
        self.m._tare_counts = self.w.counts()
        try:
            return zl.Phoming.probing_move(self, endstop, pos, speed)
        finally:
            self.m._tare_counts = saved


def build(mod, world, mcu=True, settle=0., travel=1.):
    m, ph = ms.build(mod, world, mcu=mcu)
    aph = AutoOffsetPhoming(world, m, mcu=mcu)
    m._printer.objects['homing'] = aph
    m._z_watch._printer = m._printer
    m._start_collector = lambda: zl.Collector(world, m, aph)
    m._tare_settle_time = settle
    m._tare_settle_travel = travel
    return m, aph


class MovingToolhead(zl.Toolhead):
    """A toolhead whose X/Y the test sets, recording every dwell."""

    def __init__(self, world, log):
        zl.Toolhead.__init__(self, world)
        self.xy = [100., 100.]
        self.log = log

    def get_position(self):
        return [self.xy[0], self.xy[1], self.w.z, 0.]

    def dwell(self, t):
        self.log.append(('dwell', round(t, 3)))
        zl.Toolhead.dwell(self, t)


def with_log(m, w):
    log = []
    th = MovingToolhead(w, log)
    m._printer.objects['toolhead'] = th
    host, mcutare = m._pause_and_tare, m._mcu_tare

    def pause_and_tare(gcmd):
        log.append(('host-zero',))
        return host(gcmd)

    def mcu_tare(gcmd):
        log.append(('mcu-zero',))
        return mcutare(gcmd)
    m._pause_and_tare = pause_and_tare
    m._mcu_tare = mcu_tare
    return th, log


def test_1_mcutare_after_a_big_xy_shift_is_not_aborted(mod):
    # A fresh zero (1 s old, so MCUTARE is used) but the cell has moved by
    # 600-900k since it, either way.  Before the fix the watch judged
    # against that zero and the ceiling ended the descent in mid-air.
    for shift in (600000, -600000, 900000, -900000):
        w = zl.World(real=10.)
        m, ph = build(mod, w)
        ms.first_tap(m, w)
        err = ms.tap(m, w, wait=1., shift=shift)
        assert m.paths == ['mcu'], (shift, m.paths)
        assert err is None, (shift, err)
        assert ph.calls == [], (shift, ph.calls)
        # the contact was found where it should be, at about the trigger
        assert -0.2 < w.real < 0., (shift, w.real)
        assert m._z_watch._tare is not None
    print('ok  1 MCUTARE 1 s after a +-600k/900k XY shift: no false ceiling'
          ' trip, contact found at the trigger')


def test_2_old_reference_would_have_aborted(mod):
    # The same tap judged against the stale zero (the old behaviour) does
    # abort: the test above is testing the change, not a lenient world.
    w = zl.World(real=10.)
    m, ph = build(mod, w)
    ms.first_tap(m, w)
    orig = m._z_watch.arm

    def old_arm(start_time, tare_counts, trigger_delta, press_direction,
                mcutare=False):
        orig(start_time, tare_counts, trigger_delta, press_direction,
             mcutare=mcutare)
        m._z_watch._tare = tare_counts      # the stale host zero
    m._z_watch.arm = old_arm
    err = ms.tap(m, w, wait=1., shift=-900000)
    assert err is not None and CEILING in err, err
    print('ok  2 the old reference (the stale host zero) aborts that tap')


def test_3_real_press_still_caught_under_mcutare(mod):
    # A dead MCU trigger: only the host watch can stop the press, and its
    # reference now comes from the descent.
    for shift in (0, 600000, -600000):
        w = zl.World(real=10.)
        m, ph = build(mod, w, mcu=False)
        ms.first_tap(m, w) if False else None
        m._approx_tare = w.tare0
        m._approx_tare_t = w.t
        err = ms.tap(m, w, wait=1., shift=shift)
        assert m.paths == ['mcu'], (shift, m.paths)
        assert err is not None and CEILING in err, (shift, err)
        # stopped at 2.5 x the delta into the bed, not further
        assert w.real > -1.0, (shift, w.real)
    print('ok  3 a dead MCU trigger under MCUTARE is stopped by the ceiling,'
          ' measured from the descent, after any shift')


def test_4_settle_goes_before_the_host_zero_after_travel(mod):
    w = zl.World(real=10.)
    m, ph = build(mod, w, settle=0.2)
    th, log = with_log(m, w)
    # first tap: unknown last position counts as travel
    assert ms.tap(m, w, mcutare=0) is None
    assert log[:2] == [('dwell', 0.2), ('host-zero',)], log
    assert ('dwell', 0.2) not in log[2:], log
    # same point again: no settle
    del log[:]
    assert ms.tap(m, w, mcutare=0) is None
    assert log == [('host-zero',)], log
    # 0.5 mm away (under tare_settle_travel 1 mm): no settle
    th.xy = [100.5, 100.]
    del log[:]
    assert ms.tap(m, w, mcutare=0) is None
    assert log == [('host-zero',)], log
    # a mesh-sized move: settle, then the zero
    th.xy = [160., 100.]
    del log[:]
    assert ms.tap(m, w, mcutare=0) is None
    assert log == [('dwell', 0.2), ('host-zero',)], log
    print('ok  4 host tare: 0.2 s settle before the zero after X/Y travel,'
          ' none for repeat samples or a move under 1 mm')


def test_5_settle_param_and_mcutare_path(mod):
    w = zl.World(real=10.)
    m, ph = build(mod, w, settle=0.2)
    th, log = with_log(m, w)
    ms.first_tap(m, w)
    # MCUTARE after travel: the MCU zeroes at the descent, so the settle is
    # queued after the (cheap) arming and before the descent
    th.xy = [40., 100.]
    del log[:]
    assert ms.tap(m, w, wait=0.5) is None
    assert log == [('mcu-zero',), ('dwell', 0.2)], log
    # SETTLE=0.05 asked for, after travel: the longer of the two
    th.xy = [100., 160.]
    del log[:]
    w.real = 10.
    assert m.probing_move(zl.Gcmd(MCUTARE=1, SETTLE=0.05)) is not None
    assert log == [('mcu-zero',), ('dwell', 0.2)], log
    # SETTLE=0.3 at the same point: the command's value
    del log[:]
    w.real = 10.
    assert m.probing_move(zl.Gcmd(MCUTARE=1, SETTLE=0.3)) is not None
    assert log == [('mcu-zero',), ('dwell', 0.3)], log
    # tare_settle_time 0 (the default) keeps the old behaviour exactly
    m._tare_settle_time = 0.
    th.xy = [10., 10.]
    del log[:]
    w.real = 10.
    assert m.probing_move(zl.Gcmd(MCUTARE=1, SETTLE=0.05)) is not None
    assert log == [('mcu-zero',), ('dwell', 0.05)], log
    print('ok  5 MCUTARE: settle before the descent; SETTLE= sets a floor;'
          ' tare_settle_time 0 is the old behaviour')


def test_6_settle_bounds_creep_seen_by_the_trigger(mod):
    # A creep after a -X move toward the press (counts fall), as an
    # exponential with tau 0.15 s and 500k in all (bradawl's jump after a
    # 120 mm move is up to ~900k).  This world's tare already waits 0.15 s
    # for the queue to drain, so a tare on arrival still sees ~180k of it during the 0.6 s descent from 3 mm at 5 mm/s
    # and trips in mid-air; after a 0.2 s settle the rest is well under.
    import math as _m

    def creep(s):
        return 500000. * (1. - _m.exp(-s / 0.15)) * zl.PRESS * -1.
    results = {}
    for settle in (0., 0.2):
        w = zl.World(real=3., drift=lambda s: -creep(s), noise=False)
        m, ph = build(mod, w, settle=settle)
        m._last_tap_xy = (0., 0.)       # it has just travelled
        m._param_helper = zl.ProbeParams(5.)
        try:
            m.probing_move(zl.Gcmd(MCUTARE=0))
            err = None
        except tg.CommandError as e:
            err = str(e)
        results[settle] = (err, w.real, ph.trigger_load)
    err0, real0, load0 = results[0.]
    err2, real2, load2 = results[0.2]
    assert err0 is None and real0 > 0.5 and not load0, results
    assert err2 is None and -0.2 < real2 < 0. and load2 > 0, results
    print('ok  6 creep toward the press (500k, tau 0.15 s): tare on arrival'
          ' ends at %.2f mm (load %s); after a 0.2 s settle at %.3f mm on'
          ' contact' % (real0, int(load0) if load0 is not None else None,
                         real2))


def test_7_wrong_way_allowance_grows_with_descent_time(mod):
    # A Z home from the park height: ~150 mm at 10 mm/s while the zero
    # creeps the wrong way at 30k counts a second (bradawl after the X/Y
    # homing moves).  A fixed 120000 limit stops it after ~4 s; with
    # z_move_wrong_way_rate_counts 40000 the home reaches the bed.
    def run(rate, drift, real=150.):
        w = zl.World(real=real, drift=drift, noise=False)
        m, ph = build(mod, w)
        m._param_helper = zl.ProbeParams(10.)
        m._z_watch._wrong_way_rate = rate
        try:
            m.probing_move(zl.Gcmd(MCUTARE=0))
            return None, w
        except tg.CommandError as e:
            return str(e), w
    creep = lambda s: 30000. * s * -zl.PRESS
    err, w = run(0., creep)
    assert err is not None and WRONG in err, err
    assert w.real > 50., w.real
    err, w = run(40000., creep)
    w_deep = w.real
    # It reaches the bed, but deep: the creep moved the MCU trigger's zero
    # too, so it needs the creep's worth of extra load to fire (0.6 mm in
    # this 1M counts/mm world).  On the M1 this is the fast tap only; the
    # confirm taps that set Z0 re-tare after a 1 mm lift.  A drift
    # (high-pass) stage on the MCU would remove it.
    assert err is None and -0.8 < w.real < 0., (err, w.real)
    # A fast wrong-way change is still stopped: a 400k step 2 s in, when the
    # limit is this world's 146k delta + 80k of allowance
    step = lambda s: (400000. if s > 2. else 0.) * -zl.PRESS
    err, w = run(40000., step)
    assert err is not None and WRONG in err, err
    print('ok  7 30k/s wrong-way creep over a 150 mm home: stopped with a'
          ' fixed limit, reaches the bed with 40000/s (%.2f mm deep, the'
          ' creep moved the trigger zero too); a fast 400k step is still'
          ' stopped' % (-w_deep,))


def test_8_mcutare_zero_follows_the_descent(mod):
    # After a big shift the descent's own zero becomes the approximate zero,
    # so the next tap is still fresh (MCUTARE) and nothing is rejected.
    w = zl.World(real=10.)
    m, ph = build(mod, w)
    ms.first_tap(m, w)
    with zb.LogCapture() as cap:
        assert ms.tap(m, w, wait=1., shift=-900000) is None
        # note_baseline as run_tap calls it, with the tap's samples
        m.note_baseline([[w.t, 0., w.counts()] for _ in range(64)])
        assert abs(m._approx_tare - (zl.TARE_1 - 900000)) < 20000,             m._approx_tare
        assert ms.tap(m, w, wait=1.) is None
    assert m.paths == ['mcu', 'mcu'], m.paths
    assert not [x for lv, x in cap.lines if 'rejected implausible' in x]
    print('ok  8 MCUTARE: the descent zero becomes the approximate zero after'
          ' a 900k shift; no rejection, the next tap stays on MCUTARE')


def main():
    mod = tg.load_module(tg._paths.patched(
        'klippy/extras/load_cell_probe.py'))
    tests = [test_1_mcutare_after_a_big_xy_shift_is_not_aborted,
             test_2_old_reference_would_have_aborted,
             test_3_real_press_still_caught_under_mcutare,
             test_4_settle_goes_before_the_host_zero_after_travel,
             test_5_settle_param_and_mcutare_path,
             test_6_settle_bounds_creep_seen_by_the_trigger,
             test_7_wrong_way_allowance_grows_with_descent_time,
             test_8_mcutare_zero_follows_the_descent]
    failed = []
    for t in tests:
        try:
            t(mod)
        except AssertionError as e:
            failed.append(t.__name__)
            print('FAIL %s: %s' % (t.__name__, e))
    if failed:
        print('%d of %d settle/reference tests FAILED: %s'
              % (len(failed), len(tests), ', '.join(failed)))
        sys.exit(1)
    print('All %d settle/reference tests passed' % (len(tests),))


if __name__ == '__main__':
    main()
