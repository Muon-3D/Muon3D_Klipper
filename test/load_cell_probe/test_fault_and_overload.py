"""A broken load cell latches a fault; an overload stop is retried once.

bradawl, 2026-12-01 (Harry): a load cell reading out of range most likely
means a damaged cell, so the printer should say so and point at support.
Two cases are kept apart:

1. LOAD CELL FAULT.  A zero taken at rest within fault_rail_fraction of
   the ADC's full scale is a reading no load can make (the hot end lifts
   off its preload seat long before).  It latches: every probe is refused
   with "load_cell_fault" and "contact Muon3D support" until
   LOAD_CELL_FAULT_RESET.  m1_machine lists the code and refuses a print.

2. OVERLOAD STOP.  The MCU's raw range ("Trigger analog error: RAW_RANGE")
   ends a probe whose load went past the calibrated lift-off load: a crash,
   a probe too fast, or now and then a touch on a soft preload spring.  It
   is retried once after a lift and a fresh host tare; a second one in a
   row is an error ("load_cell_overload"), not latched.

Also here: the tap record LOAD_CELL_HOME_Z's nozzle check reads, and the
filter update that a command's filter parameters now reach the MCU by.

    python3 test/load_cell_probe/test_fault_and_overload.py
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import test_tare_guard as tg  # noqa: E402

FULL = 0x7fffff
RAW = "Error during homing probe: Trigger analog error: RAW_RANGE"
EARLY = "Probe triggered prior to movement"


class Gcode(object):
    def __init__(self):
        self.info = []

    def respond_info(self, msg):
        self.info.append(msg)


class Printer(object):
    command_error = tg.CommandError

    def __init__(self):
        self.gcode = Gcode()

    def lookup_object(self, name, *default):
        if name == 'gcode':
            return self.gcode
        raise KeyError(name)

    def is_shutdown(self):
        return False


class Sensor(object):
    def get_range(self):
        return -0x800000, FULL


class LoadCell(object):
    def get_sensor(self):
        return Sensor()


def bare(mod):
    m = mod.LoadCellProbingMove.__new__(mod.LoadCellProbingMove)
    m._printer = Printer()
    m._load_cell = LoadCell()
    m._tap_zs = []
    return m


def scripted(m, outcomes):
    """_probing_move_once raises or returns the outcomes in turn and
    records each call's host_tare; _lift_for_retry records each lift."""
    calls, lifts = [], []
    seq = list(outcomes)

    def once(gcmd, host_tare=False):
        calls.append(host_tare)
        o = seq.pop(0)
        if isinstance(o, Exception):
            raise o
        return o
    m._probing_move_once = once
    m._lift_for_retry = lambda lift=None: lifts.append(lift)
    return calls, lifts


def test_rail_latches_a_fault(mod):
    m = bare(mod)
    # a normal zero, and one at 97% of full scale, are not faults
    m._check_rail(-1750000)
    m._check_rail(int(0.97 * FULL))
    assert m.get_fault() is None
    for counts in (-0x800000 + 10, FULL - 10):
        m.clear_fault()
        try:
            m._check_rail(counts)
        except tg.CommandError as e:
            text = str(e)
        else:
            raise AssertionError('a zero at the rail was accepted')
        assert 'load_cell_fault' in text and 'support' in text, text
        assert m.get_fault() is not None
    print('ok  a zero at the ADC rail latches load_cell_fault')


def test_a_latched_fault_refuses_every_probe(mod):
    m = bare(mod)
    m._fault_reason = 'the load cell reads -8388600 counts at rest'
    try:
        m._probing_move_once(None)
    except tg.CommandError as e:
        assert 'load_cell_fault' in str(e), e
    else:
        raise AssertionError('a probe ran with the fault latched')
    m.clear_fault()
    assert m.get_fault() is None
    m._check_fault()   # no longer raises
    print('ok  a latched fault refuses probes until it is cleared')


def test_the_rail_check_runs_before_the_zero_is_used(mod):
    # _apply_tare checks the rail before the headroom check, so a broken
    # cell reads as a fault, not as "the nozzle is already under load"
    src = open(tg._paths.patched('klippy/extras/load_cell_probe.py')).read()
    body = src[src.index('    def _apply_tare('):]
    assert body.index('self._check_rail(') < body.index(
        'check_tare_headroom(')
    print('ok  the rail is checked before the headroom')


def test_one_overload_stop_is_retried(mod):
    m = bare(mod)
    m._raw_range_retries = 1
    m._raw_range_lift = 1.0
    calls, lifts = scripted(m, [tg.CommandError(RAW), ('epos', 'coll')])
    assert m.probing_move(None) == ('epos', 'coll')
    assert calls == [False, True], calls   # the retry takes a host tare
    assert lifts == [1.0], lifts
    assert m._raw_range_trips == 1
    assert m.get_fault() is None
    assert any('safe range' in i for i in m._printer.gcode.info)
    print('ok  one overload stop: lift 1 mm, re-tare, probe again')


def test_a_second_overload_stop_is_an_error_not_a_fault(mod):
    m = bare(mod)
    m._raw_range_retries = 1
    calls, lifts = scripted(m, [tg.CommandError(RAW), tg.CommandError(RAW)])
    try:
        m.probing_move(None)
    except tg.CommandError as e:
        text = str(e)
    else:
        raise AssertionError('two overload stops passed')
    assert 'load_cell_overload' in text and 'support' in text, text
    assert 'RAW_RANGE' in text   # the MCU's own words kept for the log
    assert m._raw_range_trips == 2
    assert m.get_fault() is None   # not latched
    print('ok  a second overload stop in a row is an error, not latched')


def test_no_retries_configured_is_an_error_at_once(mod):
    m = bare(mod)
    m._raw_range_retries = 0
    calls, lifts = scripted(m, [tg.CommandError(RAW)])
    try:
        m.probing_move(None)
    except tg.CommandError as e:
        assert 'load_cell_overload' in str(e)
    else:
        raise AssertionError('raw range passed with no retries')
    assert lifts == []
    print('ok  raw_range_retries 0: the first stop is the error')


def test_early_trigger_retry_unchanged(mod):
    m = bare(mod)
    m._early_trigger_retries = 2
    m._raw_range_retries = 1
    calls, lifts = scripted(m, [tg.CommandError(EARLY), ('epos', 'coll')])
    assert m.probing_move(None) == ('epos', 'coll')
    assert calls == [False, True]
    assert lifts == [None]   # the early-trigger lift
    assert m._early_triggers == 1 and m._raw_range_trips == 0
    print('ok  an early trigger is still retried as before')


def test_other_errors_are_raised_unchanged(mod):
    m = bare(mod)
    m._early_trigger_retries = 2
    m._raw_range_retries = 1
    err = tg.CommandError("No trigger on probe after full movement")
    calls, lifts = scripted(m, [err])
    try:
        m.probing_move(None)
    except tg.CommandError as e:
        assert e is err
    else:
        raise AssertionError('No trigger passed')
    assert calls == [False] and lifts == []
    print('ok  other probe errors are raised as they are')


def test_tap_record(mod):
    m = bare(mod)
    assert m.get_tap_count() == 0 and m.get_taps_since(0) == []
    for i in range(25):
        m._note_tap(0.001 * i)
    assert m.get_tap_count() == 25
    assert m.get_taps_since(22) == [0.022, 0.023, 0.024]
    assert len(m.get_taps_since(0)) == 20   # bounded
    print('ok  the tap record numbers every tap and keeps the last 20')


class SosFilter(object):
    def __init__(self):
        self.designs = []

    def set_filter_design(self, design):
        self.designs.append(design)


def test_a_commands_filter_reaches_the_mcu(mod):
    # Upstream's update_from_command designed the ACTIVE filter again, so a
    # command's filter parameters never reached the MCU.
    mod.trigger_analog.DigitalFilter = (
        lambda sps, err, drift, dd, buzz, bd, notches, q: ('design', buzz))
    cfg = mod.ContinuousTareFilter(sps=1938., drift=1.0, drift_delay=2)
    cmd = mod.ContinuousTareFilter(sps=1938., drift=1.0, drift_delay=2,
                                   buzz=100., buzz_delay=2)
    h = mod.ContinuousTareFilterHelper.__new__(
        mod.ContinuousTareFilterHelper)
    h._sos_filter = SosFilter()
    h._active_design = cfg

    class Gcmd(object):
        error = tg.CommandError
    gcmd = Gcmd()
    h._build_filter = lambda g=None: cmd if g is gcmd else cfg
    h.update_from_command(gcmd)
    assert h._sos_filter.designs == [('design', 100.)], h._sos_filter.designs
    assert h._active_design is cmd
    h.update_from_command(gcmd)   # same filter: nothing sent
    assert len(h._sos_filter.designs) == 1
    h.update_from_command(None)   # a plain tap: back to the config's
    assert h._sos_filter.designs[-1] == ('design', None)
    assert h._active_design is cfg
    print("ok  a command's filter parameters reach the MCU, then revert")


def main():
    mod = tg.load_module(tg._paths.patched(
        'klippy/extras/load_cell_probe.py'))
    tests = [test_rail_latches_a_fault,
             test_a_latched_fault_refuses_every_probe,
             test_the_rail_check_runs_before_the_zero_is_used,
             test_one_overload_stop_is_retried,
             test_a_second_overload_stop_is_an_error_not_a_fault,
             test_no_retries_configured_is_an_error_at_once,
             test_early_trigger_retry_unchanged,
             test_other_errors_are_raised_unchanged,
             test_tap_record,
             test_a_commands_filter_reaches_the_mcu]
    failed = []
    for t in tests:
        try:
            t(mod)
        except AssertionError as e:
            failed.append(t.__name__)
            print('FAIL %s: %s' % (t.__name__, e))
    if failed:
        print('%d of %d fault/overload tests FAILED: %s'
              % (len(failed), len(tests), ', '.join(failed)))
        sys.exit(1)
    print('All %d fault/overload tests passed' % (len(tests),))


if __name__ == '__main__':
    main()
