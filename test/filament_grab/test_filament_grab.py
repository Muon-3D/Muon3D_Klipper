"""FILAMENT_GRAB (klippy/extras/filament_grab.py), run without a printer.

The grab winds filament in as a homing move stopped by the load cell
probe's MCU trigger, confirms the press holds, then backs off.  This drives
the real FilamentGrab.grab and GrabSteppers with fakes for the extruder
homing section, the probing move and the trigger dispatch, and checks:

- a press that holds is "grabbed", with its contact distance, a back-off
  of back_off mm and the zero forgotten afterwards;
- a grab that runs its whole distance is "no_contact" and does not back off;
- a press that does not hold is zeroed again and the grab goes on, once;
  a second one that does not hold is "unconfirmed";
- the trigger stops only the extruder during the move (the Z steppers are
  taken out, the extruder put in), and the stepper lists are restored
  whatever way the grab ends, an error included.

    python3 test/filament_grab/test_filament_grab.py
"""
import os
import types

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, '..', '..', 'klippy', 'extras', 'filament_grab.py')


class CommandError(Exception):
    pass


def load_module():
    src = open(SRC).read()
    stub = types.SimpleNamespace(check_sensor_errors=lambda r, p: r)
    src = src.replace("from . import load_cell_probe", "")
    mod = types.ModuleType('filament_grab')
    mod.__dict__['load_cell_probe'] = stub
    exec(compile(src, SRC, 'exec'), mod.__dict__)
    return mod


fg = load_module()

MCU_TOOLHEAD = object()
MCU_MAIN = object()


class Stepper(object):
    def __init__(self, name, mcu):
        self.name, self.mcu = name, mcu

    def get_name(self):
        return self.name

    def get_mcu(self):
        return self.mcu

    def get_step_dist(self):
        return 0.0025


EXTRUDER = Stepper('extruder', MCU_TOOLHEAD)
Z = [Stepper('stepper_z', MCU_MAIN)]


class Trsync(object):
    def __init__(self, mcu, steppers):
        self.mcu, self._steppers = mcu, list(steppers)

    def get_mcu(self):
        return self.mcu


class Dispatch(object):
    def __init__(self):
        self._trsyncs = [Trsync(MCU_TOOLHEAD, []), Trsync(MCU_MAIN, Z)]

    def steppers(self):
        return [[s.get_name() for s in t._steppers] for t in self._trsyncs]


class Trigger(object):
    def __init__(self):
        self.dispatch = Dispatch()

    def get_dispatch(self):
        return self.dispatch

    def get_mcu(self):
        return MCU_TOOLHEAD


class Homing(object):
    """Fake [extruder_homing]: each homing move stops at the next contact
    in `contacts` (mm from the grab's start), or runs its full distance when
    the entry is None.  `error` raises on the first move."""

    def __init__(self, contacts, trigger, error=False):
        self.contacts = list(contacts)
        self.trigger = trigger
        self.error = error
        self.stepper = EXTRUDER
        self.commanded_pos = 100.
        self.start = 100.
        self.moves = []
        self.plain = []
        self.session_open = False
        self.during = []

    def _force_enable(self):
        return False

    def _restore_enable(self, did):
        pass

    def _begin_manual_session(self):
        self.session_open = True
        return 'old'

    def _end_manual_session(self, old):
        assert old == 'old'
        self.session_open = False

    def _did_stop_early(self, req, act):
        return act < req - self.stepper.get_step_dist()

    def _do_homing_move(self, distance, speed, accel, stop, mcu_endstop=None,
                        endstop_name=None):
        assert mcu_endstop is self.trigger and stop == 2
        self.during.append(self.trigger.dispatch.steppers())
        self.moves.append(distance)
        if self.error:
            raise CommandError("Trigger analog error: RAW_RANGE")
        contact = self.contacts.pop(0) if self.contacts else None
        if contact is None:
            self.commanded_pos += distance
        else:
            self.commanded_pos = self.start + contact
        return self.commanded_pos

    def plain_move(self, distance, speed, accel):
        self.plain.append(distance)
        self.commanded_pos += distance


class ProbingMove(object):
    def __init__(self):
        self.armed = []
        self.forgot = 0

    def arm_for_grab(self, counts):
        self.armed.append(counts)
        return 0

    def forget_zero(self):
        self.forgot += 1


class Printer(object):
    command_error = CommandError


def make(contacts, presses, error=False):
    trigger = Trigger()
    g = fg.FilamentGrab.__new__(fg.FilamentGrab)
    g.printer = Printer()
    g.confirm_time = 0.15
    g.confirm_counts = 300000
    g.back_off = 1.5
    g.back_off_speed = 10.
    g.retries = 1
    g.trigger = trigger
    g.homing = Homing(contacts, trigger, error)
    g.probing_move = ProbingMove()
    g.status = g._new_status()
    presses = list(presses)
    g._press = lambda tare, wait: presses.pop(0)
    return g


def grab(g):
    return g.grab(75., 30., 200., 500000, lambda msg: None)


def test_grabbed():
    # press at contact, held after confirm_time, after the back-off
    g = make([14.2], [1200000, 1150000, 40000])
    st = grab(g)
    assert st['result'] == 'grabbed' and st['grabbed'], st
    assert abs(st['contact_mm'] - 14.2) < 1e-9, st
    assert st['held_counts'] == 1150000 and st['after_counts'] == 40000, st
    assert g.homing.plain == [-1.5], g.homing.plain
    assert g.probing_move.armed == [500000], g.probing_move.armed
    assert g.probing_move.forgot == 1
    assert not g.homing.session_open
    assert g.status is st
    print("ok  a press that holds is grabbed at 14.2 mm, then backs off 1.5")


def test_no_contact():
    g = make([None], [])
    st = grab(g)
    assert st['result'] == 'no_contact' and not st['grabbed'], st
    assert abs(st['moved_mm'] - 75.) < 1e-9 and st['contact_mm'] == -1., st
    assert g.homing.plain == [], "no back-off without contact"
    print("ok  75 mm with no contact is no_contact, no back-off")


def test_first_load_long_path():
    # an empty hot end: the filament runs 60 mm before it meets the end
    g = make([60.0], [1300000, 1250000, 20000])
    st = grab(g)
    assert st['result'] == 'grabbed' and abs(st['contact_mm'] - 60.) < 1e-9
    print("ok  contact at 60 mm (first load of an empty hot end) is grabbed")


def test_retry_then_grabbed():
    # a knock trips the trigger at 5 mm and lets go; the real ram at 14 mm
    g = make([5.0, 14.0], [600000, 50000, 1300000, 1250000, 30000])
    st = grab(g)
    assert st['result'] == 'grabbed' and st['attempts'] == 2, st
    assert abs(st['contact_mm'] - 14.) < 1e-9, st
    # the second move only covers what is left of the 75 mm
    assert abs(g.homing.moves[1] - 70.) < 1e-9, g.homing.moves
    assert g.probing_move.armed == [500000, 500000]
    print("ok  a press that lets go is zeroed again and the grab goes on")


def test_unconfirmed():
    g = make([5.0, 6.0], [600000, 50000, 600000, 80000])
    st = grab(g)
    assert st['result'] == 'unconfirmed' and st['attempts'] == 2, st
    assert g.homing.plain == []
    print("ok  two presses that do not hold are unconfirmed")


def test_trigger_stops_only_the_extruder():
    g = make([14.0], [1200000, 1200000, 0])
    before = g.trigger.dispatch.steppers()
    grab(g)
    assert g.homing.during == [[['extruder'], []]], g.homing.during
    assert g.trigger.dispatch.steppers() == before == [[], ['stepper_z']]
    print("ok  during the grab the trigger stops the extruder, not Z")


def test_restored_on_error():
    g = make([14.0], [], error=True)
    before = g.trigger.dispatch.steppers()
    try:
        grab(g)
    except CommandError:
        pass
    else:
        raise AssertionError("the error was swallowed")
    assert g.status['result'] == 'error', g.status
    assert 'RAW_RANGE' in g.status['message']
    assert g.trigger.dispatch.steppers() == before
    assert not g.homing.session_open and g.probing_move.forgot == 1
    print("ok  an error leaves the trigger, the session and the zero restored")


def main():
    tests = [test_grabbed, test_no_contact, test_first_load_long_path,
             test_retry_then_grabbed, test_unconfirmed,
             test_trigger_stops_only_the_extruder, test_restored_on_error]
    for t in tests:
        t()
    print("All %d filament grab tests passed" % len(tests))


if __name__ == '__main__':
    main()
