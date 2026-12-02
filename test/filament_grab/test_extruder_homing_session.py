"""extruder_homing's manual session runs a plain step generator.

The extruder's step generator (kin_extruder.c) reads a move as start +
distance and ignores axes_r.  extruder_homing queues a reverse move as
axes_r -1 with positive velocities, so the extruder's generator ran it
forward, and its pressure advance smoothing blended the session's position
resets into the motion.  On bradawl (2026-12-02) a retract went forward, a
back-off did not move, and a 10 mm retract at 10 mm/s shut the toolhead MCU
down ("Timer too close").  With SMOOTH_TIME=0 a -2 mm move ran +402 steps.

The session now swaps in a cartesian generator and, at the end, gives the
extruder's generator back at the new position with a trapq_set_position
marker.  This drives the real _begin_manual_session / _end_manual_session
with fakes and checks exactly that.

    python3 test/filament_grab/test_extruder_homing_session.py
"""
import os
import types

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, '..', '..', 'klippy', 'extras', 'extruder_homing.py')

CALLS = []


class Lib(object):
    def cartesian_stepper_alloc(self, axis):
        return ('cartesian', axis)

    def free(self, obj):
        pass

    def trapq_set_position(self, tq, print_time, x, y, z):
        CALLS.append(('trapq_set_position', tq, print_time, x))


class Main(object):
    def gc(self, obj, free):
        return obj


def load():
    src = open(SRC).read()
    src = src.replace("import chelper\n", "")
    src = src.replace("from . import force_move\n", "")
    src = src.replace("from . import homing as homing_mod\n", "")
    mod = types.ModuleType('extruder_homing')
    mod.__dict__['chelper'] = types.SimpleNamespace(
        get_ffi=lambda: (Main(), Lib()))
    mod.__dict__['force_move'] = None
    mod.__dict__['homing_mod'] = None
    exec(compile(src, SRC, 'exec'), mod.__dict__)
    return mod


eh_mod = load()


class Stepper(object):
    def __init__(self):
        self.sk = 'extruder_sk'
        self.trapq = 'extruder_trapq'
        self.pos = None

    def set_stepper_kinematics(self, sk):
        CALLS.append(('set_sk', sk))
        old, self.sk = self.sk, sk
        return old

    def set_trapq(self, tq):
        CALLS.append(('set_trapq', self.sk, tq))
        old, self.trapq = self.trapq, tq
        return old

    def set_position(self, coord):
        CALLS.append(('set_position', self.sk, coord[0]))
        self.pos = coord[0]

    def get_mcu(self):
        return types.SimpleNamespace(is_fileoutput=lambda: False)


class Toolhead(object):
    def wait_moves(self):
        CALLS.append(('wait_moves',))

    def flush_step_generation(self):
        CALLS.append(('flush',))

    def get_last_move_time(self):
        return 12.5

    def get_extruder(self):
        return None


class MotionQueuing(object):
    def wipe_trapq(self, tq):
        CALLS.append(('wipe', tq))

    def check_step_generation_scan_windows(self):
        CALLS.append(('scan_windows',))


class Printer(object):
    def __init__(self):
        self.toolhead = Toolhead()

    def lookup_object(self, name, default=None):
        if name == 'toolhead':
            return self.toolhead
        return default


def make():
    eh = eh_mod.ExtruderHoming.__new__(eh_mod.ExtruderHoming)
    eh.printer = Printer()
    eh.motion_queuing = MotionQueuing()
    eh.trapq = 'session_trapq'
    eh.stepper = Stepper()
    eh.printer_extruder = types.SimpleNamespace(last_position=40.)
    eh._session_sk = ('cartesian', b'x')
    eh._saved_sk = None
    eh.commanded_pos = 0.
    return eh


def test_session_uses_cartesian_and_restores():
    del CALLS[:]
    eh = make()
    old = eh._begin_manual_session()
    assert old == 'extruder_trapq', old
    assert eh.stepper.sk == ('cartesian', b'x'), eh.stepper.sk
    assert eh.stepper.trapq == 'session_trapq'
    # the session generator starts at the extruder's position
    assert ('set_position', ('cartesian', b'x'), 40.) in CALLS, CALLS
    # a grab and a back-off move the session to 43.5
    eh.commanded_pos = 43.5
    del CALLS[:]
    eh._end_manual_session(old)
    assert eh.stepper.sk == 'extruder_sk', eh.stepper.sk
    assert eh.stepper.trapq == 'extruder_trapq', eh.stepper.trapq
    assert eh._saved_sk is None
    order = [c[0] for c in CALLS]
    # steps flushed before the swap; marker, then the extruder sk's position
    assert order.index('flush') < order.index('set_sk'), order
    assert ('trapq_set_position', 'extruder_trapq', 12.5, 43.5) in CALLS
    assert order.index('trapq_set_position') < order.index('set_position')
    assert ('set_position', 'extruder_sk', 43.5) in CALLS, CALLS
    assert eh.printer_extruder.last_position == 43.5
    print("ok  the session runs a cartesian generator and hands the extruder"
          " back at the new position with a trapq marker")


def test_end_without_begin_is_harmless():
    del CALLS[:]
    eh = make()
    eh._end_manual_session('extruder_trapq')
    assert eh.stepper.sk == 'extruder_sk'
    assert not any(c[0] == 'set_sk' for c in CALLS), CALLS
    print("ok  ending a session that never swapped changes no generator")


def main():
    tests = [test_session_uses_cartesian_and_restores,
             test_end_without_begin_is_harmless]
    for t in tests:
        t()
    print("All %d extruder_homing session tests passed" % len(tests))


if __name__ == '__main__':
    main()
