"""The unlock button's first press after a reattach runs (KAN-9622).

The umbilical comes off with the unlock button held, so the toolhead MCU
goes away mid-press and its release is never seen. DebounceButton then kept
"pressed" as its state, and the first press after the reconnect was
swallowed as no change: only the second press retracted. MCU_buttons now
makes its debounced buttons forget their state on a non-critical
disconnect or reconnect.

Also checks force_move.manual_move's drip lead, which the unlock retract
uses to start 100 ms after the press rather than 250 ms.

    python3 test/buttons/test_unlock_first_press.py
"""
import os
import sys

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..')
sys.path.insert(0, os.path.join(ROOT, 'klippy'))

from extras import buttons, force_move  # noqa: E402


def check(cond, what):
    if not cond:
        raise AssertionError(what)
    print("ok  " + what)


class FakeReactor:
    def __init__(self):
        self.callbacks = []
    def register_callback(self, cb, waketime):
        self.callbacks.append((waketime, cb))
    def run(self):
        while self.callbacks:
            self.callbacks.sort(key=lambda c: c[0])
            waketime, cb = self.callbacks.pop(0)
            # A real reactor runs a callback at or after its waketime.
            cb(waketime + 0.001)


class FakeMCU:
    is_non_critical = True
    def register_config_callback(self, cb):
        pass
    def get_non_critical_disconnect_event_name(self):
        return 'toolhead:disconnect'
    def get_non_critical_reconnect_event_name(self):
        return 'toolhead:reconnect'


class FakePrinter:
    def __init__(self):
        self.reactor = FakeReactor()
        self.handlers = {}
    def get_reactor(self):
        return self.reactor
    def register_event_handler(self, event, cb):
        self.handlers.setdefault(event, []).append(cb)
    def send_event(self, event):
        for cb in self.handlers.get(event, []):
            cb()


class FakeConfig:
    def __init__(self, printer):
        self.printer = printer
    def get_printer(self):
        return self.printer
    def getfloat(self, name, default=None, minval=None):
        return 0.015


def rig():
    printer = FakePrinter()
    actions = []
    debounce = buttons.DebounceButton(
        FakeConfig(printer), lambda t, s: actions.append(s))
    mcu_buttons = buttons.MCU_buttons(printer, FakeMCU())
    mcu_buttons.setup_buttons([], debounce.button_handler, debounce.forget)
    return printer, debounce, actions


def edge(printer, debounce, t, state):
    debounce.button_handler(t, state)
    printer.reactor.run()


def test_first_press_after_reattach_runs():
    printer, debounce, actions = rig()
    edge(printer, debounce, 1.0, 1)
    check(actions == [1], "a press runs the press action")
    # The umbilical comes off with the button held: no release arrives.
    printer.send_event('toolhead:disconnect')
    printer.send_event('toolhead:reconnect')
    edge(printer, debounce, 5.0, 1)
    check(actions == [1, 1],
          "the first press after the reattach runs the press action")
    edge(printer, debounce, 5.2, 0)
    check(actions == [1, 1, 0], "and its release runs the release action")


def test_without_the_reset_the_press_was_swallowed():
    printer = FakePrinter()
    actions = []
    debounce = buttons.DebounceButton(
        FakeConfig(printer), lambda t, s: actions.append(s))
    edge(printer, debounce, 1.0, 1)
    edge(printer, debounce, 5.0, 1)
    check(actions == [1], "the old behaviour: a held state swallows the"
          " next press (what the reset fixes)")


def test_pending_debounce_after_forget_does_nothing():
    printer, debounce, actions = rig()
    debounce.button_handler(1.0, 1)
    printer.send_event('toolhead:disconnect')
    printer.reactor.run()
    check(actions == [], "a debounce still pending at the disconnect does"
          " not fire")


class FakeToolhead:
    def __init__(self):
        self.calls = []
    def flush_step_generation(self):
        pass
    def get_last_move_time(self):
        self.calls.append('last')
        return 10.25
    def get_drip_start_time(self):
        self.calls.append('drip')
        return 10.10
    def dwell(self, t):
        self.calls.append('dwell')
    def drip_dwell(self, t):
        self.calls.append('drip_dwell')


class FakeStepper:
    def set_stepper_kinematics(self, sk):
        return None
    def set_trapq(self, tq):
        return None
    def set_position(self, pos):
        pass


class FakeMotionQueuing:
    def note_mcu_movequeue_activity(self, t):
        pass
    def wipe_trapq(self, tq):
        pass


def force_move_rig(toolhead):
    fm = object.__new__(force_move.ForceMove)
    fm.printer = type('P', (), {
        'send_event': lambda self, *a: None,
        'lookup_object': lambda self, name: toolhead})()
    fm.stepper_kinematics = fm.trapq = None
    fm.trapq_append = lambda *a: None
    fm.motion_queuing = FakeMotionQueuing()
    return fm


def test_manual_move_drip_lead():
    th = FakeToolhead()
    start = force_move_rig(th).manual_move(FakeStepper(), -16., 100., 3000.,
                                           drip=True)
    check(th.calls == ['drip', 'drip_dwell'],
          "drip=True starts with the drip lead and dwells with it")
    check(start == 10.10, "returns the move's start time")
    th = FakeToolhead()
    force_move_rig(th).manual_move(FakeStepper(), -16., 100., 3000.)
    check(th.calls == ['last', 'dwell'], "the default is unchanged")


class FakeEnableLine:
    def __init__(self):
        self.enabled = False
        self.times = []
    def is_motor_enabled(self):
        return self.enabled
    def motor_enable(self, t):
        self.enabled = True
        self.times.append(t)


def test_enable_takes_the_drip_lead_for_a_disabled_motor():
    from extras import stepper_enable
    th = FakeToolhead()
    se = object.__new__(stepper_enable.PrinterStepperEnable)
    se.printer = type('P', (), {'lookup_object':
                                lambda self, name: th})()
    line = FakeEnableLine()
    se.enable_lines = {'extruder': line}
    fm = force_move_rig(th)
    fm.printer = type('P', (), {
        'lookup_object': lambda self, name:
            se if name == 'stepper_enable' else th})()
    stepper = type('S', (), {'get_name': lambda self: 'extruder'})()
    check(fm._force_enable(stepper, drip=True), "a disabled motor enables")
    check(line.times == [10.10] and th.calls == ['drip', 'drip_dwell'],
          "the enable and its settle take the drip lead (KAN-9622 review)")
    th.calls[:] = []
    line.enabled = False
    fm._force_enable(stepper)
    check(th.calls == ['last', 'dwell'], "the default is unchanged")


if __name__ == '__main__':
    for name, fn in sorted(globals().items()):
        if name.startswith('test_') and callable(fn):
            fn()
    print("OK")
