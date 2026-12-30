#!/usr/bin/env python3
"""KAN-15203: a fan on a hot-plug mcu runs again after the mcu reconnects.

The M1 toolhead reboots at every swap and its fan pwm comes back at the start
value, 0. fan.py discarded a speed equal to the last one it had sent, so a
heatsink fan held at 100% stayed off while status said 1.0.
The real fan.py, temperature_fan.py, output_pin.GCodeRequestQueue and
mcu.MCU_pwm run here, against a toolhead that forgets its pwm.

    python3 test/temperature_fan/test_fan_reconnect.py
"""
import os
import sys
import unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
sys.path.insert(0, os.path.join(ROOT, 'klippy'))

import mcu as klippy_mcu  # noqa: E402
from extras import fan, temperature_fan  # noqa: E402

RECONNECTED = 'danger:non_critical_mcu_toolhead:reconnected'
FREQ = 1000000.
PWM_MAX = 255


class Reactor:
    now = 100.

    def monotonic(self):
        return self.now


class Command:
    def __init__(self, mcu, name):
        self.mcu, self.name = mcu, name

    def send(self, args, minclock=0, reqclock=0):
        self.mcu.receive(self.name, args[0], args[1], args[2], minclock)


class Mcu:
    """What MCU_pwm and Fan use of mcu.MCU, plus the board behind it."""
    def __init__(self, printer):
        self.printer = printer
        self.non_critical_disconnected = False
        self.config_cbs = []
        self.boot()

    def boot(self):
        self.oids = 0
        self.sent = []          # (oid, print_time, value)
        self.last_clock = {}

    # Host side
    def get_printer(self):
        return self.printer

    def register_config_callback(self, cb):
        self.config_cbs.append(cb)

    def create_oid(self):
        self.oids += 1
        return self.oids

    def alloc_command_queue(self):
        return None

    def request_move_queue_slot(self):
        pass

    def get_constant_float(self, name):
        return float(PWM_MAX)

    def seconds_to_clock(self, t):
        return int(t * FREQ)

    def print_time_to_clock(self, t):
        return int(t * FREQ)

    def estimated_print_time(self, eventtime):
        return eventtime

    def min_schedule_time(self):
        return .100

    def lookup_command(self, fmt, cq=None):
        return Command(self, fmt.split()[0])

    def add_config_cmd(self, cmd, is_init=False, on_restart=False):
        # Both kinds of reconnect leave the pwm at its start value
        parts = cmd.split()
        a = dict(p.split('=') for p in parts[1:])
        if parts[0] == 'queue_pwm_out':
            self.last_clock[int(a['oid'])] = int(a['clock'])
            self.values[int(a['oid'])] = int(a['value'])

    # Board side
    def receive(self, name, oid, clock, value, minclock):
        assert not self.non_critical_disconnected
        # serialqueue holds a message until minclock; the mcu shuts down
        # ("Timer too close") on a clock in the past
        now = max(int(self.printer.reactor.now * FREQ), minclock)
        assert clock > now, "Timer too close"
        assert clock > self.last_clock.get(oid, 0), "out of order"
        self.last_clock[oid] = clock
        self.values[oid] = value
        self.sent.append((name, oid, clock / FREQ, value))

    def connect(self):
        self.values = {}
        self.boot()
        for cb in self.config_cbs:
            cb()
        self.non_critical_disconnected = False

    def disconnect(self):
        self.non_critical_disconnected = True

    def reconnect(self):
        self.connect()
        for cb in self.printer.handlers.get(RECONNECTED, []):
            cb()


class HotplugMcu(Mcu):
    def get_non_critical_reconnect_event_name(self):
        return RECONNECTED


class MotionQueuing:
    def __init__(self):
        self.flush = []
        self.need_flush_time = 0.

    def register_flush_callback(self, cb):
        self.flush.append(cb)

    def note_mcu_movequeue_activity(self, t, is_step_gen=True):
        self.need_flush_time = max(self.need_flush_time, t)

    def run_flush(self):
        # As the flush timer: no further than the noted activity + .250
        for cb in self.flush:
            cb(self.need_flush_time + .250, 0.)


class Sensor:
    def setup_minmax(self, a, b):
        pass

    def setup_callback(self, cb):
        pass

    def get_report_time_delta(self):
        return .3


class Pins:
    def __init__(self, mcu):
        self.mcu = mcu
        self.pins = {}

    def setup_pin(self, pin_type, pin):
        cls = {'pwm': klippy_mcu.MCU_pwm,
               'digital_out': klippy_mcu.MCU_digital_out}[pin_type]
        self.pins[pin] = p = cls(self.mcu, {'pin': pin, 'invert': 0})
        return p


class Printer:
    config_error = command_error = Exception

    def __init__(self, mcu_class):
        self.reactor = Reactor()
        self.handlers = {}
        self.mcu = mcu_class(self)
        self.mq = MotionQueuing()
        self.pins = Pins(self.mcu)

    def get_reactor(self):
        return self.reactor

    def register_event_handler(self, name, cb):
        self.handlers.setdefault(name, []).append(cb)

    def load_object(self, config, name):
        return self.mq if name == 'motion_queuing' else self

    def lookup_object(self, name, default=None):
        return self.pins if name == 'pins' else self

    # heaters and gcode
    def setup_sensor(self, config):
        return Sensor()

    def register_sensor(self, config, obj):
        pass

    def register_mux_command(self, *args, **kw):
        pass


class Config:
    def __init__(self, printer, **values):
        self.printer = printer
        self.values = dict({
            'pin': 'fan_pin', 'hardware_pwm': True, 'cycle_time': .00001,
            'kick_start_time': 0., 'shutdown_speed': 1.}, **values)

    def get_printer(self):
        return self.printer

    def get_name(self):
        return 'temperature_fan toolhead_heatsink'

    def get(self, name, default=None, **kw):
        return self.values.get(name, default)

    getfloat = getint = getboolean = get

    def getchoice(self, name, choices, default=None):
        return choices[self.values[name]]

    def getlists(self, name, **kw):
        return self.values[name]


HEATSINK = dict(      # core/M1/core.cfg [temperature_fan toolhead_heatsink]
    min_temp=-50., max_temp=100., target_temp=65., min_speed=0.,
    max_speed=1., control='curve', cooling_hysteresis=1.,
    points=[(37.9, 0.), (38., .3), (45., .85), (50., 1.)])


class Base(unittest.TestCase):
    def make(self, mcu_class=HotplugMcu, **values):
        self.printer = Printer(mcu_class)
        self.mcu = self.printer.mcu
        f = fan.Fan(Config(self.printer, **values))
        self.mcu.connect()
        self.wait(1.)
        return f

    def wait(self, t):
        self.printer.reactor.now += t

    def swap(self, off_for=20.):
        self.mcu.disconnect()
        self.wait(off_for)
        self.mcu.reconnect()

    def duty(self, f):
        return self.mcu.values[f.mcu_fan._oid] / float(PWM_MAX)

    def speed(self, f):
        return f.get_status(0.)['speed']


class FanReconnect(Base):
    def test_same_speed_is_sent_again(self):
        f = self.make()
        f.set_speed(1.)
        self.assertEqual(self.duty(f), 1.)
        self.swap()
        self.assertEqual(self.duty(f), 1.)
        self.assertEqual(self.speed(f), 1.)

    def test_every_swap(self):
        f = self.make()
        f.set_speed(.6)
        for i in range(3):
            self.swap()
            self.assertAlmostEqual(self.duty(f), .6, places=2)

    def test_off_stays_off(self):
        f = self.make()
        self.swap()
        f.set_speed(1.)
        self.wait(1.)
        f.set_speed(0.)
        self.swap()
        self.assertEqual(self.mcu.sent, [])
        self.assertEqual(self.duty(f), 0.)
        self.assertEqual(self.speed(f), 0.)

    def test_quick_reconnect_is_after_the_start_value(self):
        # MCU_pwm schedules the start value .200 ahead when it is configured.
        # The fake board fails on a clock that is late or out of order.
        f = self.make()
        f.set_speed(1.)
        self.swap(off_for=0.)
        self.assertEqual(self.duty(f), 1.)

    def test_change_while_away(self):
        # Status keeps the last speed sent, then the new one goes out.
        for new in (.5, 0.):
            f = self.make()
            f.set_speed(1.)
            self.wait(1.)
            self.mcu.disconnect()
            f.set_speed(new)
            self.assertEqual(self.speed(f), 1.)
            self.wait(10.)
            self.mcu.reconnect()
            self.assertAlmostEqual(self.duty(f), new, places=2)
            self.assertEqual(self.speed(f), new)

    def test_requested_before_the_first_connect(self):
        # A printer that starts with no toolhead, plugged in later
        f = self.make()
        self.mcu.disconnect()
        f.set_speed(1.)
        self.assertEqual(self.speed(f), 0.)
        self.wait(10.)
        self.mcu.reconnect()
        self.assertEqual(self.duty(f), 1.)
        self.assertEqual(self.speed(f), 1.)

    def test_stale_queued_request_is_not_sent_in_the_past(self):
        # Due before the resend, right after it, or long ago; with no move
        # after it, the flush timer itself must still send it.
        for due in (-20., .2, .35):
            for kick in (0., 1.):
                f = self.make(kick_start_time=kick)
                f.set_speed(1.)
                self.mcu.disconnect()
                self.wait(20.)
                f.gcrq._queue_request(self.printer.reactor.now + due, .4)
                self.mcu.reconnect()
                self.assertEqual(self.duty(f), 1.)
                self.printer.mq.run_flush()
                self.assertAlmostEqual(self.duty(f), .4, places=2)
                self.assertEqual(f.gcrq.rqueue, [])

    def test_max_power_is_not_applied_twice(self):
        f = self.make(max_power=.5)
        f.set_speed(1.)
        self.swap()
        self.assertAlmostEqual(self.duty(f), .5, places=2)

    def test_kick_start_and_enable_pin(self):
        f = self.make(kick_start_time=.5, enable_pin='enable_pin')
        f.set_speed(.4)
        self.swap()
        sent = [(n, round(v / 255., 1) if n == 'queue_pwm_out' else v)
                for n, oid, t, v in self.mcu.sent]
        self.assertEqual(sent, [('queue_digital_out', 1),
                                ('queue_pwm_out', 1.),
                                ('queue_pwm_out', .4)])
        self.assertEqual(self.speed(f), .4)

    def test_mcu_without_reconnect_support(self):
        f = self.make(Mcu)
        f.set_speed(1.)
        self.assertNotIn(RECONNECTED, self.printer.handlers)
        self.assertEqual(self.duty(f), 1.)


class HeatsinkFanReconnect(Base):
    """The M1 heatsink fan, through temperature_fan's own suppression."""
    def make_tf(self):
        self.printer = Printer(HotplugMcu)
        self.mcu = self.printer.mcu
        tf = temperature_fan.TemperatureFan(Config(self.printer, **HEATSINK))
        self.mcu.connect()
        self.wait(1.)
        return tf

    def sample(self, tf, temp, seconds):
        for i in range(int(seconds / .3)):
            self.wait(.3)
            tf.temperature_callback(self.printer.reactor.now - .1, temp)

    def check_swap(self, before, after, floor):
        tf = self.make_tf()
        if floor:
            tf.set_min_speed(1.)
        self.sample(tf, before, 30.)
        self.swap()
        self.sample(tf, after, 30.)
        self.assertEqual(self.speed(tf), self.speed(tf.fan))
        self.assertAlmostEqual(self.duty(tf.fan), self.speed(tf), places=2)
        return self.duty(tf.fan)

    def test_print_floor(self):
        # _HEATSINK_FAN_PRINT ON=1 (Quince, 30 Dec: 61 C heatsink)
        self.assertEqual(self.check_swap(44., 43., True), 1.)

    def test_above_the_curve(self):
        self.assertEqual(self.check_swap(55., 54., False), 1.)

    def test_steady_warm(self):
        self.assertGreater(self.check_swap(44., 44., False), .7)

    def test_cold_toolhead_turns_it_off(self):
        self.assertEqual(self.check_swap(44., 25., False), 0.)

    def test_cold_stays_off(self):
        self.assertEqual(self.check_swap(25., 25., False), 0.)


if __name__ == '__main__':
    unittest.main()
