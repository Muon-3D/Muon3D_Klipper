#!/usr/bin/env python3
# Offline tests for the neopixel resend (klippy/extras/neopixel.py).
#
#   python3 scripts/test_neopixel_resend.py      (or: pytest <this file>)
#
# The mcu clocks a frame out to the strip and reports success=0 when an
# interrupt stretched a bit; the LEDs before that bit have taken the new
# colour, the rest keep the old one. The host used to try 8 times and then
# leave it until the colours next changed. These tests drive the real
# PrinterNeoPixel and LEDHelper against a fake mcu and reactor: no
# hardware, Linux only (klippy's imports).
import contextlib
import logging
import os
import sys
import unittest
import unittest.mock

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), 'klippy'))

from extras import neopixel  # noqa: E402


class CommandError(Exception):
    pass


class FakeReactor:
    NOW = 0.
    NEVER = 9999999999999999.

    def __init__(self):
        self.now = 0.
        self.timers = []
        self.callbacks = []

    def monotonic(self):
        return self.now

    def mutex(self):
        return contextlib.nullcontext()

    def register_timer(self, callback, waketime=NEVER):
        timer = [callback, waketime]
        self.timers.append(timer)
        return timer

    def update_timer(self, timer, waketime):
        timer[1] = waketime

    def register_callback(self, callback):
        self.callbacks.append(callback)

    def run_callbacks(self):
        while self.callbacks:
            self.callbacks.pop(0)(self.now)

    def advance(self, seconds):
        end = self.now + seconds
        while True:
            self.run_callbacks()
            due = [t for t in self.timers if t[1] <= end]
            if not due:
                break
            timer = min(due, key=lambda t: t[1])
            self.now = max(self.now, timer[1])
            timer[1] = timer[0](self.now)
        self.now = end
        self.run_callbacks()


class FakeCommand:
    def __init__(self, mcu, name):
        self.mcu = mcu
        self.name = name

    def send(self, data, minclock=0, reqclock=0):
        return self.mcu.handle(self.name, data)


class FakeMcu:
    """Holds the frame buffer as the firmware does, and the strip, which
    takes the buffer only up to the first stretched bit."""

    def __init__(self, data_size):
        self.buffer = bytearray(data_size)
        self.strip = bytearray(data_size)
        # Each neopixel_send pops the next result: None for success, or
        # the byte the transmission gave up at. Empty: success.
        self.results = []
        self.sends = 0
        self.raise_error = False

    def create_oid(self):
        return 0

    def register_config_callback(self, callback):
        self.config_callback = callback

    def add_config_cmd(self, cmd):
        pass

    def alloc_command_queue(self):
        return None

    def lookup_command(self, msgformat, cq=None):
        return FakeCommand(self, 'update')

    def lookup_query_command(self, msgformat, respformat, oid=None,
                             cq=None):
        return FakeCommand(self, 'send')

    def seconds_to_clock(self, seconds):
        return int(seconds * 1000000)

    def print_time_to_clock(self, print_time):
        return int(print_time * 1000000)

    def handle(self, name, data):
        if name == 'update':
            oid, pos, payload = data
            self.buffer[pos:pos + len(payload)] = payload
            return None
        if self.raise_error:
            raise CommandError("mcu shutdown")
        self.sends += 1
        stop = self.results.pop(0) if self.results else None
        if stop is None:
            self.strip[:] = self.buffer
            return {'success': 1}
        self.strip[:stop] = self.buffer[:stop]
        return {'success': 0}


class FakePins:
    def __init__(self, mcu):
        self.mcu = mcu

    def lookup_pin(self, name):
        return {'chip': self.mcu, 'pin': name}


class FakeGcode:
    def register_mux_command(self, *args, **kwargs):
        pass


class FakePrinter:
    command_error = CommandError

    def __init__(self, reactor, mcu):
        self.reactor = reactor
        self.objects = {'pins': FakePins(mcu), 'gcode': FakeGcode()}
        self.handlers = {}

    def get_reactor(self):
        return self.reactor

    def get_start_args(self):
        return {}

    def lookup_object(self, name, default=None):
        return self.objects.get(name, default)

    def register_event_handler(self, event, callback):
        self.handlers.setdefault(event, []).append(callback)

    def send_event(self, event):
        for callback in self.handlers.get(event, []):
            callback()


class FakeConfig:
    def __init__(self, printer, options):
        self.printer = printer
        self.options = options

    def get_printer(self):
        return self.printer

    def get_name(self):
        return 'neopixel Left'

    def get(self, option, default=None):
        return self.options.get(option, default)

    def getint(self, option, default=None, minval=None, maxval=None):
        return int(self.options.get(option, default))

    def getfloat(self, option, default=None, minval=None, maxval=None,
                 above=None, below=None):
        return float(self.options.get(option, default))

    def getlist(self, option, default=None):
        return self.options.get(option, default)

    def getboolean(self, option, default=None):
        return bool(self.options.get(option, default))


LEDS = 40


class NeopixelResend(unittest.TestCase):
    def setUp(self):
        self.reactor = FakeReactor()
        self.mcu = FakeMcu(LEDS * 3)
        self.printer = FakePrinter(self.reactor, self.mcu)
        with contextlib.ExitStack() as stack:
            # output_pin.lookup_template_eval wants a real printer.
            stack.enter_context(unittest.mock.patch(
                'extras.output_pin.lookup_template_eval',
                lambda config: None))
            self.np = neopixel.PrinterNeoPixel(FakeConfig(self.printer, {
                'pin': 'gpio4', 'chain_count': LEDS,
                'color_order': ['GRB'], 'initial_RED': 0.,
                'initial_GREEN': 0., 'initial_BLUE': 0.,
                'initial_WHITE': 0., 'output_gamma': 1.}))
        self.mcu.config_callback()
        self.printer.send_event('klippy:connect')
        self.assertEqual(self.mcu.strip, bytearray(LEDS * 3))
        logging.disable(logging.CRITICAL)
        self.addCleanup(logging.disable, logging.NOTSET)

    def show(self, color):
        """A static colour, as an effect's last frame or SET_LED is."""
        helper = self.np.led_helper
        helper._set_color(None, color)
        helper._check_transmit()
        self.reactor.run_callbacks()

    def red(self):
        return bytearray([0, 255, 0] * LEDS)

    def test_a_frame_that_goes_is_not_sent_again(self):
        self.show((1., 0., 0., 0.))
        self.assertEqual(self.mcu.strip, self.red())
        sends = self.mcu.sends
        self.reactor.advance(5.)
        self.assertEqual(self.mcu.sends, sends)

    def test_a_part_written_frame_is_sent_again(self):
        # Every one of the 8 tries stops a third of the way along.
        self.mcu.results = [LEDS] * 8
        self.show((1., 0., 0., 0.))
        self.assertNotEqual(self.mcu.strip, self.red())
        self.assertEqual(self.mcu.strip[:LEDS], self.red()[:LEDS])
        self.assertTrue(self.np.resend_pending)
        self.reactor.advance(1.)
        self.assertEqual(self.mcu.strip, self.red())
        self.assertFalse(self.np.resend_pending)

    def test_it_keeps_trying_while_the_mcu_is_busy(self):
        # Homing: three rounds of 8 fail before one goes.
        self.mcu.results = [LEDS] * (8 * 4)
        self.show((1., 0., 0., 0.))
        self.reactor.advance(neopixel.RESEND_DELAY * 3 + .01)
        self.assertNotEqual(self.mcu.strip, self.red())
        self.reactor.advance(neopixel.RESEND_DELAY)
        self.assertEqual(self.mcu.strip, self.red())
        sends = self.mcu.sends
        self.reactor.advance(5.)
        self.assertEqual(self.mcu.sends, sends)

    def test_a_newer_frame_that_goes_ends_the_resend(self):
        self.mcu.results = [LEDS] * 8
        self.show((1., 0., 0., 0.))
        self.show((0., 1., 0., 0.))
        self.assertFalse(self.np.resend_pending)
        sends = self.mcu.sends
        self.reactor.advance(1.)
        self.assertEqual(self.mcu.sends, sends)
        self.assertEqual(self.mcu.strip, bytearray([255, 0, 0] * LEDS))

    def test_an_mcu_error_ends_the_resend_without_raising(self):
        self.mcu.results = [LEDS] * 8
        self.show((1., 0., 0., 0.))
        self.mcu.raise_error = True
        self.reactor.advance(1.)
        sends = self.mcu.sends
        self.reactor.advance(5.)
        self.assertEqual(self.mcu.sends, sends)


if __name__ == '__main__':
    unittest.main()
