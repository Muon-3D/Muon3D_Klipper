#!/usr/bin/env python3
"""Cancel, or heaters off, while RESUME is waiting for a reheat (KAN-13158).

RESUME holds the gcode mutex while MACHINE_HEAT_WAIT waits for the bed and
then the hot end, so a CANCEL_PRINT or TURN_OFF_HEATERS sent meanwhile is
queued behind it.  These tests drive klippy's real reactor, gcode dispatcher,
gcode_macro, virtual_sdcard, pause_resume and TURN_OFF_HEATERS, the real M1
RESUME and CANCEL_PRINT macros from core/M1/macros/print.cfg, and the real
m1_machine heat wait.  The heaters are stubs that reach temperature when the
test says so.

    python3 -m pytest test/print_cancel/test_cancel_during_resume.py
"""
import os
import select
import shutil
import sys
import time
import types
import unittest

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

if sys.platform == 'win32':
    # klippy's util needs pty/fcntl, and Windows cannot select on the
    # reactor's pipe.  Nothing here registers a file or async callback.
    _util = types.ModuleType('util')
    _util.set_nonblock = lambda fd: None
    sys.modules.setdefault('util', _util)
    select.select = lambda r, w, x, timeout=None: (
        time.sleep(timeout or 0.), ([], [], []))[1]

from test_cancel_during_print_start import (  # noqa: E402
    Harness, M1_PRINT_CFG, read_macro_section)
from extras import heaters, m1_machine  # noqa: E402

BED_TARGET, HOTEND_TARGET = 60., 210.
# Seconds after RESUME that the stub heaters reach temperature
SLOW_HEAT = 3.

READY = {'column': 'locked', 'bed_power': 'ready', 'plate': 'present',
         'toolhead': 'connected', 'hotend': 'ntc', 'filament': 'present',
         'fan_fault': False}

RESUME_MACROS = ('RESUME', '_RESUME_RESTORE_BED', '_RESUME_RESTORE_HOTEND',
                 '_RESUME_UNRETRACT', '_RESUME_RESTORE_FAN')


class Heater:
    def __init__(self):
        self.temp, self.target = 25., 0.

    def get_temp(self, eventtime):
        return self.temp, self.target

    def set_temp(self, target):
        self.target = target

    def get_status(self, eventtime):
        return {'temperature': self.temp, 'target': self.target,
                'can_extrude': self.temp >= 160.}


class Status:
    def __init__(self, **status):
        self.status = status

    def get_status(self, eventtime):
        return self.status


class ResumeHarness(Harness):
    """A paused print on an M1 whose heaters went off during the pause."""

    def __init__(self):
        macros = {name: read_macro_section(M1_PRINT_CFG,
                                           'gcode_macro ' + name)
                  for name in RESUME_MACROS}
        Harness.__init__(self, macros)

    def _register_test_commands(self):
        Harness._register_test_commands(self)
        p, g = self.printer, self.gcode
        self.bed, self.hotend = Heater(), Heater()
        ph = object.__new__(heaters.PrinterHeaters)
        ph.printer = p
        ph.heaters = {'heater_bed': self.bed, 'extruder': self.hotend}
        p.objects['heaters'] = ph
        p.objects['heater_bed'] = self.bed
        p.objects['extruder'] = self.hotend
        p.objects['m1_machine'] = Status(
            job_targets={'bed': BED_TARGET}, saved_fan=0.)
        p.objects['gcode_macro PAUSE'] = Status(
            saved_hotend_target=HOTEND_TARGET, extrude=1.)
        # Only what MACHINE_HEAT_WAIT reads
        m1 = object.__new__(m1_machine.M1Machine)
        m1.printer, m1.gcode, m1.reactor = p, g, self.reactor
        m1.heaters, m1.batch, m1.heat_timeout = ph, False, 900.
        m1.conditions = lambda eventtime: dict(READY)
        g.register_command('MACHINE_HEAT_WAIT', m1.cmd_MACHINE_HEAT_WAIT)
        g.register_command('TURN_OFF_HEATERS', ph.cmd_TURN_OFF_HEATERS)
        g.register_command('M140', lambda gcmd: self.bed.set_temp(
            gcmd.get_float('S')))
        g.register_command('M104', lambda gcmd: self.hotend.set_temp(
            gcmd.get_float('S')))
        g.register_command('RESTORE_GCODE_STATE',
                           lambda gcmd: self.log.append('move_back'))
        for name in ('SAVE_GCODE_STATE', 'MACHINE_REQUIRE', 'MACHINE_RESUMED',
                     '_HOTEND_FAN_GUARD', 'LED_PRINTING', 'M106', 'M107',
                     'G91'):
            g.register_command(name, lambda gcmd: None)

    def _cmd_PRINT_END(self, gcmd):
        # The real one turns the heaters off
        Harness._cmd_PRINT_END(self, gcmd)
        self.gcode.run_script_from_command('TURN_OFF_HEATERS')

    def resume_then(self, request=None, delay=0.3, heat_after=SLOW_HEAT):
        """Pause a print, send RESUME, then `delay` seconds later `request`
        ('cancel' or 'heaters_off') from its own greenlet, as a webhook
        arrives.  Raises RuntimeError if the harness itself goes wrong."""
        with open(os.path.join(self.sddir, 't.gcode'), 'w') as f:
            f.write('STEP NAME=a\nPAUSE\nSTEP NAME=after_resume\n')
        self.request_took = None
        self.at_return = None
        resume_done = []
        failures = []

        def send_resume(eventtime):
            try:
                self.webhooks.endpoints['pause_resume/resume'](None)
            except self.gcode.error:
                # A resume that is stopped may report it this way
                pass
            finally:
                resume_done.append(True)

        def send_request(eventtime):
            sent = self.reactor.monotonic()
            if request == 'cancel':
                self.webhooks.endpoints['pause_resume/cancel'](None)
            else:
                self.gcode.run_client_script('TURN_OFF_HEATERS', 'webhooks')
            self.at_return = (self.bed.target, self.hotend.target)
            self.request_took = self.reactor.monotonic() - sent

        def heated(eventtime):
            self.bed.temp, self.hotend.temp = BED_TARGET, HOTEND_TARGET

        def wait_for(condition, what):
            deadline = self.reactor.monotonic() + 15.
            while not condition():
                if self.reactor.monotonic() > deadline:
                    raise RuntimeError('timed out waiting for ' + what)
                self.reactor.pause(self.reactor.monotonic() + 0.02)

        def main(eventtime):
            try:
                self.gcode.run_script('SDCARD_PRINT_FILE FILENAME=t.gcode')
                wait_for(lambda: self.pause_resume.is_paused
                         and self.vsd.work_timer is None, 'the pause')
                start = self.reactor.monotonic()
                self.reactor.register_callback(send_resume)
                self.reactor.register_callback(heated, start + heat_after)
                if request is not None:
                    self.reactor.register_callback(send_request,
                                                   start + delay)
                wait_for(lambda: resume_done and self.vsd.work_timer is None
                         and (request is None
                              or self.request_took is not None), 'the end')
            except Exception as e:
                failures.append(repr(e))
            finally:
                self.reactor.end()

        self.reactor.register_callback(main)
        self.reactor.run()
        self.reactor.finalize()
        shutil.rmtree(self.sddir, ignore_errors=True)
        if failures or self.printer.shutdown_msgs:
            raise RuntimeError(failures + self.printer.shutdown_msgs)


class CancelDuringResumeHeat(unittest.TestCase):
    def test_a_resume_nobody_stops_reheats_and_moves_back(self):
        h = ResumeHarness()
        h.resume_then(heat_after=0.5)
        self.assertEqual(h.errors(), [])
        self.assertEqual(h.log, ['step:a', 'G1', 'move_back',
                                 'step:after_resume'])
        self.assertEqual((h.bed.target, h.hotend.target),
                         (BED_TARGET, HOTEND_TARGET))
        self.assertEqual(h.print_stats.state, 'complete')

    @pytest.mark.xfail(strict=True, raises=AssertionError,
                       reason="KAN-13158")
    def test_cancel_ends_the_heat_wait(self):
        h = ResumeHarness()
        h.resume_then('cancel')
        self.assertLess(h.request_took, 1.5)
        self.assertNotIn('move_back', h.log)
        self.assertEqual(h.at_return, (0., 0.))
        self.assertEqual(h.print_stats.state, 'cancelled')

    @pytest.mark.xfail(strict=True, raises=AssertionError,
                       reason="KAN-13158")
    def test_heaters_off_ends_the_heat_wait(self):
        h = ResumeHarness()
        h.resume_then('heaters_off')
        self.assertLess(h.request_took, 1.5)
        self.assertNotIn('move_back', h.log)
        self.assertEqual(h.at_return, (0., 0.))

    @pytest.mark.xfail(strict=True, raises=AssertionError,
                       reason="KAN-13158")
    def test_cancel_as_the_heat_wait_ends_does_not_move_back(self):
        # The heaters arrive before the wait next looks: it returns normally
        h = ResumeHarness()
        h.resume_then('cancel', heat_after=0.5)
        self.assertNotIn('G1', h.log)
        self.assertNotIn('move_back', h.log)
        self.assertEqual(h.print_stats.state, 'cancelled')


if __name__ == '__main__':
    unittest.main(verbosity=2)
