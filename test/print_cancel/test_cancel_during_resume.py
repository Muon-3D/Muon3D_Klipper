#!/usr/bin/env python3
"""Cancel, or heaters off, while RESUME is reheating (KAN-13158).

RESUME holds the gcode mutex while it waits for the bed and then the hot end,
so a CANCEL_PRINT or TURN_OFF_HEATERS sent meanwhile is queued behind it.
pause_resume counts such a request as it arrives, and the resume gives way
before it heats or moves.  These tests drive klippy's real reactor, gcode
dispatcher, gcode_macro, virtual_sdcard, pause_resume and TURN_OFF_HEATERS,
the real M1 macros read from core/M1, and the real m1_machine heat wait.  The
heaters are stubs that reach temperature when the test says so.

    python3 test/print_cancel/test_cancel_during_resume.py
"""
import os
import select
import shutil
import sys
import time
import types
import unittest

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
from extras import heaters, m1_machine, pause_resume  # noqa: E402

MACROS_DIR = os.path.dirname(M1_PRINT_CFG)
BED_TARGET, HOTEND_TARGET = 60., 210.
# Seconds after RESUME that the stub heaters reach temperature, and by which
# a stopped resume must have given way (the wait looks once a second)
SLOW_HEAT = 3.
GIVES_WAY = 1.5

READY = {'column': 'locked', 'bed_power': 'ready', 'plate': 'present',
         'toolhead': 'connected', 'hotend': 'ntc', 'filament': 'present',
         'fan_fault': False}

MACROS = (
    ('print.cfg', ('RESUME', '_RESUME_RESTORE_BED', '_RESUME_RESTORE_HOTEND',
                   '_RESUME_UNRETRACT', '_RESUME_RESTORE_FAN')),
    ('bed.cfg', ('_BED_RESUME_NOW',)),
    ('filament.cfg', ('_CANCEL_M600',)),
    ('homing.cfg', ('CANCEL_AND_CLOSE',)),
)

# What a resume that reheats both heaters sends after the waits
MOVE_BACK = ('RESTORE_GCODE_STATE NAME=PAUSE_STATE MOVE=1'
             ' MOVE_SPEED=50.0000')
NORMAL_RESUME = [
    '_HOTEND_FAN_GUARD WHAT=Resume', 'MACHINE_REQUIRE ACTION=resume WAIT=3', 'LED_PRINTING',
    'M140 S60.0', 'M104 S210.0',
    'G91', 'G1 E1.0 F2100', 'M107', 'MACHINE_RESUMED', MOVE_BACK,
    'STEP NAME=after_resume']


class Heater:
    def __init__(self):
        self.temp, self.target = 25., 0.
        # From then on it is at whatever target it has
        self.arrives_at = None

    def get_temp(self, eventtime):
        if self.target and self.arrives_at is not None \
                and eventtime >= self.arrives_at:
            self.temp = self.target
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
        macros = {name: read_macro_section(os.path.join(MACROS_DIR, cfg),
                                           'gcode_macro ' + name)
                  for cfg, names in MACROS for name in names}
        macros['_WRAPPER'] = {'gcode': 'RESUME\nSTEP NAME=wrapper_after'}
        # Commands as they ran, and per command what to do while it runs
        self.sent = []
        self.during = {}
        self.conditions = dict(READY)
        self.resume_error = None
        Harness.__init__(self, macros)

    def _stub(self, name, action=None):
        def cmd(gcmd):
            self.sent.append(gcmd.get_commandline())
            if action is not None:
                action(gcmd)
            hook = self.during.pop(name, None)
            if hook is not None:
                hook()
        self.gcode.register_command(name, cmd)

    def _register_test_commands(self):
        Harness._register_test_commands(self)
        p, g = self.printer, self.gcode
        self.bed, self.hotend = Heater(), Heater()
        ph = object.__new__(heaters.PrinterHeaters)
        ph.printer = p
        ph.heaters = {'heater_bed': self.bed, 'extruder': self.hotend}
        ph.available_heaters = sorted(ph.heaters)
        ph.available_sensors, ph.available_monitors = [], []
        p.objects['heaters'] = ph
        p.objects['heater_bed'] = self.bed
        p.objects['extruder'] = self.hotend
        p.objects['gcode_macro PAUSE'] = Status(
            saved_hotend_target=HOTEND_TARGET, extrude=1.)
        # The real class, with only what MACHINE_HEAT_WAIT and the paused
        # bed's time limit read
        m1 = object.__new__(m1_machine.M1Machine)
        m1.printer, m1.gcode, m1.reactor = p, g, self.reactor
        m1.heaters, m1.batch, m1.heat_timeout = ph, False, 900.
        m1.conditions = lambda eventtime: dict(self.conditions)
        m1.job_targets, m1.saved_fan = {'bed': BED_TARGET}, 0.
        m1.pause_reason, m1.paused_at, m1.bed_off_done = None, None, False
        m1.pause_bed_off_time, m1.cooling = 1800., None
        m1.get_status = lambda eventtime: {
            'job_targets': m1.job_targets, 'saved_fan': m1.saved_fan}
        p.objects['m1_machine'] = m1
        # How long the print has been paused when RESUME is sent
        self.paused_for = 0.
        p.objects['toolhead'].register_lookahead_callback = lambda cb: cb(0.)
        g.register_command('MACHINE_HEAT_WAIT', m1.cmd_MACHINE_HEAT_WAIT)
        self.m1 = m1
        g.register_command('TURN_OFF_HEATERS', ph.cmd_TURN_OFF_HEATERS)
        self._stub('M140', lambda gcmd: self.bed.set_temp(
            gcmd.get_float('S', 0.)))
        self._stub('M104', lambda gcmd: self.hotend.set_temp(
            gcmd.get_float('S', 0.)))
        g.register_command(
            'SET_HEATER_TEMPERATURE', lambda gcmd:
            ph.heaters[gcmd.get('HEATER')].set_temp(
                gcmd.get_float('TARGET', 0.)))
        g.register_command('G1', None)
        for name in ('LED_INFO', 'LED_WARNING'):
            p.objects['gcode_macro ' + name] = Status()
            self._stub(name)
        for name in ('G1', 'G90', 'G91', 'M106', 'M107', 'MACHINE_REQUIRE',
                     '_HOTEND_FAN_GUARD', 'LED_PRINTING',
                     'RESPOND', 'RESTORE_GCODE_STATE', 'SAVE_GCODE_STATE'):
            self._stub(name)
        self._stub('MACHINE_RESUMED', lambda gcmd: m1._clear_pause())

    def _cmd_STEP(self, gcmd):
        Harness._cmd_STEP(self, gcmd)
        self.sent.append(gcmd.get_commandline())

    def _cmd_PRINT_END(self, gcmd):
        # The real one turns the heaters off
        Harness._cmd_PRINT_END(self, gcmd)
        self.gcode.run_script_from_command('TURN_OFF_HEATERS')

    def time_limit_passes(self):
        # The paused bed's time limit, as m1_machine's timer runs it
        self.m1._paused_tick(self.reactor.monotonic() + 1800.)

    # The ways a request arrives
    def cancel(self):
        self.webhooks.endpoints['pause_resume/cancel'](None)

    def script(self, text):
        return lambda: self.gcode.run_client_script(text, 'webhooks')

    def serial(self, line):
        def send():
            with self.gcode.get_mutex():
                self.gcode._process_commands([line], origin='pty')
        return send

    def run_print_start(self, request, delay=0.3, heat_after=SLOW_HEAT,
                        wait_args=''):
        """Print a file whose start heats bed then hot end, as PRINT_START
        does, and send `request` `delay` seconds into it."""
        self._add_macro('_START', {'abortable': 'True', 'gcode': '\n'.join([
            'M140 S60',
            'MACHINE_HEAT_WAIT HEATER=heater_bed MINIMUM=59' + wait_args,
            'M104 S210',
            'MACHINE_HEAT_WAIT HEATER=extruder MINIMUM=209',
            'STEP NAME=started'])})
        self.gcode._build_status_commands()
        with open(os.path.join(self.sddir, 't.gcode'), 'w') as f:
            f.write('_START\n')
        self.took, failures = [], []

        def send(eventtime):
            sent = self.reactor.monotonic()
            try:
                request()
            except Exception as e:
                failures.append(repr(e))
            self.took.append(self.reactor.monotonic() - sent)

        def main(eventtime):
            try:
                self.gcode.run_script('SDCARD_PRINT_FILE FILENAME=t.gcode')
                start = self.reactor.monotonic()
                self.bed.arrives_at = self.hotend.arrives_at = \
                    start + heat_after
                self.reactor.register_callback(send, start + delay)
                while self.vsd.work_timer is not None or not self.took:
                    if self.reactor.monotonic() > start + 15.:
                        raise RuntimeError('timed out')
                    self.reactor.pause(self.reactor.monotonic() + 0.02)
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

    def run_resume(self, request=None, delay=0.3, heat_after=SLOW_HEAT,
                   resume=None, again=False):
        """Pause a print, resume it, and `delay` seconds later send `request`
        from its own greenlet.  again: once all that has ended, resume once
        more.  Raises RuntimeError if the harness itself goes wrong."""
        with open(os.path.join(self.sddir, 't.gcode'), 'w') as f:
            f.write('STEP NAME=a\nPAUSE\nSTEP NAME=after_resume\n')
        if resume is None:
            def resume():
                self.webhooks.endpoints['pause_resume/resume'](None)
        requests = request if isinstance(request, list) else (
            [] if request is None else [request])
        self.took, self.at_return = [], []
        resumes_done = []
        failures = []

        def send_resume(eventtime):
            try:
                resume()
            except self.gcode.error as e:
                self.resume_error = str(e)
            finally:
                resumes_done.append(True)

        def send(req):
            def cb(eventtime):
                sent = self.reactor.monotonic()
                try:
                    req()
                except Exception as e:
                    failures.append(repr(e))
                self.at_return.append((self.bed.target, self.hotend.target))
                self.took.append(self.reactor.monotonic() - sent)
            return cb

        def heaters_arrive(at):
            self.bed.arrives_at = self.hotend.arrives_at = at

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
                self.m1.paused_at = start - self.paused_for
                self.m1._paused_tick(start)
                del self.sent[:]
                self.reactor.register_callback(send_resume)
                heaters_arrive(start + heat_after)
                for req in requests:
                    self.reactor.register_callback(send(req), start + delay)
                wait_for(lambda: resumes_done and self.vsd.work_timer is None
                         and len(self.took) == len(requests), 'the end')
                if again:
                    del self.sent[:]
                    self.first_error, self.resume_error = \
                        self.resume_error, None
                    start = self.reactor.monotonic()
                    self.reactor.register_callback(send_resume)
                    self.bed.temp = self.hotend.temp = 25.
                    heaters_arrive(start + 0.5)
                    wait_for(lambda: len(resumes_done) == 2
                             and self.vsd.work_timer is None, 'the resume')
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


class ResumeCase(unittest.TestCase):
    def assert_gave_way(self, h, move_back=False):
        self.assertNotIn(MOVE_BACK, h.sent)
        self.assertNotIn('STEP NAME=after_resume', h.sent)
        self.assertNotIn('MACHINE_RESUMED', h.sent)
        self.assertIn('Resume stopped', h.resume_error)
        self.assertEqual(h.hotend.target, 0.)
        self.assertEqual(h.pause_resume.stop_requests, [])

    def assert_cancelled(self, h):
        self.assert_gave_way(h)
        self.assertLess(max(h.took), GIVES_WAY)
        self.assertNotIn('G1 E1.0 F2100', h.sent)
        self.assertEqual((h.bed.target, h.hotend.target), (0., 0.))
        self.assertEqual(h.print_stats.state, 'cancelled')
        self.assertEqual(h.log.count('PRINT_END'), 1)

    def assert_left_paused(self, h):
        self.assert_gave_way(h)
        self.assertNotIn('G1 E1.0 F2100', h.sent)
        self.assertEqual((h.bed.target, h.hotend.target), (0., 0.))
        self.assertTrue(h.pause_resume.is_paused)
        self.assertEqual(h.print_stats.state, 'paused')


class CancelDuringResume(ResumeCase):
    def test_a_resume_nobody_stops_sends_what_it_always_did(self):
        h = ResumeHarness()
        h.run_resume(heat_after=0.5)
        self.assertEqual(h.sent, NORMAL_RESUME)
        self.assertIsNone(h.resume_error)
        self.assertEqual(h.errors(), [])
        self.assertEqual((h.bed.target, h.hotend.target),
                         (BED_TARGET, HOTEND_TARGET))
        self.assertEqual(h.print_stats.state, 'complete')

    def test_cancel_ends_the_heat_wait(self):
        h = ResumeHarness()
        h.run_resume(h.cancel)
        self.assert_cancelled(h)

    def test_cancel_in_the_last_moment_of_the_wait(self):
        # The heaters arrive before the wait next looks
        h = ResumeHarness()
        h.run_resume(h.cancel, heat_after=0.5)
        self.assert_cancelled(h)

    def test_cancel_pressed_twice(self):
        h = ResumeHarness()
        h.run_resume([h.cancel, h.cancel])
        self.assert_cancelled(h)

    def test_cancel_print_from_a_script(self):
        h = ResumeHarness()
        h.run_resume(h.script('n4 cancel_print*71'))
        self.assert_cancelled(h)

    def test_cancel_and_close_from_a_prompt_button(self):
        h = ResumeHarness()
        h.run_resume(h.script('CANCEL_AND_CLOSE'))
        self.assert_cancelled(h)
        self.assertIn('RESPOND TYPE=command MSG="action:prompt_end"', h.sent)

    def test_hot_end_wait_with_the_bed_already_hot(self):
        h = ResumeHarness()
        h.bed.temp = h.bed.target = BED_TARGET
        h.run_resume(h.cancel)
        # No bed reheat: the first M140 is the stopped resume putting the
        # hot bed back, after the hot end was switched on
        self.assertLess(h.sent.index('M104 S210.0'),
                        h.sent.index('M140 S60.0'))
        self.assert_cancelled(h)

    def test_heaters_off_ends_the_heat_wait(self):
        h = ResumeHarness()
        h.run_resume(h.script('TURN_OFF_HEATERS'))
        self.assertLess(h.took[0], GIVES_WAY)
        self.assertEqual(h.at_return, [(0., 0.)])
        self.assert_left_paused(h)

    def test_a_resume_after_a_stopped_one_runs_whole(self):
        h = ResumeHarness()
        h.run_resume(h.script('TURN_OFF_HEATERS'), again=True)
        self.assertIsNone(h.resume_error)
        self.assertEqual(h.sent, NORMAL_RESUME)
        self.assertEqual(h.print_stats.state, 'complete')


class EveryRoute(ResumeCase):
    """Holes 1 to 4 of the first design under trial."""

    def test_hot_end_off_during_the_bed_wait_is_not_undone(self):
        for line in ('M104 S0', 'M109',
                     'SET_HEATER_TEMPERATURE HEATER=extruder TARGET=0'):
            h = ResumeHarness()
            h.run_resume(h.script(line))
            self.assertNotIn('M104 S210.0', h.sent, line)
            self.assert_left_paused(h)

    def test_bed_off_stops_the_resume(self):
        h = ResumeHarness()
        h.run_resume(h.script('m140 s0 ; off'))
        self.assert_left_paused(h)

    def test_heaters_off_as_the_bed_arrives_is_not_undone(self):
        h = ResumeHarness()
        h.run_resume(h.script('TURN_OFF_HEATERS'), heat_after=0.5)
        self.assertNotIn('M104 S210.0', h.sent)
        self.assert_left_paused(h)

    def test_heaters_off_during_the_resume_gate(self):
        h = ResumeHarness()
        h.during['MACHINE_REQUIRE'] = lambda: h.reactor.pause(
            h.reactor.monotonic() + 1.)
        h.run_resume(h.script('TURN_OFF_HEATERS'))
        self.assertNotIn('M140 S60.0', h.sent)
        self.assertNotIn('LED_PRINTING', h.sent)
        self.assert_left_paused(h)

    def test_resume_called_by_another_macro(self):
        for macro in ('_BED_RESUME_NOW', '_CANCEL_M600', '_WRAPPER'):
            h = ResumeHarness()
            h.run_resume(h.cancel, resume=h.script(macro))
            self.assert_cancelled(h)
            self.assertNotIn('STEP NAME=wrapper_after', h.sent)
            h = ResumeHarness()
            h.run_resume(h.script('TURN_OFF_HEATERS'), resume=h.script(macro))
            self.assert_left_paused(h)

    def test_resume_sent_over_serial(self):
        h = ResumeHarness()
        h.run_resume(h.cancel, resume=h.serial('RESUME'))
        self.assertIn('!! ' + pause_resume.RESUME_STOPPED_MSG, h.output)
        self.assertNotIn(MOVE_BACK, h.sent)
        self.assertEqual(h.print_stats.state, 'cancelled')


class BedAfterAStoppedResume(ResumeCase):
    def stopped_in_the_hot_end_wait(self, request, paused_for, bed_on,
                                    again=False, meanwhile=None):
        h = ResumeHarness()
        h.paused_for = paused_for
        if bed_on:
            h.bed.temp = h.bed.target = BED_TARGET

        def during_the_hot_end_wait():
            h.hotend.arrives_at = None
            if meanwhile is not None:
                meanwhile(h)
            h.reactor.register_callback(lambda e: h.script(request)())
            h.reactor.pause(h.reactor.monotonic() + 0.1)
        h.during['M104'] = during_the_hot_end_wait
        h.run_resume(heat_after=0.5, again=again)
        return h

    def test_short_pause_keeps_the_bed_until_the_time_limit(self):
        for line in ('M104 S0', 'M109 S0',
                     'SET_HEATER_TEMPERATURE HEATER=extruder TARGET=0'):
            h = self.stopped_in_the_hot_end_wait(line, 60., bed_on=True)
            self.assertIn('Resume stopped', h.resume_error, line)
            self.assertEqual((h.bed.target, h.hotend.target),
                             (BED_TARGET, 0.), line)
            self.assertFalse(h.m1.bed_off_done)
            # Not before its time, then off
            h.m1._paused_tick(h.m1.paused_at + 1799.)
            self.assertEqual(h.bed.target, BED_TARGET)
            h.m1._paused_tick(h.m1.paused_at + 1800.)
            self.assertEqual(h.bed.target, 0.)

    def test_long_pause_leaves_the_bed_off(self):
        # The time limit turned it off; this resume turned it on again
        h = self.stopped_in_the_hot_end_wait('M104 S0', 2000., bed_on=True)
        self.assertIn('M140 S60.0', h.sent)
        self.assert_left_paused(h)

    def test_time_limit_passing_during_the_resume_leaves_the_bed_off(self):
        h = self.stopped_in_the_hot_end_wait(
            'M104 S0', 60., bed_on=True,
            meanwhile=lambda h: h.time_limit_passes())
        self.assert_left_paused(h)

    def test_a_bed_that_was_off_stays_off(self):
        h = self.stopped_in_the_hot_end_wait('M104 S0', 60., bed_on=False)
        self.assert_left_paused(h)

    def test_heaters_off_leaves_everything_off(self):
        for line in ('TURN_OFF_HEATERS', 'M140 S0'):
            h = self.stopped_in_the_hot_end_wait(line, 60., bed_on=True)
            self.assert_left_paused(h)
            h.time_limit_passes()
            self.assertEqual((h.bed.target, h.hotend.target), (0., 0.))

    def test_a_later_resume_reheats_and_prints(self):
        for paused_for, bed_on in ((60., True), (2000., False)):
            h = self.stopped_in_the_hot_end_wait(
                'M104 S0', paused_for, bed_on, again=True)
            self.assertIn('Resume stopped', h.first_error)
            self.assertIsNone(h.resume_error)
            self.assertIn('M104 S210.0', h.sent)
            self.assertIn(MOVE_BACK, h.sent)
            self.assertEqual((h.bed.target, h.hotend.target),
                             (BED_TARGET, HOTEND_TARGET))
            self.assertEqual(h.print_stats.state, 'complete')


class AfterTheWaits(ResumeCase):
    def _stop_while(self, command):
        h = ResumeHarness()
        arrived = []

        def arrive():
            h.reactor.register_callback(
                lambda e: h.script('TURN_OFF_HEATERS')())
            h.reactor.pause(h.reactor.monotonic() + 0.1)
            arrived.append(True)
        h.during[command] = arrive
        h.run_resume(heat_after=0.5)
        self.assertEqual(arrived, [True])
        return h

    def test_stop_during_the_un_retract_leaves_absolute_mode(self):
        h = self._stop_while('G1')
        self.assert_gave_way(h)
        self.assertNotIn('M107', h.sent)
        self.assertLess(h.sent.index('G91'), h.sent.index('G90'))

    def test_stop_during_the_fan_restore(self):
        self.assert_gave_way(self._stop_while('M107'))

    def test_stop_just_before_the_move_back(self):
        # Past the last check in the macro: cmd_RESUME looks once more
        h = self._stop_while('MACHINE_RESUMED')
        self.assertNotIn(MOVE_BACK, h.sent)
        self.assertNotIn('STEP NAME=after_resume', h.sent)
        self.assertTrue(h.pause_resume.is_paused)


class PutRight(ResumeCase):
    def test_part_fan_goes_off_again_once_it_was_restored(self):
        for command in ('M106', 'MACHINE_RESUMED'):
            h = ResumeHarness()
            h.m1.saved_fan = 0.8
            h.during[command] = lambda h=h: (h.reactor.register_callback(
                lambda e: h.script('TURN_OFF_HEATERS')()),
                h.reactor.pause(h.reactor.monotonic() + 0.1))
            h.run_resume(heat_after=0.5)
            self.assertIn('Resume stopped', h.resume_error)
            self.assertNotIn(MOVE_BACK, h.sent)
            self.assertLess(h.sent.index('M106 S204'), h.sent.index('M107'))

    def test_part_fan_is_left_alone_before_it_is_restored(self):
        h = ResumeHarness()
        h.run_resume(h.script('TURN_OFF_HEATERS'))
        self.assertNotIn('M107', h.sent)

    def test_leds_go_back_to_the_paused_state(self):
        for reason, led in ((None, 'LED_INFO'), ('user', 'LED_INFO'),
                            ('fan_fault', 'LED_WARNING')):
            h = ResumeHarness()
            h.m1.pause_reason = reason
            h.run_resume(h.script('TURN_OFF_HEATERS'))
            self.assertEqual(h.sent[-1], led, reason)
            self.assertIn('LED_PRINTING', h.sent)


class Unchanged(ResumeCase):
    def test_plate_off_during_a_resume(self):
        h = ResumeHarness()

        def plate_off():
            h.conditions['plate'] = 'absent'
        h.run_resume(plate_off)
        self.assertIn('Stopped waiting for heater_bed', h.resume_error)
        self.assertEqual(h.sent, NORMAL_RESUME[:4])
        self.assertEqual(h.bed.target, BED_TARGET)

    def test_a_script_that_heats_does_not_stop_a_resume(self):
        h = ResumeHarness()
        h.run_resume(h.script('M104 S0\nM104 S200'), heat_after=0.5)
        self.assertIsNone(h.resume_error)
        self.assertIn(MOVE_BACK, h.sent)

    def test_nothing_is_stopped_unless_paused(self):
        h = ResumeHarness()
        with h.pause_resume.stop_wanted():
            h.pause_resume.is_paused = True
            # The request's own script is not stopped
            h.pause_resume.check_resume_stop()
            h.pause_resume.is_paused = False
        h.pause_resume.check_resume_stop()

    def test_a_script_that_fails_is_no_longer_counted(self):
        h = ResumeHarness()
        h.gcode.register_command(
            'CANCEL_AND_CLOSE', None)
        h.gcode.register_command(
            'CANCEL_AND_CLOSE', lambda gcmd: (_ for _ in ()).throw(
                gcmd.error('boom')))
        with self.assertRaises(h.gcode.error):
            h.gcode.run_script_from_command('CANCEL_AND_CLOSE')
        with self.assertRaises(h.gcode.error):
            with h.pause_resume.stop_wanted():
                h.gcode.run_script_from_command('CANCEL_AND_CLOSE')
        self.assertEqual(h.pause_resume.stop_requests, [])


class HeatersOffDuringPrintStart(unittest.TestCase):
    def assert_start_ended(self, h):
        self.assertLess(h.took[0], GIVES_WAY)
        self.assertNotIn('STEP NAME=started', h.sent)
        self.assertEqual((h.bed.target, h.hotend.target), (0., 0.))
        self.assertEqual(h.print_stats.state, 'error')
        self.assertIn('!! ' + pause_resume.START_STOPPED_MSG, h.output)
        self.assertEqual(h.pause_resume.stop_requests, [])

    def test_heaters_off_ends_the_print_start(self):
        for line in ('TURN_OFF_HEATERS', 'M104 S0', 'M140 S0'):
            h = ResumeHarness()
            h.run_print_start(h.script(line))
            self.assert_start_ended(h)
            self.assertNotIn('M104 S210', h.sent, line)

    def test_heaters_off_as_the_bed_arrives(self):
        h = ResumeHarness()
        h.run_print_start(h.script('M104 S0'), heat_after=0.5)
        self.assert_start_ended(h)
        self.assertNotIn('M104 S210', h.sent)

    def test_heaters_off_while_waiting_for_the_plate(self):
        h = ResumeHarness()
        h.conditions['plate'] = 'absent'
        h.m1._z_known = lambda eventtime: True
        h.m1._run_led = lambda name: None
        h.m1.settle_time, h.m1.gate_timeout, h.m1.poll_time = 0., 0., 0.1
        h.run_print_start(h.script('TURN_OFF_HEATERS'),
                          wait_args=' REHOME=_REHOME')
        self.assert_start_ended(h)

    def test_cancel_stops_a_print_start_as_before(self):
        h = ResumeHarness()
        h.run_print_start(h.cancel)
        self.assertEqual(h.print_stats.state, 'cancelled')
        self.assertNotIn('!! ' + pause_resume.START_STOPPED_MSG, h.output)
        self.assertNotIn('STEP NAME=started', h.sent)

    def test_a_cancel_wins_over_heaters_off(self):
        h = ResumeHarness()

        def both():
            h.reactor.register_callback(
                lambda e: h.script('TURN_OFF_HEATERS')())
            h.cancel()
        h.run_print_start(both)
        self.assertEqual(h.print_stats.state, 'cancelled')
        self.assertNotIn('!! ' + pause_resume.START_STOPPED_MSG, h.output)
        self.assertEqual((h.bed.target, h.hotend.target), (0., 0.))

    def test_a_script_that_heats_leaves_the_print_start_running(self):
        h = ResumeHarness()
        h.run_print_start(h.script('M104 S0\nM104 S200'), heat_after=0.5)
        self.assertIn('STEP NAME=started', h.sent)
        self.assertEqual(h.print_stats.state, 'complete')


class WhatAsksToStop(unittest.TestCase):
    def test_scripts(self):
        h = ResumeHarness()

        def stops(script):
            return pause_resume.asks_to_stop(h.gcode.parse_script(script))
        for script in (
                'CANCEL_PRINT', 'cancel_print', ' N12 CANCEL_PRINT*33',
                'CANCEL_AND_CLOSE ; button', 'TURN_OFF_HEATERS',
                'M104 S0', 'm104 s0.0', 'M104', 'M109 S0', 'M190 S0',
                'N3 M140 S0*91', 'M140 S0 ; S60',
                'set_heater_temperature heater=extruder target=0',
                'SET_HEATER_TEMPERATURE HEATER=heater_bed',
                'M104 S0\nM140 S0\n\nM107', 'M140 S0\nG1 X1'):
            self.assertIn(stops(script), ('cancel', 'off'), script)
        for script in (
                '', '; CANCEL_PRINT', 'M117 CANCEL_PRINT', 'M107', 'M106 S0',
                'M104 S200', 'M104 S0\nM104 S200', 'TURN_OFF_HEATERS\nM140 S60',
                'SET_HEATER_TEMPERATURE HEATER=extruder TARGET=200',
                'SET_HEATER_TEMPERATURE HEATER="bad', 'M104 S', 'RESUME',
                'PAUSE', 'G28'):
            self.assertIsNone(stops(script), script)


if __name__ == '__main__':
    unittest.main(verbosity=2)
