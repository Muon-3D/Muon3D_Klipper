#!/usr/bin/env python3
"""The question a print start asks after it waited for a person (KAN-13018).

The rules themselves are unit-tested in test_m1_machine.py. This drives them
as they run on the printer: klippy's real reactor, GCodeDispatch, webhooks
request handlers, virtual_sdcard, print_stats, pause_resume,
bed_removal_detector and m1_machine, and the shipped PAUSE, CANCEL_PRINT,
PRINT_END, _ON_PRINT_ERROR and _STOW_AFTER_PRINT_ERROR macros. Every client
request runs in its own greenlet, as Klipper runs it. The printer is homed, so
a macro that wants to move can. PRINT_START is a short stand-in: the start
gate, heat, home.

What it asks of every wait: no heater has a target and nothing moves until
somebody says yes, whatever else a person or a client does meanwhile.

Needs greenlet and jinja2:

    python3 test/m1_machine/test_start_question.py
"""
import json
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'landing'))

import test_abort_mid_print_start as landing  # noqa: E402
import gcode  # noqa: E402
import webhooks  # noqa: E402
from extras import virtual_sdcard  # noqa: E402

base = landing.base
POSITION_CFG = os.path.join(landing.ROOT, 'core', 'M1', 'macros',
                            'position.cfg')
MOVES = ('G0', 'G1', 'G28', '_PRINT_END_PARK', '_PRINT_END_PARK_SAFE',
         'Z_PARK', 'LOAD_FILAMENT')


class Request:
    """A client's request and what became of it."""

    def __init__(self, rig, method, params):
        self.rig = rig
        self.sent = rig.reactor.monotonic()
        self.took = self.error = None
        web_request = webhooks.WebRequest(None, json.dumps(
            {'id': 1, 'method': method, 'params': params}).encode())

        def run(eventtime):
            # webhooks.ClientConnection._process_request
            try:
                rig.endpoints[method](web_request)
            except gcode.CommandError as e:
                self.error = str(e)
            except webhooks.WebRequestError as e:
                self.error = str(e)
            self.took = rig.reactor.monotonic() - self.sent
        rig.reactor.register_callback(run)


class Rig(landing.Rig):
    def __init__(self, gate_timeout=20.):
        landing.Rig.__init__(self)
        g = self.gcode
        self.moves = []
        self.endpoints = self.printer.objects['webhooks'].endpoints
        webhooks.GCodeHelper(self.printer)
        self.bed.target = self.hotend.target = 0.
        self.m1.gate_timeout = gate_timeout
        self.printer.objects['print_stats'].reset()
        for name in ('PRINT_END', 'G1', 'G28'):
            g.register_command(name, None)
        for name in MOVES:
            g.register_command(name, self._move)
        for name in ('M84', 'M400', 'G92', 'LED_COMPLETE', 'M105', 'SET_LED',
                     '_HEATSINK_FAN_PRINT'):
            g.register_command(name, lambda gcmd: self.note(
                gcmd.get_command()))
        g.request_restart = lambda result: self.note('RESTART')
        self._macro('PRINT_END', base.read_macro_section(
            landing.PRINT_CFG, 'gcode_macro PRINT_END'))
        self._macro('_STOW_AFTER_PRINT_ERROR', base.read_macro_section(
            POSITION_CFG, 'gcode_macro _STOW_AFTER_PRINT_ERROR'))
        # Watches the heaters all the time, not only when a test looks
        self.heated = []
        self.reactor.register_timer(self._watch, self.reactor.NOW)

    def _watch(self, eventtime):
        if self.bed.target or self.hotend.target:
            self.heated.append(eventtime)
        return eventtime + 0.02

    def _move(self, gcmd):
        name = gcmd.get_command()
        self.moves.append(name)
        self.note(name)
        if name == 'G28':
            # Homing takes a while and holds the gcode lock for it
            self.wait(gcmd.get_float('T', 0.05))

    def request(self, method, **params):
        return Request(self, method, params)

    def script(self, script, **params):
        return self.request('gcode/script', script=script, **params)

    def answered(self, *requests):
        assert self.wait_until(
            lambda: all(r.took is not None for r in requests)), \
            "no answer to a request"

    def gate(self):
        return self.m1.get_status(self.reactor.monotonic())['gate']

    def write(self, name='benchy.gcode', lines=('PRINT_START',
                                                'STEP NAME=body')):
        with open(os.path.join(self.sddir, name), 'w') as f:
            f.write('\n'.join(lines) + '\n')

    def start(self, **kw):
        self.write(**kw)
        r = self.script('SDCARD_PRINT_FILE FILENAME=benchy.gcode')
        self.answered(r)
        assert r.error is None, r.error

    def plate(self, there):
        self.pulled = not there
        assert self.wait_until(lambda: self.det.plate_present() == there)

    def start_without_plate(self, **kw):
        self.plate(False)
        self.wait(0.1)
        self.start(**kw)
        assert self.wait_until(lambda: self.gate() is not None)

    def asked(self):
        """Up to the question: the plate was missing and is back."""
        self.start_without_plate()
        self.plate(True)
        self.question()

    def question(self):
        assert self.wait_until(
            lambda: (self.gate() or {}).get('state') == 'confirm'), "not asked"
        return self.gate()['confirm_id']

    def yes(self, confirm_id=None):
        return self.request('m1_machine/confirm_start',
                            id=confirm_id or self.gate()['confirm_id'])

    def ended(self):
        assert self.wait_until(lambda: self.vsd.work_timer is None
                               and not self.gcode.get_mutex().test()), self.log
        # and whatever was still queued has had its chance to run
        self.wait(0.3)

    def state(self):
        return self.stats.get_status(0.)['state']


class StartQuestion(unittest.TestCase):
    def play(self, scenario, **kw):
        rig = Rig(**kw)
        rig.run(scenario)
        return rig

    def assertStill(self, rig):
        self.assertEqual(rig.moves, [])
        self.assertEqual(rig.heated, [])
        self.assertNotIn('step:before_home', rig.names())

    def test_nothing_missing_starts_without_a_question(self):
        def scenario(rig):
            assert rig.wait_until(lambda: rig.det.plate_present())
            rig.start()
            rig.ended()
        rig = self.play(scenario)
        self.assertIn('step:body', rig.names())
        self.assertEqual(rig.state(), 'complete')

    def test_a_fitted_part_and_no_answer(self):
        def scenario(rig):
            rig.asked()
            rig.ended()
        rig = self.play(scenario, gate_timeout=2.)
        self.assertStill(rig)
        self.assertEqual(rig.state(), 'error')
        self.assertIn('nobody confirmed that the plate is empty',
                      rig.stats.get_status(0.)['message'])
        self.assertIn('TURN_OFF_HEATERS', rig.names())

    def test_yes_goes_on(self):
        def scenario(rig):
            rig.asked()
            rig.still = (list(rig.moves), list(rig.heated))
            rig.r = rig.yes()
            rig.answered(rig.r)
            rig.ended()
        rig = self.play(scenario)
        self.assertEqual(rig.still, ([], []))
        self.assertIsNone(rig.r.error)
        self.assertLess(rig.r.took, 0.1)
        self.assertIn('step:body', rig.names())
        # no pause left over from the plate that came and went at the gate
        self.assertEqual(rig.state(), 'complete')
        self.assertFalse(rig.pr.is_paused)

    def test_plate_taken_off_at_the_question(self):
        # "Is the plate empty?" makes people take it off to look
        def scenario(rig):
            rig.asked()
            first = rig.gate()['confirm_id']
            rig.plate(False)
            assert rig.wait_until(lambda: rig.gate()['state'] == 'waiting')
            rig.early = rig.yes(first)
            rig.answered(rig.early)
            rig.plate(True)
            second = rig.question()
            rig.late = rig.yes(first)
            rig.answered(rig.late)
            rig.wait(0.5)
            rig.still = (list(rig.moves), list(rig.heated))
            rig.good = rig.yes(second)
            rig.ended()
        rig = self.play(scenario)
        self.assertIn('Something is missing again: Fit the build plate',
                      rig.early.error)
        self.assertIn('no longer open', rig.late.error)
        self.assertEqual(rig.still, ([], []))
        self.assertIsNone(rig.good.error)
        self.assertEqual(rig.state(), 'complete')

    def test_a_double_yes(self):
        def scenario(rig):
            rig.asked()
            a, b = rig.yes(), rig.yes()
            confirm_id = rig.gate()['confirm_id']
            rig.answered(a, b)
            rig.ended()
            c = rig.yes(confirm_id)
            rig.answered(c)
            rig.said = [a.error, b.error, c.error]
        rig = self.play(scenario)
        self.assertEqual(rig.said, [None, None, None])
        self.assertEqual(rig.names().count('step:before_home'), 1)

    def cancelled(self, stage, how):
        def scenario(rig):
            if stage == 'waiting':
                rig.start_without_plate()
            else:
                rig.asked()
            rig.r = how(rig)
            rig.answered(rig.r)
            rig.ended()
        rig = self.play(scenario)
        self.assertIsNone(rig.r.error)
        self.assertLess(rig.r.took, 1.)
        self.assertEqual(rig.state(), 'cancelled')
        self.assertStill(rig)
        self.assertIn('TURN_OFF_HEATERS', rig.names())
        self.assertIsNone(rig.m1.gate)

    def test_a_cancel_pressed_after_it_ended_itself(self):
        def scenario(rig):
            rig.asked()
            rig.ended()
            rig.wait(1.)
            rig.answered(rig.request('pause_resume/cancel'))
            rig.first = list(rig.moves)
            # and the next print pauses and ends as always
            rig.start(lines=('STEP NAME=other', 'PAUSE', 'STEP NAME=body'))
            rig.ended()
            rig.answered(rig.request('pause_resume/cancel'))
        rig = self.play(scenario, gate_timeout=2.)
        self.assertEqual(rig.first, [])
        self.assertIn('_PRINT_END_PARK', rig.moves)

    def test_cancel_while_a_part_is_missing(self):
        self.cancelled('waiting', lambda rig: rig.request(
            'pause_resume/cancel'))

    def test_cancel_at_the_question(self):
        self.cancelled('confirm', lambda rig: rig.request(
            'pause_resume/cancel'))

    def test_cancel_sent_as_gcode(self):
        self.cancelled('confirm', lambda rig: rig.script('CANCEL_PRINT'))

    def test_the_cancel_button_of_the_homing_prompt(self):
        def cancel(rig):
            rig._macro('CANCEL_AND_CLOSE', {'gcode': 'CANCEL_PRINT'})
            return rig.script('CANCEL_AND_CLOSE')
        self.cancelled('confirm', cancel)

    def test_cancel_when_a_start_macro_of_its_own_calls_print_start(self):
        # Not abortable, so the cancel's abort does not reach the gate
        def scenario(rig):
            rig._macro('MY_START', {'gcode': 'PRINT_START\nSTEP NAME=mine'})
            rig.plate(False)
            rig.start(lines=('MY_START', 'STEP NAME=body'))
            assert rig.wait_until(lambda: rig.gate() is not None)
            rig.r = rig.request('pause_resume/cancel')
            rig.answered(rig.r)
            rig.ended()
        rig = self.play(scenario)
        self.assertLess(rig.r.took, 1.)
        self.assertEqual(rig.state(), 'cancelled')
        self.assertNotIn('step:mine', rig.names())
        self.assertStill(rig)

    def test_the_pseudo_terminal_does_not_queue_either(self):
        def scenario(rig):
            rig.reactor.register_callback(lambda e: rig.gcode.run_pty_commands(
                ['G28 T0.8', 'STEP NAME=terminal']))
            rig.wait(0.1)
            rig.before = list(rig.moves)
            assert rig.wait_until(lambda: not rig.gcode.get_mutex().test())
            rig.ran = 'step:terminal' in rig.names()
            del rig.moves[:]
            rig.start_without_plate()
            rig.gcode.run_pty_commands(['G28', 'M105', 'M104 S200'])
            rig.meanwhile = rig.names()
            rig.gcode.run_pty_commands(['CANCEL_PRINT'])
            rig.ended()
        rig = self.play(scenario)
        # As always while nothing waits
        self.assertEqual(rig.before, ['G28'])
        self.assertTrue(rig.ran)
        self.assertIn('M105', rig.meanwhile)
        self.assertEqual(
            len([o for o in rig.errors() if 'waiting to start' in o]), 2)
        self.assertEqual(rig.state(), 'cancelled')
        self.assertStill(rig)

    def test_yes_and_cancel_at_the_same_moment(self):
        for order in ('yes first', 'cancel first'):
            with self.subTest(order=order):
                def both(rig):
                    if order == 'yes first':
                        rig.yes()
                        return rig.request('pause_resume/cancel')
                    r = rig.request('pause_resume/cancel')
                    rig.yes()
                    return r
                self.cancelled('confirm', both)

    def test_a_cancel_after_the_yes_parks_as_always(self):
        # Negative control for "nothing moves": the same macros do move once
        # the print has begun
        def scenario(rig):
            rig.asked()
            rig.answered(rig.yes())
            assert rig.wait_until(lambda: 'G28' in rig.names())
            rig.answered(rig.request('pause_resume/cancel'))
            rig.ended()
        rig = self.play(scenario)
        self.assertIn('_PRINT_END_PARK', rig.moves)

    def test_emergency_stop(self):
        for stage in ('waiting', 'confirm'):
            for how in ('endpoint', 'gcode'):
                with self.subTest(stage=stage, how=how):
                    def scenario(rig):
                        if stage == 'waiting':
                            rig.start_without_plate()
                        else:
                            rig.asked()
                        if how == 'gcode':
                            r = rig.script('M112')
                            rig.answered(r)
                            rig.took = r.took
                        else:
                            rig.printer.invoke_shutdown('stop')
                            rig.took = 0.
                        rig.down = rig.printer.is_shutdown()
                        rig.ended()
                    rig = self.play(scenario)
                    self.assertTrue(rig.down)
                    self.assertLess(rig.took, 0.1)
                    self.assertIsNone(rig.m1.gate)
                    self.assertStill(rig)

    def test_what_a_client_sends_meanwhile_does_not_run_later(self):
        # Refused at once, so nothing of it is left to run in the print or
        # after the cancel
        def scenario(rig):
            rig.start_without_plate()
            rig.refused = [rig.script('G28'), rig.script('LOAD_FILAMENT'),
                           rig.script('M104 S200'), rig.script('M104 P1S200'),
                           rig.script('M105\nG28'),
                           rig.script('PRINT_START'),
                           rig.script('SDCARD_PRINT_FILE'
                                      ' FILENAME=benchy.gcode'),
                           rig.request('pause_resume/pause'),
                           rig.request('pause_resume/resume')]
            rig.answered(*rig.refused)
            rig.answered(rig.request('pause_resume/cancel'))
            rig.ended()
        rig = self.play(scenario)
        for r in rig.refused:
            self.assertIn('waiting to start a print', r.error or '')
            self.assertLess(r.took, 0.1)
        self.assertStill(rig)
        self.assertEqual(rig.state(), 'cancelled')

    def test_what_was_queued_when_the_wait_began_is_dropped(self):
        def scenario(rig):
            rig._macro('SLOW_START', {'abortable': 'True', 'gcode':
                                      'SLOW\nMACHINE_WAIT_READY ACTION=print'})
            rig.gcode.register_command('SLOW', lambda gcmd: rig.wait(0.4))
            rig.plate(False)
            rig.start(lines=('SLOW_START',))
            rig.wait(0.1)
            rig.home = rig.script('G28')
            assert rig.wait_until(lambda: rig.gate() is not None)
            rig.answered(rig.request('pause_resume/cancel'))
            rig.answered(rig.home)
            rig.ended()
        rig = self.play(scenario)
        self.assertIn('Not done', rig.home.error)
        self.assertStill(rig)

    def test_a_pause_asked_for_before_the_wait_is_kept(self):
        # It pauses the print once it runs, and does nothing if it never does
        for goes_on in (True, False):
            for how in ('request', 'script'):
                with self.subTest(goes_on=goes_on, how=how):
                    def scenario(rig):
                        rig._macro('SLOW_START', {
                            'abortable': 'True', 'gcode':
                            'SLOW\nMACHINE_WAIT_READY ACTION=print'})
                        rig.gcode.register_command(
                            'SLOW', lambda gcmd: rig.wait(0.4))
                        rig.plate(False)
                        rig.start(lines=('SLOW_START', 'STEP NAME=body'))
                        rig.wait(0.1)
                        rig.r = (rig.script('PAUSE') if how == 'script' else
                                 rig.request('pause_resume/pause'))
                        assert rig.wait_until(lambda: rig.gate() is not None)
                        if goes_on:
                            rig.plate(True)
                            rig.yes(rig.question())
                        else:
                            rig.answered(rig.request('pause_resume/cancel'))
                        rig.answered(rig.r)
                        rig.ended()
                    rig = self.play(scenario)
                    self.assertIsNone(rig.r.error)
                    self.assertEqual(rig.state(),
                                     'paused' if goes_on else 'cancelled')
                    if not goes_on:
                        self.assertStill(rig)

    def test_heaters_off_lights_and_status_work_meanwhile(self):
        def scenario(rig):
            rig.start_without_plate()
            rig.done = [rig.script(s) for s in (
                'TURN_OFF_HEATERS', 'M104 S0', 'M140 S0\nM104 S0',
                'SET_LED LED=a RED=1', 'M105', 'M117 a M104 S200 b',
                '; a comment', '')]
            rig.answered(*rig.done)
            rig.now = rig.names()
            rig.gate_open = rig.gate() is not None
            rig.answered(rig.request('pause_resume/cancel'))
            rig.ended()
        rig = self.play(scenario)
        for r in rig.done:
            self.assertIsNone(r.error)
            self.assertLess(r.took, 0.1)
        self.assertTrue(rig.gate_open)
        for name in ('TURN_OFF_HEATERS', 'M104 S0', 'SET_LED', 'M105'):
            self.assertIn(name, rig.now)
        self.assertStill(rig)

    def test_restart_ends_the_wait(self):
        for script in ('RESTART', 'FIRMWARE_RESTART'):
            with self.subTest(script=script):
                def scenario(rig):
                    rig.asked()
                    rig.r = rig.script(script)
                    rig.answered(rig.r)
                    rig.wait(0.2)
                rig = self.play(scenario)
                self.assertLess(rig.r.took, 1.)
                self.assertIn('RESTART', rig.names())
                self.assertStill(rig)

    def test_an_event_macro_does_not_pause_and_park(self):
        # TOOLHEAD_DISCONNECT runs from a timer, without the gcode lock, and
        # PAUSE lifts and parks a homed printer
        def scenario(rig):
            rig.asked()
            rig.gcode.run_script_from_command(
                'PAUSE REASON=toolhead_disconnected')
            rig.paused = rig.pr.is_paused
            rig.answered(rig.request('pause_resume/cancel'))
            rig.ended()
        rig = self.play(scenario)
        self.assertFalse(rig.paused)
        self.assertStill(rig)

    def test_heat_that_was_on_goes_off(self):
        def scenario(rig):
            rig.plate(False)
            rig.hotend.target = 200.
            rig.start()
            assert rig.wait_until(lambda: rig.gate() is not None)
            assert rig.wait_until(lambda: rig.hotend.target == 0.)
            del rig.heated[:]
            rig.plate(True)
            rig.ended()
        rig = self.play(scenario, gate_timeout=2.)
        self.assertStill(rig)


class RefittedPlate(unittest.TestCase):
    """The plate comes off in PRINT_START's bed wait, with the detector's own
    readings and events."""

    def to_the_yes(self, rig):
        # The Z home is behind us, the bed is heating, the hot end is warm
        rig._macro('BED_WAIT', {'abortable': 'True', 'gcode': '\n'.join([
            'MACHINE_WAIT_READY ACTION=print', 'MARK_PHASE',
            'M140 S65', 'M104 S135',
            'MACHINE_HEAT_WAIT HEATER=heater_bed MINIMUM=55'
            ' REHOME=_PRINT_START_REHOME_Z', 'STEP NAME=mesh'])})
        rig._macro('_PRINT_START_REHOME_Z', {'gcode': 'G28'})
        assert rig.wait_until(lambda: rig.det.plate_present())
        rig.start(lines=('BED_WAIT', 'STEP NAME=body'))
        assert rig.wait_until(lambda: rig.bed.target == 65.)
        rig.plate(False)
        assert rig.wait_until(lambda: rig.gate() is not None)
        rig.hotend.last_temp = 30.          # cooled while it waited
        rig.plate(True)
        rig.first = rig.question()
        assert not rig.hotend.target and not rig.bed.target
        rig.answered(rig.yes())
        assert rig.wait_until(lambda: rig.hotend.target == 135.)

    def play(self, scenario, **kw):
        rig = Rig(**kw)
        rig.run(scenario)
        return rig

    def test_lifted_and_put_back_while_the_hot_end_warms_up(self):
        def scenario(rig):
            self.to_the_yes(rig)
            rig.plate(False)
            rig.plate(True)
            rig.second = rig.question()
            rig.cold = rig.hotend.target == rig.bed.target == 0.
            rig.hotend.last_temp = 135.     # warm enough to go on by itself
            rig.old = rig.yes(rig.first)
            rig.answered(rig.old)
            rig.ended()
        rig = self.play(scenario, gate_timeout=3.)
        self.assertNotEqual(rig.first, rig.second)
        self.assertTrue(rig.cold)
        self.assertIn('no longer open', rig.old.error)
        self.assertEqual(rig.moves, [])
        self.assertEqual(rig.state(), 'error')

    def test_left_alone_it_homes_and_goes_on(self):
        def scenario(rig):
            self.to_the_yes(rig)
            rig.before = list(rig.moves)
            rig.hotend.last_temp = 135.
            assert rig.wait_until(lambda: 'G28' in rig.moves)
            rig.answered(rig.request('pause_resume/cancel'))
            rig.ended()
        rig = self.play(scenario)
        self.assertEqual(rig.before, [])


class LateStart(unittest.TestCase):
    """A start or a resume begins soon or not at all."""

    def setUp(self):
        self.saved = (gcode.START_LOCK_TIME, virtual_sdcard.FIRST_LINE_TIME)
        gcode.START_LOCK_TIME = virtual_sdcard.FIRST_LINE_TIME = 0.4

    def tearDown(self):
        gcode.START_LOCK_TIME, virtual_sdcard.FIRST_LINE_TIME = self.saved

    def play(self, scenario):
        rig = Rig()
        rig.run(scenario)
        return rig

    def test_a_start_that_arrives_while_homing(self):
        def scenario(rig):
            rig.write()
            home = rig.script('G28 T1.5')
            rig.wait(0.1)
            rig.r = rig.script('SDCARD_PRINT_FILE FILENAME=benchy.gcode')
            rig.answered(home, rig.r)
            rig.ended()
            rig.wait(0.5)
        rig = self.play(scenario)
        self.assertIn('The printer is busy, so this was not started',
                      rig.r.error)
        self.assertLess(rig.r.took, 0.8)
        self.assertEqual(rig.state(), 'standby')
        self.assertNotIn('step:before_home', rig.names())

    def test_a_start_that_waits_only_a_moment(self):
        def scenario(rig):
            rig.write()
            home = rig.script('G28 T0.2')
            rig.wait(0.05)
            rig.r = rig.script('SDCARD_PRINT_FILE FILENAME=benchy.gcode')
            rig.answered(home, rig.r)
            rig.ended()
        rig = self.play(scenario)
        self.assertIsNone(rig.r.error)
        self.assertEqual(rig.state(), 'complete')

    def test_a_start_whose_caller_has_given_up(self):
        def scenario(rig):
            rig.write()
            rig.r = rig.script('SDCARD_PRINT_FILE FILENAME=benchy.gcode',
                               start_by=landing.time.monotonic() - 1.)
            rig.ok = rig.script('M105', start_by=0)
            rig.answered(rig.r, rig.ok)
            rig.ended()
        rig = self.play(scenario)
        self.assertIn('took too long', rig.r.error)
        self.assertIsNone(rig.ok.error)
        self.assertEqual(rig.state(), 'standby')

    def test_a_started_file_that_other_commands_hold_up(self):
        def scenario(rig):
            rig.write()
            rig.gcode.run_script('SDCARD_PRINT_FILE FILENAME=benchy.gcode')
            # already queued when the start came: it goes before the file
            rig.gcode.run_script('G28 T1.')
            rig.ended()
        rig = self.play(scenario)
        self.assertEqual(rig.state(), 'error')
        self.assertIn('the print was not started',
                      rig.stats.get_status(0.)['message'])
        self.assertNotIn('step:before_home', rig.names())

    def test_a_resume_that_arrives_while_something_runs(self):
        for script in (None, 'RESUME'):
            with self.subTest(script=script):
                def scenario(rig):
                    rig.gcode.register_command(
                        'RESUME', None)
                    rig.gcode.register_command(
                        'RESUME', lambda gcmd: rig.note('RESUME'))
                    busy = rig.script('G28 T1.2')
                    rig.wait(0.1)
                    rig.r = (rig.script(script) if script else
                             rig.request('pause_resume/resume'))
                    rig.answered(busy, rig.r)
                    rig.wait(0.5)
                rig = self.play(scenario)
                self.assertIn('The printer is busy', rig.r.error)
                self.assertNotIn('RESUME', rig.names())


if __name__ == '__main__':
    unittest.main()
