#!/usr/bin/env python3
"""A paused print keeps its file: SDCARD_PRINT_FILE, M23 and
SDCARD_RESET_FILE are refused until it is resumed or cancelled (KAN-13311).

Real reactor, gcode dispatcher, virtual_sdcard, print_stats, pause_resume and
M1 CANCEL_PRINT macro, on the harness of test_cancel_during_print_start.py.

Needs Linux, like that file:

    python3 test/print_cancel/test_no_start_while_paused.py
"""
import os
import shutil
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_cancel_during_print_start import Harness  # noqa: E402

REFUSED = 'A print is paused. Resume or cancel it first.'
STARTS = ('SDCARD_PRINT_FILE FILENAME=other.gcode', 'M23 other.gcode',
          'SDCARD_RESET_FILE')


class PausedHarness(Harness):
    def __init__(self):
        Harness.__init__(self, {
            'PRINT_START': {'gcode': 'STEP NAME=print_start'}})
        for name in ('SAVE_GCODE_STATE', 'RESTORE_GCODE_STATE'):
            self.gcode.register_command(name, lambda gcmd: None)

    def drive(self, scenario):
        files = {'t.gcode': ['STEP NAME=a', 'SLOW', 'STEP NAME=b'],
                 'other.gcode': ['PRINT_START', 'G1']}
        for fname, lines in files.items():
            with open(os.path.join(self.sddir, fname), 'w') as f:
                f.write('\n'.join(lines) + '\n')
        failures = []

        def main(eventtime):
            try:
                scenario()
            except BaseException as e:
                failures.append(e)
            finally:
                self.reactor.end()

        self.reactor.register_callback(main)
        self.reactor.run()
        self.reactor.finalize()
        if self.vsd.current_file is not None:
            self.vsd.current_file.close()
        shutil.rmtree(self.sddir, ignore_errors=True)
        if failures:
            raise failures[0]

    def script(self, line):
        self.gcode.run_script(line)

    def wait(self, condition, timeout=10.):
        deadline = self.reactor.monotonic() + timeout
        while not condition():
            if self.reactor.monotonic() > deadline:
                raise AssertionError('timed out: %s' % (self.log,))
            self.reactor.pause(self.reactor.monotonic() + 0.02)

    def start_and_pause(self):
        self.script('SDCARD_PRINT_FILE FILENAME=t.gcode')
        self.wait(lambda: 'slow:start' in self.log)
        self.script('PAUSE')
        self.wait(lambda: self.vsd.work_timer is None)
        assert self.print_stats.state == 'paused', self.print_stats.state

    def snapshot(self):
        return (self.print_stats.state, self.print_stats.filename,
                self.vsd.current_file, self.vsd.file_position,
                self.vsd.work_timer, self.pause_resume.is_paused,
                self.pause_resume.sd_paused, list(self.log))


class NoStartWhilePaused(unittest.TestCase):
    def check_refused(self, h, line):
        before = h.snapshot()
        with self.assertRaises(h.gcode.error) as caught:
            h.script(line)
        self.assertEqual(str(caught.exception), REFUSED)
        # Give a wrongly started file the chance to run
        h.reactor.pause(h.reactor.monotonic() + 0.1)
        self.assertEqual(h.snapshot(), before)

    def resume_to_the_end(self, h):
        h.script('RESUME')
        h.wait(lambda: h.print_stats.state == 'complete')
        self.assertEqual(h.print_stats.filename, 't.gcode')
        self.assertEqual(h.log, ['step:a', 'slow:start', 'slow:end',
                                 'step:b'])

    def refused_while_paused(self, line):
        h = PausedHarness()

        def scenario():
            h.start_and_pause()
            self.check_refused(h, line)
            self.resume_to_the_end(h)

        h.drive(scenario)

    def test_a_print_file_is_refused(self):
        self.refused_while_paused(STARTS[0])

    def test_b_m23_is_refused(self):
        self.refused_while_paused(STARTS[1])

    def test_c_reset_file_is_refused(self):
        self.refused_while_paused(STARTS[2])

    def test_d_resume_continues_the_same_file(self):
        h = PausedHarness()

        def scenario():
            h.start_and_pause()
            self.resume_to_the_end(h)

        h.drive(scenario)

    def test_m26_is_refused(self):
        self.refused_while_paused('M26 S0')

    def test_m26_without_a_pause_sets_the_position(self):
        h = PausedHarness()

        def scenario():
            h.script('M23 t.gcode')
            h.script('M26 S5')
            self.assertEqual(h.vsd.file_position, 5)

        h.drive(scenario)

    def test_e_after_cancel_a_start_works(self):
        h = PausedHarness()

        def scenario():
            h.start_and_pause()
            h.script('CANCEL_PRINT')
            self.assertEqual(h.print_stats.state, 'cancelled')
            self.assertIsNone(h.vsd.current_file)
            h.script('SDCARD_PRINT_FILE FILENAME=other.gcode')
            h.wait(lambda: h.print_stats.state == 'complete')
            self.assertEqual(h.log[-2:], ['step:print_start', 'G1'])

        h.drive(scenario)

    def check_cancel_frees_the_printer(self, pause):
        h = PausedHarness()

        def scenario():
            h.script('SDCARD_PRINT_FILE FILENAME=t.gcode')
            h.wait(lambda: 'slow:start' in h.log)
            h.script(pause)
            h.wait(lambda: h.vsd.work_timer is None)
            self.assertEqual(h.print_stats.state, 'paused')
            current = h.vsd.current_file
            h.script('CANCEL_PRINT')
            self.assertEqual(h.print_stats.state, 'cancelled')
            self.assertIsNone(h.vsd.current_file)
            self.assertTrue(current.closed)
            self.assertFalse(h.pause_resume.is_paused)
            self.assertEqual(h.log.count('PRINT_END'), 1)
            h.script('SDCARD_PRINT_FILE FILENAME=other.gcode')
            h.wait(lambda: h.print_stats.state == 'complete')

        h.drive(scenario)

    def test_cancel_after_m25_frees_the_printer(self):
        self.check_cancel_frees_the_printer('M25')

    def test_cancel_after_pause_frees_the_printer(self):
        self.check_cancel_frees_the_printer('PAUSE')

    def test_f_busy_while_printing_and_free_when_idle(self):
        h = PausedHarness()

        def scenario():
            # No print at all: all three work
            h.script('SDCARD_RESET_FILE')
            h.script('M23 other.gcode')
            h.script('SDCARD_PRINT_FILE FILENAME=t.gcode')
            h.wait(lambda: 'slow:start' in h.log)
            for line in STARTS[:2]:
                with self.assertRaises(h.gcode.error) as caught:
                    h.script(line)
                self.assertEqual(str(caught.exception), 'SD busy')
            h.wait(lambda: h.print_stats.state == 'complete')
            # And again once complete
            h.script('SDCARD_PRINT_FILE FILENAME=other.gcode')
            h.wait(lambda: h.log[-1] == 'G1')

        h.drive(scenario)

    def test_g_pause_flag_without_a_file_does_not_block(self):
        # KAN-462: no file, so nothing to replace; the start clears the flag
        h = PausedHarness()

        def scenario():
            h.script('PAUSE')
            self.assertTrue(h.pause_resume.is_paused)
            h.script('SDCARD_PRINT_FILE FILENAME=other.gcode')
            self.assertFalse(h.pause_resume.is_paused)
            h.wait(lambda: h.print_stats.state == 'complete')

        h.drive(scenario)

    def test_pause_flag_with_a_selected_file_refuses(self):
        h = PausedHarness()

        def scenario():
            h.script('M23 t.gcode')
            h.script('PAUSE')
            self.assertEqual(h.print_stats.state, 'standby')
            for line in STARTS:
                self.check_refused(h, line)
            h.script('CANCEL_PRINT')
            h.script('SDCARD_PRINT_FILE FILENAME=other.gcode')
            h.wait(lambda: h.print_stats.state == 'complete')

        h.drive(scenario)

    def test_still_refused_after_clear_pause(self):
        h = PausedHarness()

        def scenario():
            h.start_and_pause()
            h.script('CLEAR_PAUSE')
            for line in STARTS:
                self.check_refused(h, line)
            h.script('CANCEL_PRINT')
            self.assertEqual(h.print_stats.state, 'cancelled')

        h.drive(scenario)

    def test_start_works_after_an_error(self):
        h = PausedHarness()

        def scenario():
            with open(os.path.join(h.sddir, 'bad.gcode'), 'w') as f:
                f.write('TEMPERATURE_WAIT\n')
            h.script('SDCARD_PRINT_FILE FILENAME=bad.gcode')
            h.wait(lambda: h.print_stats.state == 'error')
            h.script('PAUSE')
            h.script('SDCARD_PRINT_FILE FILENAME=other.gcode')
            h.wait(lambda: h.print_stats.state == 'complete')

        h.drive(scenario)


if __name__ == '__main__':
    unittest.main()
