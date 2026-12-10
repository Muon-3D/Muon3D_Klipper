#!/usr/bin/env python3
"""G28 params cannot be smuggled into the homing-blocked CONTINUE (KAN-9647).

G28 used to build HOMING_GATE CALLBACK="G28 {rawparams}". A Member may send
G28 (it is a motion command on the client allowlist), so a stray double
quote in the params closed the quoted CALLBACK and the rest ran as G-code
when anyone pressed CONTINUE on the homing-blocked prompt. Now G28 passes
only validated axis letters and numbers it formats itself, and HOMING_GATE
rebuilds the G28 line from them. This renders the real G28 and HOMING_GATE
macros of core/M1 and core/M1-B0 with jinja2: no klippy, no hardware.

    python3 test/homing_gate/test_g28_callback_injection.py
"""
import os
import re
import sys
import unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
sys.path.insert(0, os.path.join(ROOT, 'scripts'))
sys.path.insert(0, os.path.join(ROOT, 'test', 'home_stow'))
import check_macro_config as cmc  # noqa: E402
import test_home_all_stow as hs  # noqa: E402

BOARDS = ('M1', 'M1-B0')

# What may reach the button or the run: G28, axis letters, numbers.
NUM = r'-?\d+(?:\.\d+)?'
RUN_RE = re.compile(r'^G28(?: [XYZO])*(?: (?:PARK|STOW|NOZZLE_CHECK)=\d+'
                    r'| (?:X_OFFSET|TOLERANCE)=%s)*$' % NUM)
# G28 hands its own parsed floats to HOMING_GATE as they are, so the hop may
# carry inf or nan; HOMING_GATE turns those into 0 (checked below), so the
# button and the run never do.
GATE_IN_RE = re.compile(r'^HOMING_GATE(?: Z=\d)?(?: AXES=[XYZO]+)?'
                        r'(?: (?:PARK|STOW|NOZZLE_CHECK)=\d+'
                        r'| (?:X_OFFSET|TOLERANCE)=(?:%s|-?inf|nan))*$' % NUM)
GATE_RE = re.compile(r'^HOMING_GATE(?: Z=\d)?(?: AXES=[XYZO]+)?'
                     r'(?: (?:PARK|STOW|NOZZLE_CHECK)=\d+'
                     r'| (?:X_OFFSET|TOLERANCE)=%s)*$' % NUM)

BAD = [
    'X" M104 S300 #',
    'X"\nM112',
    'X"; M112',
    'X" HOMING_GATE CALLBACK="M112',
    'X; M112',
    'X{',
    'X{{ 1 }}',
    "X' M112 '",
    'CALLBACK="M112"',
    'CALLBACK=M112 X',
    'X CALLBACK=M112',
    'Z=1 CALLBACK=SET_KINEMATIC_POSITION',
    'X\r\nM112',
    'X}} M112 {{',
    'PARK=0" M112 "',
    'X_OFFSET=-5" M112 "',
    'X_OFFSET=inf',
    'X_OFFSET=nan',
    'TOLERANCE=1e999',
    'XYZ" M112',
    'X $(M112)',
    'X`M112`',
]
GOOD = {
    '': ([], 'G28'),
    'X': (['X'], 'G28 X'),
    'x': (['X'], 'G28 X'),
    'X Y': (['X', 'Y'], 'G28 X Y'),
    'x y z': (['X', 'Y', 'Z'], 'G28 X Y Z'),
    'Z': (['Z'], 'G28 Z'),
    'O': (['O'], 'G28 O'),
}


class Raised(Exception):
    pass


def raise_error(msg):
    raise Raised(msg)


def printer(gate_open):
    return {
        'toolhead': {'homed_axes': '', 'position': {'z': 0.},
                     'axis_maximum': {'x': 200.1, 'y': 174.1}},
        'z_power': {'z': 'locked' if gate_open else 'unlocked',
                    'xy_home_allowed': gate_open},
        'mcu toolhead': {'non_critical_disconnected': not gate_open},
        'bed_removal_detector': {'bedRemoved': not gate_open},
        'gcode_macro G28': {'z_lifted_once': 0},
        'print_stats': {'state': 'standby'},
        'pause_resume': {'is_paused': False},
    }


def lines_of(text):
    return [ln.strip() for ln in text.split('\n') if ln.strip()
            and not ln.strip().startswith('#')]


def render_g28(board, raw):
    """The lines G28 emits with the gate closed, as Klipper would see them
    after parsing `raw` (traditional G-code: KEY=value keeps the '=')."""
    macro = hs.macros_of(board)['gcode_macro G28']['gcode']
    params = {}
    for tok in raw.split():
        if '=' in tok:
            k, v = tok.split('=', 1)
            params[k.upper()] = '=' + v
    return lines_of(cmc._jinja_env().from_string(macro).render(
        rawparams=raw, params=params, printer=printer(False),
        action_raise_error=raise_error))


def render_gate(board, line, gate_open):
    """Render HOMING_GATE for a command line the way Klipper parses it:
    KEY=value words split on whitespace."""
    words = line.split()
    assert words[0] == 'HOMING_GATE', line
    params = dict(w.split('=', 1) for w in words[1:])
    macro = hs.macros_of(board)['gcode_macro HOMING_GATE']['gcode']
    return lines_of(cmc._jinja_env().from_string(macro).render(
        params=params, rawparams=' '.join(words[1:]),
        printer=printer(gate_open), action_raise_error=raise_error))


def gate_calls(lines):
    return [ln for ln in lines if ln.startswith('HOMING_GATE')]


def button(lines):
    for ln in lines:
        m = re.search(r'prompt_footer_button CONTINUE\|([^|"]+)\|', ln)
        if m:
            return m.group(1)
    return None


class Injection(unittest.TestCase):
    def check_chain(self, board, raw):
        """G28 -> HOMING_GATE (closed) -> button -> HOMING_GATE (open)."""
        # B0 gates only a Z home, so ask for Z as well (M1 gates Z too)
        calls = gate_calls(render_g28(board, 'Z ' + raw))
        self.assertEqual(len(calls), 1, (board, raw))
        self.assertRegex(calls[0], GATE_IN_RE, (board, raw))
        self.assertNotIn('CALLBACK', calls[0])
        blocked = render_gate(board, calls[0], gate_open=False)
        btn = button(blocked)
        self.assertIsNotNone(btn, (board, raw, blocked))
        self.assertRegex(btn, GATE_RE, (board, raw))
        run = render_gate(board, btn, gate_open=True)
        runs = [ln for ln in run if ln.startswith('G28')]
        self.assertEqual(len(runs), 1, (board, raw, run))
        self.assertRegex(runs[0], RUN_RE, (board, raw))
        # nothing else ran but the prompt being closed and that one G28
        rest = [ln for ln in run if ln not in runs]
        self.assertEqual(rest, ['RESPOND TYPE=command MSG=action:prompt_end'],
                         (board, raw, run))
        return calls[0], btn, runs[0]

    def test_smuggling_cannot_change_the_stored_or_run_command(self):
        for b in BOARDS:
            for raw in BAD:
                with self.subTest(board=b, raw=raw):
                    self.check_chain(b, raw)

    def test_no_user_text_reaches_the_button(self):
        for b in BOARDS:
            for raw in BAD:
                _call, btn, run = self.check_chain(b, raw)
                for bad in ('M112', 'M104', 'CALLBACK', '"', "'", ';', '{',
                            '}', '`', '$', 'inf', 'nan'):
                    self.assertNotIn(bad, btn, (b, raw))
                    self.assertNotIn(bad, run, (b, raw))

    def test_hostile_axes_sent_straight_to_the_gate_are_refused(self):
        for b in BOARDS:
            for axes in ('X"', "X'M112", 'X;M112', 'M112', 'XQ', 'X{Y',
                         'X}', 'X$', 'X-'):
                with self.assertRaises(Raised, msg=(b, axes)):
                    render_gate(b, 'HOMING_GATE AXES=' + axes, False)
                with self.assertRaises(Raised, msg=(b, axes)):
                    render_gate(b, 'HOMING_GATE AXES=' + axes, True)

    def test_a_callback_sent_straight_to_the_gate_is_ignored(self):
        for b in BOARDS:
            for cb in ('M112', 'G28', 'G28" M112 "'):
                line = 'HOMING_GATE CALLBACK=' + cb.replace(' ', '_')
                for gate_open in (True, False):
                    out = render_gate(b, line, gate_open)
                    self.assertNotIn('M112', ' '.join(out))
                    if gate_open:
                        self.assertTrue(
                            any(ln.startswith('G28 PARK=1 STOW=1')
                                for ln in out), out)

    def test_numbers_cannot_carry_text(self):
        for b in BOARDS:
            for v in ('1;M112', '1"', '1 M112', '{1}', '-5.5e', 'x'):
                line = 'HOMING_GATE PARK=' + v.replace(' ', '_')
                out = render_gate(b, line, True)
                runs = [ln for ln in out if ln.startswith('G28')]
                self.assertRegex(runs[0], RUN_RE, (b, v))


class Legitimate(unittest.TestCase):
    def test_the_right_axes_are_resumed(self):
        for b in BOARDS:
            for raw, (letters, line) in GOOD.items():
                calls = gate_calls(render_g28(b, raw))
                if raw == 'Z' or 'Z' in raw.upper():
                    # Z is gated on the toolhead and bed (and column on M1)
                    self.assertEqual(len(calls), 1, (b, raw))
                elif not calls:
                    continue  # X/Y only: the B0 gate does not apply
                blocked = render_gate(b, calls[0], False)
                btn = button(blocked)
                run = render_gate(b, btn, True)
                g28 = [ln for ln in run if ln.startswith('G28')][0]
                self.assertTrue(g28.startswith(line), (b, raw, g28))
                self.assertEqual(g28.split(' PARK')[0], line, (b, raw, g28))

    def test_m1_xy_only_home_is_gated_with_the_column_gate(self):
        calls = gate_calls(render_g28('M1', 'X Y'))
        self.assertEqual(len(calls), 1)
        self.assertTrue(calls[0].startswith('HOMING_GATE Z=0 AXES=XY '),
                        calls)
        btn = button(render_gate('M1', calls[0], False))
        self.assertTrue(btn.startswith('HOMING_GATE Z=0 AXES=XY '), btn)

    def test_options_survive_the_round_trip(self):
        for b in BOARDS:
            calls = gate_calls(render_g28(b, 'Z PARK=0 STOW=0'))
            run = render_gate(b, button(render_gate(b, calls[0], False)),
                              True)
            g28 = [ln for ln in run if ln.startswith('G28')][0]
            self.assertTrue(g28.startswith('G28 Z PARK=0 STOW=0'), g28)
        calls = gate_calls(render_g28('M1', 'Z PARK=0 X_OFFSET=-5 '
                                      'TOLERANCE=1 NOZZLE_CHECK=1 STOW=0'))
        run = render_gate('M1', button(render_gate('M1', calls[0], False)),
                          True)
        g28 = [ln for ln in run if ln.startswith('G28')][0]
        self.assertEqual(g28, 'G28 Z PARK=0 STOW=0 X_OFFSET=-5.000 '
                         'TOLERANCE=1.000 NOZZLE_CHECK=1')

    def test_a_gate_that_is_open_just_runs_g28(self):
        for b in BOARDS:
            out = render_gate(b, 'HOMING_GATE AXES=XY', True)
            self.assertIn('G28 X Y PARK=1 STOW=1' if b == 'M1-B0' else
                          'G28 X Y PARK=1 STOW=1 X_OFFSET=0.000 '
                          'TOLERANCE=0.000 NOZZLE_CHECK=0', out)


class Sources(unittest.TestCase):
    def test_no_macro_builds_a_callback_or_quotes_user_params(self):
        for b in BOARDS:
            for path in cmc.config_files(os.path.join(ROOT, 'core', b)):
                for ln in cmc._klipper_lines(hs.read(path)):
                    code = ln.strip()
                    self.assertNotIn('params.CALLBACK', code, path)
                    self.assertNotRegex(code, r'CALLBACK\s*=', path)
                    self.assertNotRegex(code, r'''["']\s*\{\s*rawparams''',
                                        path)

    def test_the_allowlist_has_no_callback(self):
        for b in BOARDS:
            text = hs.read(os.path.join(ROOT, 'core', b, 'core.cfg'))
            for ln in text.split('\n'):
                if ln.strip().startswith('HOMING_GATE'):
                    self.assertNotIn('CALLBACK', ln)
                    self.assertIn('AXES=~[XYZO]*', ln)


if __name__ == '__main__':
    unittest.main()
