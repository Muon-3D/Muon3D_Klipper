# Tests for klippy/extras/z_speeds.py (regular and rapid Z speeds, slower in
# quiet mode) and the Z rise of klippy/extras/print_end_park.py (Z climbs
# along the XY moves of the end-of-print cut and park), against stubs.
#
#   python3 test/z_speeds/test_z_speeds.py
#
# Offline, no hardware: the G-code each command sends is recorded, and the
# position follows it.
import collections
import math
import os
import re
import sys
import unittest

KLIPPY = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                      '..', '..', 'klippy')
sys.path.insert(0, KLIPPY)

from extras import z_speeds  # noqa: E402
from extras import print_end_park  # noqa: E402

Coord = collections.namedtuple('Coord', 'x y z e')


class CommandError(Exception):
    pass


class Reactor:
    def monotonic(self):
        return 0.


class Section:
    def __init__(self, printer, values):
        self.printer = printer
        self.values = values

    def get_printer(self):
        return self.printer

    def getsection(self, name):
        return Section(self.printer, self.printer.sections.get(name, {}))

    def getfloat(self, name, default=None, above=None, minval=None):
        return float(self.values.get(name, default)) \
            if self.values.get(name, default) is not None else None

    def getlist(self, name, default=None):
        v = self.values.get(name)
        return default if v is None else v.split(',')


class Template:
    def __init__(self, printer, script=''):
        self.printer = printer
        self.script = script

    def run_gcode_from_command(self):
        if self.script:
            self.printer.gcode.run_script_from_command(self.script)


class GcodeMacro:
    def __init__(self, printer):
        self.printer = printer

    def load_template(self, config, option, default=None):
        return Template(self.printer)


class GCode:
    error = CommandError

    def __init__(self, printer):
        self.printer = printer
        self.commands = {}
        self.sent = []

    def register_command(self, name, func, desc=None):
        self.commands[name] = func

    def run_script_from_command(self, script):
        for line in script.split('\n'):
            self.sent.append(line)
            self.printer.gcode_move.apply(line)

    def run(self, name, **params):
        self.commands[name](Gcmd(params))


class Gcmd:
    def __init__(self, params):
        self.params = {k: str(v) for k, v in params.items()}
        self.replies = []

    def get(self, name, default=None):
        return self.params.get(name, default)

    def get_float(self, name, default=Exception, above=None, minval=None):
        if name not in self.params:
            if default is Exception:
                raise CommandError("missing %s" % name)
            return default
        return float(self.params[name])

    def get_int(self, name, default=None, minval=None, maxval=None):
        return int(self.params.get(name, default))

    def respond_info(self, msg):
        self.replies.append(msg)


class GcodeMove:
    """Absolute G1 X Y Z F, tracking the position."""

    def __init__(self, x=100., y=100., z=20.):
        self.pos = [x, y, z]
        self.absolute_coord = True

    def apply(self, line):
        if not line.startswith('G1'):
            return
        for axis, i in (('X', 0), ('Y', 1), ('Z', 2)):
            m = re.search(r'\b%s(-?[\d.]+)' % axis, line)
            if m:
                self.pos[i] = float(m.group(1))

    def get_status(self, eventtime=None):
        return {'gcode_position': Coord(self.pos[0], self.pos[1],
                                        self.pos[2], 0.)}


class Toolhead:
    def __init__(self, homed='xyz'):
        self.homed = homed

    def get_status(self, eventtime):
        return {'homed_axes': self.homed,
                'axis_maximum': Coord(200., 174., 160., 0.)}


class Status:
    def __init__(self, status):
        self.status = status

    def get_status(self, eventtime=None):
        return self.status


class FanModes:
    def __init__(self, mode='normal'):
        self.mode = mode


class Printer:
    command_error = CommandError

    def __init__(self, max_z_velocity=25., mode='normal', z_known=True,
                 homed='xyz'):
        self.sections = {'printer': {'max_z_velocity': max_z_velocity}}
        self.gcode = GCode(self)
        self.gcode_move = GcodeMove()
        self.objects = {
            'gcode': self.gcode, 'gcode_move': self.gcode_move,
            'toolhead': Toolhead(homed), 'fan_modes': FanModes(mode),
            'contact_guard': Status({'z_known': z_known}),
            'gcode_macro': GcodeMacro(self),
        }
        self.handlers = {}

    def lookup_object(self, name, default=Exception):
        if name in self.objects:
            return self.objects[name]
        if default is Exception:
            raise KeyError(name)
        return default

    def load_object(self, config, name):
        return self.objects[name]

    def register_event_handler(self, event, cb):
        self.handlers[event] = cb

    def get_reactor(self):
        return Reactor()


def make(options=None, **kw):
    printer = Printer(**kw)
    speeds = z_speeds.load_config(Section(printer, options or {}))
    printer.objects['z_speeds'] = speeds
    printer.handlers['klippy:connect']()
    park = print_end_park.load_config(Section(printer, {}))
    return printer, speeds, park


def moves(printer):
    return [ln for ln in printer.gcode.sent if ln.startswith('G1')]


def parse(line):
    out = {}
    for k, v in re.findall(r'\b([XYZF])(-?[\d.]+)', line):
        out[k] = float(v)
    return out


class TestZSpeeds(unittest.TestCase):
    def test_defaults(self):
        printer, speeds, park = make()
        st = speeds.get_status()
        self.assertEqual((st['regular'], st['rapid']), (10., 25.))
        self.assertEqual((st['regular_f'], st['rapid_f']), (600., 1500.))

    def test_quiet_mode_slows_the_rapid_only(self):
        printer, speeds, park = make(mode='quiet')
        st = speeds.get_status()
        self.assertEqual((st['regular'], st['rapid']), (10., 12.))
        self.assertEqual(st['mode'], 'quiet')
        # and back when the mode changes (fan_modes is read each time)
        printer.objects['fan_modes'].mode = 'turbo'
        self.assertEqual(speeds.get_status()['rapid'], 25.)

    def test_never_above_max_z_velocity(self):
        printer, speeds, park = make(max_z_velocity=15.)
        self.assertEqual(speeds.get_status()['rapid'], 15.)
        printer, speeds, park = make({'regular_speed': '30'},
                                     max_z_velocity=15.)
        self.assertEqual(speeds.get_status()['regular'], 15.)

    def test_without_fan_modes_it_is_normal(self):
        printer = Printer()
        del printer.objects['fan_modes']
        speeds = z_speeds.load_config(Section(printer, {}))
        printer.handlers['klippy:connect']()
        self.assertEqual(speeds.get_status()['rapid'], 25.)


class TestRise(unittest.TestCase):
    def z_rate(self, start, line):
        # Z speed of a G1 (mm/s) from where it starts
        p = parse(line)
        d = [p.get('X', start[0]) - start[0], p.get('Y', start[1]) - start[1],
             p.get('Z', start[2]) - start[2]]
        path = math.sqrt(sum(c * c for c in d))
        return p['F'] / 60. * abs(d[2]) / path, \
            p['F'] / 60. * math.hypot(d[0], d[1]) / path

    def test_a_move_carries_what_z_climbs_in_its_time(self):
        printer, speeds, park = make()
        printer.gcode.run('Z_RISE_BEGIN', Z=140)
        start = list(printer.gcode_move.pos)
        printer.gcode.run('Z_RISE_MOVE', X=199, Y=16, F=7800)
        (line,) = moves(printer)
        vz, vxy = self.z_rate(start, line)
        # XY at its own speed, Z at the rapid alongside it
        self.assertAlmostEqual(vxy, 130., places=1)
        self.assertAlmostEqual(vz, 25., places=1)
        dxy = math.hypot(99., 84.)
        self.assertAlmostEqual(parse(line)['Z'], 20. + 25. * dxy / 130.,
                               places=2)

    def test_quiet_mode_climbs_at_twelve(self):
        printer, speeds, park = make(mode='quiet')
        printer.gcode.run('Z_RISE_BEGIN', Z=140)
        start = list(printer.gcode_move.pos)
        printer.gcode.run('Z_RISE_MOVE', X=199, Y=16, F=7800)
        vz, vxy = self.z_rate(start, moves(printer)[0])
        self.assertAlmostEqual(vz, 12., places=1)
        self.assertAlmostEqual(vxy, 130., places=1)

    def test_unknown_height_climbs_at_the_regular_speed(self):
        printer, speeds, park = make(z_known=False)
        printer.gcode.run('Z_RISE_BEGIN', Z=140)
        start = list(printer.gcode_move.pos)
        printer.gcode.run('Z_RISE_MOVE', X=199, Y=16, F=7800)
        vz, vxy = self.z_rate(start, moves(printer)[0])
        self.assertAlmostEqual(vz, 10., places=1)

    def test_finish_takes_the_rest_and_slows_xy_to_z(self):
        printer, speeds, park = make()
        printer.gcode.run('Z_RISE_BEGIN', Z=140)
        start = list(printer.gcode_move.pos)
        printer.gcode.run('Z_RISE_MOVE', X=135, Y=69, F=4800, FINISH=1)
        (line,) = moves(printer)
        self.assertAlmostEqual(parse(line)['Z'], 140.)
        vz, vxy = self.z_rate(start, line)
        self.assertAlmostEqual(vz, 25., places=1)
        self.assertLess(vxy, 80.)
        self.assertFalse(park.get_status()['rising'])

    def test_never_past_the_target_and_plain_after(self):
        printer, speeds, park = make()
        printer.gcode.run('Z_RISE_BEGIN', Z=25)
        printer.gcode.run('Z_RISE_MOVE', X=199, Y=16, F=7800)
        printer.gcode.run('Z_RISE_MOVE', X=100, Y=16, F=7800)
        a, b = moves(printer)
        self.assertAlmostEqual(parse(a)['Z'], 25.)
        self.assertNotIn('Z', parse(b))
        self.assertEqual(parse(b)['F'], 7800.)

    def test_finish_with_no_xy_climbs_on_its_own(self):
        printer, speeds, park = make()
        printer.gcode.run('Z_RISE_BEGIN', Z=140)
        printer.gcode.run('Z_RISE_MOVE', X=100, Y=100, F=4800, FINISH=1)
        (line,) = moves(printer)
        self.assertEqual(parse(line), {'Z': 140., 'F': 1500.})

    def test_never_down(self):
        # A print taller than the stow: the target is where Z already is
        printer, speeds, park = make()
        printer.gcode_move.pos[2] = 150.
        printer.gcode.run('Z_RISE_BEGIN', Z=140)
        printer.gcode.run('Z_RISE_MOVE', X=135, Y=69, F=4800, FINISH=1)
        (line,) = moves(printer)
        self.assertNotIn('Z', parse(line))

    def test_without_a_rise_it_is_a_plain_move(self):
        printer, speeds, park = make()
        printer.gcode.run('Z_RISE_MOVE', X=199, Y=16, F=7800)
        self.assertEqual(moves(printer), ['G1 X199.000 Y16.000 F7800.0'])

    def test_z_unhomed_does_not_rise(self):
        printer, speeds, park = make(homed='xy')
        printer.gcode.run('Z_RISE_BEGIN', Z=140)
        self.assertFalse(park.get_status()['rising'])

    def test_the_park_never_leaves_a_rise_behind(self):
        printer, speeds, park = make()

        class Raising:
            def run_gcode_from_command(self):
                printer.gcode.run('Z_RISE_BEGIN', Z=140)
                raise CommandError("refused")
        park.template = Raising()
        printer.gcode.run('_PRINT_END_PARK')
        self.assertTrue(park.get_status()['failed'])
        self.assertFalse(park.get_status()['rising'])

    def test_relative_mode_is_refused(self):
        printer, speeds, park = make()
        printer.gcode_move.absolute_coord = False
        with self.assertRaises(CommandError):
            printer.gcode.run('Z_RISE_MOVE', X=199, Y=16, F=7800)


if __name__ == '__main__':
    unittest.main()
