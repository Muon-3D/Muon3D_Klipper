"""hot_purge: the purge starts at the hotter of the nozzle's material and the
print's, cools halfway, and settles within the band before the PA lanes.

A simulated extruder moves towards its target at a fixed rate each time the
module pauses the reactor, so waits, timeouts and the backstop are checked
without a printer.

    python3 test/hot_purge/test_hot_purge.py
"""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                '..', '..', 'klippy'))
from extras import hot_purge  # noqa: E402


class CommandError(Exception):
    pass


class Reactor:
    NEVER = 9999999999999999.

    def __init__(self, heater):
        self.now = 1000.
        self.heater = heater
        self.timers = []

    def monotonic(self):
        return self.now

    def pause(self, waketime):
        self.heater.step(waketime - self.now)
        self.now = waketime
        return waketime

    def register_timer(self, callback, waketime):
        t = [callback, waketime]
        self.timers.append(t)
        return t

    def unregister_timer(self, t):
        self.timers.remove(t)

    def advance(self, seconds):
        end = self.now + seconds
        for t in list(self.timers):
            if t[1] <= end:
                self.heater.step(t[1] - self.now)
                self.now = t[1]
                t[1] = t[0](self.now)
        self.heater.step(end - self.now)
        self.now = end


class Heater:
    def __init__(self, temp, max_temp=300., rate=2.):
        self.temp, self.target, self.max_temp = temp, 0., max_temp
        self.rate = rate      # C/s towards the target, either way
        self.cool_rate = rate

    def step(self, dt):
        if dt <= 0:
            return
        rate = self.rate if self.target > self.temp else self.cool_rate
        if self.target > self.temp:
            self.temp = min(self.target, self.temp + rate * dt)
        else:
            self.temp = max(self.target, self.temp - rate * dt)

    def get_temp(self, eventtime):
        return self.temp, self.target


class Heaters:
    def __init__(self, heater):
        self.heater = heater

    def lookup_heater(self, name):
        return self.heater

    def set_temperature(self, heater, temp, wait=False):
        heater.target = temp


class Status:
    def __init__(self, status):
        self.status = status

    def get_status(self, eventtime):
        return self.status


class Toolhead:
    def wait_moves(self):
        pass


class GCode:
    def __init__(self, printer):
        self.printer = printer
        self.commands = {}
        self.script = []
        self.responses = []

    def register_command(self, name, func, desc=None):
        self.commands[name] = func

    def respond_info(self, msg):
        self.responses.append(msg)

    def run_script_from_command(self, script):
        for line in script.split('\n'):
            self.script.append(line)
            words = line.split()
            if words[0] == 'SAVE_VARIABLE':
                kv = dict(w.split('=', 1) for w in words[1:])
                val = kv['VALUE']
                if val.startswith("'"):
                    val = val.strip("'").strip('"')
                else:
                    val = float(val)
                self.printer.variables[kv['VARIABLE']] = val
            elif words[0] in ('M106', 'M107'):
                speed = int(words[1][1:]) / 255. if words[0] == 'M106' else 0.
                self.printer.fan['commanded_speed'] = speed
                self.printer.heater.cool_rate = (
                    self.printer.base_cool * (3. if speed else 1.))

    def run(self, line):
        words = line.split()
        params = dict(w.split('=', 1) for w in words[1:])
        self.commands[words[0]](Gcmd(params))


class Gcmd:
    error = CommandError

    def __init__(self, params):
        self.params = params

    def get(self, name, default=None):
        return self.params.get(name, default)

    def get_float(self, name, default=None, **kw):
        if name not in self.params:
            if default is None:
                raise CommandError("missing " + name)
            return default
        return float(self.params[name])

    def get_int(self, name, default=None, **kw):
        return int(self.params.get(name, default))


class Config:
    def __init__(self, printer):
        self.printer = printer

    def get_printer(self):
        return self.printer

    def getfloat(self, name, default, **kw):
        return default


class Printer:
    command_error = CommandError

    def __init__(self, nozzle_temp=None, nozzle_material=None, temp=215.,
                 max_temp=300., cool_rate=0.5):
        self.heater = Heater(temp, max_temp)
        self.base_cool = cool_rate
        self.heater.cool_rate = cool_rate
        self.reactor = Reactor(self.heater)
        self.variables = {}
        if nozzle_temp is not None:
            self.variables[hot_purge.VAR_TEMP] = nozzle_temp
            self.variables[hot_purge.VAR_MATERIAL] = nozzle_material
        self.fan = {'commanded_speed': 0.}
        self.stats = {'filament_used': 0.}
        self.gcode = GCode(self)
        self.objects = {
            'gcode': self.gcode, 'heaters': Heaters(self.heater),
            'save_variables': Status({'variables': self.variables}),
            'fan_modes': Status(self.fan),
            'print_stats': Status(self.stats), 'toolhead': Toolhead()}
        self.hp = hot_purge.HotPurge(Config(self))

    def get_reactor(self):
        return self.reactor

    def lookup_object(self, name, default=None):
        return self.objects.get(name, default)

    def is_shutdown(self):
        return False


def begin(p, temp=215, material='PLA', enable=1):
    p.heater.target = temp   # PRINT_START's M104 S{EXTRUDER_TEMP}
    p.gcode.run('HOT_PURGE_BEGIN EXTRUDER=%s MATERIAL=%s ENABLE=%d'
                % (temp, material, enable))


class HotPurgeTest(unittest.TestCase):
    def test_petg_then_pla_purges_hot_cools_and_settles(self):
        p = Printer(nozzle_temp=245., nozzle_material='PETG')
        begin(p)
        # Heated to PETG's 245 and waited for it, docked
        self.assertEqual(p.heater.target, 245.)
        self.assertGreaterEqual(p.heater.temp, 244.)
        self.assertTrue(p.hp.pending)
        # Halfway through the purge: the print temperature, no wait
        p.reactor.advance(10)
        p.gcode.run('HOT_PURGE_COOL')
        self.assertEqual(p.heater.target, 215.)
        p.reactor.advance(11)          # the purge's second half
        before = p.heater.temp
        self.assertGreater(before, 220.)
        p.gcode.run('HOT_PURGE_END MATERIAL=PLA')
        # Settled within 5 C, with the part fan on and then off again
        self.assertLessEqual(p.heater.temp, 220.)
        self.assertIn('M106 S153', p.gcode.script)
        self.assertEqual(p.gcode.script[-3], 'M107')
        self.assertEqual(p.fan['commanded_speed'], 0.)
        self.assertEqual(p.variables[hot_purge.VAR_TEMP], 215.)
        self.assertEqual(p.variables[hot_purge.VAR_MATERIAL], 'PLA')
        self.assertFalse(p.hp.pending)
        self.assertEqual(p.reactor.timers, [])

    def test_a_fan_already_on_is_put_back(self):
        p = Printer(nozzle_temp=245., nozzle_material='PETG')
        begin(p)
        p.fan['commanded_speed'] = 0.2
        p.gcode.run('HOT_PURGE_END MATERIAL=PLA')
        self.assertIn('M106 S51', p.gcode.script)

    def test_no_wait_and_no_fan_when_already_in_the_band(self):
        p = Printer(nozzle_temp=245., nozzle_material='PETG')
        begin(p)
        p.gcode.run('HOT_PURGE_COOL')
        p.reactor.advance(100)
        p.gcode.run('HOT_PURGE_END MATERIAL=PLA')
        self.assertFalse([l for l in p.gcode.script if l.startswith('M10')])

    def test_same_or_cooler_nozzle_material_changes_nothing(self):
        for saved in (None, 200., 218.):
            with self.subTest(saved=saved):
                p = Printer(nozzle_temp=saved, nozzle_material='PLA')
                begin(p)
                self.assertEqual(p.heater.target, 215.)
                self.assertFalse(p.hp.pending)
                p.gcode.run('HOT_PURGE_COOL')
                p.gcode.run('HOT_PURGE_END MATERIAL=PLA')
                self.assertFalse([l for l in p.gcode.script
                                  if l.startswith('M10')])
                self.assertEqual(p.variables[hot_purge.VAR_TEMP], 215.)

    def test_without_hot_purge_1_never_heats_past_the_print_temp(self):
        # An older sliced file: no HOT_PURGE=1 and no HOT_PURGE_END
        p = Printer(nozzle_temp=260., nozzle_material='ABS')
        begin(p, enable=0)
        self.assertEqual(p.heater.target, 215.)
        self.assertFalse(p.hp.pending)
        p.reactor.advance(400)
        self.assertEqual(p.heater.target, 215.)

    def test_print_end_records_once_enough_filament_went_through(self):
        p = Printer(nozzle_temp=260., nozzle_material='ABS')
        begin(p, enable=0)
        p.stats['filament_used'] = 30.
        p.gcode.run('HOT_PURGE_RECORD')
        self.assertEqual(p.variables[hot_purge.VAR_TEMP], 260.)
        begin(p, enable=0)
        p.stats['filament_used'] = 120.
        p.gcode.run('HOT_PURGE_RECORD')
        self.assertEqual(p.variables[hot_purge.VAR_TEMP], 215.)
        self.assertEqual(p.variables[hot_purge.VAR_MATERIAL], 'PLA')

    def test_a_cancel_before_the_purge_keeps_the_old_material(self):
        p = Printer(nozzle_temp=245., nozzle_material='PETG')
        begin(p)
        p.heater.target = 0.     # PRINT_END's TURN_OFF_HEATERS
        p.gcode.run('HOT_PURGE_RECORD')
        self.assertEqual(p.variables[hot_purge.VAR_TEMP], 245.)
        self.assertEqual(p.reactor.timers, [])

    def test_capped_below_the_heater_max(self):
        p = Printer(nozzle_temp=300., nozzle_material='PC', max_temp=300.)
        begin(p)
        self.assertEqual(p.heater.target, 285.)

    def test_backstop_drops_to_the_print_temp(self):
        p = Printer(nozzle_temp=245., nozzle_material='PETG')
        begin(p)
        p.reactor.advance(301)
        self.assertEqual(p.heater.target, 215.)
        self.assertFalse(p.hp.pending)
        self.assertTrue(any('never ended' in r for r in p.gcode.responses))

    def test_backstop_leaves_a_heater_that_was_turned_off(self):
        p = Printer(nozzle_temp=245., nozzle_material='PETG')
        begin(p)
        p.heater.target = 0.
        p.reactor.advance(301)
        self.assertEqual(p.heater.target, 0.)

    def test_a_heater_that_cannot_reach_the_purge_temp_fails_safe(self):
        p = Printer(nozzle_temp=245., nozzle_material='PETG')
        p.heater.rate = 0.05
        with self.assertRaises(CommandError):
            begin(p)
        self.assertEqual(p.heater.target, 215.)
        self.assertFalse(p.hp.pending)
        self.assertEqual(p.reactor.timers, [])

    def test_a_settle_that_times_out_goes_on_with_the_fan_restored(self):
        p = Printer(nozzle_temp=280., nozzle_material='PC', cool_rate=0.05)
        begin(p)
        p.gcode.run('HOT_PURGE_END MATERIAL=PLA')
        self.assertTrue(any('still above' in r for r in p.gcode.responses))
        self.assertEqual(p.fan['commanded_speed'], 0.)
        self.assertEqual(p.variables[hot_purge.VAR_TEMP], 215.)

    def test_the_material_name_is_cleaned(self):
        p = Printer()
        begin(p, material='pla"x;y')
        p.gcode.run('HOT_PURGE_END')
        self.assertEqual(p.variables[hot_purge.VAR_MATERIAL], 'PLAXY')


if __name__ == '__main__':
    unittest.main()
