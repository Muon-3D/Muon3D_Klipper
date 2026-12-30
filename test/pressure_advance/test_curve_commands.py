# When a measured pressure advance curve is kept and when it is dropped
# (klippy/kinematics/extruder.py).  Run:
#   python3 test/pressure_advance/test_curve_commands.py
import os, sys, types, unittest

KLIPPY = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..',
                      'klippy')
calls = []
lib = types.SimpleNamespace(
    extruder_stepper_alloc=lambda: 'sk', extruder_stepper_free=None,
    extruder_set_pressure_advance=lambda *a: calls.append(('pa',) + a),
    extruder_set_pressure_advance_curve=lambda *a: calls.append(
        ('curve',) + a))
ffi = types.SimpleNamespace(gc=lambda p, f: p)
sys.modules['chelper'] = types.SimpleNamespace(get_ffi=lambda: (ffi, lib))
RECONNECT = 'toolhead:reconnect'


class FakeStepper:
    def __init__(self, config):
        pass
    def set_stepper_kinematics(self, sk):
        pass
    def get_mcu(self):
        return types.SimpleNamespace(
            get_non_critical_reconnect_event_name=lambda: RECONNECT)


sys.modules['stepper'] = types.SimpleNamespace(PrinterStepper=FakeStepper)
sys.path.insert(0, KLIPPY)
from kinematics import extruder


class Gcmd:
    error = ValueError
    def __init__(self, **params):
        self.params = params
    def get(self, name, default=None):
        return self.params.get(name, default)
    def get_float(self, name, default=None, **kw):
        return float(self.params.get(name, default))
    def get_int(self, name, default=None, **kw):
        return int(self.params.get(name, default))
    def respond_info(self, msg, log=True):
        pass


class Printer:
    def __init__(self):
        self.events, self.from_file, self.flushes = {}, True, 0
        def flush():
            self.flushes += 1
        self.objs = {
            'gcode': types.SimpleNamespace(
                register_mux_command=lambda *a, **k: None),
            'toolhead': types.SimpleNamespace(
                flush_step_generation=flush,
                register_lookahead_callback=lambda cb: cb(5.)),
            'motion_queuing': types.SimpleNamespace(
                check_step_generation_scan_windows=lambda: None),
            'virtual_sdcard': types.SimpleNamespace(
                is_cmd_from_sd=lambda: self.from_file)}
    def lookup_object(self, name, default=None):
        return self.objs.get(name, default)
    def register_event_handler(self, name, cb):
        self.events[name] = cb
    def set_rollover_info(self, *a):
        pass


class CurveCommands(unittest.TestCase):
    def setUp(self):
        self.printer = Printer()
        config = types.SimpleNamespace(
            get_printer=lambda: self.printer, get_name=lambda: 'extruder',
            getfloat=lambda k, d=None, **kw: {'pressure_advance': .076}.get(
                k, d))
        self.es = extruder.ExtruderStepper(config)
        self.es._handle_connect()
        self.es._set_pressure_advance(.001, .04)
        self.flushes = self.printer.flushes
        self.es.set_pa_curve(.0157, .107, 3., 20., .0525)
        del calls[1:-1]
    def send(self, **params):
        self.es.cmd_SET_PRESSURE_ADVANCE(Gcmd(**params))
    def test_units_and_no_motion_stop(self):
        c = calls[-1]
        area = self.es.filament_area
        self.assertEqual(c[0], 'curve')
        self.assertAlmostEqual(c[3] * area, 3.)
        self.assertAlmostEqual(c[4] * area, 20.)
        self.assertAlmostEqual(c[5] + c[6] / (10. / area), .0157 + .0107)
        self.assertEqual(self.printer.flushes, self.flushes)
    def test_slicer_default_keeps_the_curve(self):
        self.send(ADVANCE='0.0525')
        self.assertIsNotNone(self.es.pa_curve)
        self.assertEqual(calls[-1][0], 'curve')
    def test_other_value_from_the_file_wins(self):
        self.send(ADVANCE='0.03')
        self.assertIsNone(self.es.pa_curve)
        self.assertEqual((calls[-1][0], calls[-1][3]), ('pa', .03))
    def test_a_person_always_wins(self):
        self.printer.from_file = False
        self.send(ADVANCE='0.0525')
        self.assertIsNone(self.es.pa_curve)
        self.assertEqual(self.es.pressure_advance, .0525)
    def test_smooth_time_only(self):
        self.send(SMOOTH_TIME='0.03')
        self.assertIsNotNone(self.es.pa_curve)
        self.assertEqual(self.es.pressure_advance_smooth_time, .03)
        self.send(SMOOTH_TIME='0')
        self.assertIsNone(self.es.pa_curve)
    def test_new_file_and_new_toolhead_drop_it(self):
        for event in ('virtual_sdcard:reset_file', RECONNECT):
            self.es.set_pa_curve(.0157, .107, 3., 20., .0525)
            self.printer.events[event]()
            self.assertIsNone(self.es.pa_curve)
            self.assertEqual(self.es.pressure_advance, .0525)
    def test_status_and_single_value(self):
        st = self.es.get_status(0.)
        self.assertEqual(st['pressure_advance_curve']['flow_max'], 20.)
        # steady 10 mm3/s: the integral of the curve over the flow
        n = 20000
        want = sum(self.es.pa_curve.local_pa((i + .5) * 10. / n)
                   for i in range(n)) / n
        self.assertAlmostEqual(st['pressure_advance'], want, 6)
    def test_bad_curves_are_refused(self):
        for c in ((-1., .1, 3., 20.), (.01, -.1, 3., 20.), (.01, .1, 0., 20.),
                  (.01, .1, 9., 3.), (float('nan'), .1, 3., 20.)):
            with self.assertRaises(ValueError):
                self.es.set_pa_curve(*c)
        class CommandError(Exception):
            pass
        bad = Gcmd(BASE='nan', SLOPE='.1')
        bad.error = CommandError
        with self.assertRaises(CommandError):
            self.es.cmd_SET_PRESSURE_ADVANCE_CURVE(bad)
        self.assertEqual(self.es.pa_curve.base, .0157)


if __name__ == '__main__':
    unittest.main()
