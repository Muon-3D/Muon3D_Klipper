# Tests for klippy/extras/m1_machine.py: the requirement and activity
# decisions, and the gates, heat waits and pause bookkeeping run against
# stub sources (z_power, the plate detector, the toolhead MCU, the hot end,
# the filament switch, the fan latch, print_stats, pause_resume, heaters).
#
#   python3 test/m1_machine/test_m1_machine.py
#
# Offline, no hardware. The reactor is a fake clock: pause() advances it and
# runs whatever a test scheduled for that time, so a gate that waits for a
# plate is exercised by fitting the plate at t+5 s.
import os
import sys
import unittest

KLIPPY = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                      '..', '..', 'klippy')
sys.path.insert(0, KLIPPY)

from extras import m1_machine  # noqa: E402
from extras.m1_machine import missing, activity  # noqa: E402
from extras import z_power  # noqa: E402

READY = {'column': 'locked', 'bed_power': 'ready', 'plate': 'present',
         'toolhead': 'connected', 'hotend': 'ntc', 'filament': 'present',
         'fan_fault': False}


def cond(**kw):
    c = dict(READY)
    c.update(kw)
    return c


class TestMissing(unittest.TestCase):
    def test_ready_machine_needs_nothing(self):
        for action in m1_machine.REQUIRES:
            self.assertEqual(missing(action, cond()), [], action)

    def test_everything_missing_is_listed_at_once_in_order(self):
        # Audit R3/F14: not the first missing item, all of them.
        c = cond(column='unlocked', plate='absent', toolhead='disconnected',
                 bed_power='unlocked')
        self.assertEqual(missing('print', c), [
            'column_unlocked', 'plate_absent', 'toolhead_disconnected'])

    def test_bed_power_only_once_column_and_plate_are_right(self):
        self.assertEqual(missing('print', cond(plate='absent',
                                               bed_power='no_plate')),
                         ['plate_absent'])
        self.assertEqual(missing('print', cond(bed_power='powering')),
                         ['bed_power_starting'])
        self.assertEqual(missing('print', cond(bed_power='no_plate')),
                         ['bed_power_starting'])
        # Its own faults are always listed.
        self.assertEqual(missing('print', cond(plate='absent',
                                               bed_power='fault')),
                         ['plate_absent', 'bed_power_fault'])

    def test_idle_recovery_is_starting_not_a_fault(self):
        # z_power's idle PGOOD recovery (KAN-3955) is a short wait.
        self.assertEqual(missing('print', cond(bed_power='recovering')),
                         ['bed_power_starting'])
        self.assertNotIn('bed_power_fault',
                         missing('print', cond(bed_power='recovering')))

    def test_unread_column_is_waited_for(self):
        self.assertEqual(missing('print', cond(column='reading')),
                         ['column_reading'])
        self.assertNotIn('column_reading', m1_machine.REFUSE)
        self.assertNotIn('column_unknown', m1_machine.REFUSE)

    def test_hotend_and_filament_only_with_a_toolhead(self):
        c = cond(toolhead='disconnected', hotend='disconnected',
                 filament='absent')
        self.assertEqual(missing('print', c), ['toolhead_disconnected'])
        self.assertEqual(missing('print', cond(hotend='settling')),
                         ['hotend_detecting'])
        self.assertEqual(missing('print', cond(hotend='failed')),
                         ['hotend_failed'])

    def test_a_load_cell_fault_refuses_a_print_and_a_z_home(self):
        # load_cell_probe latched the ADC at its rail at rest (2026-12-01)
        c = cond(load_cell_fault=True)
        self.assertEqual(missing('print', c), ['load_cell_fault'])
        self.assertEqual(missing('home_z', c), ['load_cell_fault'])
        # resume probes nothing, and an X/Y home does not touch the cell
        self.assertEqual(missing('resume', c), [])
        self.assertEqual(missing('home_xy', c), [])
        self.assertIn('load_cell_fault', m1_machine.REFUSE)
        self.assertIn('support', m1_machine.REASONS['load_cell_fault'])

    def test_resume_takes_either_hotend_type(self):
        # Harry, 2026-11-04: nobody changes a hot end mid-print, and
        # muon_hotend re-detects the type itself. No same-type check.
        self.assertEqual(missing('resume', cond(hotend='pt1000')), [])

    def test_xy_home_needs_the_column_fitted_not_locked(self):
        self.assertEqual(missing('home_xy', cond(column='unlocked',
                                                 plate='absent')), [])
        self.assertEqual(missing('home_xy', cond(column='absent')),
                         ['column_absent'])
        self.assertEqual(missing('home_z', cond(column='unlocked')),
                         ['column_unlocked'])

    def test_machine_without_the_b1_sources(self):
        c = cond(column='none', bed_power='none', plate='none',
                 toolhead='none', hotend='none', filament='none')
        self.assertEqual(missing('print', c), [])


class TestActivity(unittest.TestCase):
    def test_motion_is_never_a_job(self):
        # Audit R1/F1: the boot auto-load made idle_timeout "Printing".
        self.assertEqual(activity('standby', False, False, False, [], True),
                         'busy')
        self.assertEqual(activity('standby', False, False, False, [], False),
                         'idle')

    def test_job_states(self):
        self.assertEqual(activity('printing', False, True, True, [], True),
                         'waiting')
        self.assertEqual(activity('printing', False, False, True, [], True),
                         'preparing')
        self.assertEqual(activity('printing', False, False, False, [], True),
                         'printing')
        self.assertEqual(activity('printing', True, False, False,
                                  ['fan_fault'], False), 'paused')
        self.assertEqual(activity('paused', False, False, False, [], False),
                         'paused')

    def test_a_finished_job_is_idle(self):
        # Nothing waits for the plate to be cleared (2026-12-02).
        self.assertEqual(activity('complete', False, False, False, [], False),
                         'idle')
        self.assertEqual(activity('cancelled', False, False, False, [],
                                  False), 'idle')

    def test_fault_without_a_job(self):
        self.assertEqual(activity('complete', False, False, False,
                                  ['fan_fault'], False), 'fault')


# --- Stubs ---------------------------------------------------------------
class CommandError(Exception):
    pass


class ConfigError(Exception):
    pass


class Shutdown(Exception):
    pass


class FakeReactor:
    NOW = 0.

    def __init__(self):
        self.now = 1000.
        self.at = []        # (time, fn) run when the clock passes time
        self.timers = []
        self.pauses = 0

    def monotonic(self):
        return self.now

    def schedule(self, delay, fn):
        self.at.append((self.now + delay, fn))

    def pause(self, waketime):
        self.pauses += 1
        if self.pauses > 100000:
            raise AssertionError("wait never ended")
        self.now = max(self.now, waketime)
        for item in sorted(self.at, key=lambda x: x[0]):
            if item[0] <= self.now:
                self.at.remove(item)
                item[1]()
        return self.now

    def register_timer(self, fn, when):
        self.timers.append(fn)


class FakeGcode:
    def __init__(self):
        self.commands = {}
        self.out = []
        self.scripts = []      # run_script_from_command (inside a command)
        self.run = []          # (time, script) from run_script (a timer)
        self.abort = None
        self.busy = False      # another command holds the gcode lock
        self.hold = None       # (allow, message) while a start waits
        self.reactor = None

    def set_client_hold(self, allow, msg=None):
        self.hold = None if allow is None else (allow, msg)

    def register_command(self, name, fn, desc=None):
        self.commands[name] = fn

    def respond_raw(self, msg):
        self.out.append(msg)

    def respond_info(self, msg):
        self.out.append('// ' + msg)

    def run_script_from_command(self, script):
        self.scripts.append(script)

    def run_script(self, script):
        self.run.append((self.reactor.now, script))

    def get_mutex(self):
        gcode = self

        class Mutex:
            def test(self):
                return gcode.busy
        return Mutex()

    def check_abort(self):
        if self.abort:
            raise CommandError(self.abort)


class FakeGcmd:
    def __init__(self, gcode, params):
        self.gcode = gcode
        self.params = params
        self.error = CommandError

    def get(self, name, default=None):
        if name in self.params:
            return str(self.params[name])
        if default is None:
            raise CommandError("missing %s" % (name,))
        return default

    def get_float(self, name, default=None, minval=None, maxval=None):
        return float(self.get(name, default if default is None
                              else str(default)))

    def respond_info(self, msg):
        self.gcode.respond_info(msg)

    def respond_raw(self, msg):
        self.gcode.respond_raw(msg)


class Status:
    def __init__(self, **status):
        self.status = status

    def get_status(self, eventtime):
        return self.status


class FakeDetector:
    def __init__(self):
        self.present = True

    def plate_present(self):
        return self.present


class FakeHeater:
    def __init__(self, temp=25., target=0.):
        self.temp = temp
        self.target = target

    def get_temp(self, eventtime):
        return self.temp, self.target


class FakeHeaters:
    def __init__(self):
        self.heaters = {'heater_bed': FakeHeater(), 'extruder': FakeHeater()}

    def lookup_heater(self, name):
        if name not in self.heaters:
            raise ConfigError(name)
        return self.heaters[name]

    def set_temperature(self, heater, temp, wait=False):
        heater.target = temp


class FakePrinter:
    command_error = CommandError
    config_error = ConfigError

    def __init__(self, reactor, gcode):
        self.reactor = reactor
        self.objects = {'gcode': gcode}
        self.handlers = {}
        self.shutdown = False
        self.start_args = {}

    def get_reactor(self):
        return self.reactor

    def lookup_object(self, name, default=Shutdown):
        if name in self.objects:
            return self.objects[name]
        if default is Shutdown:
            raise ConfigError(name)
        return default

    def register_event_handler(self, event, fn):
        self.handlers[event] = fn

    def get_start_args(self):
        return self.start_args

    def is_shutdown(self):
        return self.shutdown


class FakeConfig:
    def __init__(self, printer, values=None):
        self.printer = printer
        self.values = values or {}

    def get_printer(self):
        return self.printer

    def get(self, name, default=None):
        return self.values.get(name, default)

    def getfloat(self, name, default=None, **kw):
        return float(self.values.get(name, default))

    def getboolean(self, name, default=None):
        return bool(self.values.get(name, default))

    def has_section(self, name):
        return name in self.values.get('sections', {})

    def getsection(self, name):
        return FakeConfig(self.printer, self.values['sections'][name])


class Machine:
    """An M1 that is ready to print, with every source m1_machine reads."""

    def __init__(self, **cfg):
        self.reactor = FakeReactor()
        self.gcode = FakeGcode()
        self.gcode.reactor = self.reactor
        self.printer = p = FakePrinter(self.reactor, self.gcode)
        self.zp = Status(z='locked', state='ready', reason='')
        self.detector = FakeDetector()
        self.mcu = type('MCU', (), {'non_critical_disconnected': False})()
        self.hotend = Status(state='ntc')
        self.filament = Status(filament_detected=True)
        self.latch = type('Latch', (), {'latched': False})()
        self.ps = Status(state='standby')
        self.pr = type('PR', (), {'is_paused': False})()
        self.idle = Status(state='Idle')
        self.heaters = FakeHeaters()
        self.lc_fault = None
        self.lcp = type('LCP', (), {})()
        self.lcp.get_load_cell_fault = lambda: self.lc_fault
        for name, obj in (
                ('z_power', self.zp), ('bed_removal_detector', self.detector),
                ('mcu toolhead', self.mcu), ('muon_hotend extruder',
                                             self.hotend),
                ('filament_switch_sensor filament_sensor_toolhead',
                 self.filament), ('hotend_fan_latch', self.latch),
                ('print_stats', self.ps), ('pause_resume', self.pr),
                ('idle_timeout', self.idle), ('heaters', self.heaters),
                ('load_cell_probe', self.lcp),
                ('gcode_macro LED_WARNING', object())):
            p.objects[name] = obj
        self.m1 = m1_machine.M1Machine(FakeConfig(p, cfg))
        p.objects['m1_machine'] = self.m1
        p.handlers['klippy:connect']()
        p.handlers['klippy:ready']()

    def run(self, name, **params):
        return self.gcode.commands[name](FakeGcmd(self.gcode, params))

    def poll(self):
        self.m1._track(self.reactor.now)

    def gate(self):
        return self.m1.get_status(self.reactor.now)['gate']

    def yes(self, confirm_id=None):
        """The answer a client sends: to the question that is up, or to
        `confirm_id`."""
        if confirm_id is None:
            confirm_id = self.gate()['confirm_id']
        self.m1.confirm_start(confirm_id)

    def yes_when_asked(self, asked=None):
        """Somebody who says yes as soon as the printer asks. `asked` gets
        the time and the gate."""
        def look():
            gate = self.gate()
            if gate is not None and gate['state'] == 'confirm':
                if asked is not None:
                    asked.append((self.reactor.now, gate))
                self.yes()
            else:
                self.reactor.schedule(0.5, look)
        self.reactor.schedule(0.5, look)

    def lift(self, back_after=None):
        """The plate comes off, as bed_removal_detector handles it: the bed
        off, then its event. Put down again after `back_after` seconds."""
        self.detector.present = False
        self.heaters.heaters['heater_bed'].target = 0.
        self.printer.handlers.get('bed_removal_detector:removed',
                                  lambda: None)()
        if back_after is not None:
            self.reactor.schedule(back_after, lambda: setattr(
                self.detector, 'present', True))

    def heat_and_motion(self):
        """What a wait must not have done: heater targets and scripts."""
        return ([h.target for h in self.heaters.heaters.values()],
                [x for x in self.gcode.scripts
                 if not x.startswith('LED_')
                 and x != '_GATE_FILAMENT_GRAB'])

    def prompts(self):
        return [o for o in self.gcode.out if o.startswith('// action:')]

    def last_prompt_text(self):
        """The text lines of the last prompt shown, or None if it ended."""
        out = self.prompts()
        for i in range(len(out) - 1, -1, -1):
            if out[i] == '// action:prompt_end':
                return None
            if out[i].startswith('// action:prompt_begin'):
                return [o[len('// action:'):] for o in out[i:]]
        return None

    def start_print(self):
        self.ps.status['state'] = 'printing'
        self.poll()


class TestStartGate(unittest.TestCase):
    def test_ready_machine_starts_at_once(self):
        m = Machine()
        m.start_print()
        m.run('MACHINE_WAIT_READY', ACTION='print')
        self.assertEqual(m.reactor.pauses, 0)
        self.assertEqual(m.prompts(), [])

    def test_waits_with_the_checklist_then_asks(self):
        m = Machine(settle_time=3.)
        m.start_print()
        m.detector.present = False
        m.zp.status.update(z='unlocked', state='unlocked')
        t0 = m.reactor.now

        def fit_plate():
            m.detector.present = True

        def lock():
            m.zp.status.update(z='locked', state='ready')
        m.reactor.schedule(5., fit_plate)
        m.reactor.schedule(8., lock)
        asked = []
        m.yes_when_asked(asked)
        m.run('MACHINE_WAIT_READY', ACTION='print')
        # Locked at +8, held for the 3 s settle time, and only then asked.
        self.assertGreaterEqual(asked[0][0] - t0, 11.)
        self.assertLess(m.reactor.now - t0, 13.)
        # KAN-3387: the checklist is on the console and in status, never a
        # macro prompt (a button-less one rendered with Resume and Cancel).
        text = ' '.join(m.gcode.out)
        self.assertIn('Lock the Z column', text)
        self.assertIn('Fit the build plate', text)
        self.assertIn('Is the plate empty?', text)
        self.assertNotIn('Starting in', text)
        self.assertEqual(m.prompts(), [])
        self.assertIn('LED_WARNING', m.gcode.scripts)
        self.assertIsNone(m.m1.gate)

    def test_a_condition_lost_during_the_settle_restarts_it(self):
        m = Machine(settle_time=3.)
        m.start_print()
        m.detector.present = False
        t0 = m.reactor.now
        m.reactor.schedule(2., lambda: setattr(m.detector, 'present', True))
        m.reactor.schedule(3., lambda: setattr(m.detector, 'present', False))
        m.reactor.schedule(4., lambda: setattr(m.detector, 'present', True))
        asked = []
        m.yes_when_asked(asked)
        m.run('MACHINE_WAIT_READY', ACTION='print')
        self.assertGreaterEqual(asked[0][0] - t0, 7.)

    def _grab_machine(self, grabbed):
        m = Machine(settle_time=1.)
        m.printer.objects['gcode_macro _GATE_FILAMENT_GRAB'] = object()
        m.printer.objects['extruder_homing sensorless_extruder'] = Status(
            last_triggered=grabbed)
        m.start_print()
        m.filament.status['filament_detected'] = False
        return m

    def test_filament_inserted_while_waiting_is_grabbed(self):
        # The sensor's insert_gcode does not run during a job, so the gate
        # grabs it itself before the print goes on (Harry, 2026-11-10).
        m = self._grab_machine(grabbed=True)
        m.reactor.schedule(
            3., lambda: m.filament.status.update(filament_detected=True))
        m.yes_when_asked()
        m.run('MACHINE_WAIT_READY', ACTION='print')
        self.assertEqual(m.gcode.scripts.count('_GATE_FILAMENT_GRAB'), 1)
        self.assertIn('// Filament grabbed', m.gcode.out)

    def test_filament_not_grabbed_keeps_the_gate_waiting(self):
        m = self._grab_machine(grabbed=False)
        homing = m.printer.objects['extruder_homing sensorless_extruder']
        m.reactor.schedule(
            3., lambda: m.filament.status.update(filament_detected=True))
        # Pulled out and inserted again; this time it is grabbed.
        m.reactor.schedule(
            10., lambda: m.filament.status.update(filament_detected=False))

        def reinsert():
            homing.status['last_triggered'] = True
            m.filament.status['filament_detected'] = True
        m.reactor.schedule(14., reinsert)
        m.yes_when_asked()
        t0 = m.reactor.now
        m.run('MACHINE_WAIT_READY', ACTION='print')
        self.assertGreaterEqual(m.reactor.now - t0, 14.)
        self.assertEqual(m.gcode.scripts.count('_GATE_FILAMENT_GRAB'), 2)
        # Said on the console, not in a prompt (the gate shows none).
        self.assertEqual(m.prompts(), [])
        text = ' '.join(m.gcode.out)
        self.assertIn('Filament not grabbed', text)

    def test_filament_already_in_is_not_grabbed(self):
        m = self._grab_machine(grabbed=True)
        m.filament.status['filament_detected'] = True
        m.detector.present = False
        m.reactor.schedule(3., lambda: setattr(m.detector, 'present', True))
        m.yes_when_asked()
        m.run('MACHINE_WAIT_READY', ACTION='print')
        self.assertNotIn('_GATE_FILAMENT_GRAB', m.gcode.scripts)

    def test_latched_fault_refuses_at_once(self):
        # Its acknowledgement is a gcode command, which cannot run while
        # the gate holds the gcode lock.
        m = Machine()
        m.start_print()
        m.latch.latched = True
        m.detector.present = False
        with self.assertRaises(CommandError) as e:
            m.run('MACHINE_WAIT_READY', ACTION='print')
        self.assertIn('fan', str(e.exception))
        self.assertEqual(m.reactor.pauses, 0)

    def test_fault_appearing_while_waiting_ends_the_wait(self):
        m = Machine()
        m.start_print()
        m.detector.present = False
        m.reactor.schedule(5., lambda: m.zp.status.update(state='fault'))
        with self.assertRaises(CommandError):
            m.run('MACHINE_WAIT_READY', ACTION='print')
        self.assertIsNone(m.m1.gate)
        self.assertEqual(m.prompts(), [])

    def test_times_out(self):
        m = Machine(gate_timeout=60.)
        m.start_print()
        m.filament.status['filament_detected'] = False
        with self.assertRaises(CommandError) as e:
            m.run('MACHINE_WAIT_READY', ACTION='print')
        self.assertIn('Load filament', str(e.exception))

    def _gate_seen(self, m, at):
        seen = []
        m.reactor.schedule(at, lambda: seen.append(
            (m.reactor.now, m.m1.get_status(m.reactor.now)['gate'])))
        return seen

    def test_gate_status_has_timeout_deadline_and_remaining(self):
        # KAN-3387: the panel shows the time left from status.
        m = Machine(gate_timeout=600., settle_time=3.)
        m.start_print()
        m.detector.present = False
        m.reactor.schedule(40., lambda: setattr(m.detector, 'present', True))
        t0 = m.reactor.now
        seen = self._gate_seen(m, 10.)
        m.yes_when_asked()
        m.run('MACHINE_WAIT_READY', ACTION='print')
        now, gate = seen[0]
        self.assertEqual(set(gate), {'action', 'state', 'missing', 'file',
                                     'confirm_id', 'message', 'since',
                                     'timeout', 'deadline', 'remaining'})
        self.assertEqual(gate['state'], 'waiting')
        self.assertIsNone(gate['confirm_id'])
        self.assertEqual(gate['action'], 'print')
        self.assertEqual(gate['missing'], ['plate_absent'])
        self.assertEqual(gate['since'], t0)
        self.assertEqual(gate['timeout'], 600.)
        self.assertEqual(gate['deadline'], t0 + 600.)
        self.assertAlmostEqual(gate['remaining'], t0 + 600. - now)
        self.assertIsNone(m.m1.get_status(m.reactor.now)['gate'])

    def test_gate_without_a_timeout_has_no_deadline(self):
        m = Machine(gate_timeout=0.)
        m.start_print()
        m.detector.present = False
        m.reactor.schedule(20., lambda: setattr(m.detector, 'present', True))
        seen = self._gate_seen(m, 5.)
        m.yes_when_asked()
        m.run('MACHINE_WAIT_READY', ACTION='print')
        gate = seen[0][1]
        self.assertEqual(gate['timeout'], 0.)
        self.assertIsNone(gate['deadline'])
        self.assertIsNone(gate['remaining'])

    def test_gate_remaining_counts_down(self):
        m = Machine(gate_timeout=60.)
        m.start_print()
        m.detector.present = False
        a = self._gate_seen(m, 10.)
        b = self._gate_seen(m, 30.)
        with self.assertRaises(CommandError):
            m.run('MACHINE_WAIT_READY', ACTION='print')
        self.assertLess(b[0][1]['remaining'], a[0][1]['remaining'])
        self.assertGreater(b[0][1]['remaining'], 0.)
        self.assertIsNone(m.m1.get_status(m.reactor.now)['gate'])

    def test_print_cancel_aborts_it(self):
        # KAN-382: pause_resume/cancel requests an abort, which every wait
        # checks for.
        m = Machine()
        m.start_print()
        m.detector.present = False
        m.reactor.schedule(5., lambda: setattr(m.gcode, 'abort',
                                               'Print cancelled'))
        with self.assertRaises(CommandError) as e:
            m.run('MACHINE_WAIT_READY', ACTION='print')
        self.assertIn('cancelled', str(e.exception))

    def test_job_ended_under_it_without_abort_support(self):
        m = Machine()
        m.start_print()
        m.detector.present = False
        m.reactor.schedule(5., lambda: m.ps.status.update(state='cancelled'))
        with self.assertRaises(CommandError):
            m.run('MACHINE_WAIT_READY', ACTION='print')

    def test_without_a_file_it_is_refused(self):
        # KAN-13018: PRINT_START as a macro. With a part missing or not.
        for present in (True, False):
            m = Machine()
            m.detector.present = present
            with self.assertRaises(CommandError) as e:
                m.run('MACHINE_WAIT_READY', ACTION='print')
            self.assertIn('Start a file to print', str(e.exception))
            self.assertEqual(m.reactor.pauses, 0)

    def test_typed_while_a_file_is_paused_it_is_refused(self):
        m = Machine()
        m.start_print()
        m.m1.v_sd = type('SD', (), {'is_cmd_from_sd': lambda s: False})()
        with self.assertRaises(CommandError):
            m.run('MACHINE_WAIT_READY', ACTION='print')

    def test_batch_mode_does_not_wait(self):
        m = Machine()
        m.printer.start_args['debugoutput'] = 'out'
        m.m1.batch = True
        m.detector.present = False
        m.run('MACHINE_WAIT_READY', ACTION='print')
        self.assertEqual(m.reactor.pauses, 0)


class TestStartQuestion(unittest.TestCase):
    """KAN-13018: after a wait for a person the start needs a fresh yes."""

    def waiting(self, **cfg):
        """A print start with the plate off, put back after 5 s."""
        m = Machine(**dict({'settle_time': 3., 'gate_timeout': 600.}, **cfg))
        m.ps.status['filename'] = 'jobs/benchy.gcode'
        m.start_print()
        m.detector.present = False
        m.reactor.schedule(5., lambda: setattr(m.detector, 'present', True))
        return m

    def run_gate(self, m):
        m.run('MACHINE_WAIT_READY', ACTION='print')

    def refused(self, m, confirm_id):
        with self.assertRaises(CommandError) as e:
            m.m1.confirm_start(confirm_id)
        return str(e.exception)

    def test_nobody_answers_nothing_heats_or_moves(self):
        m = self.waiting()
        targets = []

        def watch():
            targets.append([h.target for h in m.heaters.heaters.values()])
            m.reactor.schedule(1., watch)
        watch()
        t0 = m.reactor.now
        with self.assertRaises(CommandError) as e:
            self.run_gate(m)
        self.assertGreaterEqual(m.reactor.now - t0, 600.)
        # Older panels know the timeout by the first words
        self.assertTrue(str(e.exception).startswith(
            'Not ready to print after 10 min'))
        self.assertIn('nobody confirmed that the plate is empty',
                      str(e.exception))
        self.assertGreater(len(targets), 500)
        self.assertEqual(set(map(tuple, targets)), {(0., 0.)})
        self.assertEqual(m.heat_and_motion(), ([0., 0.], []))
        self.assertTrue(m.m1.get_status(0)['holding_still'])

    def test_the_question_in_status(self):
        m = self.waiting()
        display = m.m1.display = type('Display', (), {'message': 'before'})()
        asked = []
        m.yes_when_asked(asked)
        self.assertTrue(m.m1.get_status(0)['asks_before_start'])
        self.run_gate(m)
        gate = asked[0][1]
        self.assertEqual(gate['state'], 'confirm')
        # not empty: a client that reads only `missing` sees that it waits
        self.assertEqual(gate['missing'], ['start_unconfirmed'])
        self.assertEqual(gate['file'], 'jobs/benchy.gcode')
        self.assertIn('Is the plate empty?', gate['message'])
        self.assertIn('benchy.gcode', gate['message'])
        self.assertNotIn('jobs/', gate['message'])
        self.assertTrue(gate['confirm_id'])
        self.assertIsNone(m.gate())
        self.assertIsNone(display.message)
        self.assertFalse(m.m1.get_status(0)['holding_still'])

    def test_the_display_message_for_clients_that_do_not_know_the_gate(self):
        m = self.waiting()
        display = m.m1.display = type('Display', (), {'message': None})()
        seen = []
        for at in (2., 20.):
            m.reactor.schedule(at, lambda: seen.append(display.message))
        m.reactor.schedule(30., m.yes)
        self.run_gate(m)
        self.assertIn('Fit the build plate', seen[0])
        self.assertIn('Is the plate empty?', seen[1])

    def test_a_yes_given_before_the_question_is_refused(self):
        m = self.waiting()
        said = []
        m.reactor.schedule(2., lambda: said.append(
            self.refused(m, 'anything')))
        m.reactor.schedule(6., lambda: said.append(
            self.refused(m, 'anything')))
        with self.assertRaises(CommandError):
            self.run_gate(m)
        self.assertIn('Fit the build plate', said[0])
        self.assertIn('no longer open', said[1])

    def test_a_part_that_goes_missing_withdraws_the_question(self):
        m = self.waiting()
        ids, said = [], []
        m.reactor.schedule(10., lambda: ids.append(m.gate()['confirm_id']))
        m.reactor.schedule(12., lambda: setattr(m.detector, 'present', False))
        # in the half second before the gate has looked again
        m.reactor.schedule(12., lambda: said.append(self.refused(m, ids[0])))
        m.reactor.schedule(13., lambda: ids.append(m.gate()['confirm_id']))
        m.reactor.schedule(15., lambda: setattr(m.detector, 'present', True))
        m.reactor.schedule(22., lambda: ids.append(m.gate()['confirm_id']))
        # the yes to the first question, sent after the second was asked
        m.reactor.schedule(23., lambda: said.append(self.refused(m, ids[0])))
        with self.assertRaises(CommandError):
            self.run_gate(m)
        self.assertTrue(ids[0])
        self.assertIsNone(ids[1])
        self.assertTrue(ids[2])
        self.assertNotEqual(ids[0], ids[2])
        self.assertIn('Something is missing again', said[0])
        self.assertIn('no longer open', said[1])
        self.assertEqual(m.heat_and_motion(), ([0., 0.], []))

    def test_a_yes_is_void_if_a_part_goes_before_the_gate_acts(self):
        m = self.waiting()

        def yes_then_pull():
            m.yes()
            m.detector.present = False
        m.reactor.schedule(12., yes_then_pull)
        m.reactor.schedule(14., lambda: setattr(m.detector, 'present', True))
        with self.assertRaises(CommandError):
            self.run_gate(m)
        self.assertEqual(m.heat_and_motion(), ([0., 0.], []))

    def test_a_double_yes_counts_once(self):
        m = self.waiting()
        ids = []

        def both():
            ids.append(m.gate()['confirm_id'])
            m.yes(ids[0])
            m.yes(ids[0])
        m.reactor.schedule(12., both)
        self.run_gate(m)
        # the retry of a client whose answer got lost
        m.yes(ids[0])
        # and not for the next print
        m.detector.present = False
        m.reactor.schedule(2., lambda: setattr(m.detector, 'present', True))
        said = []
        m.reactor.schedule(10., lambda: said.append(self.refused(m, ids[0])))
        with self.assertRaises(CommandError):
            self.run_gate(m)
        self.assertEqual(len(said), 1)

    def test_no_print_waiting(self):
        m = Machine()
        self.assertIn('No print is waiting', self.refused(m, 'x'))
        self.assertIn('No print is waiting', self.refused(m, ''))

    def test_a_restart_forgets_the_wait(self):
        m = self.waiting()
        ids = []
        m.reactor.schedule(12., lambda: ids.append(m.gate()['confirm_id']))
        m.reactor.schedule(13., lambda: setattr(m.printer, 'shutdown', True))
        with self.assertRaises(CommandError):
            self.run_gate(m)
        self.assertEqual(m.heat_and_motion(), ([0., 0.], []))
        # Klipper comes up again
        m = Machine()
        self.assertIsNone(m.gate())
        self.assertEqual(m.m1.get_status(0)['activity'], 'idle')
        self.assertIn('No print is waiting', self.refused(m, ids[0]))

    def test_cancel_beats_a_yes_at_the_same_moment(self):
        # In either order: before the gate looks, both are there
        for yes_first in (True, False):
            m = self.waiting()
            sd = type('SD', (), {'pending': False})()
            sd.is_cmd_from_sd = lambda: True
            sd.is_cancel_pending = lambda: sd.pending
            m.m1.v_sd = sd
            said = []

            def cancel():
                sd.pending = True
                m.gcode.abort = 'Print cancelled'

            def both():
                confirm_id = m.gate()['confirm_id']
                if yes_first:
                    m.yes(confirm_id)
                    cancel()
                else:
                    cancel()
                    said.append(self.refused(m, confirm_id))
            m.reactor.schedule(12., both)
            with self.assertRaises(CommandError) as e:
                self.run_gate(m)
            self.assertIn('cancelled', str(e.exception))
            self.assertTrue(m.m1.get_status(0)['holding_still'])
            self.assertEqual(m.heat_and_motion(), ([0., 0.], []))
            if not yes_first:
                self.assertIn('being cancelled', said[0])

    def test_heat_from_before_the_start_goes_off(self):
        # A preheat, or the bed of a queued job
        m = self.waiting()
        m.heaters.heaters['heater_bed'].target = 60.
        m.heaters.heaters['extruder'].target = 150.
        seen = []
        m.reactor.schedule(1., lambda: seen.append(m.heat_and_motion()))
        m.reactor.schedule(12., m.yes)
        self.run_gate(m)
        self.assertEqual(seen, [([0., 0.], [])])

    def test_a_wait_for_the_printer_itself_is_not_asked_about(self):
        # Bed power back from a dropout, nobody touched anything
        m = Machine(settle_time=3.)
        m.start_print()
        m.zp.status.update(state='recovering')
        m.heaters.heaters['heater_bed'].target = 60.
        m.reactor.schedule(6., lambda: m.zp.status.update(state='ready'))
        t0 = m.reactor.now
        self.run_gate(m)
        self.assertLess(m.reactor.now - t0, 11.)
        self.assertFalse(m.m1.get_status(0)['holding_still'])

    def test_but_it_is_after_a_long_one(self):
        m = Machine(settle_time=3., gate_timeout=120.)
        m.start_print()
        m.zp.status.update(state='recovering')
        m.reactor.schedule(30., lambda: m.zp.status.update(state='ready'))
        with self.assertRaises(CommandError):
            self.run_gate(m)

    def test_bed_power_that_dropped_with_a_part_is_a_persons_wait(self):
        # The plate was put back a moment before the start: only the bed
        # power still says so
        m = Machine(settle_time=3., gate_timeout=120.)
        m.start_print()
        m.zp.status.update(state='powering')
        m.reactor.schedule(1., lambda: m.zp.status.update(state='ready'))
        with self.assertRaises(CommandError):
            self.run_gate(m)
        # and one that starts as the printer's own and becomes a person's
        m = Machine(settle_time=3., gate_timeout=120.)
        m.start_print()
        m.zp.status.update(state='recovering')
        m.reactor.schedule(2., lambda: setattr(m.detector, 'present', False))
        m.reactor.schedule(4., lambda: setattr(m.detector, 'present', True))
        m.reactor.schedule(5., lambda: m.zp.status.update(state='ready'))
        with self.assertRaises(CommandError):
            self.run_gate(m)

    def test_each_part_a_person_handles_is_asked_about(self):
        def column(m, there):
            m.zp.status.update(z='locked' if there else 'unlocked')

        def plate(m, there):
            m.detector.present = there

        def toolhead(m, there):
            m.mcu.non_critical_disconnected = not there

        def hotend(m, there):
            m.hotend.status['state'] = 'ntc' if there else 'detecting'

        def filament(m, there):
            m.filament.status['filament_detected'] = there
        for part in (column, plate, toolhead, hotend, filament):
            m = Machine(settle_time=1., gate_timeout=120.)
            m.start_print()
            part(m, False)
            m.reactor.schedule(2., lambda: part(m, True))
            asked = []
            m.yes_when_asked(asked)
            self.run_gate(m)
            self.assertEqual(len(asked), 1, part.__name__)

    def test_a_part_moved_at_the_gate_is_no_pause_and_no_runout(self):
        m = self.waiting()
        seen = []
        m.reactor.schedule(2., lambda: seen.append(
            (m.m1.start_waiting(), m.m1.plate_pull_recoverable())))
        m.yes_when_asked()
        self.assertFalse(m.m1.start_waiting())
        self.run_gate(m)
        self.assertEqual(seen, [(True, True)])
        self.assertFalse(m.m1.start_waiting())

    def test_still_until_the_next_file(self):
        # The cancel's PRINT_END, and a cancel pressed on the failed start
        # later, must not park
        for new_job in ('reset_file', 'printing'):
            m = self.waiting(gate_timeout=20.)
            with self.assertRaises(CommandError):
                self.run_gate(m)
            for state in ('error', 'cancelled'):
                m.ps.status['state'] = state
                m.poll()
                self.assertTrue(m.m1.get_status(0)['holding_still'])
            if new_job == 'reset_file':
                m.printer.handlers['virtual_sdcard:reset_file']()
            else:
                # M24 on the same file
                m.ps.status['state'] = 'printing'
                m.poll()
            self.assertFalse(m.m1.get_status(0)['holding_still'])


class FakeHomingMove:
    def __init__(self, z):
        self.z = z
        self.aborted = None

    def involves_z(self):
        return self.z

    def abort(self, reason):
        self.aborted = reason
        return True


class TestPlateLiftedAfterTheYes(unittest.TestCase):
    """A yes stands for the plate as it lies there, until Z is homed on it.
    The refitted plate's side of it is in TestHeatWait."""

    def started(self, asked=True):
        m = Machine(settle_time=1., gate_timeout=600.)
        m.m1.start_mark = type('Mark', (), {'variables': {'phase': ''}})()
        m.start_print()
        if asked:
            m.detector.present = False
            m.reactor.schedule(2., lambda: setattr(
                m.detector, 'present', True))
            m.yes_when_asked()
        m.run('MACHINE_WAIT_READY', ACTION='print')
        m.m1.start_mark.variables['phase'] = 'start'
        return m

    def home(self, m, z=True):
        move = FakeHomingMove(z)
        m.printer.handlers['homing:homing_move_begin'](move)
        return move.aborted

    def test_the_start_ends_at_its_z_home(self):
        m = self.started()
        m.lift()
        m.detector.present = True      # put down again at once
        self.assertIsNone(self.home(m, z=False))
        self.assertIn('lifted after the answer', self.home(m))
        self.assertTrue(m.m1.get_status(0)['holding_still'])
        self.assertTrue(m.m1.plate_pull_recoverable())

    def test_an_untouched_plate_is_homed_on(self):
        m = self.started()
        self.assertIsNone(self.home(m))
        self.assertFalse(m.m1.get_status(0)['holding_still'])

    def test_a_start_that_was_not_asked_about_is_as_before(self):
        m = self.started(asked=False)
        m.lift()
        self.assertIsNone(self.home(m))
        self.assertFalse(m.m1.get_status(0)['holding_still'])

    def test_after_the_home_and_in_the_print_it_is_as_before(self):
        # holding_still in a running print would keep PAUSE from pausing
        for closed_by in ('poll', 'heat wait'):
            m = self.started()
            m.m1.start_mark.variables['phase'] = 'home'
            if closed_by == 'poll':
                m.poll()
            else:
                m.heaters.heaters['heater_bed'].temp = 60.
                m.run('MACHINE_HEAT_WAIT', HEATER='heater_bed', MINIMUM=50)
            for phase in ('home', 'mesh', ''):
                m.m1.start_mark.variables['phase'] = phase
                m.lift()
                m.detector.present = True
                self.assertIsNone(self.home(m), (closed_by, phase))
                self.assertFalse(m.m1.get_status(0)['holding_still'],
                                 (closed_by, phase))

    def test_the_next_print_starts_clean(self):
        m = self.started()
        m.lift()
        m.detector.present = True
        m.printer.handlers['virtual_sdcard:reset_file']()
        self.assertFalse(m.m1.get_status(0)['holding_still'])
        m.run('MACHINE_WAIT_READY', ACTION='print')
        self.assertIsNone(self.home(m))

    def test_lifted_between_two_looks_of_the_gate(self):
        # Off and on again within half a second, with the yes in between
        m = Machine(settle_time=1., gate_timeout=60.)
        m.start_print()
        m.detector.present = False
        m.reactor.schedule(2., lambda: setattr(m.detector, 'present', True))
        ids = []

        def yes_lift_and_back():
            ids.append(m.gate()['confirm_id'])
            m.yes()
            m.lift()
            with self.assertRaises(CommandError) as e:
                m.yes(ids[0])
            self.assertIn('Fit the build plate', str(e.exception))
            m.detector.present = True
        m.reactor.schedule(10., yes_lift_and_back)
        m.reactor.schedule(15., lambda: ids.append(m.gate()['confirm_id']))
        with self.assertRaises(CommandError):
            m.run('MACHINE_WAIT_READY', ACTION='print')
        self.assertTrue(ids[0] and ids[1])
        self.assertNotEqual(ids[0], ids[1])
        self.assertEqual(m.heat_and_motion(), ([0., 0.], []))


class TestWhatRunsWhileWaiting(unittest.TestCase):
    def test_commands(self):
        runs = m1_machine.runs_while_waiting
        for name, params in (
                ('TURN_OFF_HEATERS', {}), ('M104', {'S': '0'}),
                ('M140', {'S': '0.0'}), ('M109', {}),
                ('SET_HEATER_TEMPERATURE', {'HEATER': 'extruder'}),
                ('SET_HEATER_TEMPERATURE', {'HEATER': 'extruder',
                                            'TARGET': '0'}),
                ('M107', {}), ('M106', {'S': '0'}), ('M106', {'S': '0.0'}),
                ('SET_LED', {'LED': 'a'}),
                ('LED_MODE', {'MODE': 'off'}), ('M105', {}), ('M114', {}),
                ('STATUS', {}), ('M117', {}), ('RESPOND', {})):
            self.assertTrue(runs(name, params), (name, params))
        for name, params in (
                ('M104', {'S': '200'}), ('M140', {'S': '60'}),
                ('M104', {'S': 'x'}), ('M104', {'S': 'nan'}),
                ('SET_HEATER_TEMPERATURE', {'TARGET': '1'}), ('G28', {}),
                ('G1', {'X': '1'}), ('LOAD_FILAMENT', {}), ('RESUME', {}),
                ('PAUSE', {}), ('SDCARD_PRINT_FILE', {}), ('M106', {}),
                ('M106', {'S': '255'}), ('M106', {'S': '10'}),
                ('M106', {'S': ''}),
                ('SAVE_CONFIG', {}), ('MACHINE_WAIT_READY', {})):
            self.assertFalse(runs(name, params), (name, params))


class TestNoPlateClearedGate(unittest.TestCase):
    def test_the_next_print_does_not_wait_for_the_plate(self):
        # The plate-cleared gate was removed (Harry, 2026-12-02): it gave
        # false positives. A finished print leaves nothing missing.
        for state in ('complete', 'cancelled', 'error'):
            m = Machine()
            m.start_print()
            m.poll()            # printing, past PRINT_START
            m.ps.status['state'] = state
            m.poll()
            self.assertEqual(m.m1.get_status(0)['missing']['print'], [],
                             state)
            if state != 'error':
                # no longer held at 'complete' until the plate is cleared
                self.assertEqual(m.m1.get_status(0)['activity'], 'idle',
                                 state)
        self.assertNotIn('plate_not_cleared', m1_machine.REASONS)
        self.assertNotIn('MACHINE_PLATE_CLEAR', m.gcode.commands)


class TestPauseAndResume(unittest.TestCase):
    def paused(self, reason, **kw):
        m = Machine(**kw)
        m.heaters.heaters['heater_bed'].target = 60.
        m.heaters.heaters['extruder'].target = 215.
        m.start_print()
        m.poll()
        m.pr.is_paused = True
        m.ps.status['state'] = 'paused'
        m.run('MACHINE_PAUSED', REASON=reason, FAN=0.6)
        return m

    def test_job_targets_survive_the_zeroing(self):
        m = self.paused('plate_removed')
        m.heaters.heaters['heater_bed'].target = 0.
        m.detector.present = False
        m.poll()
        self.assertEqual(m.m1.job_targets, {'bed': 60., 'hotend': 215.})
        self.assertEqual(m.m1.saved_fan, 0.6)

    def test_plate_pause_prompt_follows_the_machine(self):
        m = self.paused('plate_removed')
        m.detector.present = False
        m.poll()
        text = m.last_prompt_text()
        self.assertIn('prompt_begin Build plate removed', text)
        self.assertIn('prompt_text - Fit the build plate', text)
        self.assertNotIn('prompt_footer_button Resume|RESUME|primary', text)
        m.detector.present = True
        m.poll()
        text = m.last_prompt_text()
        self.assertIn('prompt_footer_button Resume|RESUME|primary', text)
        # Unchanged state, no new prompt.
        n = len(m.prompts())
        m.poll()
        self.assertEqual(len(m.prompts()), n)

    def test_user_pause_has_no_prompt_until_resume_is_refused(self):
        m = self.paused('user')
        m.zp.status.update(z='unlocked', state='unlocked')
        m.poll()
        self.assertEqual(m.prompts(), [])
        with self.assertRaises(CommandError) as e:
            m.run('MACHINE_REQUIRE', ACTION='resume')
        self.assertIn('Lock the Z column', str(e.exception))
        self.assertIn('prompt_text - Lock the Z column: push the locking'
                      ' lever down', m.last_prompt_text())
        m.zp.status.update(z='locked', state='ready')
        m.poll()
        self.assertIn('prompt_footer_button Resume|RESUME|primary',
                      m.last_prompt_text())

    def test_require_rides_out_a_starting_bed_power_path(self):
        m = self.paused('column_unlocked')
        m.zp.status.update(state='powering')
        m.reactor.schedule(1., lambda: m.zp.status.update(state='ready'))
        m.run('MACHINE_REQUIRE', ACTION='resume', WAIT=3)

    def test_require_does_not_wait_for_a_part_to_be_fitted(self):
        # KAN-13018: fitting it is not the answer. Resume is refused and is
        # pressed again.
        m = self.paused('plate_removed')
        m.detector.present = False
        m.reactor.schedule(1., lambda: setattr(m.detector, 'present', True))
        with self.assertRaises(CommandError):
            m.run('MACHINE_REQUIRE', ACTION='resume', WAIT=3)
        self.assertEqual(m.reactor.pauses, 0)

    def test_resume_after_a_toolhead_swap(self):
        m = Machine()
        m.start_print()
        m.run('MACHINE_WAIT_READY', ACTION='print')
        m.poll()
        m.pr.is_paused = True
        m.run('MACHINE_PAUSED', REASON='toolhead_disconnected')
        m.hotend.status['state'] = 'pt1000'
        m.run('MACHINE_REQUIRE', ACTION='resume')

    def test_a_second_pause_keeps_the_first_reason_and_fan(self):
        m = self.paused('plate_removed')
        m.run('MACHINE_PAUSED', REASON='toolhead_disconnected', FAN=0.)
        self.assertEqual(m.m1.pause_reason, 'plate_removed')
        self.assertEqual(m.m1.saved_fan, 0.6)

    def test_an_event_reason_replaces_user(self):
        m = self.paused('user')
        m.run('MACHINE_PAUSED', REASON='plate_removed')
        self.assertEqual(m.m1.pause_reason, 'plate_removed')

    def test_resumed_ends_only_its_own_prompt(self):
        m = self.paused('plate_removed')
        m.run('MACHINE_RESUMED')
        self.assertEqual(m.prompts()[-1], '// action:prompt_end')
        self.assertIsNone(m.m1.pause_reason)
        n = len(m.prompts())
        m.run('MACHINE_RESUMED')
        self.assertEqual(len(m.prompts()), n)

    def test_bed_goes_off_after_a_long_pause(self):
        m = self.paused('user', pause_bed_off_time=1800.)
        bed = m.heaters.heaters['heater_bed']
        m.reactor.now += 1799.
        m.poll()
        self.assertEqual(bed.target, 60.)
        m.reactor.now += 2.
        m.poll()
        self.assertEqual(bed.target, 0.)
        self.assertEqual(m.m1.job_targets['bed'], 60.)

    def test_job_end_clears_the_pause(self):
        m = self.paused('plate_removed')
        m.pr.is_paused = False
        m.ps.status['state'] = 'cancelled'
        m.poll()
        self.assertIsNone(m.m1.pause_reason)
        self.assertEqual(m.prompts()[-1], '// action:prompt_end')


class TestPauseCoolDown(unittest.TestCase):
    """Harry, 2026-11-04: PAUSE turns the hot end off. A part fan that was
    on stays at the print's speed (never spun up) until the nozzle is below
    the ooze point, then stops."""

    def paused(self, temp=215., fan=0.4, **kw):
        m = Machine(**kw)
        he = m.heaters.heaters['extruder']
        he.temp, he.target = temp, 215.
        m.start_print()
        m.poll()
        m.pr.is_paused = True
        m.ps.status['state'] = 'paused'
        he.target = 0.          # PAUSE's M104 S0
        m.run('MACHINE_PAUSED', REASON='user', FAN=fan)
        return m, he

    def fan_off_times(self, m):
        return [t for t, s in m.gcode.run if s == 'M107']

    def test_fan_keeps_its_speed_until_the_nozzle_is_cool(self):
        m, he = self.paused()
        # Nothing sent: the fan carries on at the print's speed.
        self.assertEqual(m.gcode.scripts, [])
        self.assertTrue(m.m1.get_status(0)['cooling'])
        he.temp = 161.
        m.poll()
        self.assertEqual(self.fan_off_times(m), [])
        he.temp = 139.
        m.poll()
        self.assertEqual(len(self.fan_off_times(m)), 1)
        self.assertFalse(m.m1.get_status(0)['cooling'])
        m.poll()
        self.assertEqual(len(self.fan_off_times(m)), 1)
        # The print's own speed is still what RESUME puts back.
        self.assertEqual(m.m1.saved_fan, 0.4)

    def test_a_fan_that_was_off_is_not_turned_on(self):
        m, he = self.paused(fan=0.)
        self.assertEqual(m.gcode.scripts, ['M107'])
        self.assertFalse(m.m1.get_status(0)['cooling'])

    def test_the_ooze_point_is_the_nozzle_wipes(self):
        # One number for "the nozzle no longer oozes": the wipe's.
        m, he = self.paused(sections={'nozzle_wipe_smart':
                                      {'fan_off_temp': 150.}})
        self.assertEqual(m.m1.pause_cool_temp, 150.)
        self.assertEqual(Machine().m1.pause_cool_temp, 160.)

    def test_a_cool_nozzle_turns_the_fan_off_at_once(self):
        m, he = self.paused(temp=100.)
        self.assertEqual(m.gcode.scripts[-1], 'M107')
        self.assertFalse(m.m1.get_status(0)['cooling'])

    def test_no_fan_with_the_toolhead_gone(self):
        m = Machine()
        m.heaters.heaters['extruder'].temp = 215.
        m.start_print()
        m.pr.is_paused = True
        m.mcu.non_critical_disconnected = True
        m.run('MACHINE_PAUSED', REASON='toolhead_disconnected', FAN=0.4)
        self.assertFalse(m.m1.get_status(0)['cooling'])

    def test_waits_for_the_gcode_lock(self):
        m, he = self.paused()
        he.temp = 100.
        m.gcode.busy = True
        m.poll()
        self.assertEqual(self.fan_off_times(m), [])
        m.gcode.busy = False
        m.poll()
        self.assertEqual(len(self.fan_off_times(m)), 1)

    def test_ends_when_the_hot_end_is_heated_again(self):
        # A filament load or a purge while paused: the fan must not fight it.
        m, he = self.paused()
        he.target = 230.
        m.poll()
        self.assertEqual(len(self.fan_off_times(m)), 1)

    def test_ends_after_the_longest_time(self):
        m, he = self.paused(pause_cool_max_time=600.)
        m.reactor.now += 599.
        m.poll()
        self.assertEqual(self.fan_off_times(m), [])
        m.reactor.now += 2.
        m.poll()
        self.assertEqual(len(self.fan_off_times(m)), 1)

    def test_resume_takes_the_fan_back(self):
        # RESUME sets the print's speed itself; a later poll must not stop it.
        m, he = self.paused()
        m.run('MACHINE_RESUMED')
        m.pr.is_paused = False
        he.temp = 100.
        m.poll()
        self.assertEqual(self.fan_off_times(m), [])

    def test_can_be_disabled(self):
        m, he = self.paused(pause_cool_temp=0.)
        self.assertEqual(m.gcode.scripts[-1], 'M107')

    def test_a_second_pause_does_not_restart_it(self):
        m, he = self.paused()
        n = len(m.gcode.scripts)
        m.run('MACHINE_PAUSED', REASON='plate_removed')
        self.assertEqual(len(m.gcode.scripts), n)


class TestToolheadHotplug(unittest.TestCase):
    """Is a toolhead connect a toolhead plugged in (load its filament) or
    the toolhead MCU coming up at a Klipper start (do nothing)?"""

    def connect(self, m):
        m.run('MACHINE_TOOLHEAD_CONNECTED')
        return m.m1.get_status(0)['toolhead_hotplug']

    def test_the_connect_at_a_klipper_start(self):
        m = Machine()
        m.mcu.non_critical_disconnected = True      # deferred
        m.poll()
        m.reactor.now += 2.
        m.mcu.non_critical_disconnected = False
        self.assertFalse(self.connect(m))

    def test_unplugged_and_plugged_back_in(self):
        m = Machine()
        self.assertFalse(self.connect(m))
        m.reactor.now += 100.
        m.mcu.non_critical_disconnected = True
        m.poll()
        m.reactor.now += 30.
        m.mcu.non_critical_disconnected = False
        self.assertTrue(self.connect(m))

    def test_first_plugged_in_after_the_start(self):
        # Booted with no toolhead; it is plugged in a minute later.
        m = Machine(toolhead_startup_grace=15.)
        m.mcu.non_critical_disconnected = True
        m.poll()
        m.reactor.now += 60.
        m.mcu.non_critical_disconnected = False
        self.assertTrue(self.connect(m))

    def test_once_per_plug_in(self):
        m = Machine()
        self.connect(m)
        m.mcu.non_critical_disconnected = True
        m.poll()
        m.mcu.non_critical_disconnected = False
        self.assertTrue(self.connect(m))
        self.assertFalse(self.connect(m))


class TestHeatWait(unittest.TestCase):
    def test_returns_at_temperature(self):
        m = Machine()
        bed = m.heaters.heaters['heater_bed']
        bed.target = 60.
        m.reactor.schedule(10., lambda: setattr(bed, 'temp', 59.5))
        m.run('MACHINE_HEAT_WAIT', HEATER='heater_bed', MINIMUM=59)

    def test_plate_pulled_ends_the_bed_wait(self):
        # Audit F12: TEMPERATURE_WAIT on a bed whose plate was pulled (the
        # detector zeroes the target too) never finishes.
        m = Machine()
        bed = m.heaters.heaters['heater_bed']
        bed.target = 60.
        m.reactor.schedule(5., lambda: setattr(m.detector, 'present', False))
        with self.assertRaises(CommandError) as e:
            m.run('MACHINE_HEAT_WAIT', HEATER='heater_bed', MINIMUM=59)
        self.assertIn('Fit the build plate', str(e.exception))

    def test_target_zeroed_ends_it(self):
        m = Machine()
        bed = m.heaters.heaters['heater_bed']
        bed.target = 60.
        m.reactor.schedule(5., lambda: setattr(bed, 'target', 0.))
        with self.assertRaises(CommandError):
            m.run('MACHINE_HEAT_WAIT', HEATER='heater_bed', MINIMUM=59)

    def pull_during_rehome_wait(self, refit_at=30.):
        """PRINT_START's first bed wait (REHOME=): the plate comes off at
        5 s, which zeroes the bed (the detector), and goes back at refit_at."""
        m = Machine(settle_time=3.)
        bed = m.heaters.heaters['heater_bed']
        bed.target = 60.
        m.reactor.schedule(5., lambda: (
            setattr(m.detector, 'present', False),
            setattr(bed, 'target', 0.)))
        if refit_at is not None:
            m.reactor.schedule(refit_at, lambda: setattr(
                m.detector, 'present', True))
        return m, bed

    def test_plate_pull_in_print_start_is_waited_out(self):
        # bradawl, 2026-12-02: the plate came off in PRINT_START's bed wait
        # and the print ended ("heater_bed was turned off while waiting")
        m, bed = self.pull_during_rehome_wait()

        def hot():
            # Only gets hot once the target is back
            if bed.target >= 60.:
                bed.temp = 60.
            else:
                m.reactor.schedule(1., hot)
        m.reactor.schedule(40., hot)
        hotend = m.heaters.heaters['extruder']
        hotend.temp = hotend.target = 130.
        seen = []
        m.reactor.schedule(20., lambda: seen.append(m.heat_and_motion()))
        asked = []
        m.yes_when_asked(asked)
        t0 = m.reactor.now
        m.run('MACHINE_HEAT_WAIT', HEATER='heater_bed', MINIMUM=59,
              REHOME='_PRINT_START_REHOME_Z')
        self.assertEqual(bed.target, 60.)
        self.assertIn('_PRINT_START_REHOME_Z', m.gcode.scripts)
        # back on at 30 s, settled for 3 s, before Z was homed again
        self.assertGreaterEqual(m.reactor.now - t0, 40.)
        # KAN-13018: cold and still while it waits, the hot end too, and the
        # refitted plate alone does not start it again
        self.assertEqual(seen, [([0., 0.], [])])
        self.assertEqual(len(asked), 1)
        self.assertGreaterEqual(asked[0][0] - t0, 33.)
        self.assertEqual(hotend.target, 130.)
        text = "\n".join(m.gcode.out)
        self.assertIn('Build plate removed: fit it again', text)
        self.assertIn('Plate back: heater_bed to 60 C again', text)

    def test_plate_not_refitted_ends_it_after_the_gate_timeout(self):
        m, bed = self.pull_during_rehome_wait(refit_at=None)
        with self.assertRaises(CommandError) as e:
            m.run('MACHINE_HEAT_WAIT', HEATER='heater_bed', MINIMUM=59,
                  REHOME='_PRINT_START_REHOME_Z')
        self.assertIn('Not ready to print after 30 min: Fit the build plate',
                      str(e.exception))
        self.assertNotIn('_PRINT_START_REHOME_Z', m.gcode.scripts)

    def test_plate_refitted_and_nobody_answers(self):
        # KAN-13018: it stays cold, does not home and ends itself
        m, bed = self.pull_during_rehome_wait()
        m.heaters.heaters['extruder'].target = 130.
        with self.assertRaises(CommandError) as e:
            m.run('MACHINE_HEAT_WAIT', HEATER='heater_bed', MINIMUM=59,
                  REHOME='_PRINT_START_REHOME_Z')
        self.assertIn('nobody confirmed', str(e.exception))
        self.assertEqual(m.heat_and_motion(), ([0., 0.], []))
        self.assertTrue(m.m1.get_status(0)['holding_still'])

    def test_z_is_homed_with_the_hot_end_warm_again(self):
        # It cooled during the wait: the home would measure a shorter nozzle
        m, bed = self.pull_during_rehome_wait()
        hotend = m.heaters.heaters['extruder']
        hotend.temp, hotend.target = 30., 130.
        homed_at = []
        run = m.gcode.run_script_from_command

        def spy(script):
            if script == '_PRINT_START_REHOME_Z':
                homed_at.append(hotend.temp)
            run(script)
        m.gcode.run_script_from_command = spy

        def warm():
            if hotend.target >= 130. and hotend.temp < 130.:
                hotend.temp += 10.
            if homed_at:
                bed.temp = 60.
            m.reactor.schedule(1., warm)
        warm()
        m.yes_when_asked()
        m.run('MACHINE_HEAT_WAIT', HEATER='heater_bed', MINIMUM=59,
              REHOME='_PRINT_START_REHOME_Z')
        self.assertEqual(len(homed_at), 1)
        self.assertGreaterEqual(homed_at[0], 125.)

    def reheat_after_the_yes(self, **cfg):
        """The plate was refitted and somebody said yes: the hot end, cold,
        gets 1 C warmer a second."""
        m = Machine(**dict({'settle_time': 3., 'gate_timeout': 600.}, **cfg))
        hotend = m.heaters.heaters['extruder']
        hotend.temp, hotend.target = 30., 130.
        m.heaters.heaters['heater_bed'].target = 60.

        def warm():
            if hotend.target >= 130. and hotend.temp < 130.:
                hotend.temp += 1.
            m.reactor.schedule(1., warm)
        warm()
        m.reactor.schedule(5., lambda: m.lift(back_after=5.))
        asked = []
        m.yes_when_asked(asked)
        return m, asked

    def wait_for_bed(self, m):
        m.run('MACHINE_HEAT_WAIT', HEATER='heater_bed', MINIMUM=59,
              REHOME='_PRINT_START_REHOME_Z')

    def test_plate_lifted_again_while_the_hot_end_warms_up(self):
        # However short: one second, and less than the time between two looks
        for off_for in (1., 0.1):
            m, asked = self.reheat_after_the_yes()
            m.reactor.schedule(40., lambda: m.lift(back_after=off_for))
            seen = []
            m.reactor.schedule(43., lambda: seen.append(m.heat_and_motion()))
            with self.assertRaises(CommandError) as e:
                self.wait_for_bed(m)
            self.assertIn('nobody confirmed', str(e.exception))
            self.assertEqual(len(asked), 1)
            # cold again at once, no Z home, and no parking at the end
            self.assertEqual(seen, [([0., 0.], [])])
            self.assertEqual(m.heat_and_motion(), ([0., 0.], []))
            self.assertTrue(m.m1.get_status(0)['holding_still'])

    def test_and_a_second_yes_goes_on(self):
        m, asked = self.reheat_after_the_yes()
        bed = m.heaters.heaters['heater_bed']
        m.reactor.schedule(40., lambda: m.lift(back_after=1.))
        m.reactor.schedule(42., lambda: m.yes_when_asked(asked))
        homed = []
        run = m.gcode.run_script_from_command

        def spy(script):
            if script == '_PRINT_START_REHOME_Z':
                homed.append(m.reactor.now)
                bed.temp = 60.
            run(script)
        m.gcode.run_script_from_command = spy
        self.wait_for_bed(m)
        self.assertEqual(len(asked), 2)
        self.assertNotEqual(asked[0][1]['confirm_id'],
                            asked[1][1]['confirm_id'])
        self.assertEqual(len(homed), 1)
        self.assertGreater(homed[0], asked[1][0])
        self.assertFalse(m.m1.get_status(0)['holding_still'])

    def test_column_unlocked_and_locked_while_it_warms_up(self):
        # z_power turns the bed off with it, which outlasts the moment
        m, asked = self.reheat_after_the_yes()
        m.reactor.schedule(40.1, lambda: setattr(
            m.heaters.heaters['heater_bed'], 'target', 0.))
        with self.assertRaises(CommandError):
            self.wait_for_bed(m)
        self.assertNotIn('_PRINT_START_REHOME_Z', m.gcode.scripts)

    def test_plate_lifted_on_the_way_to_the_z_home(self):
        # After the last look and before the Z move
        m, asked = self.reheat_after_the_yes()
        moves = []

        def home(script):
            if script == '_PRINT_START_REHOME_Z':
                m.lift()
                m.detector.present = True
                move = FakeHomingMove(True)
                m.printer.handlers['homing:homing_move_begin'](move)
                moves.append(move.aborted)
                raise CommandError("Homing aborted: %s" % (move.aborted,))
        m.gcode.run_script_from_command = home
        with self.assertRaises(CommandError):
            self.wait_for_bed(m)
        self.assertIn('lifted after the answer', moves[0])
        self.assertTrue(m.m1.get_status(0)['holding_still'])

    def test_toolhead_taken_off_with_the_plate_ends_the_start(self):
        m, bed = self.pull_during_rehome_wait()
        m.reactor.schedule(10., lambda: setattr(
            m.mcu, 'non_critical_disconnected', True))
        t0 = m.reactor.now
        with self.assertRaises(CommandError) as e:
            m.run('MACHINE_HEAT_WAIT', HEATER='heater_bed', MINIMUM=59,
                  REHOME='_PRINT_START_REHOME_Z')
        self.assertIn('Connect the toolhead', str(e.exception))
        self.assertLess(m.reactor.now - t0, 12.)

    def test_a_rehome_that_leaves_z_unknown_is_an_error(self):
        # Never round and round: homing again must give a height
        m, bed = self.pull_during_rehome_wait()
        m.yes_when_asked()
        guard = Status(z_known=False)
        m.printer.objects['contact_guard'] = guard
        m.reactor.schedule(4., lambda: None)
        guard.status['z_known'] = True
        m.reactor.schedule(5., lambda: guard.status.update(z_known=False))
        with self.assertRaises(CommandError) as e:
            m.run('MACHINE_HEAT_WAIT', HEATER='heater_bed', MINIMUM=59,
                  REHOME='_PRINT_START_REHOME_Z')
        self.assertIn('height is still not known', str(e.exception))
        self.assertEqual(m.gcode.scripts.count('_PRINT_START_REHOME_Z'), 1)

    def test_without_rehome_a_pull_still_ends_the_wait(self):
        m, bed = self.pull_during_rehome_wait()
        with self.assertRaises(CommandError):
            m.run('MACHINE_HEAT_WAIT', HEATER='heater_bed', MINIMUM=59)

    def test_which_print_start_phases_put_a_pull_right(self):
        m = Machine()
        for phase, ok in (('', False), ('start', True), ('home_z', True),
                          ('save_config', True), ('bed_wait', False),
                          ('mesh', False), ('dock', False)):
            m.m1.start_mark = type('Mark', (), {'variables': {
                'phase': phase}})()
            self.assertEqual(m.m1.plate_pull_recoverable(), ok, phase)

    def test_toolhead_pulled_ends_the_hotend_wait(self):
        m = Machine()
        he = m.heaters.heaters['extruder']
        he.target = 215.
        m.reactor.schedule(5., lambda: setattr(
            m.mcu, 'non_critical_disconnected', True))
        with self.assertRaises(CommandError) as e:
            m.run('MACHINE_HEAT_WAIT', HEATER='extruder', MINIMUM=214)
        self.assertIn('Connect the toolhead', str(e.exception))

    def test_the_bed_does_not_need_the_toolhead(self):
        m = Machine()
        bed = m.heaters.heaters['heater_bed']
        bed.target = 60.
        m.mcu.non_critical_disconnected = True
        m.reactor.schedule(5., lambda: setattr(bed, 'temp', 60.))
        m.run('MACHINE_HEAT_WAIT', HEATER='heater_bed', MINIMUM=59)

    def test_times_out_with_a_clear_error(self):
        # A heater that never gets there (held, or cannot gain) used to wait
        # for ever. The default is 15 min.
        m = Machine()
        bed = m.heaters.heaters['heater_bed']
        bed.target = 60.
        t0 = m.reactor.now
        with self.assertRaises(CommandError) as e:
            m.run('MACHINE_HEAT_WAIT', HEATER='heater_bed', MINIMUM=59)
        self.assertIn('heater_bed did not reach 59 C within 15 min',
                      str(e.exception))
        self.assertIn('at 25.0 C, target 60 C', str(e.exception))
        self.assertGreaterEqual(m.reactor.now - t0, 900.)
        self.assertLess(m.reactor.now - t0, 902.)

    def test_timeout_is_configurable_and_a_command_option(self):
        m = Machine(heat_timeout=30.)
        he = m.heaters.heaters['extruder']
        he.target = 215.
        t0 = m.reactor.now
        with self.assertRaises(CommandError) as e:
            m.run('MACHINE_HEAT_WAIT', HEATER='extruder', MINIMUM=214)
        self.assertIn('within 30 s', str(e.exception))
        self.assertLess(m.reactor.now - t0, 32.)
        t0 = m.reactor.now
        with self.assertRaises(CommandError):
            m.run('MACHINE_HEAT_WAIT', HEATER='extruder', MINIMUM=214,
                  TIMEOUT=10)
        self.assertLess(m.reactor.now - t0, 12.)

    def test_arriving_before_the_timeout_is_not_an_error(self):
        m = Machine(heat_timeout=30.)
        bed = m.heaters.heaters['heater_bed']
        bed.target = 60.
        m.reactor.schedule(25., lambda: setattr(bed, 'temp', 59.5))
        m.run('MACHINE_HEAT_WAIT', HEATER='heater_bed', MINIMUM=59)

    def test_zero_timeout_waits_as_before(self):
        m = Machine(heat_timeout=0.)
        bed = m.heaters.heaters['heater_bed']
        bed.target = 60.
        m.reactor.schedule(5000., lambda: setattr(bed, 'temp', 59.5))
        m.run('MACHINE_HEAT_WAIT', HEATER='heater_bed', MINIMUM=59)

    def test_plate_pulled_still_ends_it_before_the_timeout(self):
        m = Machine(heat_timeout=300.)
        bed = m.heaters.heaters['heater_bed']
        bed.target = 60.
        t0 = m.reactor.now
        m.reactor.schedule(5., lambda: setattr(m.detector, 'present', False))
        with self.assertRaises(CommandError) as e:
            m.run('MACHINE_HEAT_WAIT', HEATER='heater_bed', MINIMUM=59)
        self.assertIn('Fit the build plate', str(e.exception))
        self.assertLess(m.reactor.now - t0, 10.)

    def test_abortable(self):
        m = Machine()
        he = m.heaters.heaters['extruder']
        he.target = 215.
        m.reactor.schedule(3., lambda: setattr(m.gcode, 'abort', 'cancel'))
        with self.assertRaises(CommandError):
            m.run('MACHINE_HEAT_WAIT', HEATER='extruder', MINIMUM=214)


class TestBedFaultPrompt(unittest.TestCase):
    """KAN-3387: _Z_POWER_FAULT's "Bed power fault" prompt (a macro's, not
    this module's) used to outlive the fault. It ends when the fault clears,
    which is z_power's state leaving 'fault' (Z_POWER_RESET)."""

    def fault(self, m):
        m.zp.status.update(state='fault', reason='over current')
        m.poll()

    def clear(self, m):
        m.zp.status.update(state='ready', reason='')
        m.poll()

    def test_the_prompt_ends_when_the_fault_clears(self):
        m = Machine()
        self.fault(m)
        # what the macro shows
        m.gcode.respond_raw('// action:prompt_begin Bed power fault')
        self.assertEqual(m.gcode.out[-1],
                         '// action:prompt_begin Bed power fault')
        self.poll_and_check_none(m)
        self.clear(m)
        self.assertEqual(m.prompts()[-1], '// action:prompt_end')

    def poll_and_check_none(self, m):
        m.poll()
        self.assertNotIn('// action:prompt_end', m.gcode.out)

    def test_a_standing_fault_ends_nothing(self):
        m = Machine()
        self.fault(m)
        m.poll()
        m.reactor.now += 30.
        m.poll()
        self.assertEqual(m.prompts(), [])

    def test_no_fault_no_prompt_end(self):
        m = Machine()
        m.poll()
        self.clear(m)
        self.assertEqual(m.prompts(), [])

    def test_only_the_clearing_ends_it_once(self):
        m = Machine()
        self.fault(m)
        self.clear(m)
        self.clear(m)
        m.poll()
        self.assertEqual(m.prompts().count('// action:prompt_end'), 1)
        self.fault(m)
        self.clear(m)
        self.assertEqual(m.prompts().count('// action:prompt_end'), 2)

    def test_a_paused_print_gets_its_own_prompt_back(self):
        # Paused for the plate when the fault came: the checklist lists it,
        # and when it clears the checklist is shown again, Resume now there.
        m = Machine()
        m.start_print()
        m.poll()
        m.pr.is_paused = True
        m.ps.status['state'] = 'paused'
        m.detector.present = False
        m.run('MACHINE_PAUSED', REASON='plate_removed')
        self.fault(m)
        text = m.last_prompt_text()
        self.assertIn('prompt_text - Bed power fault: check the bed and its'
                      ' cable, then run Z_POWER_RESET', text)
        m.detector.present = True
        m.poll()
        self.assertNotIn('prompt_footer_button Resume|RESUME|primary',
                         m.last_prompt_text())
        self.clear(m)
        out = m.prompts()
        end = len(out) - 1 - out[::-1].index('// action:prompt_end')
        self.assertIn('// action:prompt_footer_button Resume|RESUME|primary',
                      out[end:])
        self.assertEqual(out[-1], '// action:prompt_show')


class TestToolheadRemovedIsNotABedFault(unittest.TestCase):
    """KAN-5663: z_power's state 'toolhead_removed' reads as one thing, the
    toolhead, never as bed_power_fault."""
    def removed(self):
        m = Machine()
        m.zp.status.update(state='toolhead_removed',
                           reason=z_power.REMOVED_REASON)
        m.mcu.non_critical_disconnected = True
        return m

    def test_the_fault_list_has_the_toolhead_only(self):
        m = self.removed()
        c = m.m1.conditions(0)
        self.assertEqual(c['toolhead'], 'disconnected')
        self.assertEqual(c['bed_power'], 'toolhead_removed')
        self.assertEqual(c['bed_power_reason'], z_power.REMOVED_REASON)
        self.assertEqual(m.m1.faults(c), ['toolhead_disconnected'])
        self.assertNotIn('bed_power_fault', m.m1.faults(c))

    def test_nothing_asks_for_a_bed_reset(self):
        m = self.removed()
        st = m.m1.get_status(0)
        for action, miss in st['missing'].items():
            self.assertNotIn('bed_power_fault', miss, action)
            self.assertNotIn('bed_power_starting', miss, action)
        self.assertEqual(st['missing']['print'], ['toolhead_disconnected'])
        self.assertEqual(m.prompts(), [])

    def test_a_latched_load_cell_fault_is_a_fault(self):
        m = Machine()
        self.assertEqual(m.m1.faults(m.m1.conditions(0)), [])
        m.lc_fault = "the load cell reads -8388000 counts at rest"
        c = m.m1.conditions(0)
        self.assertEqual(m.m1.faults(c), ['load_cell_fault'])
        st = m.m1.get_status(0)
        self.assertIn('load_cell_fault', st['missing']['print'])
        self.assertIn('load_cell_fault', st['missing']['home_z'])
        m.lc_fault = None
        self.assertEqual(m.m1.faults(m.m1.conditions(0)), [])

    def test_a_real_bed_fault_is_unchanged(self):
        m = Machine()
        m.zp.status.update(state='fault', reason=z_power.DROPPED_REASON)
        c = m.m1.conditions(0)
        self.assertEqual(m.m1.faults(c), ['bed_power_fault'])

    def test_the_toolhead_back_clears_it(self):
        m = self.removed()
        m.mcu.non_critical_disconnected = False
        m.zp.status.update(state='ready', reason='')
        self.assertEqual(m.m1.faults(m.m1.conditions(0)), [])


class TestFilePrinting(unittest.TestCase):
    """What filament_switch_sensor asks: is a print file printing?"""
    def test_cases(self):
        m = Machine()
        m.idle.status['state'] = 'Printing'      # toolhead motion
        self.assertFalse(m.m1.file_printing(0))
        m.ps.status['state'] = 'printing'
        self.assertTrue(m.m1.file_printing(0))
        m.pr.is_paused = True
        self.assertFalse(m.m1.file_printing(0))


class TestBedPowerFaultReason(unittest.TestCase):
    """KAN-3334: the panel reads z_power's reason as bed_power_reason and
    'bed_power_fault' from faults(); the reason is one plain sentence."""
    def fault_machine(self, fault, fault_reason):
        m = Machine()
        _state, reason, _en = z_power.decide('locked', True, fault, False,
                                             fault_reason)
        m.zp.status.update(state='fault', reason=reason)
        return m

    def test_pgood_drop_reads_as_one_plain_sentence(self):
        m = self.fault_machine('PGOOD dropped (eFuse tripped, peak 2.10 A'
                               ' over 2 s)', z_power.DROPPED_REASON)
        c = m.m1.conditions(0)
        self.assertEqual(c['bed_power'], 'fault')
        self.assertEqual(c['bed_power_reason'], z_power.DROPPED_REASON)
        self.assertEqual(c['bed_power_reason'],
                         "Bed power cut out. Check the plate is seated and"
                         " its connector is clean, then reset bed power.")
        for engineering in ('0.00 A', 'PGOOD', 'eFuse'):
            self.assertNotIn(engineering, c['bed_power_reason'])
        self.assertIn('bed_power_fault', m.m1.faults(c))

    def test_did_not_come_back_after_a_reset(self):
        m = self.fault_machine('PGOOD did not rise after the reset within'
                               ' 2.00s (0.00 A peak)',
                               z_power.NO_RETURN_REASON)
        c = m.m1.conditions(0)
        self.assertEqual(c['bed_power_reason'], z_power.NO_RETURN_REASON)
        self.assertIn('bed_power_fault', m.m1.faults(c))

    def test_other_faults_keep_the_old_reason_and_the_fault_key(self):
        m = self.fault_machine('overcurrent: 5.80 A over 5.00 A', None)
        c = m.m1.conditions(0)
        self.assertIn('overcurrent', c['bed_power_reason'])
        self.assertIn('Z_POWER_RESET', c['bed_power_reason'])
        self.assertEqual(m.m1.faults(c), ['bed_power_fault'])

    def test_a_glitch_alone_is_not_a_fault(self):
        m = Machine()
        m.zp.status.update(pgood_glitches=3)
        self.assertEqual(m.m1.faults(m.m1.conditions(0)), [])


class TestStatus(unittest.TestCase):
    def test_status_shape(self):
        m = Machine()
        st = m.m1.get_status(0)
        self.assertEqual(st['activity'], 'idle')
        self.assertTrue(all(st['ready'].values()))
        self.assertEqual(set(st['missing']), set(m1_machine.REQUIRES))
        m.run('MACHINE_STATUS')
        self.assertIn('print: ready', m.gcode.out[-1])

    def test_reasons_cover_every_code(self):
        # Every code missing() can return has a default text.
        for code in ('column_absent', 'column_unlocked', 'column_unknown',
                     'column_reading', 'plate_absent', 'plate_unknown',
                     'toolhead_disconnected', 'hotend_detecting',
                     'hotend_failed', 'filament_absent',
                     'bed_power_starting', 'bed_power_inhibited',
                     'bed_power_fault', 'fan_fault',
                     'load_cell_fault'):
            self.assertIn(code, m1_machine.REASONS)


if __name__ == '__main__':
    unittest.main()
