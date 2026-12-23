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
import time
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
        self.reactor = None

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


class FakeWebhooks:
    def __init__(self):
        self.endpoints = {}

    def register_endpoint(self, path, callback):
        self.endpoints[path] = callback


class FakeWebRequest:
    def __init__(self, **params):
        self.params = params
        self.response = None

    def get(self, item, default=None):
        return self.params.get(item, default)

    def send(self, data):
        self.response = data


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
                ('gcode_macro LED_WARNING', object()),
                ('webhooks', FakeWebhooks())):
            p.objects[name] = obj
        self.m1 = m1_machine.M1Machine(FakeConfig(p, cfg))
        # Hold ids from 1, for readable tests. The real seed (the clock) is
        # TestStartHold.test_hold_ids_are_not_reused_after_a_restart's.
        self.seed = self.m1.hold_seq
        self.m1.hold_seq = 0
        p.objects['m1_machine'] = self.m1
        p.handlers['klippy:connect']()
        p.handlers['klippy:ready']()

    def run(self, name, **params):
        return self.gcode.commands[name](FakeGcmd(self.gcode, params))

    def poll(self):
        self.m1._track(self.reactor.now)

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

    def gate(self):
        return self.m1.get_status(self.reactor.now)['gate']

    def confirm(self, **params):
        """A press of Start the print, through the webhook (KAN-12865)."""
        req = FakeWebRequest(**params)
        self.printer.objects['webhooks'].endpoints[
            m1_machine.START_CONFIRM_ENDPOINT](req)
        return req.response

    def press_when_held(self, after=0.):
        """Press Start the print once a hold has been on `after` seconds,
        and again for every later hold: the person at the printer."""
        def tick():
            h = self.m1.hold
            if h is not None and not h['confirmed'] \
                    and self.reactor.now - h['since'] >= after:
                self.confirm()
            self.reactor.schedule(0.5, tick)
        self.reactor.schedule(0., tick)


class TestStartGate(unittest.TestCase):
    def test_ready_machine_starts_at_once(self):
        m = Machine()
        m.start_print()
        m.run('MACHINE_WAIT_READY', ACTION='print')
        self.assertEqual(m.reactor.pauses, 0)
        self.assertEqual(m.prompts(), [])

    def test_waits_with_the_checklist_then_continues_by_itself(self):
        # The behaviour before KAN-12865, kept by start_hold: False.
        m = Machine(settle_time=3., start_hold=False)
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
        m.run('MACHINE_WAIT_READY', ACTION='print')
        # Locked at +8, held for the 3 s settle time.
        self.assertGreaterEqual(m.reactor.now - t0, 11.)
        self.assertLess(m.reactor.now - t0, 12.)
        # KAN-3387: the checklist is on the console and in status, never a
        # macro prompt (a button-less one rendered with Resume and Cancel).
        text = ' '.join(m.gcode.out)
        self.assertIn('Lock the Z column', text)
        self.assertIn('Fit the build plate', text)
        self.assertIn('// Starting in 3 seconds', m.gcode.out)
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
        m.press_when_held()
        m.run('MACHINE_WAIT_READY', ACTION='print')
        self.assertGreaterEqual(m.reactor.now - t0, 7.)

    def _grab_machine(self, grabbed):
        m = Machine(settle_time=1.)
        m.printer.objects['gcode_macro _GATE_FILAMENT_GRAB'] = object()
        m.printer.objects['extruder_homing sensorless_extruder'] = Status(
            last_triggered=grabbed)
        m.start_print()
        m.filament.status['filament_detected'] = False
        m.press_when_held()
        return m

    def test_filament_inserted_while_waiting_is_grabbed(self):
        # The sensor's insert_gcode does not run during a job, so the gate
        # grabs it itself before the print goes on (Harry, 2026-11-10).
        m = self._grab_machine(grabbed=True)
        m.reactor.schedule(
            3., lambda: m.filament.status.update(filament_detected=True))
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
        m.press_when_held()
        m.run('MACHINE_WAIT_READY', ACTION='print')
        now, gate = seen[0]
        self.assertEqual(set(gate), {'action', 'missing', 'since', 'timeout',
                                     'deadline', 'remaining', 'start_hold',
                                     'awaiting_start', 'hold_id'})
        self.assertTrue(gate['start_hold'])
        self.assertFalse(gate['awaiting_start'])
        self.assertIsNone(gate['hold_id'])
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
        m.press_when_held()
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

    def test_by_hand_outside_a_job_still_waits(self):
        m = Machine(settle_time=0.)
        m.detector.present = False
        m.reactor.schedule(5., lambda: setattr(m.detector, 'present', True))
        m.run('MACHINE_WAIT_READY', ACTION='print')

    def test_batch_mode_does_not_wait(self):
        m = Machine()
        m.printer.start_args['debugoutput'] = 'out'
        m.m1.batch = True
        m.detector.present = False
        m.run('MACHINE_WAIT_READY', ACTION='print')
        self.assertEqual(m.reactor.pauses, 0)


class TestStartHold(unittest.TestCase):
    """KAN-12865: a print that had to wait holds, once ready, for one press
    of Start the print (machine/start_confirm); one that never waited starts
    as before."""

    def waited(self, fit_at=5., **cfg):
        """A print that waits for its plate, fitted at +fit_at s."""
        cfg.setdefault('settle_time', 3.)
        m = Machine(**cfg)
        m.start_print()
        m.detector.present = False
        if fit_at is not None:
            m.reactor.schedule(fit_at, lambda: setattr(m.detector, 'present',
                                                       True))
        return m

    def at(self, m, t, fn):
        out = []
        m.reactor.schedule(t, lambda: out.append(fn()))
        return out

    def test_a_print_that_never_waited_does_not_hold(self):
        m = Machine()
        m.start_print()
        m.run('MACHINE_WAIT_READY', ACTION='print')
        self.assertEqual(m.reactor.pauses, 0)
        self.assertIsNone(m.m1.hold)
        self.assertEqual(m.m1.hold_seq, 0)
        self.assertNotIn('// ' + m1_machine.HOLD_TEXT, m.gcode.out)

    def test_a_print_that_waited_holds_after_the_settle(self):
        m = self.waited(gate_timeout=1800.)
        t0 = m.reactor.now
        # Well past the 3 s settle, and much later still: holding.
        early = self.at(m, 20., m.gate)
        late = self.at(m, 1500., m.gate)
        activity_late = self.at(m, 1500., lambda: m.m1.get_status(
            m.reactor.now)['activity'])
        scripts_at_late = self.at(m, 1500., lambda: list(m.gcode.scripts))
        m.reactor.schedule(1600., m.confirm)
        m.run('MACHINE_WAIT_READY', ACTION='print')
        for g in (early[0], late[0]):
            self.assertTrue(g['awaiting_start'])
            self.assertEqual(g['missing'], [])
            self.assertEqual(g['hold_id'], 1)
        self.assertEqual(activity_late[0], 'waiting')
        # Released by the press at +1600, not before.
        self.assertGreaterEqual(m.reactor.now - t0, 1600.)
        self.assertLess(m.reactor.now - t0, 1601.)
        # While it held: no heater set, nothing homed or moved.
        self.assertEqual(scripts_at_late[0], ['LED_WARNING'])
        for h in m.heaters.heaters.values():
            self.assertEqual(h.target, 0.)
        self.assertIn('// Ready in 3 seconds', m.gcode.out)
        self.assertNotIn('// Starting in 3 seconds', m.gcode.out)
        self.assertIn('// ' + m1_machine.HOLD_TEXT, m.gcode.out)
        self.assertIn('// Start the print pressed', m.gcode.out)
        self.assertIsNone(m.m1.hold)
        self.assertIsNone(m.gate())

    def test_holds_until_the_gate_timeout_with_no_press(self):
        m = self.waited(gate_timeout=600.)
        t0 = m.reactor.now
        with self.assertRaises(CommandError) as e:
            m.run('MACHINE_WAIT_READY', ACTION='print')
        # The gate timeout's own words, so the panel says it did not start.
        self.assertEqual(str(e.exception), "Not ready to print after 10 min:"
                         " Start the print was not pressed")
        self.assertGreaterEqual(m.reactor.now - t0, 600.)
        self.assertIsNone(m.m1.hold)
        self.assertIsNone(m.gate())

    def test_the_wait_sets_no_heater_and_a_left_on_heater_goes_off(self):
        m = self.waited()
        bed = m.heaters.heaters['heater_bed']
        he = m.heaters.heaters['extruder']
        bed.target, he.target = 60., 200.     # a preheat before the print
        waiting = self.at(m, 2., lambda: (bed.target, he.target))
        holding = self.at(m, 30., lambda: (bed.target, he.target))
        m.press_when_held(after=60.)
        m.run('MACHINE_WAIT_READY', ACTION='print')
        self.assertEqual(waiting[0], (60., 200.))   # the wait touches none
        self.assertEqual(holding[0], (0., 0.))      # off while it holds
        self.assertIn('// heater_bed and extruder off until Start the print'
                      ' is pressed', m.gcode.out)

    def test_no_filament_grab_while_holding(self):
        # Filament pulled while holding ends the hold; the grab of the
        # reinserted filament runs while waiting, never while holding.
        m = self.waited()
        m.printer.objects['gcode_macro _GATE_FILAMENT_GRAB'] = object()
        m.printer.objects['extruder_homing sensorless_extruder'] = Status(
            last_triggered=True)
        grabs = []
        run = m.gcode.run_script_from_command

        def record(script):
            if script == '_GATE_FILAMENT_GRAB':
                grabs.append(m.m1.hold)
            run(script)
        m.gcode.run_script_from_command = record
        m.reactor.schedule(20., lambda: m.filament.status.update(
            filament_detected=False))
        m.reactor.schedule(30., lambda: m.filament.status.update(
            filament_detected=True))
        first = self.at(m, 15., m.gate)
        m.press_when_held(after=30.)
        m.run('MACHINE_WAIT_READY', ACTION='print')
        self.assertTrue(first[0]['awaiting_start'])
        self.assertEqual(grabs, [None])
        self.assertIn('// Not ready any more: Load filament: insert it into'
                      ' the toolhead', m.gcode.out)
        self.assertEqual(m.m1.hold_seq, 2)

    def test_a_press_with_nothing_holding_does_nothing(self):
        m = Machine()
        self.assertEqual(m.confirm(), {'released': False,
                                       'reason': 'not holding'})
        # Nor while it still waits: that press is not kept for later.
        m = self.waited(fit_at=20.)
        early = self.at(m, 10., m.confirm)
        held = self.at(m, 40., m.gate)
        m.reactor.schedule(100., m.confirm)
        t0 = m.reactor.now
        m.run('MACHINE_WAIT_READY', ACTION='print')
        self.assertEqual(early[0]['reason'], 'not holding')
        self.assertTrue(held[0]['awaiting_start'])
        self.assertGreaterEqual(m.reactor.now - t0, 100.)

    def test_a_press_releases_only_the_hold_on_now(self):
        m = self.waited()
        stale = self.at(m, 15., lambda: m.confirm(hold_id=7))
        still = self.at(m, 16., m.gate)
        # Pulled and refitted: a new hold, which the first id cannot release.
        m.reactor.schedule(20., lambda: setattr(m.detector, 'present', False))
        m.reactor.schedule(25., lambda: setattr(m.detector, 'present', True))
        old = self.at(m, 40., lambda: m.confirm(hold_id=1))
        second = self.at(m, 41., m.gate)
        ok = self.at(m, 50., lambda: m.confirm(hold_id=2))
        again = self.at(m, 50., m.confirm)
        m.run('MACHINE_WAIT_READY', ACTION='print')
        self.assertEqual(stale[0], {'released': False, 'reason': 'stale',
                                    'hold_id': 1})
        self.assertTrue(still[0]['awaiting_start'])
        self.assertEqual(old[0]['reason'], 'stale')
        self.assertEqual(second[0]['hold_id'], 2)
        self.assertTrue(second[0]['awaiting_start'])
        self.assertEqual(ok[0], {'released': True, 'hold_id': 2})
        self.assertEqual(again[0]['reason'], 'already released')
        self.assertEqual(m.confirm(), {'released': False,
                                       'reason': 'not holding'})

    def test_a_press_while_something_is_missing_is_refused(self):
        m = self.waited()

        def press_with_the_plate_up():
            # Lifted just as the press comes, and put straight back
            m.detector.present = False
            r = m.confirm()
            m.detector.present = True
            return r
        refused = self.at(m, 15., press_with_the_plate_up)
        later = self.at(m, 30., m.gate)
        m.reactor.schedule(40., m.confirm)
        t0 = m.reactor.now
        m.run('MACHINE_WAIT_READY', ACTION='print')
        self.assertEqual(refused[0], {'released': False, 'reason': 'not ready',
                                      'missing': ['plate_absent'],
                                      'hold_id': 1})
        # Back to waiting, then held again for a new press
        self.assertIn('// Not ready any more: Fit the build plate',
                      m.gcode.out)
        self.assertEqual(later[0]['hold_id'], 2)
        self.assertGreaterEqual(m.reactor.now - t0, 40.)

    def test_a_release_the_gate_finds_missing_is_refused_too(self):
        # The press found everything there, but before the gate's next poll
        # the plate came off: the gate's own check refuses it.
        m = self.waited()

        def press_then_lift():
            r = m.confirm()
            m.detector.present = False
            return r
        released = self.at(m, 15., press_then_lift)
        m.reactor.schedule(20., lambda: setattr(m.detector, 'present', True))
        held = self.at(m, 30., m.gate)
        m.reactor.schedule(40., m.confirm)
        t0 = m.reactor.now
        m.run('MACHINE_WAIT_READY', ACTION='print')
        self.assertTrue(released[0]['released'])
        self.assertEqual(held[0]['hold_id'], 2)
        self.assertTrue(held[0]['awaiting_start'])
        self.assertGreaterEqual(m.reactor.now - t0, 40.)

    def test_cancel_during_the_hold(self):
        m = self.waited()
        m.reactor.schedule(30., lambda: setattr(m.gcode, 'abort',
                                                'Print cancelled'))
        with self.assertRaises(CommandError) as e:
            m.run('MACHINE_WAIT_READY', ACTION='print')
        self.assertIn('cancelled', str(e.exception))
        self.assertEqual(m.m1.hold_seq, 1)
        self.assertIsNone(m.m1.hold)
        self.assertIsNone(m.gate())

    def test_job_ended_under_the_hold(self):
        m = self.waited()
        m.reactor.schedule(30., lambda: m.ps.status.update(state='cancelled'))
        with self.assertRaises(CommandError):
            m.run('MACHINE_WAIT_READY', ACTION='print')
        self.assertIsNone(m.m1.hold)

    def test_cancel_during_the_wait_still_works(self):
        m = self.waited(fit_at=None)
        m.reactor.schedule(5., lambda: setattr(m.gcode, 'abort', 'cancel'))
        with self.assertRaises(CommandError):
            m.run('MACHINE_WAIT_READY', ACTION='print')
        self.assertEqual(m.m1.hold_seq, 0)

    def test_emergency_stop_during_the_hold(self):
        m = self.waited()

        def estop():
            m.printer.shutdown = True
            return m.confirm()
        pressed = self.at(m, 30., estop)
        with self.assertRaises(CommandError) as e:
            m.run('MACHINE_WAIT_READY', ACTION='print')
        self.assertIn('Shutdown', str(e.exception))
        self.assertEqual(pressed[0], {'released': False,
                                      'reason': 'shutdown'})
        self.assertIsNone(m.m1.hold)

    def test_the_press_never_takes_the_gcode_lock(self):
        # webhooks calls it from the reactor while PRINT_START holds the
        # gcode lock (busy): it runs no gcode at all.
        m = self.waited()
        self.assertIn(m1_machine.START_CONFIRM_ENDPOINT,
                      m.printer.objects['webhooks'].endpoints)
        before = []

        def press():
            m.gcode.busy = True
            before.append((list(m.gcode.scripts), list(m.gcode.run)))
            return m.confirm()
        r = self.at(m, 30., press)
        after = self.at(m, 30., lambda: (list(m.gcode.scripts),
                                         list(m.gcode.run)))
        m.run('MACHINE_WAIT_READY', ACTION='print')
        self.assertTrue(r[0]['released'])
        self.assertEqual(before[0], after[0])

    def test_a_restart_during_the_hold_loses_it(self):
        # A Klipper restart builds the module again: nothing of the hold
        # (or the print) is kept, so nothing starts by itself.
        m = self.waited()
        m.reactor.schedule(30., lambda: setattr(m.gcode, 'abort', 'restart'))
        with self.assertRaises(CommandError):
            m.run('MACHINE_WAIT_READY', ACTION='print')
        fresh = Machine()
        self.assertIsNone(fresh.m1.hold)
        self.assertIsNone(fresh.gate())
        self.assertEqual(fresh.confirm()['reason'], 'not holding')
        path = os.path.join(KLIPPY, 'extras', 'm1_machine.py')
        with open(path, encoding='utf-8') as f:
            text = f.read()
        for saver in ('save_variables', 'SAVE_VARIABLE', 'open('):
            self.assertNotIn(saver, text)

    def test_hold_ids_are_not_reused_after_a_restart(self):
        # A press in flight across a restart names an old id: the module
        # built again must not count from 1 and hand that id out again.
        a = m1_machine.M1Machine(FakeConfig(Machine().printer, {}))
        self.assertGreater(a.hold_seq, 10 ** 12)
        self.assertLess(a.hold_seq, 2 ** 53)
        old_ids = set(range(1, 1000))
        time.sleep(0.002)
        b = m1_machine.M1Machine(FakeConfig(Machine().printer, {}))
        self.assertGreater(b.hold_seq, a.hold_seq)
        self.assertFalse({b.hold_seq + 1} & old_ids)

    def test_batch_mode_still_skips_it(self):
        m = Machine()
        m.m1.batch = True
        m.start_print()
        m.detector.present = False
        m.run('MACHINE_WAIT_READY', ACTION='print')
        self.assertEqual(m.reactor.pauses, 0)
        self.assertEqual(m.m1.hold_seq, 0)

    def test_by_hand_from_the_console_does_not_hold(self):
        m = Machine(settle_time=0.)
        m.detector.present = False
        m.reactor.schedule(5., lambda: setattr(m.detector, 'present', True))
        m.run('MACHINE_WAIT_READY', ACTION='print')
        self.assertEqual(m.m1.hold_seq, 0)

    def test_start_hold_off(self):
        m = self.waited(start_hold=False)
        t0 = m.reactor.now
        m.run('MACHINE_WAIT_READY', ACTION='print')
        self.assertLess(m.reactor.now - t0, 9.)
        self.assertEqual(m.m1.hold_seq, 0)


class TestPlateBackHold(unittest.TestCase):
    """KAN-12865: the plate pulled during PRINT_START's first bed wait and
    put back holds for a press before the bed heats and Z homes again."""

    def pulled(self, refit_at=30., **cfg):
        cfg.setdefault('settle_time', 3.)
        m = Machine(**cfg)
        m.start_print()
        bed = m.heaters.heaters['heater_bed']
        bed.target = 60.
        m.reactor.schedule(5., lambda: (
            setattr(m.detector, 'present', False),
            setattr(bed, 'target', 0.)))
        if refit_at is not None:
            m.reactor.schedule(refit_at, lambda: setattr(
                m.detector, 'present', True))

        def hot():
            if bed.target >= 60.:
                bed.temp = 60.
            else:
                m.reactor.schedule(1., hot)
        m.reactor.schedule(40., hot)
        return m, bed

    def wait(self, m):
        m.run('MACHINE_HEAT_WAIT', HEATER='heater_bed', MINIMUM=59,
              REHOME='_PRINT_START_REHOME_Z')

    def test_holds_then_one_press_heats_and_homes_again(self):
        m, bed = self.pulled()
        he = m.heaters.heaters['extruder']
        he.target = 130.                       # held at OOZE_TEMP
        seen = []
        for t in (60., 500.):
            m.reactor.schedule(t, lambda: seen.append((
                m.gate(), bed.target, list(m.gcode.scripts))))
        m.reactor.schedule(600., m.confirm)
        t0 = m.reactor.now
        self.wait(m)
        for gate, target, scripts in seen:
            self.assertTrue(gate['awaiting_start'])
            self.assertEqual(gate['action'], 'print')
            self.assertEqual(gate['missing'], [])
            self.assertEqual(target, 0.)        # no heat while it holds
            self.assertNotIn('_PRINT_START_REHOME_Z', scripts)
        self.assertGreaterEqual(m.reactor.now - t0, 600.)
        self.assertEqual(bed.target, 60.)
        self.assertEqual(m.gcode.scripts.count('_PRINT_START_REHOME_Z'), 1)
        self.assertEqual(he.target, 130.)       # untouched by the hold
        text = '\n'.join(m.gcode.out)
        self.assertIn('Build plate removed: fit it again, then press Start'
                      ' the print', text)
        self.assertIn('Start the print pressed', text)
        self.assertIsNone(m.gate())
        self.assertIsNone(m.m1.hold)

    def test_no_press_ends_it_at_the_gate_timeout(self):
        m, bed = self.pulled(gate_timeout=300.)
        with self.assertRaises(CommandError) as e:
            self.wait(m)
        self.assertIn('Start the print was not pressed', str(e.exception))
        self.assertNotIn('_PRINT_START_REHOME_Z', m.gcode.scripts)
        self.assertEqual(bed.target, 0.)
        self.assertIsNone(m.gate())

    def test_pulled_again_while_holding_needs_a_new_press(self):
        m, bed = self.pulled()
        old = []
        m.reactor.schedule(50., lambda: setattr(m.detector, 'present', False))
        m.reactor.schedule(55., lambda: setattr(m.detector, 'present', True))
        m.reactor.schedule(70., lambda: old.append(m.confirm(hold_id=1)))
        m.reactor.schedule(80., m.confirm)
        self.wait(m)
        self.assertEqual(old[0]['reason'], 'stale')
        self.assertEqual(m.m1.hold_seq, 2)
        self.assertEqual(m.gcode.scripts.count('_PRINT_START_REHOME_Z'), 1)

    def test_cancel_while_holding(self):
        m, bed = self.pulled()
        m.reactor.schedule(60., lambda: setattr(m.gcode, 'abort', 'cancel'))
        with self.assertRaises(CommandError):
            self.wait(m)
        self.assertNotIn('_PRINT_START_REHOME_Z', m.gcode.scripts)
        self.assertIsNone(m.gate())
        self.assertIsNone(m.m1.hold)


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
        t0 = m.reactor.now
        m.run('MACHINE_HEAT_WAIT', HEATER='heater_bed', MINIMUM=59,
              REHOME='_PRINT_START_REHOME_Z')
        self.assertEqual(bed.target, 60.)
        self.assertIn('_PRINT_START_REHOME_Z', m.gcode.scripts)
        # back on at 30 s, settled for 3 s, before Z was homed again
        self.assertGreaterEqual(m.reactor.now - t0, 40.)
        text = "\n".join(m.gcode.out)
        self.assertIn('Build plate removed: fit it again', text)
        self.assertIn('Plate back: heater_bed to 60 C again', text)

    def test_plate_not_refitted_ends_it_after_the_gate_timeout(self):
        m, bed = self.pull_during_rehome_wait(refit_at=None)
        with self.assertRaises(CommandError) as e:
            m.run('MACHINE_HEAT_WAIT', HEATER='heater_bed', MINIMUM=59,
                  REHOME='_PRINT_START_REHOME_Z')
        self.assertIn('not refitted within', str(e.exception))
        self.assertNotIn('_PRINT_START_REHOME_Z', m.gcode.scripts)

    def test_a_rehome_that_leaves_z_unknown_is_an_error(self):
        # Never round and round: homing again must give a height
        m, bed = self.pull_during_rehome_wait()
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
