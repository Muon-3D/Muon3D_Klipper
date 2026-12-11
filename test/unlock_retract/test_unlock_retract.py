"""unlock_retract host side: profile, arming, the press command (KAN-9622).

Drives the real klippy/extras/unlock_retract.py with fakes (no MCU, no
hardware): the speed profile the firmware runs, when the toolhead is armed,
how UNLOCK_RETRACT reads the firmware's outcome and when it falls back to
COLD_RETRACT, hot-plug, and the shipped M1 config and press macro.

    python3 test/unlock_retract/test_unlock_retract.py
"""
import os
import re
import sys

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..')
sys.path.insert(0, os.path.join(ROOT, 'klippy'))

from extras import unlock_retract as ur  # noqa: E402

M1 = os.path.join(ROOT, 'core', 'M1')
FREQ = 12000000
STEP_DIST = 36.1 / (400 * 16 * 91. / 10.)


def check(cond, msg):
    if not cond:
        raise AssertionError(msg)


######################################################################
# Fakes
######################################################################

class ConfigError(Exception):
    pass


class CommandError(Exception):
    pass


class FakeReactor:
    NOW, NEVER = 0., 9e99

    def __init__(self):
        self.now = 100.
        self.timers = []
        self.on_pause = None
    def monotonic(self):
        return self.now
    def pause(self, waketime):
        self.now = max(self.now, waketime)
        if self.on_pause is not None:
            self.on_pause(self.now)
        return self.now
    def register_timer(self, cb, waketime):
        self.timers.append(cb)
        return cb
    def register_async_callback(self, cb):
        cb(self.now)


class FakeCmd:
    def __init__(self):
        self.sent = []
    def send(self, args):
        self.sent.append(list(args))


class FakeQuery:
    """Answers unlock_retract_query from mcu.fw (a dict)"""
    def __init__(self, mcu):
        self.mcu = mcu
        self.count = 0
    def send(self, args):
        self.count += 1
        if self.mcu.on_query is not None:
            self.mcu.on_query(self.count)
        return dict(self.mcu.fw, oid=args[0])


class FakeMCU:
    def __init__(self, has_fw=True):
        self.has_fw = has_fw
        self.is_non_critical = True
        self.non_critical_disconnected = False
        self.config_cbs = []
        self.config_cmds = []
        self.init_cmds = []
        self.restart_cmds = []
        self.responses = {}
        self.oids = 5
        self.arm_cmd = FakeCmd()
        self.fw = {'seq': 0, 'status': ur.STATUS_NONE, 'steps': 0,
                   'clock': 0, 'armed': 0}
        self.on_query = None
    def get_name(self):
        return 'toolhead'
    def register_config_callback(self, cb):
        self.config_cbs.append(cb)
    def build(self):
        # As mcu.py does on a reconnect: the oids are handed out again
        self.config_cmds, self.init_cmds, self.restart_cmds = [], [], []
        self.oids = 5
        for cb in self.config_cbs:
            cb()
    def try_lookup_command(self, fmt):
        return object() if self.has_fw else None
    def seconds_to_clock(self, t):
        return int(t * FREQ)
    def create_oid(self):
        self.oids += 1
        return self.oids - 1
    def add_config_cmd(self, cmd, is_init=False, on_restart=False):
        if on_restart:
            self.restart_cmds.append(cmd)
        else:
            (self.init_cmds if is_init else self.config_cmds).append(cmd)
    def alloc_command_queue(self):
        return 'cq'
    def lookup_command(self, fmt, cq=None):
        check(fmt.startswith('unlock_retract_arm'), fmt)
        return self.arm_cmd
    def lookup_query_command(self, fmt, resp, oid=None, cq=None):
        check(fmt == ur.QUERY_FMT and resp == ur.STATE_FMT, fmt)
        self.query = FakeQuery(self)
        return self.query
    def register_response(self, cb, msg, oid=None):
        self.responses[msg] = cb
    def get_non_critical_reconnect_event_name(self):
        return 'reconnected'
    def get_non_critical_disconnect_event_name(self):
        return 'disconnected'


class FakeStepper:
    def __init__(self, mcu):
        self.mcu = mcu
    def get_mcu(self):
        return self.mcu
    def get_step_dist(self):
        return STEP_DIST
    def get_dir_inverted(self):
        return True, True
    def get_oid(self):
        return 3


class FakeDigitalOut:
    def __init__(self, mcu):
        self.mcu = mcu
    def get_mcu(self):
        return self.mcu
    def get_oid(self):
        return 4
    def get_invert(self):
        return True


class Obj:
    def __init__(self, **kw):
        self.__dict__.update(kw)


class FakeGCode:
    def __init__(self):
        self.commands = {}
        self.scripts = []
    def register_command(self, name, func, desc=None):
        self.commands[name] = func
    def run_script_from_command(self, script):
        self.scripts.append(script)


class FakeTMC:
    """[tmc2241 extruder]'s ensure_initialized: each call takes the next
    result (None: fine, a string: it re-initialized, an exception: not
    ready); the last result repeats"""
    def __init__(self):
        self.results = [None]
        self.calls = 0
    def ensure_initialized(self):
        self.calls += 1
        r = self.results[0] if len(self.results) == 1 \
            else self.results.pop(0)
        if isinstance(r, Exception):
            raise r
        return r


class FakeGCmd:
    error = CommandError

    def __init__(self, params=None):
        self.info = []
        self.params = params or {}
    def get_int(self, name, default=None, minval=None, maxval=None):
        return int(self.params.get(name, default))
    def respond_info(self, msg):
        self.info.append(msg)


class FakePrinter:
    config_error = ConfigError
    command_error = CommandError

    def __init__(self, mcu):
        self.reactor = FakeReactor()
        self.mcu = mcu
        self.handlers = {}
        self.gcode = FakeGCode()
        self.state = 'standby'
        self.shutdown = False
        stepper = FakeStepper(mcu)
        self.pins = Obj(
            allowed=[],
            allow_multi_use_pin=lambda d: self.pins.allowed.append(d),
            lookup_pin=lambda d, can_invert, can_pullup: {
                'chip': mcu, 'pin': 'gpio3', 'invert': 1, 'pullup': 0})
        self.objects = {
            'gcode': self.gcode, 'pins': self.pins,
            'force_move': Obj(lookup_stepper=lambda n: stepper),
            'stepper_enable': Obj(lookup_enable=lambda n: Obj(
                enable=Obj(mcu_enable=FakeDigitalOut(mcu)))),
            'print_stats': Obj(get_status=lambda e: {'state': self.state}),
            'tmc2241 extruder': FakeTMC(),
        }
        self.tmc = self.objects['tmc2241 extruder']
    def lookup_objects(self):
        return list(self.objects.items())
    def get_reactor(self):
        return self.reactor
    def lookup_object(self, name, default=None):
        return self.objects.get(name, default)
    def load_object(self, config, name):
        return self.objects[name]
    def register_event_handler(self, name, cb):
        self.handlers.setdefault(name, []).append(cb)
    def send_event(self, name):
        for cb in self.handlers.get(name, []):
            cb()
    def is_shutdown(self):
        return self.shutdown


class FakeConfig:
    error = ConfigError

    def __init__(self, printer, values=None, sections=None):
        self.printer = printer
        self.values = dict(values or {})
        self.values.setdefault('button_pin', '!toolhead:gpio3')
        self.sections = sections if sections is not None else {
            'cold_retract': {'max_distance': 16.},
            'gcode_button toolhead_umbilical_unlock_button': {
                'pin': '!toolhead:gpio3', 'debounce_delay': .015}}
    def get_printer(self):
        return self.printer
    def get_name(self):
        return 'unlock_retract'
    def get(self, name, default=None):
        return self.values.get(name, default)
    def getfloat(self, name, default=None, minval=None, maxval=None,
                 above=None):
        return float(self.values.get(name, default))
    def has_section(self, name):
        return name in self.sections
    def getsection(self, name):
        sect = self.sections[name]
        return Obj(get=lambda n, d=None, **kw: sect.get(n, d),
                   getfloat=lambda n, d=None, **kw: float(sect.get(n, d)))
    def get_prefix_sections(self, prefix):
        return [self.getsection(n) for n in self.sections
                if n.startswith(prefix)]


def make(has_fw=True, values=None, connect=True, sections=None):
    mcu = FakeMCU(has_fw)
    printer = FakePrinter(mcu)
    obj = ur.UnlockRetract(FakeConfig(printer, values, sections))
    printer.send_event('klippy:mcu_identify')
    mcu.build()
    if connect:
        printer.send_event('klippy:connect')
    return printer, mcu, obj


def tick(printer, obj, dt=0.):
    printer.reactor.now += dt
    obj._arm_check(printer.reactor.now)


def press_fw(mcu, status, steps=0):
    mcu.fw = dict(mcu.fw, seq=(mcu.fw['seq'] + 1) & 0xff, status=status,
                  steps=steps, armed=0)


######################################################################
# Speed profile
######################################################################

def replay(segs):
    t, out = 0, []
    for interval, count, add in segs:
        iv = interval
        for _ in range(count):
            t += iv
            iv += add
            out.append(t)
    return out


def test_m1_profile_follows_the_trapezoid():
    # core.cfg: 65 mm at 100 mm/s, 3000 mm/s^2
    steps, segs = ur.plan_segments(65., STEP_DIST, 100., 3000., FREQ,
                                   .000025)
    check(steps == round(65. / STEP_DIST), steps)
    # well inside the table, with room for a slower ramp
    check(len(segs) * 2 <= ur.MAX_SEGMENTS, len(segs))
    times = replay(segs)
    ideal = [t * FREQ for t in ur.step_times(steps, STEP_DIST, 100., 3000.)]
    check(len(times) == steps, (len(times), steps))
    worst = max(abs(a - b) for a, b in zip(times, ideal))
    check(worst <= .000025 * FREQ, worst)
    # 1.67 mm up to 100 mm/s, 61.67 mm at 100 mm/s, 1.67 mm down: 0.683 s
    check(abs(times[-1] / FREQ - (2 * 100. / 3000. + (65. - 2 * 100. ** 2
                                  / 6000.) / 100.)) < .001,
          times[-1] / FREQ)
    # the step rate never spikes past twice the cruise rate
    fastest = min(b - a for a, b in zip(times, times[1:]))
    check(fastest >= .5 * STEP_DIST / 100. * FREQ, fastest)
    for interval, count, add in segs:
        check(0 < count <= 0xffff and -0x8000 <= add <= 0x7fff,
              (interval, count, add))


def test_short_move_is_a_triangle():
    steps, segs = ur.plan_segments(1., STEP_DIST, 100., 1000., FREQ,
                                   .000025)
    times = replay(segs)
    # 1 mm at 1000 mm/s^2 never reaches 100 mm/s: 2*sqrt(2*0.5/1000) s
    check(abs(times[-1] / FREQ - 2 * (1. / 1000.) ** .5) < .0005,
          times[-1])


def test_profile_refuses_less_than_a_step():
    try:
        ur.plan_segments(STEP_DIST / 3., STEP_DIST, 100., 1000., FREQ,
                         .000025)
    except ValueError:
        return
    raise AssertionError("a sub-step distance was accepted")


######################################################################
# Configuration and arming
######################################################################

def test_config_commands():
    printer, mcu, obj = make()
    cfg = mcu.config_cmds[0]
    check(cfg.startswith('config_unlock_retract oid=5 stepper_oid=3'), cfg)
    # retract = negative: dir is the stepper's invert_dir; the enable pin
    # is inverted so the firmware drives it low to enable
    for part in ('button_pin=gpio3', 'pull_up=0', 'invert=1', 'dir=1',
                 'has_enable=1', 'enable_oid=4', 'enable_value=0',
                 'sample_ticks=12000', 'debounce_count=16',
                 'start_delay_ticks=12000'):
        check(part in cfg, (part, cfg))
    n = int(re.search(r'segment_count=(\d+)', cfg).group(1))
    # The segments are config commands, so the config CRC covers them and
    # a CRC-matched reconnect (MCU not reset) never sends them again
    segs = mcu.config_cmds[1:]
    check(n == len(segs) == len(obj.segments), n)
    check(segs[0].startswith('unlock_retract_set_segment oid=5 index=0 '),
          segs[0])
    check(mcu.init_cmds == [], mcu.init_cmds)
    # ... and gets a reset instead, matching the host's own reset
    check(mcu.restart_cmds == ['unlock_retract_reset oid=5'],
          mcu.restart_cmds)
    check(printer.pins.allowed == ['toolhead:gpio3'], printer.pins.allowed)


def debounce_count(mcu):
    return int(re.search(r'debounce_count=(\d+)', mcu.config_cmds[0])
               .group(1))


def test_debounce_follows_the_gcode_button():
    # The firmware must never retract for a press the press macro's
    # gcode_button debounces away: pressed on N consecutive 1 ms samples
    # spans N-1 ms, so 15 ms needs 16
    printer, mcu, obj = make()
    check(obj.debounce_time == .015, obj.debounce_time)
    check(debounce_count(mcu) == 16, mcu.config_cmds[0])
    sects = {'cold_retract': {'max_distance': 16.},
             'gcode_button other': {'pin': 'toolhead:gpio9',
                                    'debounce_delay': .001},
             'gcode_button unlock': {'pin': '!toolhead:gpio3',
                                     'debounce_delay': .03}}
    printer, mcu, obj = make(sections=sects)
    check(obj.debounce_time == .03, obj.debounce_time)
    check(debounce_count(mcu) == 31, mcu.config_cmds[0])
    # No gcode_button on the pin: its own option, 15 ms by default
    del sects['gcode_button unlock']
    printer, mcu, obj = make(sections=sects)
    check(obj.debounce_time == .015, obj.debounce_time)
    printer, mcu, obj = make(sections=sects, values={'debounce_time': .02})
    check(debounce_count(mcu) == 21, mcu.config_cmds[0])


def test_profile_is_not_planned_inside_the_config_callbacks():
    # Cutter, 11 Dec: "MCU 'toolhead' error during config: Timer too
    # close".  Planning 104864 steps inside _build_config delayed the rest
    # of the config past buttons_query's query slot clock.
    calls = []
    real = ur.plan_segments
    ur.plan_segments = lambda *a: calls.append(a) or real(*a)
    try:
        printer, mcu, obj = make()
        n = len(calls)
        check(n == 1, "planned %d times before the first config" % n)
        mcu.build()
        mcu.build()
        check(len(calls) == n, "planned inside the config callbacks")
    finally:
        ur.plan_segments = real


def test_old_firmware_configures_nothing_and_falls_back():
    printer, mcu, obj = make(has_fw=False)
    check(mcu.config_cmds == [] and obj.oid is None, mcu.config_cmds)
    tick(printer, obj, 5.)
    check(mcu.arm_cmd.sent == [], mcu.arm_cmd.sent)
    gcmd = FakeGCmd()
    printer.gcode.commands['UNLOCK_RETRACT'](gcmd)
    check(printer.gcode.scripts == ['COLD_RETRACT DISTANCE=16.000'],
          printer.gcode.scripts)


def test_distance_is_bounded_by_cold_retract():
    for values, sections in (({'distance': 20.}, None), ({}, {})):
        mcu = FakeMCU()
        printer = FakePrinter(mcu)
        try:
            ur.UnlockRetract(FakeConfig(printer, values, sections))
        except ConfigError:
            continue
        raise AssertionError("accepted %s %s" % (values, sections))


def test_arms_at_once_and_never_while_printing():
    printer, mcu, obj = make()
    tick(printer, obj)
    check(mcu.arm_cmd.sent == [[5, 1]], mcu.arm_cmd.sent)
    check(printer.tmc.calls == 1, "armed without checking the driver")
    tick(printer, obj, 0.1)
    check(len(mcu.arm_cmd.sent) == 1, "re-sent an unchanged arm")
    printer.state = 'printing'
    tick(printer, obj, 0.1)
    check(mcu.arm_cmd.sent[-1] == [5, 0], mcu.arm_cmd.sent)
    printer.state = 'paused'
    tick(printer, obj, 0.1)
    check(mcu.arm_cmd.sent[-1] == [5, 1], "a paused print may unlock")
    printer.shutdown = True
    n = len(mcu.arm_cmd.sent)
    tick(printer, obj, 0.1)
    check(len(mcu.arm_cmd.sent) == n, "sent to a shut down MCU")


def test_rearms_after_a_press_but_not_during_it():
    printer, mcu, obj = make()
    tick(printer, obj, 2.)
    events = mcu.responses['unlock_retract_event']
    events({'seq': 1, 'status': ur.STATUS_RUNNING, 'steps': 0,
            'clock': 1})
    check(obj.fw_armed is False, "firmware disarms itself on a press")
    tick(printer, obj, 0.1)
    check(mcu.arm_cmd.sent == [[5, 1]], "re-armed during the move")
    events({'seq': 1, 'status': ur.STATUS_DONE, 'steps': 25813,
            'clock': 1})
    tick(printer, obj, 0.1)
    check(mcu.arm_cmd.sent == [[5, 1], [5, 1]], mcu.arm_cmd.sent)


def test_hot_plug():
    printer, mcu, obj = make()
    tick(printer, obj, 2.)
    obj.consumed_seq = 3
    mcu.non_critical_disconnected = True
    printer.send_event('disconnected')
    n = len(mcu.arm_cmd.sent)
    tick(printer, obj, 5.)
    check(len(mcu.arm_cmd.sent) == n, "sent to a disconnected MCU")
    gcmd = FakeGCmd()
    printer.gcode.commands['UNLOCK_RETRACT'](gcmd)
    check(printer.gcode.scripts == [], "retracted with no toolhead")
    # Reconnect: the MCU was reset, config rebuilt, seq back to 0
    mcu.non_critical_disconnected = False
    mcu.build()
    printer.send_event('reconnected')
    check(obj.consumed_seq == 0, obj.consumed_seq)
    calls = printer.tmc.calls
    tick(printer, obj)
    check(mcu.arm_cmd.sent[-1] == [5, 1], mcu.arm_cmd.sent)
    check(printer.tmc.calls == calls + 1, "no driver check on reconnect")


######################################################################
# The extruder driver (bench, cutter 11 Dec: steps counted, motor still)
######################################################################

def test_stays_disarmed_until_the_driver_is_ready():
    printer, mcu, obj = make()
    printer.tmc.results = [CommandError("TMC 'extruder' still reports"
                                        " GSTAT vm_uvlo=1"), None]
    tick(printer, obj)
    check(mcu.arm_cmd.sent == [], "armed with the driver in reset")
    check('vm_uvlo' in obj.get_status(0)['driver_error'],
          obj.get_status(0))
    tick(printer, obj, ur.DRIVER_RETRY_TIME)
    check(mcu.arm_cmd.sent == [[5, 1]], mcu.arm_cmd.sent)
    check(obj.get_status(0)['driver_error'] is None, obj.get_status(0))


def test_reinitialized_driver_then_arms():
    printer, mcu, obj = make()
    printer.tmc.results = ["GSTAT reset=1 uv_cp=1", None]
    tick(printer, obj)
    check(mcu.arm_cmd.sent == [[5, 1]], mcu.arm_cmd.sent)
    check(obj.get_status(0)['driver_fault'] == "GSTAT reset=1 uv_cp=1",
          obj.get_status(0))


def test_every_rearm_checks_the_driver():
    printer, mcu, obj = make()
    tick(printer, obj)
    events = mcu.responses['unlock_retract_event']
    events({'seq': 1, 'status': ur.STATUS_RUNNING, 'steps': 0, 'clock': 1})
    events({'seq': 1, 'status': ur.STATUS_DONE, 'steps': 25813,
            'clock': 1})
    calls = printer.tmc.calls
    tick(printer, obj, 0.1)
    check(mcu.arm_cmd.sent == [[5, 1], [5, 1]], mcu.arm_cmd.sent)
    check(printer.tmc.calls == calls + 1, "re-armed without a check")


def test_driver_lost_while_armed_disarms():
    printer, mcu, obj = make()
    tick(printer, obj)
    printer.tmc.results = [CommandError("TMC 'extruder' unable to read")]
    tick(printer, obj, ur.DRIVER_RECHECK_TIME)
    check(mcu.arm_cmd.sent == [[5, 1], [5, 0]], mcu.arm_cmd.sent)


def test_done_on_a_reset_driver_is_never_silent():
    printer, mcu, obj = armed()
    press_fw(mcu, ur.STATUS_DONE, obj.steps)
    printer.tmc.results = ["GSTAT reset=1"]
    gcmd = run_press(printer, obj)
    check(any('WARNING' in m and 'reset=1' in m for m in gcmd.info),
          gcmd.info)


######################################################################
# UNLOCK_RETRACT
######################################################################

def run_press(printer, obj, params=None):
    gcmd = FakeGCmd(params)
    printer.gcode.commands['UNLOCK_RETRACT'](gcmd)
    return gcmd


def armed():
    printer, mcu, obj = make()
    tick(printer, obj, 2.)
    return printer, mcu, obj


def test_firmware_retract_done_runs_no_cold_retract():
    printer, mcu, obj = armed()
    press_fw(mcu, ur.STATUS_RUNNING)
    def finish(count):
        if count == 3:
            mcu.fw = dict(mcu.fw, status=ur.STATUS_DONE, steps=obj.steps)
    mcu.on_query = finish
    gcmd = run_press(printer, obj)
    check(printer.gcode.scripts == [], printer.gcode.scripts)
    check(any('done by the toolhead' in m for m in gcmd.info), gcmd.info)
    check(obj.consumed_seq == 1, obj.consumed_seq)
    # The next press without a new firmware press falls back
    mcu.on_query = None
    run_press(printer, obj)
    check(printer.gcode.scripts == ['COLD_RETRACT DISTANCE=16.000'],
          printer.gcode.scripts)


def test_waits_for_a_late_firmware_report():
    printer, mcu, obj = armed()
    def late(count):
        if count == 2:
            press_fw(mcu, ur.STATUS_DONE, obj.steps)
    mcu.on_query = late
    run_press(printer, obj)
    check(printer.gcode.scripts == [], printer.gcode.scripts)


def test_busy_falls_back_to_the_full_retract():
    printer, mcu, obj = armed()
    press_fw(mcu, ur.STATUS_BUSY)
    run_press(printer, obj)
    check(printer.gcode.scripts == ['COLD_RETRACT DISTANCE=16.000'],
          printer.gcode.scripts)


def test_cut_short_retracts_only_the_rest():
    printer, mcu, obj = armed()
    press_fw(mcu, ur.STATUS_ABORTED, steps=obj.steps // 4)
    run_press(printer, obj)
    rest = 16. - (obj.steps // 4) * STEP_DIST
    check(printer.gcode.scripts == ['COLD_RETRACT DISTANCE=%.3f' % rest],
          printer.gcode.scripts)


def test_no_firmware_press_falls_back():
    printer, mcu, obj = armed()
    start = printer.reactor.now
    run_press(printer, obj)
    check(printer.gcode.scripts == ['COLD_RETRACT DISTANCE=16.000'],
          printer.gcode.scripts)
    check(printer.reactor.now - start <= ur.PRESS_WAIT + ur.QUERY_TIME,
          printer.reactor.now - start)


def test_toolhead_lost_mid_move_runs_nothing():
    printer, mcu, obj = armed()
    press_fw(mcu, ur.STATUS_RUNNING)
    def unplug(count):
        if count == 2:
            mcu.non_critical_disconnected = True
    mcu.on_query = unplug
    gcmd = run_press(printer, obj)
    check(printer.gcode.scripts == [], printer.gcode.scripts)
    check(any('lost' in m for m in gcmd.info), gcmd.info)


def test_stuck_running_raises_and_never_doubles():
    printer, mcu, obj = armed()
    press_fw(mcu, ur.STATUS_RUNNING)
    try:
        run_press(printer, obj)
    except CommandError:
        check(printer.gcode.scripts == [], printer.gcode.scripts)
        return
    raise AssertionError("a retract that never ended was accepted")


def test_reconnect_without_reset_resyncs():
    # The toolhead stayed powered (openocd reset failed): the config CRC
    # matches, so mcu.py sends only restart commands.  The firmware gets
    # unlock_retract_reset (seq 0, disarmed); the host forgets its state.
    printer, mcu, obj = armed()
    press_fw(mcu, ur.STATUS_DONE, obj.steps)
    run_press(printer, obj)
    check(obj.consumed_seq == 1, obj.consumed_seq)
    mcu.non_critical_disconnected = True
    printer.send_event('disconnected')
    mcu.non_critical_disconnected = False
    mcu.build()
    check(mcu.restart_cmds == ['unlock_retract_reset oid=5'],
          mcu.restart_cmds)
    mcu.fw = dict(mcu.fw, seq=0, status=ur.STATUS_NONE, steps=0, armed=0)
    printer.send_event('reconnected')
    check(obj.consumed_seq == 0 and not obj.fw_armed, obj.consumed_seq)
    press_fw(mcu, ur.STATUS_DONE, obj.steps)
    run_press(printer, obj)
    check(printer.gcode.scripts == [], printer.gcode.scripts)


def test_late_macros_never_retract_on_top():
    # Two presses the toolhead retracted for, both macros run late: the
    # first sees seq 2 while it is consuming press 1
    printer, mcu, obj = armed()
    press_fw(mcu, ur.STATUS_DONE, obj.steps)
    mcu.responses['unlock_retract_event'](dict(mcu.fw))
    press_fw(mcu, ur.STATUS_DONE, obj.steps)
    mcu.responses['unlock_retract_event'](dict(mcu.fw))
    run_press(printer, obj)
    run_press(printer, obj)
    check(printer.gcode.scripts == [], printer.gcode.scripts)
    check(obj.consumed_seq == 2, obj.consumed_seq)


def test_late_macros_after_two_refusals_retract_each():
    printer, mcu, obj = armed()
    for _ in range(2):
        press_fw(mcu, ur.STATUS_BUSY)
        mcu.responses['unlock_retract_event'](dict(mcu.fw))
    run_press(printer, obj)
    run_press(printer, obj)
    check(printer.gcode.scripts == ['COLD_RETRACT DISTANCE=16.000'] * 2,
          printer.gcode.scripts)


def test_late_macro_with_unknown_older_press_does_nothing():
    # The event for press 1 was lost: assume it moved
    printer, mcu, obj = armed()
    press_fw(mcu, ur.STATUS_BUSY)
    press_fw(mcu, ur.STATUS_BUSY)
    run_press(printer, obj)
    check(printer.gcode.scripts == [], printer.gcode.scripts)


def test_fallback_0_accounts_for_the_press_only():
    printer, mcu, obj = armed()
    run_press(printer, obj, {'FALLBACK': 0})
    check(printer.gcode.scripts == [], "host retract with FALLBACK=0")
    press_fw(mcu, ur.STATUS_DONE, obj.steps)
    run_press(printer, obj, {'FALLBACK': 0})
    check(obj.consumed_seq == 1, obj.consumed_seq)
    check(printer.gcode.scripts == [], printer.gcode.scripts)


def test_press_moved_reports_this_press():
    # The press macro clears the guard offset on press_moved, also before
    # its own arm (FALLBACK=0)
    printer, mcu, obj = armed()
    check(obj.get_status(0)['press_moved'] is False, "starts False")
    press_fw(mcu, ur.STATUS_DONE, obj.steps)
    run_press(printer, obj, {'FALLBACK': 0})
    check(obj.get_status(0)['press_moved'] is True, "FALLBACK=0 done")
    run_press(printer, obj, {'FALLBACK': 0})
    check(obj.get_status(0)['press_moved'] is False, "no press: stale")
    press_fw(mcu, ur.STATUS_BUSY)
    run_press(printer, obj, {'FALLBACK': 0})
    check(obj.get_status(0)['press_moved'] is False, "busy")
    press_fw(mcu, ur.STATUS_ABORTED, steps=3)
    run_press(printer, obj, {'FALLBACK': 0})
    check(obj.get_status(0)['press_moved'] is True, "cut short")
    press_fw(mcu, ur.STATUS_DONE, obj.steps)
    run_press(printer, obj)
    check(obj.get_status(0)['press_moved'] is True, "armed done")


def test_press_while_printing_is_consumed():
    printer, mcu, obj = armed()
    printer.state = 'printing'
    mcu.responses['unlock_retract_event'](
        {'seq': 1, 'status': ur.STATUS_BUSY, 'steps': 0, 'clock': 1})
    check(obj.consumed_seq == 1, "a press no macro consumes stays pending")


######################################################################
# Shipped config
######################################################################

def read(path):
    with open(path, encoding='utf-8') as f:
        return f.read()


def section(text, name):
    m = re.search(r'^\[%s\]\n(.*?)(?=^\[)' % re.escape(name), text,
                  re.M | re.S)
    check(m, "no [%s]" % name)
    opts = {}
    for line in m.group(1).split('\n'):
        line = line.split('#', 1)[0]
        if ':' in line and not line.startswith((' ', '\t')):
            k, v = line.split(':', 1)
            opts[k.strip()] = v.strip()
    return opts


def test_m1_config():
    core = read(os.path.join(M1, 'core.cfg'))
    sect = section(core, 'unlock_retract')
    button = section(core, 'gcode_button toolhead_umbilical_unlock_button')
    cold = section(core, 'cold_retract')
    check(sect['button_pin'] == button['pin'], (sect, button))
    check(sect['stepper'] == cold['stepper'] == 'extruder', sect)
    for k in ('velocity', 'accel'):
        check(float(sect[k]) == float(cold[k]), k)
    # 65 mm, Harry 2026-12-11 (was 16)
    check(float(sect['distance']) == float(cold['max_distance']) == 65.,
          sect)


def prefix_sections(text, *prefixes):
    names = re.findall(r'^\[([^\]]+)\]', text, re.M)
    return {n: section(text, n) for n in names if n.startswith(prefixes)}


def test_m1_firmware_debounce_matches_the_gcode_button():
    core = read(os.path.join(M1, 'core.cfg'))
    sect = section(core, 'unlock_retract')
    button = section(core, 'gcode_button toolhead_umbilical_unlock_button')
    check('debounce_time' not in sect, "set by the gcode_button only")
    sects = prefix_sections(core, 'cold_retract', 'gcode_button ')
    printer, mcu, obj = make(
        values={k: v for k, v in sect.items() if k == 'button_pin'},
        sections=sects)
    delay = float(button['debounce_delay'])
    check(obj.debounce_time == delay, (obj.debounce_time, delay))
    span = (debounce_count(mcu) - 1) * obj.sample_time
    check(span >= delay - 1e-9, (span, delay))


def test_press_macro_never_retracts_twice():
    text = read(os.path.join(M1, 'macros', 'toolhead.cfg'))
    m = re.search(r'\[gcode_macro TOOLHEAD_UMBILICAL_UNLOCK_BUTTON_PRESSED\]'
                  r'(.*?)\n\[', text, re.S)
    body = re.sub(r'^\s*[;#].*$', '', m.group(1), flags=re.M)
    block = re.search(r"\{% if 'unlock_retract' in printer %\}\s*"
                      r"UNLOCK_RETRACT\s*\{% else %\}\s*"
                      r"COLD_RETRACT DISTANCE=65\s*\{% endif %\}", body)
    check(block, "UNLOCK_RETRACT and COLD_RETRACT are not exclusive")
    check(body.count('UNLOCK_RETRACT\n') == 1, "UNLOCK_RETRACT once")
    check(body.count('COLD_RETRACT') == 1, "COLD_RETRACT once")
    # Before the macro's own arm: the toolhead's retract only
    check(body.count('UNLOCK_RETRACT FALLBACK=0') == 1, "FALLBACK=0")
    check(body.index('UNLOCK_RETRACT FALLBACK=0')
          < body.index('elif printer.print_stats.state'), "not-armed branch")
    check(body.index('M104 S0') < body.index('UNLOCK_RETRACT\n')
          < body.index('SET_STEPPER_ENABLE'),
          "heater off first, stepper disabled after the retract")


def main():
    tests = [v for k, v in sorted(globals().items())
             if k.startswith('test_') and callable(v)]
    for t in tests:
        print("== " + t.__name__)
        t()
    print("All %d unlock_retract tests passed" % len(tests))


if __name__ == '__main__':
    main()
