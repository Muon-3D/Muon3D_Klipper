"""PA_TEST_BEGIN / PA_TEST_END (klippy/extras/pa_line_test.py), no printer.

The module measures the PA test lanes of the M1 start G-code from the load
cell samples and the commanded extruder moves.  These tests drive its
analysis core with recorded bench runs from bradawl (fixtures/, every 2nd
sample) whose printed PA is known, and with a synthetic first-order hot end:

- PETG 240 C in free air (t24): passes, lag 0.061 s.  Printed 0.060-0.065.
- ASA 255 C on the bed at mean 4 (b7 P5): the unexplained force moves the
  load the wrong way; both direction gates reject it.
- PETG 240 C on the bed at mean 5 (b5 P3): right way, but its lag read 94 ms
  (printed 0.060-0.065); the 3rd-harmonic ratio (1.28) rejects it.
- ASA 255 C on the bed at mean 10 (b8 L10a): right way but on the floor.
- A synthetic tau = 50 ms response is measured to within 2.5 ms.
- The mode and material rules decide which PA is set and the log is written.
- The analysis runs in a child process: its limit, its failures, and what
  ends the wait for it.
- PA_TEST_BEGIN / PA_TEST_END end to end on fake Klipper objects, and no
  failure inside them (a missing trapq, a broken collector) escapes: an
  exception there would shut the printer down or end the print.

    python3 test/pa_line_test/test_pa_line_test.py
"""
import contextlib
import gzip
import json
import logging
import math
import os
import random
import re
import shutil
import sys
import tempfile
import time
import types

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, '..', '..', 'klippy', 'extras', 'pa_line_test.py')
AREA = math.pi * 1.75 ** 2 / 4


def load_module():
    mod = types.ModuleType('pa_line_test')
    mod.__file__ = os.path.abspath(SRC)
    exec(compile(open(SRC).read(), SRC, 'exec'), mod.__dict__)
    return mod


pa = load_module()


def fixture(name):
    with gzip.open(os.path.join(HERE, 'fixtures', name + '.json.gz'),
                   'rt') as f:
        b = json.load(f)
    return ([tuple(s) for s in b['samples']], [tuple(m) for m in b['moves']],
            b['press_dir'], b['floor_counts'])


def run(name):
    samples, moves, pdir, floor = fixture(name)
    return pa.analyse(samples, moves, AREA, pdir, floor, pa.DEFAULT_CFG)


def test_petg_free_air_passes():
    segs, chosen = run('petg_free_t24_purge2')
    assert chosen is not None, segs
    assert abs(chosen['lag'] - 0.061) < 0.004, chosen['lag']
    assert chosen['f5_ratio'] is not None and 0.6 < chosen['f5_ratio'] < 0.8
    roles = sorted(s['role'] for s in segs)
    assert roles == ['candidate', 'check'], roles


def test_wrong_way_rejected():
    segs, chosen = run('asa_bed_b7_P5')
    assert chosen is None
    assert 'wrong_way_settled' in segs[0]['reasons'], segs[0]
    assert 'wrong_way_1hz' in segs[0]['reasons'], segs[0]


def test_bed_petg_rejected_by_harmonic_ratio():
    segs, chosen = run('petg_bed_b5_P3')
    assert chosen is None
    assert segs[0]['reasons'] == ['harmonic_ratio'], segs[0]
    assert abs(segs[0]['lag'] - 0.094) < 0.004


def test_floor_rejected():
    segs, chosen = run('asa_bed_b8_L10a')
    assert chosen is None
    assert 'floor' in segs[0]['reasons'], segs[0]


def synthetic(tau, mean=5., step=1., level=0.39, cycles=8, gain=-150000.,
              rate=1000., noise=8000., seed=1):
    """A constant-speed lane: anchor, square wave, tail.  The load follows a
    first-order lag of the flow, delayed by the 4 ms sensor delay."""
    rnd = random.Random(seed)
    moves, t = [], 0.
    seq = [(mean, 1.0)] + [(mean - step, level), (mean + step, level)] * cycles
    seq += [(mean, 1.0)]
    for q, d in seq:
        moves.append((t, d, q / AREA, 0.))
        t += d
    samples, y = [], mean
    k = 1. - math.exp(-1. / (rate * tau))
    n = int(t * rate)
    flows = pa.flow_at(moves, [i / rate for i in range(n)], AREA)
    delay = int(0.004 * rate)
    for i in range(n):
        y += k * (flows[max(0, i - delay)] - y)
        samples.append((i / rate, int(gain * y + rnd.gauss(0., noise))))
    return samples, moves


def test_synthetic_lag():
    samples, moves = synthetic(0.050)
    segs, chosen = pa.analyse(samples, moves, AREA, -1., None,
                              pa.DEFAULT_CFG)
    assert chosen is not None, segs
    assert abs(chosen['lag'] - 0.050) < 0.0025, chosen['lag']
    assert chosen['slope'] > 100000


def test_synthetic_wrong_way():
    samples, moves = synthetic(0.050, gain=+150000.)
    segs, chosen = pa.analyse(samples, moves, AREA, -1., None,
                              pa.DEFAULT_CFG)
    assert chosen is None
    assert 'wrong_way_settled' in segs[0]['reasons']


# --- the decision and the log, with a fake printer ----------------------
class Gcmd(object):
    def __init__(self, params):
        self.params = params
        self.said = []

    def get(self, k, default=None):
        return self.params.get(k, default)

    def get_float(self, k, default=None, minval=None):
        v = self.params.get(k)
        return default if v is None else float(v)

    def get_int(self, k, default=None):
        v = self.params.get(k)
        return default if v is None else int(v)

    def respond_info(self, msg):
        self.said.append(msg)

    def error(self, msg):
        return Exception(msg)


class Config(object):
    def __init__(self, printer, opts):
        self.printer, self.opts = printer, opts

    def get_printer(self):
        return self.printer

    def get(self, k, default=None):
        return self.opts.get(k, default)

    def getint(self, k, default=None, minval=None):
        return int(self.opts.get(k, default)) if self.opts.get(
            k, default) is not None else None

    def getfloat(self, k, default=None, minval=None, above=None):
        return float(self.opts.get(k, default))

    def getboolean(self, k, default=None):
        return bool(self.opts.get(k, default))

    def getchoice(self, k, choices, default):
        return choices[self.opts.get(k, default)]


class Printer(object):
    def __init__(self):
        self.scripts = []
        self.gcode = types.SimpleNamespace(
            register_command=lambda *a, **kw: None,
            run_script_from_command=self.scripts.append)

    def lookup_object(self, name, default=None):
        if name == 'gcode':
            return self.gcode
        return default

    def load_object(self, config, name):
        return None

    def get_reactor(self):
        if not hasattr(self, 'reactor'):
            self.reactor = FakeReactor()
        return self.reactor

    def register_event_handler(self, event, cb):
        self.events = getattr(self, 'events', {})
        self.events.setdefault(event, []).append(cb)

    def send_event(self, event):
        for cb in self.events.get(event, []):
            cb()

    shutdown = False

    def is_shutdown(self):
        return self.shutdown

    def invoke_shutdown(self):
        self.shutdown = True
        self.send_event('klippy:shutdown')


class FakeReactor(object):
    """Real time; timers run only while something pauses."""
    NEVER = 9999999999999999.

    def __init__(self):
        self.timers = []

    def monotonic(self):
        return time.monotonic()

    def register_timer(self, cb, waketime):
        timer = [cb, waketime]
        self.timers.append(timer)
        return timer

    def unregister_timer(self, timer):
        self.timers.remove(timer)

    def pause(self, waketime):
        while True:
            now = time.monotonic()
            for timer in list(self.timers):
                if timer in self.timers and timer[1] <= now:
                    timer[1] = timer[0](now)
            if now >= waketime:
                return now
            time.sleep(.005)

    def drain(self, limit=60.):
        end = time.monotonic() + limit
        while self.timers:
            assert time.monotonic() < end, 'timer never ended'
            self.pause(time.monotonic() + .02)


def make(opts):
    printer = Printer()
    return pa.PALineTest(Config(printer, opts)), printer


def decide(opts, material, measured, default_pa=0.06, mode=None):
    tmp = tempfile.mkdtemp()
    try:
        opts = dict(opts, log_dir=tmp)
        t, printer = make(opts)
        mode = mode or t.mode
        job = {'no_apply': False, 'default_pa': default_pa,
               'pa_before': 0.076, 'log_dir': tmp, 'log_keep': 200,
               'apply': mode == 'apply' and material in t.apply_materials,
               'samples': [(0., 1)], 'moves': [(0., 1., 1., 0.)],
               'area': AREA, 'press_dir': -1., 'floor': None,
               'cfg': pa.DEFAULT_CFG, 'factor': 1., 'pa_min': t.pa_min,
               'pa_max': t.pa_max,
               'record': {'time': 0., 'material': material, 'kind': 'bed'}}
        real = pa.analyse
        chosen = {'lag': measured, 'mean': 5.} if measured else None
        pa.analyse = lambda *a: ([], chosen)
        try:
            rec = pa.run_job(job)
            pa.write_index(tmp, rec)
        finally:
            pa.analyse = real
        printer.scripts.append('SET_PRESSURE_ADVANCE ADVANCE=%.4f'
                               % rec['pa_used'])
        idx = open(os.path.join(tmp, 'index.jsonl')).read().splitlines()
        assert len(idx) == 1 and json.loads(idx[0])['pa_source']
        files = [f for f in os.listdir(tmp) if f.endswith('.json.gz')]
        assert len(files) == 1, files
        return printer.scripts[-1], json.loads(idx[0])
    finally:
        shutil.rmtree(tmp)


def test_shadow_uses_default():
    cmd, rec = decide({'mode': 'shadow'}, 'PETG', 0.064)
    assert cmd == 'SET_PRESSURE_ADVANCE ADVANCE=0.0600', cmd
    assert rec['pa_source'] == 'default'


def test_apply_needs_listed_material():
    cmd, rec = decide({'mode': 'apply', 'apply_materials': 'ASA'}, 'PETG',
                      0.064)
    assert rec['pa_source'] == 'default', rec
    cmd, rec = decide({'mode': 'apply', 'apply_materials': 'PETG, ASA'},
                      'PETG', 0.064)
    assert cmd == 'SET_PRESSURE_ADVANCE ADVANCE=0.0640', cmd
    assert rec['pa_source'] == 'measured'


def test_apply_failed_falls_back():
    cmd, rec = decide({'mode': 'apply', 'apply_materials': 'PETG'}, 'PETG',
                      None)
    assert rec['pa_source'] == 'default'


def test_no_default_keeps_current():
    cmd, rec = decide({'mode': 'shadow'}, 'PETG', 0.064, default_pa=None)
    assert cmd == 'SET_PRESSURE_ADVANCE ADVANCE=0.0760', cmd
    assert rec['pa_source'] == 'unchanged'



# --- the commands end to end, with fake Klipper objects -------------------
class FakeCollector(object):
    def __init__(self, samples, fail=False):
        self.samples, self.fail, self.started = samples, fail, False

    def start_collecting(self, min_time=None):
        self.started = True

    def collect_until(self, print_time=None):
        if self.fail:
            raise RuntimeError('collector broke')
        return [(t, 0., c, 0) for t, c in self.samples], 0

    def stop_collecting(self):
        self.started = False
        return [], 0


class FakeMove(object):
    def __init__(self, pt, mt, v0, ac):
        self.print_time, self.move_t, self.start_v, self.accel = pt, mt, v0, ac


class FakeDump(object):
    def __init__(self, moves):
        self.moves = moves

    def extract_trapq(self, start, end):
        return [FakeMove(*m) for m in self.moves], None


class E2EPrinter(Printer):
    command_error = RuntimeError

    def __init__(self, samples, moves, attr='dtrapqs', fail=False):
        Printer.__init__(self)
        self.handlers = {}
        self.gcode.register_command = (
            lambda name, fn, desc=None: self.handlers.__setitem__(name, fn))
        self.collector = FakeCollector(samples, fail)
        self.t_end = samples[-1][0]
        lc = types.SimpleNamespace(get_collector=lambda: self.collector)
        self.probe = types.SimpleNamespace(
            get_load_cell=lambda: lc,
            get_press_direction=lambda zero=None: -1.)
        es = types.SimpleNamespace(pressure_advance=0.076)
        ext = types.SimpleNamespace(filament_area=AREA, extruder_stepper=es)
        self.calls = 0

        def lookahead(cb):
            self.calls += 1
            cb(0. if self.calls == 1 else self.t_end)
        self.toolhead = types.SimpleNamespace(
            register_lookahead_callback=lookahead, wait_moves=lambda: None,
            get_extruder=lambda: ext)
        self.mr = types.SimpleNamespace(**{attr: {'extruder': FakeDump(moves)}})

    def lookup_object(self, name, default=None):
        return {'gcode': self.gcode, 'toolhead': self.toolhead,
                'load_cell_probe': self.probe,
                'motion_report': self.mr}.get(name, default)


def e2e(attr='dtrapqs', fail=False, mode='shadow', setup=None):
    samples, moves, pdir, floor = fixture('petg_free_t24_purge2')
    printer = E2EPrinter(samples, moves, attr, fail)
    tmp = tempfile.mkdtemp()
    t = pa.PALineTest(Config(printer, {'mode': mode, 'log_dir': tmp,
                                       'apply_materials': 'PETG',
                                       'floor_counts': str(floor)}))
    if setup:
        setup(t, printer)
    try:
        begin = Gcmd({'MATERIAL': 'petg', 'DEFAULT_PA': '0.062'})
        printer.handlers['PA_TEST_BEGIN'](begin)
        end = Gcmd({})
        t0 = time.monotonic()
        printer.handlers['PA_TEST_END'](end)
        t.end_took = time.monotonic() - t0
        t.scripts_at_return = list(printer.scripts)
        printer.get_reactor().drain()
        assert not t.children
        files = os.listdir(tmp)
        idx = []
        if 'index.jsonl' in files:
            idx = [json.loads(x) for x in
                   open(os.path.join(tmp, 'index.jsonl')).read().splitlines()]
        return printer, t, end, idx, files
    finally:
        shutil.rmtree(tmp)


def test_e2e_shadow_measures_and_sets_default():
    printer, t, end, idx, files = e2e()
    assert printer.scripts[0] == 'SET_PRESSURE_ADVANCE ADVANCE=0.0010'
    assert printer.scripts[-1] == 'SET_PRESSURE_ADVANCE ADVANCE=0.0620'
    assert idx and idx[0]['result'] == 'passed', idx
    assert abs(idx[0]['measured_pa'] - 0.061) < 0.004, idx[0]
    assert any(f.endswith('.json.gz') for f in files), files
    assert t.get_status(0.)['result'] == 'passed'


def test_e2e_old_motion_report_name():
    # Upstream Klipper later named it trapqs; either must work.
    printer, t, end, idx, files = e2e(attr='trapqs')
    assert idx and idx[0]['result'] == 'passed', idx


def test_e2e_no_trapq_does_not_raise():
    printer, t, end, idx, files = e2e(attr='nothing')
    assert idx and idx[0]['result'] == 'error', idx
    assert printer.scripts[-1] == 'SET_PRESSURE_ADVANCE ADVANCE=0.0620'


def test_e2e_collector_failure_does_not_raise():
    printer, t, end, idx, files = e2e(fail=True)
    assert t.get_status(0.)['result'] == 'error'
    assert printer.scripts[-1] == 'SET_PRESSURE_ADVANCE ADVANCE=0.0620'
    assert 'error' in end.said[-1]

# --- the child process ---------------------------------------------------
def python_child(code):
    return [sys.executable, '-I', '-S', '-c', code]


SLEEPER = 'import time; time.sleep(60)'
DEFAULT = 'SET_PRESSURE_ADVANCE ADVANCE=0.0620'


def child_of(code, **more):
    def setup(t, printer):
        t.child_cmd = python_child(code)
        for k, v in more.items():
            setattr(t, k, v)
    return setup


class Warnings(logging.Handler):
    def __enter__(self):
        self.lines = []
        logging.getLogger().addHandler(self)
        return self.lines

    def __exit__(self, *a):
        logging.getLogger().removeHandler(self)

    def emit(self, record):
        self.lines.append(record.getMessage())


def test_apply_uses_the_child_result():
    printer, t, end, idx, files = e2e(mode='apply')
    assert idx[0]['result'] == 'passed', idx
    assert idx[0]['pa_source'] == 'measured' and len(idx) == 1
    want = 'SET_PRESSURE_ADVANCE ADVANCE=%.4f' % idx[0]['measured_pa']
    assert t.scripts_at_return[-1] == want, t.scripts_at_return
    assert any(f.endswith('.json.gz') for f in files), files


def test_shadow_does_not_wait():
    printer, t, end, idx, files = e2e(
        setup=child_of(SLEEPER, background_limit=1.))
    assert t.end_took < 0.9, t.end_took
    assert t.scripts_at_return[-1] == DEFAULT
    assert idx[0]['result'] == 'error', idx
    assert t.get_status(0.)['result'] == 'error'


def check_default(end, idx, t, printer, warnings, text):
    assert printer.scripts[-1] == DEFAULT, printer.scripts
    assert idx[0]['result'] == 'error' and text in idx[0]['reason'], idx
    assert len(warnings) == 1 and text in warnings[0], warnings


def test_slow_child_hits_the_limit():
    ticks = []

    def setup(t, printer):
        t.child_cmd, t.wait_limit = python_child(SLEEPER), 0.6
        r = printer.get_reactor()

        def tick(now):
            ticks.append(now)
            return now + .05
        t.tick = r.register_timer(tick, 0.)
        handler = printer.handlers['PA_TEST_END']

        def end(gcmd):
            handler(gcmd)
            r.unregister_timer(t.tick)
        printer.handlers['PA_TEST_END'] = end
    with Warnings() as w:
        printer, t, end, idx, files = e2e(mode='apply', setup=setup)
    assert 0.6 <= t.end_took < 3., t.end_took
    assert len(ticks) >= 5, ticks       # the reactor kept running
    check_default(end, idx, t, printer, w, 'took longer')


def test_crash_garbage_and_failed_start():
    for cmd, text in (
            (python_child('raise SystemExit(3)'), 'exit 3'),
            (python_child('print("nonsense")'), 'Expecting value'),
            (python_child('print(\'{"result": "passed"}\')'), 'measured_pa'),
            ([os.path.join(HERE, 'no-such-program')], 'could not start')):
        def setup(t, printer):
            t.child_cmd = cmd
        with Warnings() as w:
            printer, t, end, idx, files = e2e(mode='apply', setup=setup)
        check_default(end, idx, t, printer, w, text)


def during_wait(action):
    """PA_TEST_END with a child that never ends; action runs 0.2 s in."""
    seen = {}

    def setup(t, printer):
        t.child_cmd = python_child(SLEEPER)
        r = printer.get_reactor()

        def fire(now):
            seen['child'] = t.children[0]
            seen['at'] = now
            action(printer)
            return r.NEVER

        def begin_hook(gcmd, fn=printer.handlers['PA_TEST_BEGIN']):
            fn(gcmd)
            seen['timer'] = r.register_timer(fire, r.monotonic() + .2)

        def end_hook(gcmd, fn=printer.handlers['PA_TEST_END']):
            fn(gcmd)
            r.unregister_timer(seen['timer'])
        printer.handlers['PA_TEST_BEGIN'] = begin_hook
        printer.handlers['PA_TEST_END'] = end_hook
    printer, t, end, idx, files = e2e(mode='apply', setup=setup)
    assert t.end_took < 3., t.end_took
    assert seen['child'].proc.returncode is not None, 'not reaped'
    return printer, t, end, idx


def test_shutdown_during_wait_kills_the_child():
    def stop(printer):
        printer.invoke_shutdown()
    printer, t, end, idx = during_wait(stop)
    assert printer.scripts == ['SET_PRESSURE_ADVANCE ADVANCE=0.0010']
    assert not idx and not end.said


def test_pause_ends_the_wait():
    printer, t, end, idx = during_wait(
        lambda p: p.send_event('pause_resume:stop_requested'))
    assert printer.scripts[-1] == DEFAULT
    assert 'cancel or pause' in idx[0]['reason'], idx


def load_gcode():
    src = os.path.join(HERE, '..', '..', 'klippy', 'gcode.py')
    mod = types.ModuleType('gcode')
    exec(compile(open(src).read(), src, 'exec'), mod.__dict__)
    return mod


def dispatch_of(gc, printer):
    d = object.__new__(gc.GCodeDispatch)
    d.printer, d.mutex = printer, contextlib.nullcontext()
    d._process_commands = lambda *a, **kw: None
    return d


def typed_by_client(gc, printer, line):
    dispatch_of(gc, printer).run_client_script(line, 'webhooks')


def typed_on_console(gc, printer, line):
    io = object.__new__(gc.GCodeIO)
    io.gcode = dispatch_of(gc, printer)
    io.fd, wr = os.pipe()
    os.write(wr, (line + '\n').encode())
    io.input_log, io.bytes_read, io.partial_input = [], 0, ''
    io.pending_commands, io.pipe_is_active = [], False
    io.is_fileinput, io.is_processing_data = False, True
    io.m112_r = re.compile('^(?:[nN][0-9]+)?\\s*[mM]112(?:\\s|$)')
    try:
        io._process_data(0.)
    finally:
        os.close(wr)
        os.close(io.fd)


def test_typed_stop_commands_end_the_wait():
    gc = load_gcode()
    for send, line in ((typed_by_client, 'PAUSE'),
                       (typed_by_client, 'G4 P1\ncancel_print'),
                       (typed_on_console, 'N7 CANCEL_PRINT ; now')):
        printer, t, end, idx = during_wait(
            lambda p: send(gc, p, line))
        assert printer.scripts[-1] == DEFAULT
        assert 'cancel or pause' in idx[0]['reason'], (line, idx)


def test_other_typed_commands_do_not_count():
    gc = load_gcode()
    seen = []
    printer = types.SimpleNamespace(send_event=seen.append)
    for line in ('PAUSE_AT_LAYER', 'M117 PAUSE', '; CANCEL_PRINT',
                 'CANCEL_PRINT_BASE', 'M220 S90'):
        typed_by_client(gc, printer, line)
        typed_on_console(gc, printer, line)
    assert not seen, seen


def test_cancel_ends_the_wait():
    def cancel(printer):
        sd = types.SimpleNamespace(is_cancel_pending=lambda: True)
        found = printer.lookup_object
        printer.lookup_object = (lambda name, default=None:
                                 sd if name == 'virtual_sdcard'
                                 else found(name, default))
    printer, t, end, idx = during_wait(cancel)
    assert printer.scripts[-1] == DEFAULT
    assert 'cancel or pause' in idx[0]['reason'], idx


def real_child():
    return python_child(pa.CHILD_BOOT) + [os.path.abspath(SRC)]


def test_child_matches_in_process_analysis():
    for name in ('petg_free_t24_purge2', 'asa_bed_b7_P5', 'petg_bed_b5_P3',
                 'asa_bed_b8_L10a'):
        samples, moves, pdir, floor = fixture(name)
        segs, chosen = pa.analyse(samples, moves, AREA, pdir, floor,
                                  pa.DEFAULT_CFG)
        want = (None if chosen is None
                else round(min(max(chosen['lag'], .005), .15), 4))
        tmp = tempfile.mkdtemp()
        child = pa.Child(real_child(), {
            'record': {'time': 0., 'material': 'PETG', 'kind': 'bed'},
            'samples': samples, 'moves': moves, 'area': AREA,
            'press_dir': pdir, 'floor': floor, 'cfg': pa.DEFAULT_CFG,
            'factor': 1., 'pa_min': .005, 'pa_max': .15, 'apply': False,
            'no_apply': False, 'default_pa': .06, 'pa_before': .07,
            'log_dir': tmp, 'log_keep': 5})
        try:
            child.proc.wait(60.)
            rec = child.result()
        finally:
            child.close()
            shutil.rmtree(tmp)
        assert rec['segments'] == json.loads(json.dumps(segs)), name
        assert rec.get('measured_pa') == want, (name, rec, want)


def test_one_line_when_stopped_after_the_data_file():
    # The child does its whole job, then does not exit.
    code = ('import runpy, sys, time; '
            'runpy.run_path(sys.argv[1], run_name="__main__"); time.sleep(60)')

    def setup(t, printer):
        t.child_cmd = python_child(code) + [os.path.abspath(SRC)]
        t.wait_limit = 4.
    printer, t, end, idx, files = e2e(mode='apply', setup=setup)
    assert len(idx) == 1, idx
    assert idx[0]['pa_source'] == 'default' and idx[0]['pa_used'] == 0.062
    assert idx[0]['file'] and idx[0]['file'] in files, (idx, files)


def test_partial_logs_are_dropped_at_the_next_test():
    seen = {}

    def setup(t, printer):
        path = os.path.join(t.log_dir, 'x.json.gz.tmp')
        open(path, 'w').close()
        seen['path'] = path
    printer, t, end, idx, files = e2e(setup=setup)
    assert 'x.json.gz.tmp' not in files, files


def test_child_gets_no_inherited_descriptors():
    tmp = tempfile.TemporaryFile()
    os.set_inheritable(tmp.fileno(), True)
    probe = ('import os, sys\n'
             'try:\n os.fstat(%d); sys.exit(7)\n'
             'except OSError:\n sys.exit(0)\n' % tmp.fileno())
    child = pa.Child(python_child(probe), {})
    try:
        assert child.proc.wait(30.) == 0, child.proc.returncode
    finally:
        child.close()
        tmp.close()


# --- the flow curve (KAN-15193) -------------------------------------------
CFG = dict(pa.DEFAULT_CFG)


def lane(mean, lag, reasons=(), role='candidate'):
    return {'mean': mean, 'lag': lag, 'role': role, 'reasons': list(reasons),
            'passed': not reasons}


def test_curve_two_lanes():
    fit = pa.fit_curve([lane(5., .0364), lane(9., .0261),
                        lane(5., .02, role='check')], .0525, CFG)
    assert fit['ok'] and abs(fit['scale'] - .0283) < .0005, fit


def test_curve_soft_gate_is_no_veto():
    fit = pa.fit_curve([lane(5., .0364), lane(9., .0261, ['harmonic_ratio'])],
                       .0525, CFG)
    assert fit['ok'] and len(fit['lanes']) == 2, fit


def test_curve_refused():
    for segs, default_pa, word in (
            ([], .05, 'no usable lane'),
            ([lane(5., .0364), lane(9., .0261, ['wrong_way_settled'])], .0525,
             'wrong way'),
            ([lane(9., .0261, ['halves_disagree'])], .0525, 'no lane passed'),
            ([lane(5., .094, ['harmonic_ratio']),
              lane(9., .055, ['halves_disagree'])], .0625, 'no lane passed'),
            ([lane(5., .0364), lane(9., .0261)], 0., 'off in the slicer'),
            ([lane(5., .020), lane(9., .06)], .0525, 'disagree'),
            ([lane(5., .0364), lane(9., .0261)], .15, 'too far'),
            ([lane(5., .0364), lane(9., .0261)], .02, 'too far'),
            ([lane(5., .119), lane(9., .09)], None, 'out of range')):
        fit = pa.fit_curve(segs, default_pa, CFG)
        assert not fit['ok'] and word in fit['reason'], (word, fit)


def write_gcode(path, n=400, size=0, mode='M83'):
    # n moves of 10 mm at 5 mm3/s, then n at 12 mm3/s
    with open(path, 'w') as f:
        f.write('%s\nG92 E0\nG1 X0 Y0 F6000\n' % (mode,))
        e = 0.
        for q in (5., 12.):
            for i in range(n):
                de = q / AREA * .1
                e = de if mode == 'M83' else e + de
                f.write('G1 X10 Y0 E%.5f F6000 ; x\n' % (e,))
                f.write('G1 X0 Y0 F12000\n')
        f.write(';' * size)


def test_scan_flows():
    tmp = tempfile.mkdtemp()
    try:
        path = os.path.join(tmp, 'a.gcode')
        for mode in ('M83', 'M82', '; not said'):
            write_gcode(path, mode=mode)
            r = pa.scan_flows(path, AREA)
            assert abs(r['p99'] - 12.) < .11 and abs(r['p5'] - 5.) < .11, r
        write_gcode(path, n=20000)
        r = pa.scan_flows(path, AREA, max_bytes=100000)
        assert r['sampled'] and abs(r['p99'] - 12.) < .11, r
        with open(path, 'wb') as f:
            f.write(b'\xff\x00G1 X E F\nG1 Xq\n' * 500)
        assert pa.scan_flows(path, AREA) is None
    finally:
        shutil.rmtree(tmp)


def curve_e2e(gcode=None, fail_set=False, **opts):
    calls = []

    def setup(t, printer):
        t.flow_curve = True
        for k, v in opts.items():
            setattr(t, k, v)
        es = printer.toolhead.get_extruder().extruder_stepper

        def set_pa_curve(*a):
            if fail_set:
                raise RuntimeError('no')
            calls.append(a)
        es.set_pa_curve = set_pa_curve
        if gcode:
            t._gcode_path = lambda: gcode
    return e2e(mode='apply', setup=setup) + (calls,)


def test_curve_is_applied():
    tmp = tempfile.mkdtemp()
    try:
        path = os.path.join(tmp, 'a.gcode')
        write_gcode(path)
        printer, t, end, idx, files, calls = curve_e2e(path)
        assert idx[0]['pa_source'] == 'curve', idx
        (base, slope, lo, hi, default_pa), = calls
        assert abs(base + slope / 8. - .061) < .004, calls
        assert lo == 3. and abs(hi - 12.) < .11 and default_pa == .062, calls
        # Nothing after the curve may set a single value
        assert printer.scripts == ['SET_PRESSURE_ADVANCE ADVANCE=0.0010']
        assert 'curve: PA' in end.said[-1], end.said
    finally:
        shutil.rmtree(tmp)


def test_curve_without_a_readable_file():
    for path in (None, '/does/not/exist.gcode'):
        printer, t, end, idx, files, calls = curve_e2e(path)
        assert idx[0]['pa_source'] == 'curve' and calls[0][3] == 20., idx


def test_curve_falls_back_to_the_default():
    for opts in ({'fail_set': True}, {'pa_max': .05},
                 {'cfg': dict(CFG, curve_ratio_max=1.0)}):
        with Warnings():
            printer, t, end, idx, files, calls = curve_e2e(**opts)
        assert not calls and idx[0]['pa_source'] == 'default', (opts, idx)
        assert printer.scripts[-1] == DEFAULT, printer.scripts


def test_the_fallback_removes_a_curve():
    cleared = []

    def setup(t, printer):
        es = printer.toolhead.get_extruder().extruder_stepper
        es.clear_pa_curve = lambda: cleared.append(len(printer.scripts))
    printer, t, end, idx, files = e2e(setup=setup)
    # before the 0.001 at the start, and before the default at the end
    assert cleared == [0, 1] and printer.scripts[-1] == DEFAULT, cleared


def test_flexible_materials_are_skipped():
    for name, skipped in (('TPU', 1), ('tpu 85a', 1), ('TPU-AMS', 1),
                          ('TPE', 1), ('PEBA', 1), ('PETG', 0), ('PLA', 0)):
        samples, moves, pdir, floor = fixture('petg_free_t24_purge2')
        printer = E2EPrinter(samples, moves)
        t = pa.PALineTest(Config(printer, {'mode': 'apply'}))
        t.cmd_PA_TEST_BEGIN(Gcmd({'MATERIAL': name, 'DEFAULT_PA': '0.05'}))
        assert (t.session['skip'] == 'material_skipped') == bool(skipped), name


if __name__ == '__main__':
    n = 0
    for name, fn in sorted(globals().items()):
        if name.startswith('test_') and callable(fn):
            fn()
            n += 1
            print('ok', name)
    print('%d tests passed' % n)
