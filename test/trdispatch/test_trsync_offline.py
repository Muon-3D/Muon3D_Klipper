"""A homing move must not outlive the MCU that triggers it.

On the M1 the Z home is triggered by the load cell on the toolhead, a
non-critical MCU; the Z stepper is on the main MCU.  The two are joined by
trsync: the host's C trigger dispatch (klippy/chelper/trdispatch.c) only
extends the main MCU's trsync timeout as far as the toolhead has
acknowledged, so a toolhead that stops reporting stops Z within
TRSYNC_TIMEOUT (25 ms) -- in the main MCU, with no host involvement.

bradawl, 2026-12-08 17:07: the toolhead dropped off its link 12 s into a
G28 descent.  The stats show Z stepping stopped about 20 ms after the
toolhead's last bytes, so that fail-safe held.  What did not hold:

* The host declared the toolhead offline ~1 s later and freed its
  serialqueue while the C dispatch still pointed at it.  trdispatch_stop
  (and any further trsync_state from the main MCU, had it come first) then
  used the freed queue.
* home_wait went on to query the dead MCU, mid-reconnect, and the error came
  6 s later as "Unable to obtain 'trigger_analog_state' response".

Part A drives the real C dispatch over socketpairs, with two simulated MCUs
that speak the serial framing: the 25 ms bound, trdispatch_mcu_offline
(immediate stop, dead queue never touched, even after it is freed), a start
with an offline member, and a reconnect.  Part B checks the mcu.py and
trigger_analog.py wiring with stand-ins.

Part A needs Linux, gcc and cffi (it builds klippy/chelper like klippy
does); elsewhere it reports SKIP.  Part B runs anywhere.

    python3 test/trdispatch/test_trsync_offline.py
"""
import os
import sys
import threading
import time
import types

HERE = os.path.dirname(os.path.abspath(__file__))
KLIPPY = os.path.join(HERE, '..', '..', 'klippy')
sys.path.insert(0, KLIPPY)
sys.path.insert(0, os.path.join(KLIPPY, 'extras'))

try:
    import tty
except ImportError:   # Windows: part A is skipped there
    tty = None

for _name in ('serial', 'termios', 'fcntl', 'pty'):
    try:
        __import__(_name)
    except Exception:
        sys.modules[_name] = types.ModuleType(_name)

import msgproto  # noqa: E402

CHECKS = []
FAILED = []


def check(cond, msg):
    CHECKS.append(msg)
    if cond:
        print("ok   " + msg)
    else:
        FAILED.append(msg)
        print("FAIL " + msg)


######################################################################
# Part A: the real C trigger dispatch
######################################################################

FREQ = 1000000.        # simulated MCU clock, 1 MHz: 1 tick = 1 us
EXPIRE_TICKS = 25000   # TRSYNC_TIMEOUT
REPORT_TICKS = 7500    # 30% of it, as MCU_trsync.start
MIN_EXTEND = 6000      # 80% of the report interval
TAG_SET_TIMEOUT, TAG_TRIGGER, TAG_STATE = 70, 71, 72
REASON_HOST_REQUEST, REASON_COMMS_TIMEOUT = 2, 4
SYNC = msgproto.MESSAGE_SYNC
PT = msgproto.PT_uint32()


def vlq(values):
    out = []
    for v in values:
        PT.encode(out, v)
    return out


class SimMCU:
    """The MCU end of one serial link: acks what the host sends, records
    its trsync commands, and sends trsync_state when told to."""
    def __init__(self, name, oid, clock0):
        self.name = name
        self.oid = oid
        self.clock0 = clock0
        # A pty, like the UART the host normally has (it tcflushes it)
        self.fd, self.host_fd = os.openpty()
        tty.setraw(self.host_fd)
        tty.setraw(self.fd)
        self.lock = threading.Lock()
        self.send_lock = threading.Lock()
        self.expect_seq = 1
        self.received = []   # (monotonic, tag, oid, value)
        self.closed = False
        self.thread = threading.Thread(target=self._reader, daemon=True)
        self.thread.start()

    def _send_frame(self, payload):
        with self.lock:
            seq = self.expect_seq
        msglen = len(payload) + msgproto.MESSAGE_MIN
        frame = [msglen, msgproto.MESSAGE_DEST | seq] + payload
        frame += msgproto.crc16_ccitt(frame) + [SYNC]
        with self.send_lock:   # the reader's acks and the reports
            if self.closed:
                return
            try:
                os.write(self.fd, bytes(frame))
            except OSError:
                pass

    def _reader(self):
        buf = b''
        while True:
            try:
                data = os.read(self.fd, 4096)
            except OSError:
                return
            if not data:
                return
            buf += data
            # Frame by the length byte, as the MCU does (0x7e can occur
            # inside a frame); on a bad frame drop to the next sync byte
            while buf:
                msglen = buf[0]
                if not (msgproto.MESSAGE_MIN <= msglen
                        <= msgproto.MESSAGE_MAX):
                    buf = buf[1:]
                    continue
                if len(buf) < msglen:
                    break
                frame = buf[:msglen]
                crc = msgproto.crc16_ccitt(frame[:-3])
                if (frame[-1] != SYNC or list(frame[-3:-1]) != crc
                        or frame[1] & ~msgproto.MESSAGE_SEQ_MASK
                        != msgproto.MESSAGE_DEST):
                    i = buf.find(bytes([SYNC]))
                    buf = buf[i + 1:] if i >= 0 else b''
                    continue
                buf = buf[msglen:]
                self._handle(frame)

    def _handle(self, frame):
        seq = frame[1] & msgproto.MESSAGE_SEQ_MASK
        with self.lock:
            fresh = seq == self.expect_seq
            if fresh:
                self.expect_seq = (seq + 1) & msgproto.MESSAGE_SEQ_MASK
        self._send_frame([])   # ack (a repeat ack asks for a resend)
        if not fresh:
            return
        payload = list(frame[2:-3])
        now = time.monotonic()
        pos = 0
        while pos < len(payload):
            tag, pos = PT.parse(payload, pos)
            oid, pos = PT.parse(payload, pos)
            val, pos = PT.parse(payload, pos)
            with self.lock:
                self.received.append((now, tag, oid, val))

    def clock(self):
        return int((self.clock0() * FREQ))

    def report(self, can_trigger=1, reason=0):
        clock = self.clock() & 0xffffffff
        self._send_frame(vlq([TAG_STATE, self.oid, can_trigger, reason,
                              clock]))
        return clock

    def msgs(self, tag, since=0.):
        with self.lock:
            return [(t, v) for t, tg, oid, v in self.received
                    if tg == tag and oid == self.oid and t >= since]

    def close(self):
        with self.send_lock:
            self.closed = True
        os.close(self.host_fd)
        os.close(self.fd)


class Link:
    """A host serialqueue to one SimMCU, as SerialReader would make it."""
    def __init__(self, ffi_main, lib, name, oid, t0):
        self.lib = lib
        self.oid = oid
        self.sim = SimMCU(name, oid, lambda: lib.get_monotonic() - t0)
        self.sq = lib.serialqueue_alloc(self.sim.host_fd, b'u', 0,
                                        name.encode()[:15])
        lib.serialqueue_set_clock_est(self.sq, FREQ, t0, 0, 0)
        # serialqueue_alloc starts the queue's own background thread
        self.cq = lib.serialqueue_alloc_commandqueue()
        self.tdm = None

    def join(self, lib, td):
        self.tdm = lib.trdispatch_mcu_alloc(td, self.sq, self.cq, self.oid,
                                            TAG_SET_TIMEOUT, TAG_TRIGGER,
                                            TAG_STATE)

    def setup(self, lib):
        clock = self.sim.clock()
        lib.trdispatch_mcu_setup(self.tdm, clock, clock + EXPIRE_TICKS,
                                 EXPIRE_TICKS, MIN_EXTEND)

    def free(self, lib):
        lib.serialqueue_exit(self.sq)
        lib.serialqueue_free(self.sq)
        self.sq = None
        self.sim.close()


def reporter(links, stop, interval=REPORT_TICKS / FREQ):
    """Each live link's MCU reports can_trigger=1 every 7.5 ms."""
    def run():
        while not stop.is_set():
            for link in list(links):
                link.sim.report()
            time.sleep(interval)
    t = threading.Thread(target=run, daemon=True)
    t.start()
    return t


def load_c():
    if not sys.platform.startswith('linux'):
        return None, "not Linux"
    try:
        import cffi  # noqa: F401
        import chelper
    except Exception as e:
        return None, "no cffi/chelper (%s)" % (e,)
    ffi_main, lib = chelper.get_ffi()
    return (ffi_main, lib), None


def test_c_dispatch(ffi_main, lib):
    t0 = lib.get_monotonic()

    # --- A1: the toolhead goes quiet; the main MCU is bounded by 25 ms
    td = lib.trdispatch_alloc()
    tool = Link(ffi_main, lib, "toolhead", 3, t0)
    main = Link(ffi_main, lib, "mcu", 5, t0)
    tool.join(lib, td)
    main.join(lib, td)
    tool.setup(lib)
    main.setup(lib)
    lib.trdispatch_start(td, REASON_HOST_REQUEST)
    live = [tool, main]
    stop = threading.Event()
    rep = reporter(live, stop)
    time.sleep(0.15)
    extended = main.sim.msgs(TAG_SET_TIMEOUT)
    check(len(extended) >= 5,
          "A1: while both report, the main MCU's timeout keeps being"
          " extended (%d set_timeout)" % (len(extended),))
    # the toolhead drops off: no more reports from it
    live.remove(tool)
    silent_at = time.monotonic()
    last_tool_clock = tool.sim.clock()
    time.sleep(0.15)
    later = [v for t, v in main.sim.msgs(TAG_SET_TIMEOUT, silent_at + .010)]
    worst = max([v for t, v in main.sim.msgs(TAG_SET_TIMEOUT)])
    check(worst <= last_tool_clock + EXPIRE_TICKS + 1000,
          "A1: the main MCU's trsync is never extended past 25 ms after"
          " the toolhead's last report (by %+.1f ms)"
          % ((worst - last_tool_clock - EXPIRE_TICKS) / 1000.,))
    check(later == [],
          "A1: no extension at all once the toolhead is quiet (got %d)"
          % (len(later),))
    stop.set()
    rep.join()
    lib.trdispatch_stop(td)

    # --- A2: the host declares the toolhead offline mid-move
    td = lib.trdispatch_alloc()
    tool = Link(ffi_main, lib, "toolhead2", 3, t0)
    main = Link(ffi_main, lib, "mcu2", 5, t0)
    tool.join(lib, td)
    main.join(lib, td)
    tool.setup(lib)
    main.setup(lib)
    lib.trdispatch_start(td, REASON_HOST_REQUEST)
    live = [tool, main]
    stop = threading.Event()
    rep = reporter(live, stop)
    time.sleep(0.10)
    check(main.sim.msgs(TAG_TRIGGER) == [],
          "A2: no trigger while both MCUs are healthy")
    tool_before = len(tool.sim.received)
    offline_at = time.monotonic()
    lib.trdispatch_mcu_offline(tool.tdm, REASON_COMMS_TIMEOUT)
    deadline = offline_at + 0.5
    while not main.sim.msgs(TAG_TRIGGER) and time.monotonic() < deadline:
        time.sleep(0.001)
    trig = main.sim.msgs(TAG_TRIGGER)
    check(len(trig) == 1 and trig[0][1] == REASON_COMMS_TIMEOUT,
          "A2: the main MCU is sent trsync_trigger reason=COMMS_TIMEOUT"
          " (got %r)" % ([v for t, v in trig],))
    if trig:
        check(trig[0][0] - offline_at < 0.025,
              "A2: within the trsync timeout of going offline (%.1f ms)"
              % ((trig[0][0] - offline_at) * 1000.,))
    # the toolhead link may still be up (a serial-only drop): whatever it
    # sends now must change nothing, and nothing more is sent to it
    time.sleep(0.05)
    after_off = len(main.sim.msgs(TAG_SET_TIMEOUT, offline_at + .005))
    check(after_off == 0,
          "A2: no further extension of the main MCU (got %d)" % (after_off,))
    sent_to_tool = [m for m in tool.sim.received[tool_before:]
                    if m[0] > offline_at + .005]
    check(sent_to_tool == [],
          "A2: nothing more is queued to the offline MCU (got %d)"
          % (len(sent_to_tool),))
    # now its serialqueue goes away, as handle_non_critical_disconnect does,
    # while the main MCU keeps reporting; then the move is stopped
    live.remove(tool)
    tool.free(lib)
    time.sleep(0.05)
    lib.trdispatch_stop(td)
    check(True, "A2: main reports and trdispatch_stop after the offline"
          " MCU's queue was freed (no crash)")
    stop.set()
    rep.join()

    # --- A3: a reconnect replaces it, and the next move works normally
    tool2 = Link(ffi_main, lib, "toolhead3", 3, t0)
    lib.trdispatch_mcu_clear(tool.tdm)
    tool2.join(lib, td)
    tool2.setup(lib)
    main.setup(lib)
    mark = time.monotonic()
    lib.trdispatch_start(td, REASON_HOST_REQUEST)
    live = [tool2, main]
    stop = threading.Event()
    rep = reporter(live, stop)
    time.sleep(0.10)
    ext = main.sim.msgs(TAG_SET_TIMEOUT, mark)
    check(len(ext) >= 3 and main.sim.msgs(TAG_TRIGGER, mark) == [],
          "A3: after a reconnect the dispatch runs normally (%d set_timeout)"
          % (len(ext),))
    stop.set()
    rep.join()
    lib.trdispatch_stop(td)

    # --- A4: a move started with an offline member stops at once
    td = lib.trdispatch_alloc()
    tool = Link(ffi_main, lib, "toolhead4", 3, t0)
    main = Link(ffi_main, lib, "mcu4", 5, t0)
    tool.join(lib, td)
    main.join(lib, td)
    lib.trdispatch_mcu_offline(tool.tdm, REASON_COMMS_TIMEOUT)
    tool.free(lib)
    tool.setup(lib)
    main.setup(lib)
    mark = time.monotonic()
    lib.trdispatch_start(td, REASON_HOST_REQUEST)
    deadline = mark + 0.5
    while not main.sim.msgs(TAG_TRIGGER) and time.monotonic() < deadline:
        time.sleep(0.001)
    trig = main.sim.msgs(TAG_TRIGGER)
    check(len(trig) == 1 and trig[0][1] == REASON_COMMS_TIMEOUT,
          "A4: starting with an offline MCU triggers the others at once"
          " (got %r)" % ([v for t, v in trig],))
    lib.trdispatch_stop(td)


######################################################################
# Part B: the Python wiring (stand-ins, no C)
######################################################################

class FakeCompletion:
    def __init__(self):
        self.result = None
    def test(self):
        return self.result is not None
    def complete(self, result):
        self.result = result


class FakeReactor:
    def __init__(self):
        self.pending = []
    def async_complete(self, completion, result):
        self.pending.append((completion, result))
    def run(self):
        for c, r in self.pending:
            c.complete(r)
        self.pending = []


class FakeLib:
    def __init__(self):
        self.calls = []
    def __getattr__(self, name):
        def call(*args):
            self.calls.append((name,) + args)
        return call


class CommandError(Exception):
    pass


def fake_mcu(name, offline=False):
    m = types.SimpleNamespace(non_critical_disconnected=offline,
                              _connecting=False)
    m.get_name = lambda: name
    m.is_fileoutput = lambda: False
    m.register_response = lambda *a: None
    m.get_printer = lambda: types.SimpleNamespace(command_error=CommandError)
    return m


def make_trsync(mcu_mod, m, reactor):
    t = object.__new__(mcu_mod.MCU_trsync)
    t._mcu = m
    t._reactor = reactor
    t._oid = 1
    t._steppers = []
    t._offline = False
    t._trdispatch_mcu = 'tdm-' + m.get_name()
    t._trigger_completion = None
    t._home_end_clock = None
    queries = []
    t._trsync_query_cmd = types.SimpleNamespace(
        send=lambda data: queries.append(data) or {'trigger_reason': 1})
    return t, queries


def test_wiring():
    import mcu as mcu_mod
    real_get_ffi = mcu_mod.chelper.get_ffi
    lib = FakeLib()
    mcu_mod.chelper.get_ffi = lambda: (None, lib)
    try:
        reactor = FakeReactor()
        tool = fake_mcu('toolhead')
        t, queries = make_trsync(mcu_mod, tool, reactor)

        # B1: going offline detaches the C dispatch member and wakes the
        # move as a failure
        tc = FakeCompletion()
        t._trigger_completion = tc
        t.note_offline()
        check(('trdispatch_mcu_offline', 'tdm-toolhead',
               mcu_mod.MCU_trsync.REASON_COMMS_TIMEOUT) in lib.calls,
              "B1: note_offline calls trdispatch_mcu_offline(COMMS_TIMEOUT)")
        reactor.run()
        check(tc.result is True,
              "B1: the move's trigger completion is completed as a failure")

        # B2: stop() on an offline MCU does not query it
        res = t.stop()
        check(res == mcu_mod.MCU_trsync.REASON_COMMS_TIMEOUT and not queries,
              "B2: stop() on an offline MCU returns COMMS_TIMEOUT, no query")

        # B3: the MCU facade notifies every trsync on it
        facade = object.__new__(mcu_mod.MCU)
        facade._name = 'toolhead'
        facade._trsyncs = []
        seen = []
        for i in range(2):
            facade.register_trsync(types.SimpleNamespace(
                note_offline=lambda i=i: seen.append(i)))
        facade.note_trsyncs_offline()
        check(seen == [0, 1], "B3: note_trsyncs_offline reaches every trsync")

        # B4: handle_non_critical_disconnect detaches the trsyncs before the
        # serialqueue is freed
        order = []
        h = object.__new__(mcu_mod.MCUConnectHelper)
        h._name = 'toolhead'
        h._reactor = types.SimpleNamespace(monotonic=lambda: 1000.,
                                           update_timer=lambda *a: None)
        h._printer = types.SimpleNamespace(
            send_event=lambda *a: None,
            lookup_object=lambda name, default=None: default)
        h._mcu = types.SimpleNamespace(
            non_critical_disconnected=False, _connecting=False,
            note_trsyncs_offline=lambda: order.append('trsyncs offline'))
        h._serial = types.SimpleNamespace(
            disconnect=lambda: order.append('serialqueue freed'))
        h._clocksync = types.SimpleNamespace()
        h.is_non_critical = True
        h.non_critical_recon_timer = None
        h.reconnect_interval = 2.
        h._non_critical_disconnect_event_name = "danger:x"
        h.handle_non_critical_disconnect()
        check(order == ['trsyncs offline', 'serialqueue freed'],
              "B4: trsyncs are detached before the serialqueue is freed"
              " (got %r)" % (order,))

        # B5: a homing move cannot start with an offline member
        main = fake_mcu('mcu')
        tm, _ = make_trsync(mcu_mod, main, reactor)
        tt, _ = make_trsync(mcu_mod, fake_mcu('toolhead', offline=True),
                            reactor)
        started = []
        tm.start = tt.start = lambda *a: started.append(a)
        d = object.__new__(mcu_mod.TriggerDispatch)
        d._mcu = tt.get_mcu()
        d._trsyncs = [tt, tm]
        try:
            d.start(1.)
            err = None
        except CommandError as e:
            err = str(e)
        check(err is not None and 'toolhead' in err and not started,
              "B5: TriggerDispatch.start refuses an offline MCU (%r)"
              % (err,))
    finally:
        mcu_mod.chelper.get_ffi = real_get_ffi

    # B6: trigger_analog.home_wait reports the disconnect at once, without
    # querying the dead MCU
    # As klippy loads it (extras is a package: it imports sos_design
    # relatively)
    from extras import trigger_analog
    ta = object.__new__(trigger_analog.MCU_trigger_analog)
    ta._mcu = fake_mcu('toolhead', offline=True)
    ta._printer = types.SimpleNamespace(command_error=CommandError)
    asked = []
    ta._clear_home = lambda: asked.append('clear_home') or 0.
    ta._dispatch = types.SimpleNamespace(
        wait_end=lambda t: None,
        stop=lambda: mcu_mod.MCU_trsync.REASON_COMMS_TIMEOUT)
    try:
        ta.home_wait(1.)
        err = None
    except CommandError as e:
        err = str(e)
    check(err == "Communication timeout during homing: MCU 'toolhead'"
          " disconnected" and not asked,
          "B6: home_wait raises the disconnect without querying (%r)"
          % (err,))


def main():
    loaded, why = load_c()
    if loaded is None:
        print("SKIP part A (real C dispatch): %s" % (why,))
    else:
        test_c_dispatch(*loaded)
    test_wiring()
    sys.stdout.flush()
    if FAILED:
        print("%d of %d checks FAILED" % (len(FAILED), len(CHECKS)))
        os._exit(1)
    print("all %d checks passed" % (len(CHECKS),))
    sys.stdout.flush()
    os._exit(0)


if __name__ == '__main__':
    main()
