# Interface to Klipper micro-controller code
#
# Copyright (C) 2016-2025  Kevin O'Connor <kevin@koconnor.net>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import re, shlex, subprocess, tempfile
import sys, os, signal, zlib, logging, math
import serialhdl, msgproto, pins, chelper, clocksync

class error(Exception):
    pass

# MUON: the MCU answered but is shut down. On a non-critical reconnect that
# means it needs a reset before it can be configured again.
class shutdown_error(error):
    pass

# Minimum time host needs to get scheduled events queued into mcu
MIN_SCHEDULE_TIME = 0.100
# The maximum number of clock cycles an MCU is expected
# to schedule into the future, due to the protocol and firmware.
MAX_SCHEDULE_TICKS = (1<<31) - 1
# Maximum time all MCUs can internally schedule into the future.
# Directly caused by the limitation of MAX_SCHEDULE_TICKS.
MAX_NOMINAL_DURATION = 3.0
# Upper bound on one openocd reset run for restart_method: swdio
SWDIO_OPENOCD_TIMEOUT = 10.
# MUON (KAN-11959): upper bound on one hotplug_flash_command run. The MuonOS
# flasher's own worst case for one board is 280 s (probe 20 + verify 60 +
# write 180 + a resume after a failed write 20).
HOTPLUG_FLASH_TIMEOUT = 300.

def _kill_process_group(proc, grace=5.):
    """Stop proc's whole process group: SIGTERM, then SIGKILL after grace.

    Also runs after a normal exit, for a child the command left behind.
    The wait blocks, which is acceptable only because this runs on a
    timeout or while klippy leaves, never on the normal path.
    """
    try:
        os.killpg(proc.pid, signal.SIGTERM)
    except (ProcessLookupError, PermissionError):
        return
    try:
        proc.wait(timeout=grace)
    except subprocess.TimeoutExpired:
        pass
    try:
        os.killpg(proc.pid, signal.SIGKILL)
    except (ProcessLookupError, PermissionError):
        pass
    proc.wait()

def run_reactor_process(reactor, cmd, timeout):
    """Run cmd to completion through the reactor, never blocking it.

    Returns (returncode, output). Raises subprocess.TimeoutExpired after
    timeout seconds and OSError when cmd cannot be started. The process is
    killed on a timeout, and when klippy leaves while this greenlet waits, so
    it never outlives the wait holding the SWD adapter.

    cmd runs in a session of its own and the whole process group is
    signalled. A flasher is a shell script whose openocd is a grandchild:
    killing only the shell would leave openocd writing the board while a
    restarted klippy drives the same pins.
    """
    # Output goes to a temporary file, not a pipe: nothing reads a pipe
    # while the process runs, so a full one would block the process and look
    # like the timeout below.
    with tempfile.TemporaryFile(mode='w+') as out:
        proc = subprocess.Popen(cmd, stdout=out, stderr=subprocess.STDOUT,
                                text=True, start_new_session=True)
        try:
            deadline = reactor.monotonic() + timeout
            while proc.poll() is None:
                if reactor.monotonic() > deadline:
                    raise subprocess.TimeoutExpired(cmd, timeout)
                reactor.pause(reactor.monotonic() + 0.010)
        finally:
            _kill_process_group(proc)
        out.seek(0)
        output = out.read()
    return proc.returncode, output

######################################################################
# Command transmit helper classes
######################################################################

# Generate a dummy response to query commands when in debugging mode
class DummyResponse:
    def __init__(self, serial, name, oid=None):
        params = {}
        if oid is not None:
            params['oid'] = oid
        msgparser = serial.get_msgparser()
        resp = msgparser.create_dummy_response(name, params)
        resp['#sent_time'] = 0.
        resp['#receive_time'] = 0.
        self._response = resp
    def get_response(self, cmds, cmd_queue, minclock=0, reqclock=0, retry=True):
        return dict(self._response)

# Class to retry sending of a query command until a given response is received
class RetryAsyncCommand:
    TIMEOUT_TIME = 5.0
    RETRY_TIME = 0.500
    def __init__(self, serial, name, oid=None):
        self.serial = serial
        self.name = name
        self.oid = oid
        self.reactor = serial.get_reactor()
        self.completion = self.reactor.completion()
        self.min_query_time = self.reactor.monotonic()
        self.need_response = True
        self.serial.register_response(self.handle_callback, name, oid)
    def handle_callback(self, params):
        if self.need_response and params['#sent_time'] >= self.min_query_time:
            self.need_response = False
            self.reactor.async_complete(self.completion, params)
    def get_response(self, cmds, cmd_queue, minclock=0, reqclock=0, retry=True):
        cmd, = cmds
        self.serial.raw_send_wait_ack(cmd, minclock, reqclock, cmd_queue)
        self.min_query_time = 0.
        timeout_time = query_time = self.reactor.monotonic()
        if retry:
            timeout_time += self.TIMEOUT_TIME
        while 1:
            params = self.completion.wait(query_time + self.RETRY_TIME)
            if params is not None:
                self.serial.register_response(None, self.name, self.oid)
                return params
            query_time = self.reactor.monotonic()
            if query_time > timeout_time:
                self.serial.register_response(None, self.name, self.oid)
                raise serialhdl.error("Timeout on wait for '%s' response"
                                      % (self.name,))
            self.serial.raw_send(cmd, minclock, minclock, cmd_queue)

# Wrapper around query commands
class CommandQueryWrapper:
    def __init__(self, conn_helper, msgformat, respformat, oid=None,
                 cmd_queue=None, is_async=False):
        self._serial = serial = conn_helper.get_serial()
        self._cmd = serial.get_msgparser().lookup_command(msgformat)
        serial.get_msgparser().lookup_command(respformat)
        self._response = respformat.split()[0]
        self._oid = oid
        self._error = conn_helper.get_mcu().get_printer().command_error
        self._xmit_helper = serialhdl.SerialRetryCommand
        if conn_helper.get_mcu().is_fileoutput():
            self._xmit_helper = DummyResponse
        elif is_async:
            self._xmit_helper = RetryAsyncCommand
        if cmd_queue is None:
            cmd_queue = serial.get_default_command_queue()
        self._cmd_queue = cmd_queue
    def _do_send(self, cmds, minclock, reqclock, retry):
        # Fail fast on non-critical MCUs that are offline (unless reconnecting).
        mcu = getattr(self._serial, "mcu", None)
        if (mcu is not None and getattr(mcu, "is_non_critical", False)
                and getattr(mcu, "non_critical_disconnected", False)
                and not getattr(mcu, "_connecting", False)):
            raise self._error("MCU '%s' is currently disconnected"
                              % (mcu.get_name(),))
        xh = self._xmit_helper(self._serial, self._response, self._oid)
        reqclock = max(minclock, reqclock)
        try:
            return xh.get_response(cmds, self._cmd_queue, minclock, reqclock,
                                   retry)
        except serialhdl.error as e:
            if (mcu is not None and getattr(mcu, "is_non_critical", False)
                    and not getattr(mcu, "_connecting", False)):
                conn_helper = getattr(mcu, "_conn_helper", None)
                if conn_helper is not None:
                    try:
                        conn_helper.handle_non_critical_disconnect()
                    except Exception:
                        pass
            raise self._error(str(e))
    def send(self, data=(), minclock=0, reqclock=0, retry=True):
        return self._do_send([self._cmd.encode(data)], minclock, reqclock,
                             retry)
    def send_with_preface(self, preface_cmd, preface_data=(), data=(),
                          minclock=0, reqclock=0, retry=True):
        cmds = [preface_cmd._cmd.encode(preface_data), self._cmd.encode(data)]
        return self._do_send(cmds, minclock, reqclock, retry)

# Wrapper around command sending
class CommandWrapper:
    def __init__(self, conn_helper, msgformat, cmd_queue=None):
        self._serial = serial = conn_helper.get_serial()
        msgparser = serial.get_msgparser()
        self._cmd = msgparser.lookup_command(msgformat)
        if cmd_queue is None:
            cmd_queue = serial.get_default_command_queue()
        self._cmd_queue = cmd_queue
        self._msgtag = msgparser.lookup_msgid(msgformat) & 0xffffffff
        if conn_helper.get_mcu().is_fileoutput():
            # Can't use send_wait_ack when in debugging mode
            self.send_wait_ack = self.send
    def send(self, data=(), minclock=0, reqclock=0):
        cmd = self._cmd.encode(data)
        self._serial.raw_send(cmd, minclock, reqclock, self._cmd_queue)
    def send_wait_ack(self, data=(), minclock=0, reqclock=0):
        cmd = self._cmd.encode(data)
        self._serial.raw_send_wait_ack(cmd, minclock, reqclock, self._cmd_queue)
    def get_command_tag(self):
        return self._msgtag


######################################################################
# Wrapper classes for MCU pins
######################################################################

class MCU_trsync:
    REASON_ENDSTOP_HIT = 1
    REASON_HOST_REQUEST = 2
    REASON_PAST_END_TIME = 3
    REASON_COMMS_TIMEOUT = 4
    def __init__(self, mcu, trdispatch):
        self._mcu = mcu
        self._trdispatch = trdispatch
        self._reactor = mcu.get_printer().get_reactor()
        self._steppers = []
        self._trdispatch_mcu = None
        self._oid = mcu.create_oid()
        self._cmd_queue = mcu.alloc_command_queue()
        self._trsync_start_cmd = self._trsync_set_timeout_cmd = None
        self._trsync_trigger_cmd = self._trsync_query_cmd = None
        self._stepper_stop_cmd = None
        self._trigger_completion = None
        self._home_end_clock = None
        # Set by note_offline() when the mcu drops off its link; a
        # reconnect (_build_config) makes a fresh trdispatch_mcu
        self._offline = False
        mcu.register_config_callback(self._build_config)
        register = getattr(mcu, 'register_trsync', None)
        if register is not None:
            register(self)
        printer = mcu.get_printer()
        printer.register_event_handler("klippy:shutdown", self._shutdown)
    def get_mcu(self):
        return self._mcu
    def is_offline(self):
        return (self._offline
                or getattr(self._mcu, "non_critical_disconnected", False))
    def get_oid(self):
        return self._oid
    def get_command_queue(self):
        return self._cmd_queue
    def add_stepper(self, stepper):
        if stepper in self._steppers:
            return
        self._steppers.append(stepper)
    def get_steppers(self):
        return list(self._steppers)
    def _build_config(self):
        mcu = self._mcu
        # Setup config
        mcu.add_config_cmd("config_trsync oid=%d" % (self._oid,))
        mcu.add_config_cmd(
            "trsync_start oid=%d report_clock=0 report_ticks=0 expire_reason=0"
            % (self._oid,), on_restart=True)
        # Lookup commands
        self._trsync_start_cmd = mcu.lookup_command(
            "trsync_start oid=%c report_clock=%u report_ticks=%u"
            " expire_reason=%c", cq=self._cmd_queue)
        self._trsync_set_timeout_cmd = mcu.lookup_command(
            "trsync_set_timeout oid=%c clock=%u", cq=self._cmd_queue)
        self._trsync_trigger_cmd = mcu.lookup_command(
            "trsync_trigger oid=%c reason=%c", cq=self._cmd_queue)
        self._trsync_query_cmd = mcu.lookup_query_command(
            "trsync_trigger oid=%c reason=%c",
            "trsync_state oid=%c can_trigger=%c trigger_reason=%c clock=%u",
            oid=self._oid, cq=self._cmd_queue)
        self._stepper_stop_cmd = mcu.lookup_command(
            "stepper_stop_on_trigger oid=%c trsync_oid=%c", cq=self._cmd_queue)
        # Create trdispatch_mcu object
        set_timeout_tag = mcu.lookup_command(
            "trsync_set_timeout oid=%c clock=%u").get_command_tag()
        trigger_cmd = mcu.lookup_command("trsync_trigger oid=%c reason=%c")
        trigger_tag = trigger_cmd.get_command_tag()
        state_cmd = mcu.lookup_command(
            "trsync_state oid=%c can_trigger=%c trigger_reason=%c clock=%u")
        state_tag = state_cmd.get_command_tag()
        ffi_main, ffi_lib = chelper.get_ffi()
        if self._trdispatch_mcu is not None:
            # Reconnect rebuilds config callbacks against a new serialqueue
            # while the owning TriggerDispatch persists across reconnects.
            ffi_lib.trdispatch_mcu_clear(self._trdispatch_mcu)
        self._offline = False
        self._trdispatch_mcu = ffi_main.gc(ffi_lib.trdispatch_mcu_alloc(
            self._trdispatch, mcu._serial.get_serialqueue(), # XXX
            self._cmd_queue, self._oid, set_timeout_tag, trigger_tag,
            state_tag), ffi_lib.free)
    def _shutdown(self):
        tc = self._trigger_completion
        if tc is not None:
            self._trigger_completion = None
            tc.complete(False)
    def note_offline(self):
        # The mcu has dropped off its link and its serialqueue is about to
        # be freed.  Detach it from the C dispatch first: a homing move in
        # progress is ended now (the other mcus get trsync_trigger
        # REASON_COMMS_TIMEOUT, so their steppers stop at once) and the
        # dispatch never touches the dead queue again.  The move's host
        # side is woken as a failure, as a comms timeout would.
        self._offline = True
        tdm = self._trdispatch_mcu
        if tdm is not None:
            ffi_main, ffi_lib = chelper.get_ffi()
            ffi_lib.trdispatch_mcu_offline(tdm, self.REASON_COMMS_TIMEOUT)
        tc = self._trigger_completion
        if tc is not None:
            self._trigger_completion = None
            logging.info("trsync: MCU '%s' went offline during a homing"
                         " move; stopping it", self._mcu.get_name())
            self._reactor.async_complete(tc, True)
    def _handle_trsync_state(self, params):
        if not params['can_trigger']:
            tc = self._trigger_completion
            if tc is not None:
                self._trigger_completion = None
                reason = params['trigger_reason']
                is_failure = (reason >= self.REASON_COMMS_TIMEOUT)
                self._reactor.async_complete(tc, is_failure)
        elif self._home_end_clock is not None:
            clock = self._mcu.clock32_to_clock64(params['clock'])
            if clock >= self._home_end_clock:
                self._home_end_clock = None
                self._trsync_trigger_cmd.send([self._oid,
                                               self.REASON_PAST_END_TIME])
    def start(self, print_time, report_offset,
              trigger_completion, expire_timeout):
        self._trigger_completion = trigger_completion
        self._home_end_clock = None
        clock = self._mcu.print_time_to_clock(print_time)
        expire_ticks = self._mcu.seconds_to_clock(expire_timeout)
        expire_clock = clock + expire_ticks
        report_ticks = self._mcu.seconds_to_clock(expire_timeout * .3)
        report_clock = clock + int(report_ticks * report_offset + .5)
        min_extend_ticks = int(report_ticks * .8 + .5)
        ffi_main, ffi_lib = chelper.get_ffi()
        ffi_lib.trdispatch_mcu_setup(self._trdispatch_mcu, clock, expire_clock,
                                     expire_ticks, min_extend_ticks)
        self._mcu.register_response(self._handle_trsync_state,
                                    "trsync_state", self._oid)
        self._trsync_start_cmd.send([self._oid, report_clock, report_ticks,
                                     self.REASON_COMMS_TIMEOUT], reqclock=clock)
        for s in self._steppers:
            self._stepper_stop_cmd.send([s.get_oid(), self._oid])
        self._trsync_set_timeout_cmd.send([self._oid, expire_clock],
                                          reqclock=clock)
    def set_home_end_time(self, home_end_time):
        self._home_end_clock = self._mcu.print_time_to_clock(home_end_time)
    def stop(self):
        self._mcu.register_response(None, "trsync_state", self._oid)
        self._trigger_completion = None
        if self._mcu.is_fileoutput():
            return self.REASON_ENDSTOP_HIT
        if self.is_offline():
            # Nothing to ask: a query would only wait out its retries (or,
            # mid-reconnect, a whole reconnect attempt) before failing
            return self.REASON_COMMS_TIMEOUT
        params = self._trsync_query_cmd.send([self._oid,
                                              self.REASON_HOST_REQUEST])
        for s in self._steppers:
            s.note_homing_end()
        return params['trigger_reason']

TRSYNC_TIMEOUT = 0.025
TRSYNC_SINGLE_MCU_TIMEOUT = 0.250

class TriggerDispatch:
    def __init__(self, mcu):
        self._mcu = mcu
        self._trigger_completion = None
        ffi_main, ffi_lib = chelper.get_ffi()
        self._trdispatch = ffi_main.gc(ffi_lib.trdispatch_alloc(), ffi_lib.free)
        self._trsyncs = [MCU_trsync(mcu, self._trdispatch)]
    def get_oid(self):
        return self._trsyncs[0].get_oid()
    def get_command_queue(self):
        return self._trsyncs[0].get_command_queue()
    def add_stepper(self, stepper):
        trsyncs = {trsync.get_mcu(): trsync for trsync in self._trsyncs}
        trsync = trsyncs.get(stepper.get_mcu())
        if trsync is None:
            trsync = MCU_trsync(stepper.get_mcu(), self._trdispatch)
            self._trsyncs.append(trsync)
        trsync.add_stepper(stepper)
        # Check for unsupported multi-mcu shared stepper rails
        sname = stepper.get_name()
        if sname.startswith('stepper_'):
            for ot in self._trsyncs:
                for s in ot.get_steppers():
                    if ot is not trsync and s.get_name().startswith(sname[:9]):
                        cerror = self._mcu.get_printer().config_error
                        raise cerror("Multi-mcu homing not supported on"
                                     " multi-mcu shared axis")
    def get_steppers(self):
        return [s for trsync in self._trsyncs for s in trsync.get_steppers()]
    def is_offline(self):
        # True if any mcu taking part has dropped off its link
        return any(trsync.is_offline() for trsync in self._trsyncs)
    def start(self, print_time):
        for trsync in self._trsyncs:
            if trsync.is_offline():
                raise self._mcu.get_printer().command_error(
                    "MCU '%s' is disconnected; cannot start a homing move"
                    " that depends on it" % (trsync.get_mcu().get_name(),))
        reactor = self._mcu.get_printer().get_reactor()
        self._trigger_completion = reactor.completion()
        expire_timeout = TRSYNC_TIMEOUT
        if len(self._trsyncs) == 1:
            expire_timeout = TRSYNC_SINGLE_MCU_TIMEOUT
        for i, trsync in enumerate(self._trsyncs):
            report_offset = float(i) / len(self._trsyncs)
            trsync.start(print_time, report_offset,
                         self._trigger_completion, expire_timeout)
        etrsync = self._trsyncs[0]
        ffi_main, ffi_lib = chelper.get_ffi()
        ffi_lib.trdispatch_start(self._trdispatch, etrsync.REASON_HOST_REQUEST)
        return self._trigger_completion
    def wait_end(self, end_time):
        etrsync = self._trsyncs[0]
        etrsync.set_home_end_time(end_time)
        if self._mcu.is_fileoutput():
            self._trigger_completion.complete(True)
        self._trigger_completion.wait()
    def stop(self):
        ffi_main, ffi_lib = chelper.get_ffi()
        ffi_lib.trdispatch_stop(self._trdispatch)
        res = []
        first_error = None
        for trsync in self._trsyncs:
            # KAN-3370: a non-critical MCU that has gone away (the toolhead
            # unplugged during a Z move) must not stop the other MCUs'
            # trsyncs from being stopped, or the Z stepper is left to run
            # on its queued steps
            try:
                res.append(trsync.stop())
            except Exception as e:
                mcu = trsync.get_mcu()
                if not getattr(mcu, "non_critical_disconnected", False):
                    if first_error is None:
                        first_error = e
                    continue
                logging.info("trsync stop on offline MCU '%s': %s",
                             mcu.get_name(), e)
                res.append(MCU_trsync.REASON_COMMS_TIMEOUT)
        if first_error is not None:
            raise first_error
        err_res = [r for r in res if r >= MCU_trsync.REASON_COMMS_TIMEOUT]
        if err_res:
            return err_res[0]
        return res[0]

class MCU_endstop:
    def __init__(self, mcu, pin_params):
        self._mcu = mcu
        self._pin = pin_params['pin']
        self._pullup = pin_params['pullup']
        self._invert = pin_params['invert']
        self._oid = self._mcu.create_oid()
        self._home_cmd = self._query_cmd = None
        self._mcu.register_config_callback(self._build_config)
        self._rest_ticks = 0
        self._dispatch = TriggerDispatch(mcu)
    def get_mcu(self):
        return self._mcu
    def add_stepper(self, stepper):
        self._dispatch.add_stepper(stepper)
    def get_steppers(self):
        return self._dispatch.get_steppers()
    def _build_config(self):
        # Setup config
        self._mcu.add_config_cmd("config_endstop oid=%d pin=%s pull_up=%d"
                                 % (self._oid, self._pin, self._pullup))
        self._mcu.add_config_cmd(
            "endstop_home oid=%d clock=0 sample_ticks=0 sample_count=0"
            " rest_ticks=0 pin_value=0 trsync_oid=0 trigger_reason=0"
            % (self._oid,), on_restart=True)
        # Lookup commands
        cmd_queue = self._dispatch.get_command_queue()
        self._home_cmd = self._mcu.lookup_command(
            "endstop_home oid=%c clock=%u sample_ticks=%u sample_count=%c"
            " rest_ticks=%u pin_value=%c trsync_oid=%c trigger_reason=%c",
            cq=cmd_queue)
        self._query_cmd = self._mcu.lookup_query_command(
            "endstop_query_state oid=%c",
            "endstop_state oid=%c homing=%c next_clock=%u pin_value=%c",
            oid=self._oid, cq=cmd_queue)
    def home_start(self, print_time, sample_time, sample_count, rest_time,
                   triggered=True):
        clock = self._mcu.print_time_to_clock(print_time)
        rest_ticks = self._mcu.print_time_to_clock(print_time+rest_time) - clock
        self._rest_ticks = rest_ticks
        trigger_completion = self._dispatch.start(print_time)
        self._home_cmd.send(
            [self._oid, clock, self._mcu.seconds_to_clock(sample_time),
             sample_count, rest_ticks, triggered ^ self._invert,
             self._dispatch.get_oid(), MCU_trsync.REASON_ENDSTOP_HIT],
            reqclock=clock)
        return trigger_completion
    def home_wait(self, home_end_time):
        self._dispatch.wait_end(home_end_time)
        if getattr(self._mcu, "non_critical_disconnected", False):
            self._dispatch.stop()
            cmderr = self._mcu.get_printer().command_error
            raise cmderr("Communication timeout during homing: MCU '%s'"
                         " disconnected" % (self._mcu.get_name(),))
        self._home_cmd.send([self._oid, 0, 0, 0, 0, 0, 0, 0])
        res = self._dispatch.stop()
        if res >= MCU_trsync.REASON_COMMS_TIMEOUT:
            cmderr = self._mcu.get_printer().command_error
            raise cmderr("Communication timeout during homing")
        if res != MCU_trsync.REASON_ENDSTOP_HIT:
            return 0.
        if self._mcu.is_fileoutput():
            return home_end_time
        params = self._query_cmd.send([self._oid])
        next_clock = self._mcu.clock32_to_clock64(params['next_clock'])
        return self._mcu.clock_to_print_time(next_clock - self._rest_ticks)
    def query_endstop(self, print_time):
        clock = self._mcu.print_time_to_clock(print_time)
        if self._mcu.is_fileoutput():
            return 0
        params = self._query_cmd.send([self._oid], minclock=clock)
        return params['pin_value'] ^ self._invert

class MCU_digital_out:
    def __init__(self, mcu, pin_params):
        self._mcu = mcu
        self._oid = None
        self._mcu.register_config_callback(self._build_config)
        self._pin = pin_params['pin']
        self._invert = pin_params['invert']
        self._start_value = self._shutdown_value = self._invert
        self._max_duration = 2.
        self._last_clock = 0
        self._set_cmd = None
    def get_mcu(self):
        return self._mcu
    def setup_max_duration(self, max_duration):
        self._max_duration = max_duration
    def setup_start_value(self, start_value, shutdown_value):
        self._start_value = (not not start_value) ^ self._invert
        self._shutdown_value = (not not shutdown_value) ^ self._invert
    # MUON (KAN-9622): unlock_retract drives the extruder enable pin in
    # firmware, by this pin's oid; the oid is set by _build_config
    def get_oid(self):
        return self._oid
    def get_invert(self):
        return self._invert
    def _build_config(self):
        # Reconnect-safe: any MCU reboot invalidates prior scheduled clocks.
        self._last_clock = 0
        if self._max_duration and self._start_value != self._shutdown_value:
            raise pins.error("Pin with max duration must have start"
                             " value equal to shutdown value")
        mdur_ticks = self._mcu.seconds_to_clock(self._max_duration)
        if mdur_ticks > MAX_SCHEDULE_TICKS:
            raise pins.error("Digital pin max duration too large")
        self._mcu.request_move_queue_slot()
        self._oid = self._mcu.create_oid()
        self._mcu.add_config_cmd(
            "config_digital_out oid=%d pin=%s value=%d default_value=%d"
            " max_duration=%d" % (self._oid, self._pin, self._start_value,
                                  self._shutdown_value, mdur_ticks))
        self._mcu.add_config_cmd("update_digital_out oid=%d value=%d"
                                 % (self._oid, self._start_value),
                                 on_restart=True)
        cmd_queue = self._mcu.alloc_command_queue()
        self._set_cmd = self._mcu.lookup_command(
            "queue_digital_out oid=%c clock=%u on_ticks=%u", cq=cmd_queue)
    def set_digital(self, print_time, value):
        clock = self._mcu.print_time_to_clock(print_time)
        self._set_cmd.send([self._oid, clock, (not not value) ^ self._invert],
                           minclock=self._last_clock, reqclock=clock)
        self._last_clock = clock

class MCU_pwm:
    def __init__(self, mcu, pin_params):
        self._mcu = mcu
        self._hardware_pwm = False
        self._cycle_time = 0.100
        self._max_duration = 2.
        self._oid = None
        self._mcu.register_config_callback(self._build_config)
        self._pin = pin_params['pin']
        self._invert = pin_params['invert']
        self._start_value = self._shutdown_value = float(self._invert)
        self._last_clock = 0
        self._last_value = .0
        self._pwm_max = 0.
        self._set_cmd = None
    def get_mcu(self):
        return self._mcu
    def setup_max_duration(self, max_duration):
        self._max_duration = max_duration
    def setup_cycle_time(self, cycle_time, hardware_pwm=False):
        self._cycle_time = cycle_time
        self._hardware_pwm = hardware_pwm
    def setup_start_value(self, start_value, shutdown_value):
        if self._invert:
            start_value = 1. - start_value
            shutdown_value = 1. - shutdown_value
        self._start_value = max(0., min(1., start_value))
        self._shutdown_value = max(0., min(1., shutdown_value))
        self._last_value = self._start_value
    def _build_config(self):
        # Reconnect-safe: any MCU reboot invalidates prior scheduled clocks.
        self._last_clock = 0
        if self._max_duration and self._start_value != self._shutdown_value:
            raise pins.error("Pin with max duration must have start"
                             " value equal to shutdown value")
        cmd_queue = self._mcu.alloc_command_queue()
        curtime = self._mcu.get_printer().get_reactor().monotonic()
        printtime = self._mcu.estimated_print_time(curtime)
        self._last_clock = self._mcu.print_time_to_clock(printtime + 0.200)
        cycle_ticks = self._mcu.seconds_to_clock(self._cycle_time)
        mdur_ticks = self._mcu.seconds_to_clock(self._max_duration)
        if mdur_ticks > MAX_SCHEDULE_TICKS:
            raise pins.error("PWM pin max duration too large")
        if self._hardware_pwm:
            self._pwm_max = self._mcu.get_constant_float("PWM_MAX")
            self._mcu.request_move_queue_slot()
            self._oid = self._mcu.create_oid()
            self._mcu.add_config_cmd(
                "config_pwm_out oid=%d pin=%s cycle_ticks=%d value=%d"
                " default_value=%d max_duration=%d"
                % (self._oid, self._pin, cycle_ticks,
                   self._start_value * self._pwm_max,
                   self._shutdown_value * self._pwm_max, mdur_ticks))
            svalue = int(self._start_value * self._pwm_max + 0.5)
            self._mcu.add_config_cmd("queue_pwm_out oid=%d clock=%d value=%d"
                                     % (self._oid, self._last_clock, svalue),
                                     on_restart=True)
            self._set_cmd = self._mcu.lookup_command(
                "queue_pwm_out oid=%c clock=%u value=%hu", cq=cmd_queue)
            return
        # Software PWM
        if self._shutdown_value not in [0., 1.]:
            raise pins.error("shutdown value must be 0.0 or 1.0 on soft pwm")
        if cycle_ticks > MAX_SCHEDULE_TICKS:
            raise pins.error("PWM pin cycle time too large")
        self._mcu.request_move_queue_slot()
        self._oid = self._mcu.create_oid()
        self._mcu.add_config_cmd(
            "config_digital_out oid=%d pin=%s value=%d"
            " default_value=%d max_duration=%d"
            % (self._oid, self._pin, self._start_value >= 1.0,
               self._shutdown_value >= 0.5, mdur_ticks))
        self._mcu.add_config_cmd(
            "set_digital_out_pwm_cycle oid=%d cycle_ticks=%d"
            % (self._oid, cycle_ticks))
        self._pwm_max = float(cycle_ticks)
        svalue = int(self._start_value * cycle_ticks + 0.5)
        self._mcu.add_config_cmd(
            "queue_digital_out oid=%d clock=%d on_ticks=%d"
            % (self._oid, self._last_clock, svalue), is_init=True)
        self._set_cmd = self._mcu.lookup_command(
            "queue_digital_out oid=%c clock=%u on_ticks=%u", cq=cmd_queue)
    def next_aligned_print_time(self, print_time, allow_early=0.):
        # Filter cases where there is no need to sync anything
        if self._hardware_pwm:
            return print_time
        if self._last_value == 1. or self._last_value == .0:
            return print_time
        # Simplify the calling and allow scheduling slightly earlier
        req_ptime = print_time - min(allow_early, 0.5 * self._cycle_time)
        cycle_ticks = self._mcu.seconds_to_clock(self._cycle_time)
        req_clock = self._mcu.print_time_to_clock(req_ptime)
        last_clock = self._last_clock
        pulses = (req_clock - last_clock + cycle_ticks - 1) // cycle_ticks
        next_clock = last_clock + pulses * cycle_ticks
        return self._mcu.clock_to_print_time(next_clock)
    def set_pwm(self, print_time, value):
        if getattr(self._mcu, "non_critical_disconnected", False):
            return
        if self._invert:
            value = 1. - value
        v = int(max(0., min(1., value)) * self._pwm_max + 0.5)
        clock = self._mcu.print_time_to_clock(print_time)
        self._set_cmd.send([self._oid, clock, v],
                           minclock=self._last_clock, reqclock=clock)
        self._last_clock = clock
        self._last_value = value

class MCU_adc:
    def __init__(self, mcu, pin_params):
        self._mcu = mcu
        self._pin = pin_params['pin']
        self._min_sample = self._max_sample = 0.
        self._sample_time = self._report_time = 0.
        self._sample_count = self._range_check_count = 0
        self._report_clock = 0
        self._last_state = (0., 0.)
        self._oid = self._callback = None
        self._mcu.register_config_callback(self._build_config)
        self._inv_max_adc = 0.
    def get_mcu(self):
        return self._mcu
    def setup_adc_sample(self, sample_time, sample_count,
                         minval=0., maxval=1., range_check_count=0):
        self._sample_time = sample_time
        self._sample_count = sample_count
        self._min_sample = minval
        self._max_sample = maxval
        self._range_check_count = range_check_count
    def setup_adc_callback(self, report_time, callback):
        self._report_time = report_time
        self._callback = callback
    def get_last_value(self):
        return self._last_state
    def _build_config(self):
        if not self._sample_count:
            return
        self._oid = self._mcu.create_oid()
        self._mcu.add_config_cmd("config_analog_in oid=%d pin=%s" % (
            self._oid, self._pin))
        clock = self._mcu.get_query_slot(self._oid)
        sample_ticks = self._mcu.seconds_to_clock(self._sample_time)
        mcu_adc_max = self._mcu.get_constant_float("ADC_MAX")
        max_adc = self._sample_count * mcu_adc_max
        self._inv_max_adc = 1.0 / max_adc
        self._report_clock = self._mcu.seconds_to_clock(self._report_time)
        min_sample = max(0, min(0xffff, int(self._min_sample * max_adc)))
        max_sample = max(0, min(0xffff, int(
            math.ceil(self._max_sample * max_adc))))
        self._mcu.add_config_cmd(
            "query_analog_in oid=%d clock=%d sample_ticks=%d sample_count=%d"
            " rest_ticks=%d min_value=%d max_value=%d range_check_count=%d" % (
                self._oid, clock, sample_ticks, self._sample_count,
                self._report_clock, min_sample, max_sample,
                self._range_check_count), is_init=True)
        self._mcu.register_response(self._handle_analog_in_state,
                                    "analog_in_state", self._oid)
    def _handle_analog_in_state(self, params):
        last_value = params['value'] * self._inv_max_adc
        next_clock = self._mcu.clock32_to_clock64(params['next_clock'])
        last_read_clock = next_clock - self._report_clock
        last_read_time = self._mcu.clock_to_print_time(last_read_clock)
        self._last_state = (last_value, last_read_time)
        if self._callback is not None:
            self._callback(last_read_time, last_value)


######################################################################
# Main MCU class (and its helper classes)
######################################################################

# Support for restarting a micro-controller
class MCURestartHelper:
    def __init__(self, config, conn_helper):
        self._printer = printer = config.get_printer()
        self._conn_helper = conn_helper
        self._mcu = mcu = conn_helper.get_mcu()
        self._serial = conn_helper.get_serial()
        self._clocksync = conn_helper.get_clocksync()
        self._reactor = printer.get_reactor()
        self._name = mcu.get_name()
        # Restart tracking
        restart_methods = [None, 'arduino', 'cheetah', 'command',
                           'rpi_usb', 'swdio']
        self._restart_method = 'command'
        serialport, baud = conn_helper.get_serialport()
        if baud:
            self._restart_method = config.getchoice('restart_method',
                                                    restart_methods, None)
        self._openocd_config = None
        if self._restart_method == 'swdio':
            self._openocd_config = config.get('openocd_config')
        self._reset_cmd = self._config_reset_cmd = None
        self._is_mcu_bridge = False
        # Register handlers
        printer.register_event_handler("klippy:firmware_restart",
                                       self._firmware_restart)
        printer.register_event_handler("klippy:disconnect", self._disconnect)
        printer.register_event_handler("klippy:mcu_identify",
                                       self._mcu_identify)
    # Connection phase
    def _check_restart(self, reason):
        start_reason = self._printer.get_start_args().get("start_reason")
        if start_reason == 'firmware_restart':
            return
        logging.info("Attempting automated MCU '%s' restart: %s",
                     self._name, reason)
        self._printer.request_exit('firmware_restart')
        self._reactor.pause(self._reactor.monotonic() + 2.000)
        raise error("Attempt MCU '%s' restart failed" % (self._name,))
    def check_restart_on_crc_mismatch(self):
        self._check_restart("CRC mismatch")
    def check_restart_on_send_config(self):
        if self._restart_method == 'rpi_usb':
            # Only configure mcu after usb power reset
            self._check_restart("full reset before config")
    def check_restart_on_attach(self):
        resmeth = self._restart_method
        serialport, baud = self._conn_helper.get_serialport()
        if resmeth == 'rpi_usb' and not os.path.exists(serialport):
            # Try toggling usb power
            self._check_restart("enable power")
    def lookup_attach_uart_rts(self):
        # Cheetah boards require RTS to be deasserted
        # else a reset will trigger the built-in bootloader.
        return (self._restart_method != "cheetah")
    def prepare_connect(self):
        if self._restart_method != 'swdio':
            return
        logging.info("%sPriming MCU via swdio/openocd", self._name)
        self._restart_via_swdio()
    def _mcu_identify(self):
        self._reset_cmd = self._mcu.try_lookup_command("reset")
        self._config_reset_cmd = self._mcu.try_lookup_command("config_reset")
        ext_only = self._reset_cmd is None and self._config_reset_cmd is None
        msgparser = self._serial.get_msgparser()
        mbaud = msgparser.get_constant('SERIAL_BAUD', None)
        if self._restart_method is None and mbaud is None and not ext_only:
            self._restart_method = 'command'
        if msgparser.get_constant('CANBUS_BRIDGE', 0):
            self._is_mcu_bridge = True
            self._printer.register_event_handler("klippy:firmware_restart",
                                                 self._firmware_restart_bridge)
    def _disconnect(self):
        note_offline = getattr(self._mcu, "note_trsyncs_offline", None)
        if note_offline is not None:
            note_offline()
        self._serial.disconnect()
    def _restart_arduino(self):
        logging.info("Attempting MCU '%s' reset", self._name)
        self._disconnect()
        serialport, baud = self._conn_helper.get_serialport()
        serialhdl.arduino_reset(serialport, self._reactor)
    def _restart_cheetah(self):
        logging.info("Attempting MCU '%s' Cheetah-style reset", self._name)
        self._disconnect()
        serialport, baud = self._conn_helper.get_serialport()
        serialhdl.cheetah_reset(serialport, self._reactor)
    def _restart_via_command(self):
        if ((self._reset_cmd is None and self._config_reset_cmd is None)
            or not self._clocksync.is_active()):
            logging.info("Unable to issue reset command on MCU '%s'",
                         self._name)
            return
        if self._reset_cmd is None:
            # Attempt reset via config_reset command
            logging.info("Attempting MCU '%s' config_reset command", self._name)
            self._conn_helper.force_local_shutdown()
            self._reactor.pause(self._reactor.monotonic() + 0.015)
            self._config_reset_cmd.send()
        else:
            # Attempt reset via reset command
            logging.info("Attempting MCU '%s' reset command", self._name)
            self._reset_cmd.send()
        self._reactor.pause(self._reactor.monotonic() + 0.015)
        self._disconnect()
    def _restart_rpi_usb(self):
        logging.info("Attempting MCU '%s' reset via rpi usb power", self._name)
        self._disconnect()
        chelper.run_hub_ctrl(0)
        self._reactor.pause(self._reactor.monotonic() + 2.)
        chelper.run_hub_ctrl(1)
    def _restart_via_swdio(self):
        logging.info("Attempting MCU '%s' reset via swdio/openocd (%s)",
                     self._name, self._openocd_config)
        cmd = ["openocd", "-f", self._openocd_config,
               "-c", "init; reset run; exit"]
        # Poll the process through the reactor rather than subprocess.run().
        # A blocking wait stalls every timer in klippy for as long as openocd
        # runs (~0.2 s when the target is absent), so step generation for the
        # other MCUs falls behind and the main MCU shuts down with "Timer too
        # close". The non-critical reconnect loop runs this every 2-30 s for
        # as long as the toolhead is unplugged, including during the park
        # move that TOOLHEAD_DISCONNECT starts.
        returncode, output = run_reactor_process(
            self._reactor, cmd, SWDIO_OPENOCD_TIMEOUT)
        if output:
            logging.info("openocd output: %s", output.strip())
        if returncode:
            raise subprocess.CalledProcessError(returncode, cmd, output)
    def reset_shutdown_mcu(self):
        # MUON: for the non-critical reconnect (see shutdown_error). The
        # "reset" command is accepted in shutdown and needs no openocd; use
        # swdio only when the firmware has no reset command.
        self._mcu_identify()
        if ((self._reset_cmd is not None or self._config_reset_cmd is not None)
                and self._clocksync.is_active()):
            self._restart_via_command()
        elif self._restart_method == 'swdio':
            self._restart_via_swdio()
        else:
            logging.info("No way to reset shut down MCU '%s'", self._name)
    def _firmware_restart(self, force=False):
        if self._is_mcu_bridge and not force:
            return
        if getattr(self._mcu, "non_critical_disconnected", False):
            return
        if self._restart_method == 'rpi_usb':
            self._restart_rpi_usb()
        elif self._restart_method == 'command':
            self._restart_via_command()
        elif self._restart_method == 'cheetah':
            self._restart_cheetah()
        elif self._restart_method == 'swdio':
            self._restart_via_swdio()
        else:
            self._restart_arduino()
    def _firmware_restart_bridge(self):
        self._firmware_restart(True)

# MUON (KAN-11959): bring a hot-plugged non-critical MCU's firmware up to
# date. The MuonOS boot flasher (klipper-mcu-flash.service) writes each RP2040
# that is attached at boot. A toolhead plugged in later -- on a first
# provisioning the user is told to plug the umbilical in after power-on -- was
# never written, and a blank or out-of-date board then failed every reconnect
# until the next boot. When the reconnect loop cannot connect, this runs the
# configured command (in MuonOS, `klipper-mcu-flash --toolhead-hotplug`). The
# command verifies the board over SWD and writes it only when the verify
# proves the firmware differs, under the flasher's own write-attempt cap.
#
# Once per plug-in. A board that is current, or that could not be brought up
# to date, is not checked again until it is unplugged and a board is plugged
# in: a toolhead that fails to connect for another reason (a UART fault) must
# not be verified on every reconnect tick. A board that does not answer SWD at
# all keeps the check armed, because that is an unplugged toolhead and the
# next one plugged in must be checked.
#
# Never during a print: print_stats "printing" or "paused" leaves the check
# armed for a later tick.
#
# Heater safety: the command runs only while klippy is not connected to the
# board, so klippy has not commanded its heater on. The verify reads flash
# without halting the core; only a proven mismatch halts it to write.
HOTPLUG_RESULT_RE = re.compile(r"klipper-mcu-flash-result:.*\btoolhead=(\S+)")

class MCUHotplugFlash:
    def __init__(self, config, mcu):
        self._printer = config.get_printer()
        self._reactor = self._printer.get_reactor()
        self._name = mcu.get_name()
        cmd = config.get('hotplug_flash_command', None)
        self._cmd = shlex.split(cmd) if cmd else None
        self._timeout = config.getfloat('hotplug_flash_timeout',
                                        HOTPLUG_FLASH_TIMEOUT, above=0.)
        self._armed = True
        self._state = 'idle'
        self._message = ''
    def is_enabled(self):
        return self._cmd is not None
    def rearm(self):
        self._armed = True
    def get_status(self):
        return {'state': self._state, 'message': self._message}
    def _print_active(self):
        print_stats = self._printer.lookup_object('print_stats', None)
        if print_stats is None:
            return False
        status = print_stats.get_status(self._reactor.monotonic())
        return status.get('state') in ('printing', 'paused')
    def _respond(self, msg):
        gcode = self._printer.lookup_object('gcode', None)
        if gcode is None:
            return
        try:
            gcode.respond_info(msg)
        except Exception:
            logging.exception("MCU '%s' firmware message failed", self._name)
    def _set(self, state, message):
        self._state = state
        self._message = message
    def check(self):
        """Settle the board's firmware. True when it was just written."""
        if self._cmd is None or not self._armed or self._print_active():
            return False
        self._set('checking', '')
        try:
            returncode, output = run_reactor_process(
                self._reactor, self._cmd, self._timeout)
        except OSError as e:
            # Not this image (a developer setup without the flasher): say so
            # once and stop asking.
            logging.info("MCU '%s' hotplug_flash_command unavailable (%s);"
                         " disabling it", self._name, e)
            self._cmd = None
            self._set('unavailable', str(e))
            return False
        except subprocess.TimeoutExpired:
            returncode, output = None, ""
        match = HOTPLUG_RESULT_RE.search(output or "")
        result = match.group(1) if match else None
        if result == 'absent' and returncode == 0:
            # Not on SWD, so unplugged. Stay armed for the next board.
            self._set('idle', '')
            return False
        self._armed = False
        logging.info("MCU '%s' hotplug firmware check: %s (rc=%s)\n%s",
                     self._name, result, returncode, (output or "").strip())
        if result == 'current' and returncode == 0:
            self._set('current', '')
            logging.info("MCU '%s' already holds the staged firmware; the"
                         " connect fails for another reason", self._name)
            return False
        if result == 'flashed' and returncode == 0:
            self._set('flashed', '')
            self._respond("MCU '%s' firmware updated" % (self._name,))
            return True
        reason = result or ("timed out" if returncode is None
                            else "exit status %s" % (returncode,))
        self._set('failed', reason)
        self._respond("MCU '%s' firmware could not be updated (%s). Restart"
                      " the printer with the board plugged in."
                      % (self._name, reason))
        return False

# Low-level mcu connection management helper
class MCUConnectHelper:
    def __init__(self, config, mcu, clocksync):
        self._mcu = mcu
        self._clocksync = clocksync
        self._printer = printer = config.get_printer()
        self.gcode = printer.lookup_object("gcode")
        self._reactor = printer.get_reactor()
        self._name = name = mcu.get_name()
        # Serial port
        self._serial = serialhdl.SerialReader(
            self._reactor, mcu_name=name, mcu=mcu
        )
        self._baud = 0
        self._canbus_iface = None
        canbus_uuid = config.get('canbus_uuid', None)
        if canbus_uuid is not None:
            self._serialport = canbus_uuid
            self._canbus_iface = config.get('canbus_interface', 'can0')
            cbid = self._printer.load_object(config, 'canbus_ids')
            cbid.add_uuid(config, canbus_uuid, self._canbus_iface)
            self._printer.load_object(config, 'canbus_stats %s' % (name,))
        else:
            self._serialport = config.get('serial')
            if not (self._serialport.startswith("/dev/rpmsg_")
                    or self._serialport.startswith("/tmp/klipper_host_")):
                self._baud = config.getint('baud', 250000, minval=2400)
        # Non-critical MCU support
        self.is_non_critical = config.getboolean("is_non_critical", False)
        if self.is_non_critical and self._name == "mcu":
            raise config.error("'mcu' section can not be non-critical")
        if self.is_non_critical and canbus_uuid is not None:
            raise config.error("CAN MCUs can't be non-critical yet")
        self.reconnect_interval = (
            config.getfloat("reconnect_interval", 2.0) + 0.12
        )
        # Back-off ceiling for a non-critical MCU that is present on the bus
        # but never answers identify (e.g. toolhead board absent or dead).
        # Each failed attempt doubles the wait up to this value; a
        # disconnect or a successful connect resets it to reconnect_interval.
        self.reconnect_max_interval = config.getfloat(
            "reconnect_max_interval", 30.0, minval=0.0
        )
        # KAN-5663: a hot-plug MCU (the toolhead) is polled every
        # reconnect_interval for this many seconds after it went away, so a
        # re-plug is picked up within a couple of seconds, then the doubling
        # back-off above. 0 is the doubling back-off from the start.
        self.reconnect_fast_window = config.getfloat(
            "reconnect_fast_window", 0., minval=0.
        )
        self._reconnect_since = None
        self._reconnect_delay = self.reconnect_interval
        self.non_critical_recon_timer = None
        self._non_critical_reconnect_event_name = (
            "danger:non_critical_mcu_%s:reconnected" % (self._name,)
        )
        self._non_critical_disconnect_event_name = (
            "danger:non_critical_mcu_%s:disconnected" % (self._name,)
        )
        self.non_crit_connect_macro = config.get('connect_macro', None)
        self.non_crit_disconnect_macro = config.get('disconnect_macro', None)
        self._hotplug_flash = None
        if self.is_non_critical:
            self._hotplug_flash = MCUHotplugFlash(config, mcu)
        else:
            # A required MCU never reconnects, so the options do nothing,
            # but a config that names them (core.cfg under a variant that
            # makes the toolhead required) must still load.
            config.get('hotplug_flash_command', None)
            config.getfloat('hotplug_flash_timeout', HOTPLUG_FLASH_TIMEOUT,
                            above=0.)
        self._mcu.is_non_critical = self.is_non_critical
        self._mcu.non_critical_disconnected = False
        self._mcu._connecting = False
        # Shutdown tracking
        self._emergency_stop_cmd = None
        self._is_shutdown = self._is_timeout = False
        self._shutdown_msg = ""
        if self.is_non_critical:
            self.non_critical_recon_timer = self._reactor.register_timer(
                self.non_critical_recon_event
            )
            if self.non_crit_connect_macro:
                printer.register_event_handler(
                    self._non_critical_reconnect_event_name,
                    self.on_non_critical_connect_event,
                )
            if self.non_crit_disconnect_macro:
                printer.register_event_handler(
                    self._non_critical_disconnect_event_name,
                    self.on_non_critical_disconnect_event,
                )
        # Register handlers
        printer.register_event_handler("klippy:mcu_identify",
                                       self._mcu_identify)
        self._restart_helper = MCURestartHelper(config, self)
        printer.register_event_handler("klippy:shutdown", self._shutdown)
        printer.register_event_handler("klippy:analyze_shutdown",
                                       self._analyze_shutdown)
    def get_mcu(self):
        return self._mcu
    def get_serial(self):
        return self._serial
    def get_clocksync(self):
        return self._clocksync
    def get_serialport(self):
        return self._serialport, self._baud
    def get_restart_helper(self):
        return self._restart_helper
    def get_non_critical_reconnect_event_name(self):
        return self._non_critical_reconnect_event_name
    def get_non_critical_disconnect_event_name(self):
        return self._non_critical_disconnect_event_name
    def on_non_critical_connect_event(self):
        if not self.non_crit_connect_macro:
            return
        def _later(eventtime):
            if self._is_shutdown or self._mcu.non_critical_disconnected:
                return self._reactor.NEVER
            try:
                self.gcode.run_script_from_command(self.non_crit_connect_macro)
            except Exception as e:
                logging.info("connect macro failed: %s", e)
            return self._reactor.NEVER
        self._reactor.register_timer(_later, self._reactor.monotonic() + 0.25)
    def on_non_critical_disconnect_event(self):
        if not self.non_crit_disconnect_macro:
            return
        def _later(eventtime):
            try:
                self.gcode.run_script_from_command(self.non_crit_disconnect_macro)
            except Exception as e:
                logging.info("disconnect macro failed: %s", e)
            return self._reactor.NEVER
        self._reactor.register_timer(_later, self._reactor.monotonic() + 0.05)
    def _handle_shutdown(self, params):
        if self._is_shutdown:
            return
        self._is_shutdown = True
        self._shutdown_msg = msg = params['static_string_id']
        shutdown_clock = params.get("clock")
        if shutdown_clock is not None:
            shutdown_clock = self._mcu.clock32_to_clock64(shutdown_clock)
        event_type = params['#name']
        if self.is_non_critical:
            # Treat as a soft disconnect; don't take the whole printer down.
            # This runs on the serial thread, inside SerialReader.lock. The
            # disconnect unregisters the 'clock' response (which takes that
            # same, non-reentrant lock) and joins this thread, so calling it
            # here deadlocked the thread and then the reactor with it: the
            # whole host froze mid-print. Hand it to the reactor instead,
            # as the critical path does with invoke_async_shutdown. Schedule
            # it before the dump below, so a dump that raises cannot leave
            # the mcu shut down but never disconnected.
            self._reactor.register_async_callback(
                lambda e: self.handle_non_critical_disconnect())
            # The same dump a critical mcu's shutdown logs: the clock it
            # stopped at and the last messages sent to it, which is what
            # names the command behind "Timer too close".
            try:
                debug = "\n%s\n%s" % (self._clocksync.dump_debug(),
                                      self._serial.dump_debug())
            except Exception:
                logging.exception("Non-critical MCU '%s' shutdown dump failed",
                                  self._name)
                debug = ""
            logging.info("Non-critical MCU '%s' reported %s: %s"
                         " (treating as disconnect) at clock %s%s",
                         self._name, event_type, self._shutdown_msg,
                         shutdown_clock, debug)
            return
        self._printer.invoke_async_shutdown(
            "MCU shutdown", {"reason": msg, "mcu": self._name,
                             "event_type": event_type,
                             "shutdown_clock": shutdown_clock})
    def _handle_starting(self, params):
        if not self._is_shutdown and not self.is_non_critical:
            self._printer.invoke_async_shutdown("MCU '%s' spontaneous restart"
                                                % (self._name,))
    def _check_serial_exists(self):
        if self._canbus_iface is not None or not self._baud:
            return True
        rts = self._restart_helper.lookup_attach_uart_rts()
        return self._serial.check_connect(self._serialport, self._baud, rts)
    def handle_non_critical_disconnect(self):
        if (not self.is_non_critical
            or self._mcu.non_critical_disconnected):
            return
        self._mcu.non_critical_disconnected = True
        self._mcu._connecting = False
        # Before self._serial.disconnect() frees the serialqueue the C
        # trigger dispatch still points at: ends any homing move this mcu
        # takes part in, at once
        note_offline = getattr(self._mcu, "note_trsyncs_offline", None)
        if note_offline is not None:
            note_offline()
        self._reconnect_delay = self.reconnect_interval
        self._reconnect_since = self._reactor.monotonic()
        # KAN-11959: the next board plugged in is checked afresh.
        hotplug_flash = getattr(self, "_hotplug_flash", None)
        if hotplug_flash is not None:
            hotplug_flash.rearm()
        # The mcu's steppersync points at the serialqueue that
        # disconnect() below frees: detach it first, or the next step flush
        # (any print with extruder moves queued) writes into freed memory
        # and klippy hangs or segfaults.
        motion_queuing = self._printer.lookup_object('motion_queuing', None)
        if motion_queuing is not None:
            motion_queuing.detach_mcu_movequeue(self._mcu)
        # Stop any clock sync activity if the object supports it.
        if hasattr(self._clocksync, "disconnect"):
            try:
                self._clocksync.disconnect()
            except Exception:
                pass
        self._serial.disconnect()
        if self.non_critical_recon_timer is not None:
            self._reactor.update_timer(
                self.non_critical_recon_timer, self._reactor.NOW
            )
        self._printer.send_event(self._non_critical_disconnect_event_name)
        logging.info("Non-critical MCU '%s' disconnected", self._name)
    def _next_reconnect_delay(self):
        delay = self._reconnect_delay
        ceiling = max(self.reconnect_max_interval, self.reconnect_interval)
        window = getattr(self, "reconnect_fast_window", 0.)
        since = getattr(self, "_reconnect_since", None)
        if (window and since is not None
                and self._reactor.monotonic() - since < window):
            # The fast window: a re-plug is picked up within one interval.
            # After it the doubling below limits the openocd resets.
            return self.reconnect_interval
        self._reconnect_delay = min(delay * 2., ceiling)
        return delay
    def non_critical_recon_event(self, eventtime):
        if not self._check_serial_exists():
            self._reconnect_delay = self.reconnect_interval
            return eventtime + self.reconnect_interval
        if self._mcu._connecting:
            return eventtime + self.reconnect_interval
        self._mcu._connecting = True
        try:
            # Forget the shutdown _handle_shutdown recorded. It describes the
            # previous connection, not the device: the MCU is about to be
            # re-identified and reports its own state in the get_config reply,
            # which _send_get_config still refuses on. Carrying it across made
            # that reply unreachable -- _send_get_config consults this latch
            # first -- so a non-critical MCU that shut down once could never
            # reconnect, however healthy it came back, and the connect macro
            # stayed blocked with it. Mirrors the initialisation in __init__.
            self._is_shutdown = self._is_timeout = False
            self._shutdown_msg = ""
            self._mcu._config_helper.reset_to_initial_state()
            self._mcu_identify()
            # Keep waiting only if identify did not establish a serial queue yet.
            # The disconnected flag is expected to be True until reconnect finalizes.
            if self._serial.get_serialqueue() is None:
                logging.info(
                    "Non-critical MCU '%s' reconnect waiting for serial queue",
                    self._name
                )
                return eventtime + self._next_reconnect_delay()
            # Run identify-time helper setup that may have been skipped during
            # initial startup deferral.
            self._mcu._config_helper._mcu_identify()
            self._mcu._stats_helper._mcu_identify()
            self._mcu._config_helper._connect(allow_noncritical=True)
            self._mcu.non_critical_disconnected = False
            self._reconnect_delay = self.reconnect_interval
            self._reconnect_since = None
        except Exception as e:
            logging.info("Non-critical MCU '%s' reconnect failed: %s",
                         self._name, str(e))
            self._mcu.non_critical_disconnected = True
            if isinstance(e, shutdown_error):
                # MUON: it answered but is shut down, and stays that way
                # until reset: every later attempt would identify it and fail
                # here again. On cutter (2026-12-09) a toolhead that rebooted
                # itself after a fault took a load cell query meant for its
                # old configuration ("Invalid oid type") and never came back.
                try:
                    self._restart_helper.reset_shutdown_mcu()
                except Exception:
                    logging.exception("Non-critical MCU '%s' reset after"
                                      " shutdown failed", self._name)
                # The usual back-off: a toolhead that shuts down again on
                # every config must not be reset every interval for ever.
            else:
                # KAN-11959: a blank or out-of-date board never connects.
                hotplug_flash = getattr(self, "_hotplug_flash", None)
                if hotplug_flash is not None and hotplug_flash.check():
                    # Written and resumed: reconnect now, not after the
                    # back-off. The write took time, so eventtime is stale.
                    self._reconnect_delay = self.reconnect_interval
                    return self._reactor.monotonic() + 0.5
            return eventtime + self._next_reconnect_delay()
        finally:
            self._mcu._connecting = False
        handlers = list(
            self._printer.event_handlers.get(
                self._non_critical_reconnect_event_name, []
            )
        )
        if handlers:
            logging.info(
                "Non-critical MCU '%s' running %d reconnect callback(s)",
                self._name, len(handlers)
            )
        callback_failures = 0
        for cb in handlers:
            cb_module = getattr(cb, "__module__", "<unknown>")
            cb_name = getattr(cb, "__qualname__", repr(cb))
            try:
                cb()
            except Exception:
                callback_failures += 1
                logging.exception(
                    "Non-critical MCU '%s' reconnect callback failed: %s.%s",
                    self._name, cb_module, cb_name
                )
        if callback_failures:
            logging.error(
                "Non-critical MCU '%s' reconnect callback failures: %d/%d"
                " - will retry reconnect",
                self._name, callback_failures, len(handlers)
            )
            return eventtime + self.reconnect_interval
        logging.info("Non-critical MCU '%s' reconnected", self._name)
        return self._reactor.NEVER
    def log_info(self):
        msgparser = self._serial.get_msgparser()
        message_count = len(msgparser.get_messages())
        version, build_versions = msgparser.get_version_info()
        log_info = [
            "Loaded MCU '%s' %d commands (%s / %s)"
            % (self._name, message_count, version, build_versions),
            "MCU '%s' config: %s" % (self._name, " ".join(
                ["%s=%s" % (k, v)
                 for k, v in msgparser.get_constants().items()]))]
        return "\n".join(log_info)
    def _attach_file(self):
        # In a debugging mode.  Open debug output file and read data dictionary
        start_args = self._printer.get_start_args()
        if self._name == 'mcu':
            out_fname = start_args.get('debugoutput')
            dict_fname = start_args.get('dictionary')
        else:
            out_fname = start_args.get('debugoutput') + "-" + self._name
            dict_fname = start_args.get('dictionary_' + self._name)
        outfile = open(out_fname, 'wb')
        dfile = open(dict_fname, 'rb')
        dict_data = dfile.read()
        dfile.close()
        self._serial.connect_file(outfile, dict_data)
        self._clocksync.connect_file(self._serial)
    def _attach(self):
        self._restart_helper.check_restart_on_attach()
        try:
            if self._canbus_iface is not None:
                cbid = self._printer.lookup_object('canbus_ids')
                nodeid = cbid.get_nodeid(self._serialport)
                self._serial.connect_canbus(self._serialport, nodeid,
                                            self._canbus_iface)
            elif self._baud:
                rts = self._restart_helper.lookup_attach_uart_rts()
                max_attempts = None
                if self.is_non_critical and self._mcu._connecting:
                    # Background reconnect: one attempt per timer tick, the
                    # timer's back-off owns the retry cadence.
                    max_attempts = 1
                self._serial.connect_uart(
                    self._serialport, self._baud, rts,
                    connect_prepare_cb=self._restart_helper.prepare_connect,
                    max_attempts=max_attempts)
            else:
                self._serial.connect_pipe(self._serialport)
            self._clocksync.connect(self._serial)
        except serialhdl.error as e:
            raise error(str(e))
    def _mcu_identify(self):
        # Never block initial startup on optional/non-critical MCUs.
        # Defer attach/identify to the background reconnect timer.
        if self.is_non_critical and not self._mcu._connecting:
            self._mcu.non_critical_disconnected = True
            if self.non_critical_recon_timer is not None:
                self._reactor.update_timer(
                    self.non_critical_recon_timer, self._reactor.NOW
                )
            logging.info(
                "Non-critical MCU '%s' deferred at startup; reconnecting in background",
                self._name
            )
            return
        if self.is_non_critical and not self._check_serial_exists():
            self._mcu.non_critical_disconnected = True
            if self.non_critical_recon_timer is not None:
                self._reactor.update_timer(
                    self.non_critical_recon_timer,
                    self._reactor.NOW + self.reconnect_interval,
                )
            return
        if self.is_non_critical and self._mcu.non_critical_disconnected:
            if not self._mcu._connecting:
                return
        if self._mcu.is_fileoutput():
            self._attach_file()
        else:
            self._attach()
        logging.info(self.log_info())
        # Setup shutdown handling
        self._emergency_stop_cmd = self._mcu.lookup_command("emergency_stop")
        self._mcu.register_response(self._handle_shutdown, 'shutdown')
        self._mcu.register_response(self._handle_shutdown, 'is_shutdown')
        self._mcu.register_response(self._handle_starting, 'starting')
    def _analyze_shutdown(self, msg, details):
        if self._mcu.is_fileoutput():
            return
        try:
            serial_debug = self._serial.dump_debug()
        except Exception as e:
            serial_debug = "Serial debug unavailable: %s" % (e,)
        logging.info("MCU '%s' shutdown: %s\n%s\n%s", self._name,
                     self._shutdown_msg, self._clocksync.dump_debug(),
                     serial_debug)
    def _shutdown(self, force=False):
        if (self._emergency_stop_cmd is None
            or (self._is_shutdown and not force)
            or self._mcu.non_critical_disconnected):
            return
        self._emergency_stop_cmd.send()
    def force_local_shutdown(self):
        self._is_shutdown = True
        self._shutdown(force=True)
    def check_timeout(self, eventtime):
        if (self._clocksync.is_active() or self._mcu.is_fileoutput()
            or self._is_timeout):
            return
        if self.is_non_critical:
            self.handle_non_critical_disconnect()
            return
        self._is_timeout = True
        logging.info("Timeout with MCU '%s' (eventtime=%f)",
                     self._name, eventtime)
        self._printer.invoke_shutdown("Lost communication with MCU '%s'" % (
            self._name,))
    def is_shutdown(self):
        return self._is_shutdown
    def get_shutdown_msg(self):
        return self._shutdown_msg

# Handle statistics reporting
class MCUStatsHelper:
    def __init__(self, config, conn_helper):
        self._printer = printer = config.get_printer()
        self._mcu = mcu = conn_helper.get_mcu()
        self._serial = conn_helper.get_serial()
        self._clocksync = conn_helper.get_clocksync()
        self._reactor = printer.get_reactor()
        self._name = mcu.get_name()
        # Statistics tracking
        self._mcu_freq = 0.
        self._get_status_info = {}
        self._stats_sumsq_base = 0.
        self._mcu_tick_avg = 0.
        self._mcu_tick_stddev = 0.
        self._mcu_tick_awake = 0.
        # Register handlers
        printer.register_event_handler("klippy:ready", self._ready)
        printer.register_event_handler("klippy:mcu_identify",
                                       self._mcu_identify)
    def _handle_mcu_stats(self, params):
        count = params['count']
        tick_sum = params['sum']
        c = 1.0 / (count * self._mcu_freq)
        self._mcu_tick_avg = tick_sum * c
        tick_sumsq = params['sumsq'] * self._stats_sumsq_base
        diff = count*tick_sumsq - tick_sum**2
        self._mcu_tick_stddev = c * math.sqrt(max(0., diff))
        self._mcu_tick_awake = tick_sum / self._mcu_freq
    def _mcu_identify(self):
        if (self._mcu.non_critical_disconnected
                and not self._mcu._connecting):
            self._get_status_info['non_critical_disconnected'] = True
            return
        self._mcu_freq = self._mcu.get_constant_float('CLOCK_FREQ')
        self._stats_sumsq_base = self._mcu.get_constant_float(
            'STATS_SUMSQ_BASE')
        msgparser = self._serial.get_msgparser()
        version, build_versions = msgparser.get_version_info()
        self._get_status_info['mcu_version'] = version
        self._get_status_info['mcu_build_versions'] = build_versions
        self._get_status_info['mcu_constants'] = msgparser.get_constants()
        self._get_status_info['non_critical_disconnected'] = False
        self._mcu.register_response(self._handle_mcu_stats, 'stats')
    def _ready(self):
        if self._mcu.is_fileoutput():
            return
        # Check that reported mcu frequency is in range
        mcu_freq = self._mcu_freq
        systime = self._reactor.monotonic()
        get_clock = self._clocksync.get_clock
        calc_freq = get_clock(systime + 1) - get_clock(systime)
        freq_diff = abs(mcu_freq - calc_freq)
        mcu_freq_mhz = int(mcu_freq / 1000000. + 0.5)
        calc_freq_mhz = int(calc_freq / 1000000. + 0.5)
        if freq_diff > mcu_freq*0.01 and mcu_freq_mhz != calc_freq_mhz:
            pconfig = self._printer.lookup_object('configfile')
            msg = ("MCU '%s' configured for %dMhz but running at %dMhz!"
                    % (self._name, mcu_freq_mhz, calc_freq_mhz))
            pconfig.runtime_warning(msg)
    def get_status(self, eventtime=None):
        return dict(self._get_status_info)
    def stats(self, eventtime):
        load = "mcu_awake=%.03f mcu_task_avg=%.06f mcu_task_stddev=%.06f" % (
            self._mcu_tick_awake, self._mcu_tick_avg, self._mcu_tick_stddev)
        stats = ' '.join([load, self._serial.stats(eventtime),
                          self._clocksync.stats(eventtime)])
        parts = [s.split('=', 1) for s in stats.split()]
        last_stats = {k:(float(v) if '.' in v else int(v)) for k, v in parts}
        self._get_status_info['last_stats'] = last_stats
        return False, '%s: %s' % (self._name, stats)

# Handle process of configuring an mcu
class MCUConfigHelper:
    def __init__(self, config, conn_helper):
        self._printer = printer = config.get_printer()
        self._conn_helper = conn_helper
        self._mcu = mcu = conn_helper.get_mcu()
        self._serial = conn_helper.get_serial()
        self._clocksync = conn_helper.get_clocksync()
        self._reactor = printer.get_reactor()
        self._name = mcu.get_name()
        # Configuration tracking
        self._oid_count = 0
        self._config_callbacks = []
        self._config_cmds = []
        self._restart_cmds = []
        self._init_cmds = []
        self._mcu_freq = 0.
        self._reserved_move_slots = 0
        self._cached_init_state = False
        self._oid_count_post_inits = 0
        self._config_cmds_post_inits = []
        self._restart_cmds_post_inits = []
        self._init_cmds_post_inits = []
        # Register handlers
        printer.lookup_object('pins').register_chip(self._name, mcu)
        printer.register_event_handler("klippy:mcu_identify",
                                       self._mcu_identify)
        printer.register_event_handler("klippy:connect", self._connect)
    def reset_to_initial_state(self):
        if self._cached_init_state:
            self._oid_count = self._oid_count_post_inits
            self._config_cmds = self._config_cmds_post_inits.copy()
            self._restart_cmds = self._restart_cmds_post_inits.copy()
            self._init_cmds = self._init_cmds_post_inits.copy()
        self._reserved_move_slots = 0
    def _send_config(self, prev_crc):
        if not self._cached_init_state:
            self._oid_count_post_inits = self._oid_count
            self._config_cmds_post_inits = self._config_cmds.copy()
            self._restart_cmds_post_inits = self._restart_cmds.copy()
            self._init_cmds_post_inits = self._init_cmds.copy()
            self._cached_init_state = True
        # Build config commands
        for cb in self._config_callbacks:
            cb()
        local_config_cmds = self._config_cmds.copy()
        local_config_cmds.insert(0, "allocate_oids count=%d"
                                 % (self._oid_count,))
        # Resolve pin names
        ppins = self._printer.lookup_object('pins')
        pin_resolver = ppins.get_pin_resolver(self._name)
        for cmdlist in (local_config_cmds, self._restart_cmds, self._init_cmds):
            for i, cmd in enumerate(cmdlist):
                cmdlist[i] = pin_resolver.update_command(cmd)
        # Calculate config CRC
        encoded_config = '\n'.join(local_config_cmds).encode()
        config_crc = zlib.crc32(encoded_config) & 0xffffffff
        local_config_cmds.append("finalize_config crc=%d" % (config_crc,))
        if prev_crc is not None and config_crc != prev_crc:
            restart_helper = self._conn_helper.get_restart_helper()
            restart_helper.check_restart_on_crc_mismatch()
            raise error("MCU '%s' CRC does not match config" % (self._name,))
        # Transmit config messages (if needed)
        try:
            if prev_crc is None:
                logging.info("Sending MCU '%s' printer configuration...",
                             self._name)
                for c in local_config_cmds:
                    self._serial.send(c)
            else:
                for c in self._restart_cmds:
                    self._serial.send(c)
            # Transmit init messages
            for c in self._init_cmds:
                self._serial.send(c)
        except msgproto.enumeration_error as e:
            enum_name, enum_value = e.get_enum_params()
            if enum_name == 'pin':
                # Raise pin name errors as a config error (not a protocol error)
                raise self._printer.config_error(
                    "Pin '%s' is not a valid pin name on mcu '%s'"
                    % (enum_value, self._name))
            raise
    def _send_get_config(self):
        get_config_cmd = self._mcu.lookup_query_command(
            "get_config",
            "config is_config=%c crc=%u is_shutdown=%c move_count=%hu")
        if self._mcu.is_fileoutput():
            return { 'is_config': 0, 'move_count': 500, 'crc': 0 }
        config_params = get_config_cmd.send()
        if self._conn_helper.is_shutdown():
            raise shutdown_error("MCU '%s' error during config: %s" % (
                self._name, self._conn_helper.get_shutdown_msg()))
        if config_params['is_shutdown']:
                raise shutdown_error(
                    "Can not update MCU '%s' config as it is shutdown" % (
                        self._name,))
        return config_params
    def _connect(self, allow_noncritical=False):
        # Non-critical MCUs are configured via reconnect workflow only.
        # Skip them during global klippy:connect to avoid startup races.
        if self._mcu.is_non_critical and not allow_noncritical:
            return
        if self._mcu.non_critical_disconnected and not self._mcu._connecting:
            return
        config_params = self._send_get_config()
        if not config_params['is_config']:
            restart_helper = self._conn_helper.get_restart_helper()
            restart_helper.check_restart_on_send_config()
            # Not configured - send config and issue get_config again
            self._send_config(None)
            config_params = self._send_get_config()
            if not config_params['is_config'] and not self._mcu.is_fileoutput():
                raise error("Unable to configure MCU '%s'" % (self._name,))
        else:
            start_reason = self._printer.get_start_args().get("start_reason")
            if start_reason == 'firmware_restart':
                raise error("Failed automated reset of MCU '%s'"
                            % (self._name,))
            # Already configured - send init commands
            self._send_config(config_params['crc'])
        # Setup steppersync with the move_count returned by get_config
        move_count = config_params['move_count']
        if move_count < self._reserved_move_slots:
            raise error("Too few moves available on MCU '%s'" % (self._name,))
        ss_move_count = move_count - self._reserved_move_slots
        motion_queuing = self._printer.lookup_object('motion_queuing')
        motion_queuing.setup_mcu_movequeue(
            self._mcu, self._serial.get_serialqueue(), ss_move_count)
        # Log config information
        move_msg = "Configured MCU '%s' (%d moves)" % (self._name, move_count)
        logging.info(move_msg)
        log_info = self._conn_helper.log_info() + "\n" + move_msg
        self._printer.set_rollover_info(self._name, log_info, log=False)
    def _mcu_identify(self):
        if (self._mcu.non_critical_disconnected
                and not self._mcu._connecting):
            return
        self._mcu_freq = self._mcu.get_constant_float('CLOCK_FREQ')
        ppins = self._printer.lookup_object('pins')
        pin_resolver = ppins.get_pin_resolver(self._name)
        for cname, value in self._mcu.get_constants().items():
            if cname.startswith("RESERVE_PINS_"):
                for pin in value.split(','):
                    pin_resolver.reserve_pin(pin, cname[13:])
        if MAX_NOMINAL_DURATION * self._mcu_freq > MAX_SCHEDULE_TICKS:
            max_possible = MAX_SCHEDULE_TICKS * 1 / self._mcu_freq
            raise error("Too high clock speed for MCU '%s'"
                        " to be able to resolve a maximum nominal duration"
                        " of %ds. Max possible duration: %ds"
                        % (self._name, MAX_NOMINAL_DURATION, max_possible))
    # Config creation helpers
    def setup_pin(self, pin_type, pin_params):
        pcs = {'endstop': MCU_endstop,
               'digital_out': MCU_digital_out, 'pwm': MCU_pwm, 'adc': MCU_adc}
        if pin_type not in pcs:
            raise pins.error("pin type %s not supported on mcu" % (pin_type,))
        return pcs[pin_type](self._mcu, pin_params)
    def create_oid(self):
        self._oid_count += 1
        return self._oid_count - 1
    def register_config_callback(self, cb):
        self._config_callbacks.append(cb)
    def add_config_cmd(self, cmd, is_init=False, on_restart=False):
        if is_init:
            self._init_cmds.append(cmd)
        elif on_restart:
            self._restart_cmds.append(cmd)
        else:
            self._config_cmds.append(cmd)
    def get_query_slot(self, oid):
        slot = self.seconds_to_clock(oid * .01)
        t = int(self._mcu.estimated_print_time(self._reactor.monotonic()) + 1.5)
        return self._mcu.print_time_to_clock(t) + slot
    def seconds_to_clock(self, time):
        return int(time * self._mcu_freq)
    def request_move_queue_slot(self):
        self._reserved_move_slots += 1

# Main MCU class
class MCU:
    error = error
    def __init__(self, config, clocksync):
        self._printer = printer = config.get_printer()
        self._clocksync = clocksync
        self._name = config.get_name()
        if self._name.startswith('mcu '):
            self._name = self._name[4:]
        self.is_non_critical = False
        self.non_critical_disconnected = False
        # Every MCU_trsync on this mcu (see note_trsyncs_offline)
        self._trsyncs = []
        # Low-level connection and helpers
        self._conn_helper = MCUConnectHelper(config, self, clocksync)
        self._serial = self._conn_helper.get_serial()
        self._config_helper = MCUConfigHelper(self, self._conn_helper)
        self._stats_helper = MCUStatsHelper(self, self._conn_helper)
        printer.load_object(config, "error_mcu")
        # Alter time reporting when debugging
        if self.is_fileoutput():
            def dummy_estimated_print_time(eventtime):
                return 0.
            self.estimated_print_time = dummy_estimated_print_time
    def get_name(self):
        return self._name
    def get_printer(self):
        return self._printer
    def register_trsync(self, trsync):
        self._trsyncs.append(trsync)
    def note_trsyncs_offline(self):
        # Called just before this mcu's serialqueue is freed (a non-critical
        # disconnect, a restart).  The C trigger dispatch holds raw pointers
        # to it and must let go first; see MCU_trsync.note_offline.
        for trsync in list(getattr(self, '_trsyncs', ())):
            try:
                trsync.note_offline()
            except Exception:
                logging.exception("trsync offline on MCU '%s'", self._name)
    def get_non_critical_reconnect_event_name(self):
        return self._conn_helper.get_non_critical_reconnect_event_name()
    def get_non_critical_disconnect_event_name(self):
        return self._conn_helper.get_non_critical_disconnect_event_name()
    def is_fileoutput(self):
        return self._printer.get_start_args().get('debugoutput') is not None
    # MCU Configuration wrappers
    def setup_pin(self, pin_type, pin_params):
        return self._config_helper.setup_pin(pin_type, pin_params)
    def create_oid(self):
        return self._config_helper.create_oid()
    def register_config_callback(self, cb):
        self._config_helper.register_config_callback(cb)
    def add_config_cmd(self, cmd, is_init=False, on_restart=False):
        self._config_helper.add_config_cmd(cmd, is_init, on_restart)
    def request_move_queue_slot(self):
        self._config_helper.request_move_queue_slot()
    def get_query_slot(self, oid):
        return self._config_helper.get_query_slot(oid)
    def seconds_to_clock(self, time):
        return self._config_helper.seconds_to_clock(time)
    # Command Handler helpers
    def min_schedule_time(self):
        return MIN_SCHEDULE_TIME
    def max_nominal_duration(self):
        return MAX_NOMINAL_DURATION
    def lookup_command(self, msgformat, cq=None):
        return CommandWrapper(self._conn_helper, msgformat, cq)
    def lookup_query_command(self, msgformat, respformat, oid=None,
                             cq=None, is_async=False):
        return CommandQueryWrapper(self._conn_helper, msgformat, respformat,
                                   oid, cq, is_async)
    def try_lookup_command(self, msgformat):
        try:
            return self.lookup_command(msgformat)
        except self._serial.get_msgparser().error as e:
            return None
    # SerialHdl wrappers
    def register_response(self, cb, msg, oid=None):
        self._serial.register_response(cb, msg, oid)
    def alloc_command_queue(self):
        return self._serial.alloc_command_queue()
    # MsgParser wrappers
    def get_enumerations(self):
        return self._serial.get_msgparser().get_enumerations()
    def get_constants(self):
        return self._serial.get_msgparser().get_constants()
    def get_constant_float(self, name):
        return self._serial.get_msgparser().get_constant_float(name)
    # ClockSync wrappers
    def print_time_to_clock(self, print_time):
        return self._clocksync.print_time_to_clock(print_time)
    def clock_to_print_time(self, clock):
        return self._clocksync.clock_to_print_time(clock)
    def estimated_print_time(self, eventtime):
        return self._clocksync.estimated_print_time(eventtime)
    def clock32_to_clock64(self, clock32):
        return self._clocksync.clock32_to_clock64(clock32)
    def calibrate_clock(self, print_time, eventtime):
        offset, freq = self._clocksync.calibrate_clock(print_time, eventtime)
        self._conn_helper.check_timeout(eventtime)
        return offset, freq
    # Statistics wrappers
    def get_status(self, eventtime=None):
        status = self._stats_helper.get_status(eventtime)
        status['non_critical_disconnected'] = self.non_critical_disconnected
        hotplug_flash = getattr(self._conn_helper, "_hotplug_flash", None)
        if hotplug_flash is not None and hotplug_flash.is_enabled():
            status['firmware_sync'] = hotplug_flash.get_status()
        return status
    def stats(self, eventtime):
        return self._stats_helper.stats(eventtime)

def add_printer_objects(config):
    printer = config.get_printer()
    reactor = printer.get_reactor()
    mainsync = clocksync.ClockSync(reactor)
    printer.add_object('mcu', MCU(config.getsection('mcu'), mainsync))
    for s in config.get_prefix_sections('mcu '):
        printer.add_object(s.section, MCU(
            s, clocksync.SecondarySync(reactor, mainsync)))

def get_printer_mcu(printer, name):
    if name == 'mcu':
        return printer.lookup_object(name)
    return printer.lookup_object('mcu ' + name)
