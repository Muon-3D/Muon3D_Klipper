# Parse gcode commands
#
# Copyright (C) 2016-2025  Kevin O'Connor <kevin@koconnor.net>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import os, re, logging, collections, contextlib, shlex, operator, time
import greenlet

class CommandError(Exception):
    pass

# Raised inside an abortable script once request_abort() has been called
# (Muon: cancelling a print while a long macro such as PRINT_START runs).
# A CommandError so that every existing "except command_error" cleanup path
# still runs, and "gcode:command_error" is still sent so probes end their
# sessions.  It is not reported as an error: nothing failed.
class CommandAbort(CommandError):
    pass

# Client requests that must not simply queue on the gcode mutex (Muon), see
# GCodeDispatch.set_client_hold().
# How long a request that starts heat or motion waits for the mutex.  Short
# enough that a client is still there for the answer.
START_LOCK_TIME = 5.
START_COMMANDS = frozenset((
    'SDCARD_PRINT_FILE', 'M24', 'PRINT_START', 'RESUME', '_BED_RESUME_NOW'))
# CANCEL_AND_CLOSE is the cancel button of the M1's "Homing blocked" prompt
CANCEL_COMMANDS = frozenset(('CANCEL_PRINT', 'CANCEL_AND_CLOSE'))
RESTART_COMMANDS = frozenset(('RESTART', 'FIRMWARE_RESTART'))
PAUSE_COMMANDS = frozenset(('PAUSE', ''))
START_BUSY_MSG = ("The printer is busy, so this was not started. Try again"
                  " when it has finished.")
START_LATE_MSG = "Starting took too long, so this was not started. Try again."
HOLD_DROPPED_MSG = ("Not done: a print start was waiting for a person. Send"
                    " it again if you still want it.")

# Custom "tuple" class for coordinates - add easy access to x, y, z components
class Coord(tuple):
    __slots__ = ()
    def __new__(cls, t):
        if len(t) < 4:
            t = tuple(t) + (0,) * (4 - len(t))
        return tuple.__new__(cls, t)
    x = property(operator.itemgetter(0))
    y = property(operator.itemgetter(1))
    z = property(operator.itemgetter(2))
    e = property(operator.itemgetter(3))

# Class for handling gcode command parameters (gcmd)
class GCodeCommand:
    error = CommandError
    def __init__(self, gcode, command, commandline, params, need_ack):
        self._command = command
        self._commandline = commandline
        self._params = params
        self._need_ack = need_ack
        # Method wrappers
        self.respond_info = gcode.respond_info
        self.respond_raw = gcode.respond_raw
    def get_command(self):
        return self._command
    def get_commandline(self):
        return self._commandline
    def get_command_parameters(self):
        return self._params
    def get_raw_command_parameters(self):
        command = self._command
        origline = self._commandline
        param_start = len(command)
        param_end = len(origline)
        if origline[:param_start].upper() != command:
            # Skip any gcode line-number and ignore any trailing checksum
            param_start += origline.upper().find(command)
            end = origline.rfind('*')
            if end >= 0 and origline[end+1:].isdigit():
                param_end = end
        if origline[param_start:param_start+1].isspace():
            param_start += 1
        return origline[param_start:param_end]
    def ack(self, msg=None):
        if not self._need_ack:
            return False
        ok_msg = "ok"
        if msg:
            ok_msg = "ok %s" % (msg,)
        self.respond_raw(ok_msg)
        self._need_ack = False
        return True
    # Parameter parsing helpers
    class sentinel: pass
    def get(self, name, default=sentinel, parser=str, minval=None, maxval=None,
            above=None, below=None):
        value = self._params.get(name)
        if value is None:
            if default is self.sentinel:
                raise self.error("Error on '%s': missing %s"
                                 % (self._commandline, name))
            return default
        try:
            value = parser(value)
        except:
            raise self.error("Error on '%s': unable to parse %s"
                             % (self._commandline, value))
        if minval is not None and value < minval:
            raise self.error("Error on '%s': %s must have minimum of %s"
                             % (self._commandline, name, minval))
        if maxval is not None and value > maxval:
            raise self.error("Error on '%s': %s must have maximum of %s"
                             % (self._commandline, name, maxval))
        if above is not None and value <= above:
            raise self.error("Error on '%s': %s must be above %s"
                             % (self._commandline, name, above))
        if below is not None and value >= below:
            raise self.error("Error on '%s': %s must be below %s"
                             % (self._commandline, name, below))
        return value
    def get_int(self, name, default=sentinel, minval=None, maxval=None):
        return self.get(name, default, parser=int, minval=minval, maxval=maxval)
    def get_float(self, name, default=sentinel, minval=None, maxval=None,
                  above=None, below=None):
        return self.get(name, default, parser=float, minval=minval,
                        maxval=maxval, above=above, below=below)

# Parse and dispatch G-Code commands
class GCodeDispatch:
    error = CommandError
    abort_error = CommandAbort
    Coord = Coord
    def __init__(self, printer):
        self.printer = printer
        self.is_fileinput = not not printer.get_start_args().get("debuginput")
        printer.register_event_handler("klippy:ready", self._handle_ready)
        printer.register_event_handler("klippy:shutdown", self._handle_shutdown)
        printer.register_event_handler("klippy:disconnect",
                                       self._handle_disconnect)
        # Command handling
        self.is_printer_ready = False
        self.mutex = printer.get_reactor().mutex()
        # Abort scope, see run_abortable_script()
        self._abort_owner = None
        self._abort_msg = None
        self._abort_hold = 0
        # Client hold, see set_client_hold()
        self.client_hold = None
        self.client_hold_count = 0
        self.output_callbacks = []
        self.base_gcode_handlers = self.gcode_handlers = {}
        self.ready_gcode_handlers = {}
        self.mux_commands = {}
        self.gcode_help = {}
        self.status_commands = {}
        # KAN-1730: checks a command a client door handed in (muon_guard)
        self.client_gate = None
        # Register commands needed before config file is loaded
        handlers = ['M110', 'M112', 'M115',
                    'RESTART', 'FIRMWARE_RESTART', 'ECHO', 'STATUS', 'HELP']
        for cmd in handlers:
            func = getattr(self, 'cmd_' + cmd)
            desc = getattr(self, 'cmd_' + cmd + '_help', None)
            self.register_command(cmd, func, True, desc)
    def is_traditional_gcode(self, cmd):
        # A "traditional" g-code command is a letter and followed by a number
        try:
            cmd = cmd.upper().split()[0]
            val = float(cmd[1:])
            return cmd[0].isupper() and cmd[1].isdigit()
        except:
            return False
    def register_command(self, cmd, func, when_not_ready=False, desc=None):
        if func is None:
            old_cmd = self.ready_gcode_handlers.get(cmd)
            if cmd in self.ready_gcode_handlers:
                del self.ready_gcode_handlers[cmd]
            if cmd in self.base_gcode_handlers:
                del self.base_gcode_handlers[cmd]
            self._build_status_commands()
            return old_cmd
        if cmd in self.ready_gcode_handlers:
            raise self.printer.config_error(
                "gcode command %s already registered" % (cmd,))
        if not self.is_traditional_gcode(cmd):
            if (cmd.upper() != cmd or not cmd.replace('_', 'A').isalnum()
                or cmd[0].isdigit() or cmd[1:2].isdigit()):
                raise self.printer.config_error(
                    "Can't register '%s' as it is an invalid name" % (cmd,))
            origfunc = func
            func = lambda params: origfunc(self._get_extended_params(params))
        self.ready_gcode_handlers[cmd] = func
        if when_not_ready:
            self.base_gcode_handlers[cmd] = func
        if desc is not None:
            self.gcode_help[cmd] = desc
        self._build_status_commands()
    def register_mux_command(self, cmd, key, value, func, desc=None):
        prev = self.mux_commands.get(cmd)
        if prev is None:
            handler = lambda gcmd: self._cmd_mux(cmd, gcmd)
            self.register_command(cmd, handler, desc=desc)
            self.mux_commands[cmd] = prev = (key, {})
        prev_key, prev_values = prev
        if prev_key != key:
            raise self.printer.config_error(
                "mux command %s %s %s may have only one key (%s)" % (
                    cmd, key, value, prev_key))
        if value in prev_values:
            raise self.printer.config_error(
                "mux command %s %s %s already registered (%s)" % (
                    cmd, key, value, prev_values))
        prev_values[value] = func
    def get_command_help(self):
        return dict(self.gcode_help)
    def get_status(self, eventtime):
        return {'commands': self.status_commands}
    def _build_status_commands(self):
        commands = {cmd: {} for cmd in self.gcode_handlers}
        for cmd in self.gcode_help:
            if cmd in commands:
                commands[cmd]['help'] = self.gcode_help[cmd]
        self.status_commands = commands
    def register_output_handler(self, cb):
        self.output_callbacks.append(cb)
    def _handle_shutdown(self):
        if not self.is_printer_ready:
            return
        self.is_printer_ready = False
        self.gcode_handlers = self.base_gcode_handlers
        self._build_status_commands()
        self._respond_state("Shutdown")
    def _handle_disconnect(self):
        self._respond_state("Disconnect")
    def _handle_ready(self):
        self.is_printer_ready = True
        self.gcode_handlers = self.ready_gcode_handlers
        self._build_status_commands()
        self._respond_state("Ready")
    # Parse input into commands
    args_r = re.compile('([A-Z_]+|[A-Z*])')
    def register_client_gate(self, func):
        if self.client_gate is not None:
            raise self.printer.config_error(
                "a client command gate is already registered")
        self.client_gate = func
    def _check_client_command(self, origin, gcmd):
        # Fail closed: a gate that breaks refuses, it does not allow.
        gate = self.client_gate
        if gate is None:
            return
        try:
            gate(origin, gcmd)
        except self.error:
            raise
        except Exception:
            logging.exception("client command gate failed")
            raise self.error("Refused: the client command check failed. Dev"
                             " mode is off, so only allowlisted commands"
                             " can be started.")
    def _split_command(self, line):
        # The command word of a line without its comment, and the line's parts
        parts = self.args_r.split(line.upper())
        if ''.join(parts[:2]) == 'N':
            # Skip line number at start of command
            return ''.join(parts[3:5]).strip(), parts
        return ''.join(parts[:3]).strip(), parts
    def _process_commands(self, commands, need_ack=True, origin=None):
        # `origin` names the client door the commands came in through
        # (webhooks, pty, file) and is None for everything the printer runs
        # on its own account, including the body of a macro a client
        # started: that calls run_script_from_command, which passes none.
        for line in commands:
            # Ignore comments and leading/trailing spaces
            line = origline = line.strip()
            cpos = line.find(';')
            if cpos >= 0:
                line = line[:cpos]
            # Break line into parts and determine command
            cmd, parts = self._split_command(line)
            # Build gcode "params" dictionary
            params = { parts[i]: parts[i+1].strip()
                       for i in range(1, len(parts), 2) }
            gcmd = GCodeCommand(self, cmd, origline, params, need_ack)
            # Invoke handler for command
            handler = self.gcode_handlers.get(cmd, self.cmd_default)
            try:
                self.check_abort()
                if origin is not None:
                    self._check_client_command(origin, gcmd)
                handler(gcmd)
            except CommandAbort as e:
                # Unwinds every macro level back to run_abortable_script().
                # Reported once there, not once per level as an error.
                self.printer.send_event("gcode:command_error")
                if not need_ack:
                    raise
                self.respond_info(str(e))
            except self.error as e:
                self._respond_error(str(e))
                self.printer.send_event("gcode:command_error")
                if not need_ack:
                    raise
            except:
                msg = 'Internal error on command:"%s"' % (cmd,)
                logging.exception(msg)
                self.printer.invoke_shutdown(msg)
                self._respond_error(msg)
                if not need_ack:
                    raise
            gcmd.ack()
    def run_script_from_command(self, script, abortable=False):
        # See run_abortable_script().  A python command running gcode of its
        # own (SHAPER_CALIBRATE restoring SET_VELOCITY_LIMIT, a homing
        # override template) must run all of it, so everything beneath it
        # is held non-abortable.  Only a gcode_macro with abortable: True
        # passes abortable, and it too is held inside a non-abortable one.
        hold = not abortable and greenlet.getcurrent() is self._abort_owner
        if hold:
            self._abort_hold += 1
        try:
            self._process_commands(script.split('\n'), need_ack=False)
        finally:
            if hold:
                self._abort_hold -= 1
    def run_script(self, script):
        with self.mutex:
            self._process_commands(script.split('\n'), need_ack=False)
    # Abortable scripts.  A script holds the gcode mutex until it returns, so
    # a request queued behind it (CANCEL_PRINT from the webhook) waits for the
    # whole of it -- for a PRINT_START macro that is minutes.  A script run
    # here can instead be stopped by request_abort() from another greenlet:
    # CommandAbort is raised between the lines of the script itself and of
    # any macro declared abortable: True (PRINT_START), and at check_abort()
    # inside a long wait (TEMPERATURE_WAIT, M109, NOZZLE_WIPE_SMART) that
    # such a line calls.  Never inside gcode that a python command runs
    # itself, nor inside an ordinary macro, so no command and no macro is
    # left half done.  Only the greenlet running the script is
    # affected, so a timer running its own commands meanwhile is not.  Moves
    # already queued are not stopped; the caller follows up with something
    # that waits for them (PRINT_END's M400).
    def run_abortable_script(self, script, origin=None):
        with self.mutex:
            self._abort_owner = greenlet.getcurrent()
            self._abort_msg = None
            self._abort_hold = 0
            try:
                self._process_commands(script.split('\n'),
                                       need_ack=False, origin=origin)
            finally:
                self._abort_owner = None
                self._abort_msg = None
    def request_abort(self, msg):
        if self._abort_owner is None:
            return False
        self._abort_msg = msg
        return True
    def check_abort(self):
        if (self._abort_msg is not None and not self._abort_hold
                and greenlet.getcurrent() is self._abort_owner):
            raise CommandAbort(self._abort_msg)
    def run_client_script(self, script, origin, abortable=False,
                          start_by=None):
        # The doors a client uses. Only the commands on this level are
        # checked; see muon_guard.  abortable: see run_abortable_script().
        # start_by: see _start_deadline().
        if abortable:
            self.run_abortable_script(script, origin)
            return
        lines = script.split('\n')
        names = set(self._split_command(line.split(';', 1)[0].strip())[0]
                    for line in lines)
        if 'M112' in names:
            self.gcode_handlers.get('M112', self.cmd_M112)(
                self.create_gcode_command('M112', 'M112', {}))
            return
        stops = names & CANCEL_COMMANDS or (self.client_hold is not None
                                            and names & RESTART_COMMANDS)
        if stops:
            self._stop_running_line()
        elif self.client_hold is not None:
            self._run_beside_hold(lines, origin)
            return
        deadline = None
        if names & START_COMMANDS and not stops:
            deadline = self._start_deadline(start_by)
        with self._client_lock(deadline, stops or names <= PAUSE_COMMANDS):
            self._process_commands(lines, need_ack=False, origin=origin)
    # Client requests that must not simply queue (Muon, KAN-13018).
    # Everything a client sends takes the gcode mutex, so it waits behind
    # whatever runs, for as long as that runs, and then runs itself, however
    # long ago it was asked for.  Three things are different:
    #   * A stop goes ahead of what it stops: M112 at once, CANCEL_PRINT by
    #     ending the PRINT_START in progress first, as the
    #     pause_resume/cancel request does, and a restart the same way while
    #     a print start waits for a person.
    #   * A request that starts heat or motion on a person's word (a print
    #     start, a resume) is meant for now.  It gets the mutex within
    #     START_LOCK_TIME or it is refused; it never runs later.
    #   * While a print start waits for a person (m1_machine sets a client
    #     hold) nothing may queue up behind it: a G28 sent then would run
    #     in the print, or right after the cancel.  What allow(name, params)
    #     accepts runs beside the wait, everything else is refused, and so
    #     is what was already in the queue when the hold began.
    def set_client_hold(self, allow, msg=None):
        self.client_hold = None if allow is None else (allow, msg)
        if allow is not None:
            self.client_hold_count += 1
    def run_pty_commands(self, pending_commands):
        # The pseudo-terminal answers each line and has no script to refuse.
        # As before, except during a client hold and after one.
        holds = self.client_hold_count
        if self.client_hold is None:
            with self.mutex:
                if self.client_hold_count == holds:
                    self._process_commands(pending_commands, origin='pty')
                    return
            self._respond_error(HOLD_DROPPED_MSG)
            return
        for line in pending_commands:
            try:
                self.run_client_script(line, 'pty')
            except CommandAbort as e:
                self.respond_info(str(e))
            except self.error as e:
                self._respond_error(str(e))
    def run_client_request(self, script, starts=False, start_by=None):
        # A client request with an endpoint of its own (pause, resume)
        if self.client_hold is not None:
            raise self.error(self.client_hold[1])
        deadline = self._start_deadline(start_by) if starts else None
        with self._client_lock(deadline, not starts):
            self._process_commands(script.split('\n'), need_ack=False)
    def _start_deadline(self, start_by):
        # start_by is when the caller gives up, on this computer's
        # time.monotonic().  It can only shorten the wait.  It also covers
        # the time the request itself spent on its way here.
        now = self.printer.get_reactor().monotonic()
        deadline = now + START_LOCK_TIME
        if start_by is not None:
            deadline = min(deadline, now + start_by - time.monotonic())
        return deadline
    @contextlib.contextmanager
    def _client_lock(self, deadline=None, keep=False):
        # keep: a stop or a pause that was already queued when a hold began
        # still runs after it
        holds = self.client_hold_count
        if deadline is not None:
            # Wait for a free mutex without queueing on it, so that giving
            # up leaves nothing behind.  Nothing runs between the last
            # test() and the lock below.
            reactor = self.printer.get_reactor()
            now = reactor.monotonic()
            if now >= deadline:
                raise self.error(START_LATE_MSG)
            while self.mutex.test():
                if self.client_hold is not None:
                    raise self.error(self.client_hold[1])
                if now >= deadline:
                    raise self.error(START_BUSY_MSG)
                now = reactor.pause(min(deadline, now + .050))
        with self.mutex:
            if self.client_hold_count != holds and not keep:
                raise self.error(HOLD_DROPPED_MSG)
            yield
    def _stop_running_line(self):
        sd = self.printer.lookup_object('virtual_sdcard', None)
        if sd is not None:
            sd.request_cancel()
    def _run_beside_hold(self, lines, origin):
        # The whole script or nothing
        allow, msg = self.client_hold
        for line in lines:
            line = line.split(';', 1)[0].strip()
            cmd, parts = self._split_command(line)
            if not cmd:
                continue
            gcmd = GCodeCommand(self, cmd, line, {
                parts[i]: parts[i+1].strip()
                for i in range(1, len(parts), 2)}, False)
            if cmd.split()[0] in ('M117', 'M118'):
                # Free text after it, see cmd_default()
                cmd = cmd.split()[0]
            elif not self.is_traditional_gcode(cmd):
                self._get_extended_params(gcmd)
            if not allow(cmd, gcmd.get_command_parameters()):
                raise self.error(msg)
        self._process_commands(lines, need_ack=False, origin=origin)
    def get_mutex(self):
        return self.mutex
    def create_gcode_command(self, command, commandline, params):
        return GCodeCommand(self, command, commandline, params, False)
    # Response handling
    def respond_raw(self, msg):
        for cb in self.output_callbacks:
            cb(msg)
    def respond_info(self, msg, log=True):
        if log:
            logging.info(msg)
        lines = [l.strip() for l in msg.strip().split('\n')]
        self.respond_raw("// " + "\n// ".join(lines))
    def _respond_error(self, msg):
        logging.warning(msg)
        lines = msg.strip().split('\n')
        if len(lines) > 1:
            self.respond_info("\n".join(lines), log=False)
        self.respond_raw('!! %s' % (lines[0].strip(),))
        if self.is_fileinput:
            self.printer.request_exit('error_exit')
    def _respond_state(self, state):
        self.respond_info("Klipper state: %s" % (state,), log=False)
    # Parameter parsing helpers
    def _get_extended_params(self, gcmd):
        rawparams = gcmd.get_raw_command_parameters()
        # Extract args while allowing shell style quoting
        s = shlex.shlex(rawparams, posix=True)
        s.whitespace_split = True
        s.commenters = '#;'
        try:
            eparams = [earg.split('=', 1) for earg in s]
            eparams = { k.upper(): v for k, v in eparams }
        except ValueError as e:
            raise self.error("Malformed command '%s'"
                             % (gcmd.get_commandline(),))
        # Update gcmd with new parameters
        gcmd._params.clear()
        gcmd._params.update(eparams)
        return gcmd
    # G-Code special command handlers
    def cmd_default(self, gcmd):
        cmd = gcmd.get_command()
        if cmd == 'M105':
            # Don't warn about temperature requests when not ready
            gcmd.ack("T:0")
            return
        if cmd == 'M21':
            # Don't warn about sd card init when not ready
            return
        if not self.is_printer_ready:
            raise gcmd.error(self.printer.get_state_message()[0])
            return
        if not cmd:
            cmdline = gcmd.get_commandline()
            if cmdline:
                logging.debug(cmdline)
            return
        if ' ' in cmd:
            # Handle M117/M118 gcode with numeric and special characters
            realcmd = cmd.split()[0]
            if realcmd in ["M117", "M118", "M23"]:
                handler = self.gcode_handlers.get(realcmd, None)
                if handler is not None:
                    gcmd._command = realcmd
                    handler(gcmd)
                    return
        elif cmd in ['M140', 'M104'] and not gcmd.get_float('S', 0.):
            # Don't warn about requests to turn off heaters when not present
            return
        elif cmd == 'M107' or (cmd == 'M106' and (
                not gcmd.get_float('S', 1.) or self.is_fileinput)):
            # Don't warn about requests to turn off fan when fan not present
            return
        gcmd.respond_info('Unknown command:"%s"' % (cmd,))
    def _cmd_mux(self, command, gcmd):
        key, values = self.mux_commands[command]
        if None in values:
            key_param = gcmd.get(key, None)
        else:
            key_param = gcmd.get(key)
        if key_param not in values:
            keys = []
            guess = ""
            for value in values:
                if value is None:
                    continue
                keys.append("\'%s\'" % value)
                if len(key_param) and key_param in value:
                    guess = ". Did you mean \'%s\'?" % value
            if guess == "":
                guess = ". Options: %s" % (", ".join(k for k in keys))
            raise gcmd.error("The value '%s' is not valid for %s%s"
                             % (key_param, key, guess))
        values[key_param](gcmd)
    # Low-level G-Code commands that are needed before the config file is loaded
    def cmd_M110(self, gcmd):
        # Set Current Line Number
        pass
    def cmd_M112(self, gcmd):
        # Emergency Stop
        self.printer.invoke_shutdown("Shutdown due to M112 command")
    def cmd_M115(self, gcmd):
        # Get Firmware Version and Capabilities
        software_version = self.printer.get_start_args().get('software_version')
        kw = {"FIRMWARE_NAME": "Klipper", "FIRMWARE_VERSION": software_version}
        msg = " ".join(["%s:%s" % (k, v) for k, v in kw.items()])
        did_ack = gcmd.ack(msg)
        if not did_ack:
            gcmd.respond_info(msg)
    def request_restart(self, result):
        if self.is_printer_ready:
            toolhead = self.printer.lookup_object('toolhead')
            print_time = toolhead.get_last_move_time()
            if result == 'exit':
                logging.info("Exiting (print time %.3fs)" % (print_time,))
            self.printer.send_event("gcode:request_restart", print_time)
            toolhead.dwell(0.500)
            toolhead.wait_moves()
        self.printer.request_exit(result)
    cmd_RESTART_help = "Reload config file and restart host software"
    def cmd_RESTART(self, gcmd):
        self.request_restart('restart')
    cmd_FIRMWARE_RESTART_help = "Restart firmware, host, and reload config"
    def cmd_FIRMWARE_RESTART(self, gcmd):
        self.request_restart('firmware_restart')
    def cmd_ECHO(self, gcmd):
        gcmd.respond_info(gcmd.get_commandline(), log=False)
    cmd_STATUS_help = "Report the printer status"
    def cmd_STATUS(self, gcmd):
        if self.is_printer_ready:
            self._respond_state("Ready")
            return
        msg = self.printer.get_state_message()[0]
        msg = msg.rstrip() + "\nKlipper state: Not ready"
        raise gcmd.error(msg)
    cmd_HELP_help = "Report the list of available extended G-Code commands"
    def cmd_HELP(self, gcmd):
        cmdhelp = []
        if not self.is_printer_ready:
            cmdhelp.append("Printer is not ready - not all commands available.")
        cmdhelp.append("Available extended commands:")
        for cmd in sorted(self.gcode_handlers):
            if cmd in self.gcode_help:
                cmdhelp.append("%-10s: %s" % (cmd, self.gcode_help[cmd]))
        gcmd.respond_info("\n".join(cmdhelp), log=False)

# Support reading gcode from a pseudo-tty interface
class GCodeIO:
    def __init__(self, printer):
        self.printer = printer
        self.gcode = printer.lookup_object('gcode')
        self.gcode_mutex = self.gcode.get_mutex()
        self.fd = printer.get_start_args().get("gcode_fd")
        self.reactor = printer.get_reactor()
        self.is_printer_ready = False
        self.is_processing_data = False
        self.is_fileinput = not not printer.get_start_args().get("debuginput")
        self.pipe_is_active = True
        self.fd_handle = None
        if not self.is_fileinput:
            self.gcode.register_output_handler(self._respond_raw)
            self.fd_handle = self.reactor.register_fd(self.fd,
                                                      self._process_data)
        self.partial_input = ""
        self.pending_commands = []
        self.bytes_read = 0
        self.input_log = collections.deque([], 50)
        # Register event handlers
        printer.register_event_handler("klippy:ready", self._handle_ready)
        printer.register_event_handler("klippy:shutdown", self._handle_shutdown)
        printer.register_event_handler("klippy:analyze_shutdown",
                                       self._handle_analyze_shutdown)
    def _handle_ready(self):
        self.is_printer_ready = True
        if self.is_fileinput and self.fd_handle is None:
            self.fd_handle = self.reactor.register_fd(self.fd,
                                                      self._process_data)
    def _handle_analyze_shutdown(self, msg, details):
        out = []
        out.append("Dumping gcode input %d blocks" % (len(self.input_log),))
        for eventtime, data in self.input_log:
            out.append("Read %f: %s" % (eventtime, repr(data)))
        logging.info("\n".join(out))
    def _handle_shutdown(self):
        if not self.is_printer_ready:
            return
        self.is_printer_ready = False
        if self.is_fileinput:
            self.printer.request_exit('error_exit')
    m112_r = re.compile(r'^(?:[nN][0-9]+)?\s*[mM]112(?:\s|$)')
    def _process_data(self, eventtime):
        # Read input, separate by newline, and add to pending_commands
        try:
            data = str(os.read(self.fd, 4096).decode())
        except (os.error, UnicodeDecodeError):
            logging.exception("Read g-code")
            return
        self.input_log.append((eventtime, data))
        self.bytes_read += len(data)
        lines = data.split('\n')
        lines[0] = self.partial_input + lines[0]
        self.partial_input = lines.pop()
        pending_commands = self.pending_commands
        pending_commands.extend(lines)
        self.pipe_is_active = True
        # Special handling for debug file input EOF
        if not data and self.is_fileinput:
            if not self.is_processing_data:
                self.reactor.unregister_fd(self.fd_handle)
                self.fd_handle = None
                self.gcode.request_restart('exit')
            pending_commands.append("")
        # Handle case where multiple commands pending
        if len(pending_commands) < 20:
            # Check for M112 out-of-order
            for line in lines:
                if self.m112_r.match(line) is not None:
                    self.gcode.cmd_M112(None)
        if self.is_processing_data:
            if len(pending_commands) >= 20:
                # Stop reading input
                self.reactor.unregister_fd(self.fd_handle)
                self.fd_handle = None
            return
        # Process commands
        self.is_processing_data = True
        while pending_commands:
            self.pending_commands = []
            self.gcode.run_pty_commands(pending_commands)
            pending_commands = self.pending_commands
        self.is_processing_data = False
        if self.fd_handle is None:
            self.fd_handle = self.reactor.register_fd(self.fd,
                                                      self._process_data)
    def _respond_raw(self, msg):
        if self.pipe_is_active:
            try:
                os.write(self.fd, (msg+"\n").encode())
            except os.error:
                logging.exception("Write g-code response")
                self.pipe_is_active = False
    def stats(self, eventtime):
        return False, "gcodein=%d" % (self.bytes_read,)

def add_early_printer_objects(printer):
    printer.add_object('gcode', GCodeDispatch(printer))
    printer.add_object('gcode_io', GCodeIO(printer))
