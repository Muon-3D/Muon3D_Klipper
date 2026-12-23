# Pause/Resume functionality with position capture/restore
#
# Copyright (C) 2019  Eric Callahan <arksine.code@gmail.com>
#
# This file may be distributed under the terms of the GNU GPLv3 license.

import contextlib, logging
import greenlet

# A client script holding one of these asks for the print to be cancelled
CANCEL_COMMANDS = ('CANCEL_PRINT', 'CANCEL_AND_CLOSE')
# Heater commands and the parameter that carries the target (left out is 0)
HEATER_COMMANDS = {'M104': 'S', 'M109': 'S', 'M140': 'S', 'M190': 'S',
                   'SET_HEATER_TEMPERATURE': 'TARGET'}
START_STOPPED_MSG = "Print start stopped: heaters off was asked for."
RESUME_STOPPED_MSG = ("Resume stopped: a cancel or heaters off was asked for."
                      " The print is still paused.")

def asks_to_stop(commands):
    """What a script, as GCodeDispatch.parse_script() reads it, asks for:
    'cancel', 'off' (it turns heat off and sets no heater target) or None."""
    off = heat = False
    for cmd, params in commands:
        if cmd in CANCEL_COMMANDS:
            return 'cancel'
        if cmd == 'TURN_OFF_HEATERS':
            off = True
        elif cmd in HEATER_COMMANDS:
            try:
                target = float(params.get(HEATER_COMMANDS[cmd], 0.))
            except ValueError:
                continue
            if target:
                heat = True
            else:
                off = True
    return 'off' if off and not heat else None

class PauseResume:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.gcode = self.printer.lookup_object('gcode')
        self.recover_velocity = config.getfloat('recover_velocity', 50.)
        self.v_sd = None
        self.is_paused = False
        self.sd_paused = False
        self.pause_command_sent = False
        # The stop requests that have arrived and not yet run, each as
        # (greenlet, 'cancel' or 'off'), see stop_wanted()
        self.stop_requests = []
        # The bed target when the resume in hand began
        self.bed_before = 0.
        self.gcode.register_client_script_watch(self._watch_client_script)
        self.gcode.register_command("_RESUME_STOP_CHECK",
                                    self.cmd_RESUME_STOP_CHECK)
        self.printer.register_event_handler("klippy:connect",
                                            self.handle_connect)
        self.printer.register_event_handler("virtual_sdcard:reset_file",
                                            self._handle_reset_file)
        self.gcode.register_command("PAUSE", self.cmd_PAUSE,
                                    desc=self.cmd_PAUSE_help)
        self.gcode.register_command("RESUME", self.cmd_RESUME,
                                    desc=self.cmd_RESUME_help)
        self.gcode.register_command("CLEAR_PAUSE", self.cmd_CLEAR_PAUSE,
                                    desc=self.cmd_CLEAR_PAUSE_help)
        self.gcode.register_command("CANCEL_PRINT", self.cmd_CANCEL_PRINT,
                                    desc=self.cmd_CANCEL_PRINT_help)
        webhooks = self.printer.lookup_object('webhooks')
        webhooks.register_endpoint("pause_resume/cancel",
                                   self._handle_cancel_request)
        webhooks.register_endpoint("pause_resume/pause",
                                   self._handle_pause_request)
        webhooks.register_endpoint("pause_resume/resume",
                                   self._handle_resume_request)
    def handle_connect(self):
        self.v_sd = self.printer.lookup_object('virtual_sdcard', None)
    def _handle_reset_file(self):
        # Muon (KAN-462): a pause belongs to the file it paused.  Without
        # this, a pause raised with no print running (a bed pulled at boot)
        # survives SDCARD_PRINT_FILE, and every PAUSE during the new print
        # answers "Print already paused" - fan and bed faults included.
        self.is_paused = self.sd_paused = self.pause_command_sent = False
    def _handle_cancel_request(self, web_request):
        # Muon: run_script() below waits for the gcode mutex, which a
        # PRINT_START in progress holds for minutes.  Stop it first.
        with self.stop_wanted():
            if self.is_sd_active():
                self.v_sd.request_cancel()
            self.gcode.run_script("CANCEL_PRINT")
    def _handle_pause_request(self, web_request):
        self.gcode.run_script("PAUSE")
    def _handle_resume_request(self, web_request):
        self.gcode.run_script("RESUME")
    # A resume holds the gcode mutex while it reheats, so a cancel or heaters
    # off waits behind it.  Such a request is counted as it arrives; the
    # resume looks at the count before it heats or moves, and gives way.
    @contextlib.contextmanager
    def stop_wanted(self, kind='cancel'):
        entry = (greenlet.getcurrent(), kind)
        self.stop_requests.append(entry)
        try:
            yield
        finally:
            self.stop_requests.remove(entry)
    def _watch_client_script(self, script):
        kind = asks_to_stop(self.gcode.parse_script(script))
        if kind is not None:
            return self.stop_wanted(kind)
        return contextlib.nullcontext()
    def _waiting_stops(self):
        # A request's own script is not stopped by itself
        me = greenlet.getcurrent()
        return [kind for g, kind in self.stop_requests if g is not me]
    def check_heat_stop(self):
        # For a heat wait, which is a resume's if the print is paused and
        # otherwise a print start's.  A cancel has its own way to stop a
        # print start; heaters off ends it here, with every heater off.
        if self.is_paused:
            self.check_resume_stop()
        elif 'off' in self._waiting_stops():
            # A cancel that is stopping this print start wins
            self.gcode.check_abort()
            self.gcode.run_script_from_command("TURN_OFF_HEATERS")
            raise self.gcode.error(START_STOPPED_MSG)
    def check_resume_stop(self, absolute=False, fan=False):
        if not self.is_paused or not self._waiting_stops():
            return
        # The hot end off, as in any pause, and the bed as it was before this
        # resume.  A request that turns the bed off runs next and does so.
        # absolute: the un-retract has left G91 on.  fan: the part fan is
        # back at the print's speed.
        off = "M104 S0\nM140 S%.1f" % (self._bed_to_put_back(),)
        self.gcode.run_script_from_command(
            "G90\n" + off if absolute else off)
        if fan:
            self.gcode.run_script_from_command("M107")
        self._show_paused_led()
        raise self.gcode.error(RESUME_STOPPED_MSG)
    def _bed_target(self):
        bed = self.printer.lookup_object('heater_bed', None)
        if bed is None:
            return 0.
        reactor = self.printer.get_reactor()
        return bed.get_status(reactor.monotonic())['target']
    def _bed_to_put_back(self):
        # A bed stays on in a pause only while m1_machine's paused-bed time
        # limit is still to run.  If it has run (before this resume or during
        # it), or there is none, the bed goes off: nothing would turn off a
        # bed that was left on.
        m1 = self.printer.lookup_object('m1_machine', None)
        if (not getattr(m1, 'pause_bed_off_time', 0.)
                or getattr(m1, 'paused_at', None) is None
                or getattr(m1, 'bed_off_done', True)):
            return 0.
        # Never more than it has now: something else may have turned it down
        return min(self.bed_before, self._bed_target())
    def _show_paused_led(self):
        # As PAUSE does: info for a person's pause, warning for the machine's
        m1 = self.printer.lookup_object('m1_machine', None)
        reason = getattr(m1, 'pause_reason', None)
        led = 'LED_INFO' if reason in (None, 'user') else 'LED_WARNING'
        if self.printer.lookup_object('gcode_macro ' + led, None) is None:
            return
        try:
            self.gcode.run_script_from_command(led)
        except self.gcode.error:
            logging.exception("pause_resume: %s failed", led)
    def cmd_RESUME_STOP_CHECK(self, gcmd):
        if gcmd.get_int('BEGIN', 0):
            self.bed_before = self._bed_target()
        self.check_resume_stop(gcmd.get_int('ABSOLUTE', 0),
                               gcmd.get_int('FAN', 0))
    def get_status(self, eventtime):
        return {
            'is_paused': self.is_paused
        }
    def is_sd_active(self):
        return self.v_sd is not None and self.v_sd.is_active()
    def send_pause_command(self):
        # This sends the appropriate pause command from an event.  Note
        # the difference between pause_command_sent and is_paused, the
        # module isn't officially paused until the PAUSE gcode executes.
        if not self.pause_command_sent:
            if self.is_sd_active():
                # Printing from virtual sd, run pause command
                self.sd_paused = True
                self.v_sd.do_pause()
            else:
                self.sd_paused = False
                self.gcode.respond_info("action:paused")
            self.pause_command_sent = True
    cmd_PAUSE_help = ("Pauses the current print")
    def cmd_PAUSE(self, gcmd):
        if self.is_paused:
            gcmd.respond_info("Print already paused")
            return
        self.send_pause_command()
        self.gcode.run_script_from_command("SAVE_GCODE_STATE NAME=PAUSE_STATE")
        self.is_paused = True
    def send_resume_command(self):
        if self.sd_paused:
            # Printing from virtual sd, run pause command
            self.v_sd.do_resume()
            self.sd_paused = False
        else:
            self.gcode.respond_info("action:resumed")
        self.pause_command_sent = False
    cmd_RESUME_help = ("Resumes the print from a pause")
    def cmd_RESUME(self, gcmd):
        if not self.is_paused:
            gcmd.respond_info("Print is not paused, resume aborted")
            return
        velocity = gcmd.get_float('VELOCITY', self.recover_velocity)
        # The last look before the head moves back to the part
        self.check_resume_stop(absolute=True, fan=True)
        self.gcode.run_script_from_command(
            "RESTORE_GCODE_STATE NAME=PAUSE_STATE MOVE=1 MOVE_SPEED=%.4f"
            % (velocity))
        self.send_resume_command()
        self.is_paused = False
    cmd_CLEAR_PAUSE_help = (
        "Clears the current paused state without resuming the print")
    def cmd_CLEAR_PAUSE(self, gcmd):
        self.is_paused = self.pause_command_sent = False
    cmd_CANCEL_PRINT_help = ("Cancel the current print")
    def cmd_CANCEL_PRINT(self, gcmd):
        # A cancel_pending print has already stopped its work timer, so
        # is_sd_active() is False for it, but its file is still open.
        if (self.is_sd_active() or self.sd_paused
                or (self.v_sd is not None and self.v_sd.is_cancel_pending())):
            self.v_sd.do_cancel()
        else:
            gcmd.respond_info("action:cancel")
        self.cmd_CLEAR_PAUSE(gcmd)

def load_config(config):
    return PauseResume(config)
