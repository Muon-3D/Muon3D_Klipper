# Generic Filament Sensor Module
#
# Copyright (C) 2019  Eric Callahan <arksine.code@gmail.com>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging
from . import buttons as buttons_mod

# Muon: how long a switch on a non-critical MCU stays quiet after that MCU
# reconnects. The MCU reports the pin within a query period and the host
# debounces it, so a reading inside this window is the state the switch was
# already in, not someone inserting or pulling filament.
RECONNECT_SETTLE = 1.0


class RunoutHelper:
    def __init__(self, config):
        self.name = config.get_name().split()[-1]
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object('gcode')
        # Read config
        self.runout_pause = config.getboolean('pause_on_runout', True)
        if self.runout_pause:
            self.printer.load_object(config, 'pause_resume')
        self.runout_gcode = self.insert_gcode = None
        gcode_macro = self.printer.load_object(config, 'gcode_macro')
        if self.runout_pause or config.get('runout_gcode', None) is not None:
            self.runout_gcode = gcode_macro.load_template(
                config, 'runout_gcode', '')
        if config.get('insert_gcode', None) is not None:
            self.insert_gcode = gcode_macro.load_template(
                config, 'insert_gcode')
        self.pause_delay = config.getfloat('pause_delay', .5, above=.0)
        self.event_delay = config.getfloat('event_delay', 3., minval=.0)
        # Internal state
        self.min_event_systime = self.reactor.NEVER
        self.filament_present = False
        self.sensor_enabled = True
        # Muon: set by SwitchSensor on a non-critical MCU. True while that
        # MCU has not (re)connected, so no pin report is an insertion.
        self.mcu_away = None
        # Register commands and event handlers
        self.printer.register_event_handler("klippy:ready", self._handle_ready)
        self.gcode.register_mux_command(
            "QUERY_FILAMENT_SENSOR", "SENSOR", self.name,
            self.cmd_QUERY_FILAMENT_SENSOR,
            desc=self.cmd_QUERY_FILAMENT_SENSOR_help)
        self.gcode.register_mux_command(
            "SET_FILAMENT_SENSOR", "SENSOR", self.name,
            self.cmd_SET_FILAMENT_SENSOR,
            desc=self.cmd_SET_FILAMENT_SENSOR_help)
    def _handle_ready(self):
        # Muon: the toolhead MCU is deferred at startup and connects some
        # seconds after klippy:ready. Its first pin report is the state the
        # switch was already in, not an insertion (KAN-2413), so the sensor
        # stays quiet until the reconnect handler opens its settle window.
        if self.mcu_away is not None and self.mcu_away():
            return
        self.min_event_systime = self.reactor.monotonic() + 2.
    def _runout_event_handler(self, eventtime):
        # Pausing from inside an event requires that the pause portion
        # of pause_resume execute immediately.
        pause_prefix = ""
        if self.runout_pause:
            pause_resume = self.printer.lookup_object('pause_resume')
            pause_resume.send_pause_command()
            pause_prefix = "PAUSE\n"
            self.printer.get_reactor().pause(eventtime + self.pause_delay)
        self._exec_gcode(pause_prefix, self.runout_gcode)
    def _insert_event_handler(self, eventtime):
        self._exec_gcode("", self.insert_gcode)
    def _exec_gcode(self, prefix, template):
        try:
            self.gcode.run_script(prefix + template.render() + "\nM400")
        except Exception:
            logging.exception("Script running error")
        self.min_event_systime = self.reactor.monotonic() + self.event_delay
    def note_filament_present(self, eventtime, is_filament_present):
        if is_filament_present == self.filament_present:
            return
        self.filament_present = is_filament_present

        # Muon: the pin report can arrive, and its debounce fire, before the
        # reconnect handler runs (the config upload and the other connect
        # steps take longer than the 0.2 s debounce), when min_event_systime
        # is still the stale "ready + 2 s" from a start 8 s earlier. While
        # the MCU is away, record the state and fire nothing (KAN-2413).
        if self.mcu_away is not None and self.mcu_away():
            return
        if eventtime < self.min_event_systime or not self.sensor_enabled:
            # do not process during the initialization time, duplicates,
            # during the event delay time, while an event is running, or
            # when the sensor is disabled
            return
        # Determine "printing" status
        now = self.reactor.monotonic()
        # Muon: on the M1, m1_machine says whether a print file is printing.
        # idle_timeout "Printing" is any toolhead motion, so an unload or a
        # jog that pulled the filament past the switch was handled as a
        # runout mid-print, and an insert during one was ignored.
        m1 = self.printer.lookup_object("m1_machine", None)
        if m1 is not None:
            if m1.start_waiting():
                # KAN-13018: a print start waits for a person. Filament that
                # goes in is grabbed by the start gate, and filament that
                # comes out is on its checklist: not a runout, which would
                # pause the print later, once it runs.
                return
            is_printing = m1.file_printing(now)
        else:
            idle_timeout = self.printer.lookup_object("idle_timeout")
            is_printing = idle_timeout.get_status(now)["state"] == "Printing"
        # Perform filament action associated with status change (if any)
        if is_filament_present:
            if not is_printing and self.insert_gcode is not None:
                # insert detected
                self.min_event_systime = self.reactor.NEVER
                logging.info(
                    "Filament Sensor %s: insert event detected, Time %.2f" %
                    (self.name, now))
                self.reactor.register_callback(self._insert_event_handler)
        elif is_printing and self.runout_gcode is not None:
            # runout detected
            self.min_event_systime = self.reactor.NEVER
            logging.info(
                "Filament Sensor %s: runout event detected, Time %.2f" %
                (self.name, now))
            self.reactor.register_callback(self._runout_event_handler)
    def get_status(self, eventtime):
        return {
            "filament_detected": bool(self.filament_present),
            "enabled": bool(self.sensor_enabled)}
    cmd_QUERY_FILAMENT_SENSOR_help = "Query the status of the Filament Sensor"
    def cmd_QUERY_FILAMENT_SENSOR(self, gcmd):
        if self.filament_present:
            msg = "Filament Sensor %s: filament detected" % (self.name)
        else:
            msg = "Filament Sensor %s: filament not detected" % (self.name)
        gcmd.respond_info(msg)
    cmd_SET_FILAMENT_SENSOR_help = "Sets the filament sensor on/off"
    def cmd_SET_FILAMENT_SENSOR(self, gcmd):
        self.sensor_enabled = gcmd.get_int("ENABLE", 1)

class SwitchSensor:
    def __init__(self, config):
        printer = config.get_printer()
        buttons = printer.load_object(config, 'buttons')
        switch_pin = config.get('switch_pin')
        self.debounce = buttons_mod.DebounceButton(config,
                                                   self._button_handler)
        buttons.register_buttons([switch_pin], self.debounce.button_handler)
        self.runout_helper = RunoutHelper(config)
        self.get_status = self.runout_helper.get_status
        # Muon: a switch on a non-critical MCU (the M1 toolhead). While that
        # MCU is away nothing reads the pin, and when it comes back it only
        # reports the pin if it differs from the released state. Without a
        # reset, filament pulled out while the toolhead was unplugged stayed
        # "detected" after the replug, and the plug-in auto-load ran with no
        # filament there (Harry, 2026-11-05).
        mcu = printer.lookup_object('pins').parse_pin(
            switch_pin, can_invert=True, can_pullup=True)['chip']
        if getattr(mcu, 'is_non_critical', False):
            self.runout_helper.mcu_away = lambda: bool(
                getattr(mcu, 'non_critical_disconnected', False))
            printer.register_event_handler(
                mcu.get_non_critical_disconnect_event_name(),
                self._mcu_disconnected)
            printer.register_event_handler(
                mcu.get_non_critical_reconnect_event_name(),
                self._mcu_reconnected)
    def _button_handler(self, eventtime, state):
        self.runout_helper.note_filament_present(eventtime, state)
    def _mcu_disconnected(self):
        # Released, which is where the MCU starts after a reconnect, so the
        # first report it sends is a real change. Silently: no runout and no
        # insert, because nobody touched the filament.
        self.debounce.logical_state = self.debounce.physical_state = 0
        helper = self.runout_helper
        helper.filament_present = False
        helper.min_event_systime = helper.reactor.NEVER
    def _mcu_reconnected(self):
        helper = self.runout_helper
        helper.min_event_systime = (helper.reactor.monotonic()
                                    + RECONNECT_SETTLE)

def load_config_prefix(config):
    return SwitchSensor(config)
