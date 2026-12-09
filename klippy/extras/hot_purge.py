# Hot-first purge: start the print's purge at the hotter of the material
# that is in the nozzle and the one about to print.
#
# A nozzle left full of a hot material (PETG, ABS, PC) may not flow at a
# cooler material's print temperature, so the purge that is meant to clear
# it stalls or drags (Harry, 2026-12-09). The printer remembers the print
# temperature of the material that is in the nozzle (save_variables), and
# the purge's first half runs at the hotter of the two:
#
#   PRINT_START ... HOT_PURGE=1
#       HOT_PURGE_BEGIN EXTRUDER=<t> MATERIAL=<m> ENABLE=1 (PRINT_START's
#       hand-over, nozzle docked): heats to the purge temperature, if the
#       nozzle's material needs it, and waits for it.
#   slicer: purge, first half
#   HOT_PURGE_COOL: the print temperature as the target, no wait. The
#       second half of the purge goes on, and the plastic flowing through
#       carries heat out.
#   slicer: purge, second half
#   HOT_PURGE_END MATERIAL=<m>: waits, with the part fan on, until the
#       nozzle is within settle_band of the print temperature, for the PA
#       lanes (pa_line_test) that follow. Then records the new material as
#       the nozzle's.
#
# Without HOT_PURGE=1 nothing is heated past the print temperature (older
# sliced files, whose start G-code has no HOT_PURGE_END, must never print
# their first layer hot). HOT_PURGE_BEGIN still notes the print, and
# PRINT_END's HOT_PURGE_RECORD records it once enough filament went through.
#
# A backstop: if the target is still the purge temperature backstop_time
# after the hand-over (no HOT_PURGE_COOL or HOT_PURGE_END came), it is set
# to the print temperature. Only then: a cancel or an error turned the
# heater off or changed it, and that stands.
#
# Copyright (C) 2026  Muon3D
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging, re

VAR_TEMP = 'hot_purge_nozzle_temp'
VAR_MATERIAL = 'hot_purge_nozzle_material'


def _material(raw):
    # Saved in variables.cfg and echoed: the allowlist's own characters
    m = re.sub(r'[^A-Z0-9_+.-]', '', str(raw or '').upper())[:16]
    return m or 'UNKNOWN'


class HotPurge:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object('gcode')
        # Hotter than the print temperature by at least this much, or the
        # purge runs at the print temperature
        self.margin = config.getfloat('margin', 5., minval=0.)
        # Never closer than this to the extruder's max_temp
        self.max_temp_margin = config.getfloat('max_temp_margin', 15.,
                                               minval=0.)
        self.settle_band = config.getfloat('settle_band', 5., above=0.)
        self.fan_speed = config.getfloat('fan_speed', 0.6, minval=0.,
                                         maxval=1.)
        self.heat_timeout = config.getfloat('heat_timeout', 180., above=0.)
        self.settle_timeout = config.getfloat('settle_timeout', 120.,
                                              above=0.)
        self.backstop_time = config.getfloat('backstop_time', 300., above=0.)
        # PRINT_END records the print's material only when at least this
        # much filament went through (a full purge is ~73 mm)
        self.min_record_filament = config.getfloat(
            'min_record_filament', 50., minval=0.)
        self.print_temp = None
        self.material = None
        self.purge_temp = None
        self.pending = False
        self.recorded = False
        self.last = ''
        self.backstop_timer = None
        for name, func in (('HOT_PURGE_BEGIN', self.cmd_HOT_PURGE_BEGIN),
                           ('HOT_PURGE_COOL', self.cmd_HOT_PURGE_COOL),
                           ('HOT_PURGE_END', self.cmd_HOT_PURGE_END),
                           ('HOT_PURGE_RECORD', self.cmd_HOT_PURGE_RECORD)):
            self.gcode.register_command(name, func,
                                        desc=getattr(self, 'cmd_%s_help'
                                                     % (name,)))

    # ---- helpers
    def _heater(self):
        return self.printer.lookup_object('heaters').lookup_heater('extruder')

    def _saved(self):
        sv = self.printer.lookup_object('save_variables', None)
        if sv is None:
            return None, None
        v = sv.get_status(self.reactor.monotonic()).get('variables', {})
        temp = v.get(VAR_TEMP)
        try:
            temp = float(temp) if temp is not None else None
        except (TypeError, ValueError):
            temp = None
        return temp, v.get(VAR_MATERIAL)

    def _commanded_fan(self):
        # The part fan speed last asked for, 0..1
        now = self.reactor.monotonic()
        modes = self.printer.lookup_object('fan_modes', None)
        if modes is not None:
            return float(modes.get_status(now).get('commanded_speed') or 0.)
        fan = self.printer.lookup_object('fan', None)
        if fan is not None:
            return float(fan.get_status(now).get('speed') or 0.)
        return 0.

    def _set_target(self, temp):
        pheaters = self.printer.lookup_object('heaters')
        pheaters.set_temperature(self._heater(), temp)

    def _respond(self, msg):
        logging.info("hot_purge: %s", msg)
        self.gcode.respond_info("hot_purge: %s" % (msg,))

    def _record(self, temp, material):
        if self.printer.lookup_object('save_variables', None) is None:
            return
        self.gcode.run_script_from_command(
            "SAVE_VARIABLE VARIABLE=%s VALUE=%.1f\n"
            "SAVE_VARIABLE VARIABLE=%s VALUE='\"%s\"'"
            % (VAR_TEMP, temp, VAR_MATERIAL, material))
        self.recorded = True
        logging.info("hot_purge: the nozzle now holds %s, %.1f C",
                     material, temp)

    def _wait(self, done, timeout):
        # Poll the extruder until done(temp) or the timeout; True if done.
        heater = self._heater()
        end = self.reactor.monotonic() + timeout
        while not self.printer.is_shutdown():
            now = self.reactor.monotonic()
            temp, target = heater.get_temp(now)
            if done(temp):
                return True
            if now >= end:
                return False
            self.reactor.pause(now + 0.5)
        return False

    def _cancel_backstop(self):
        if self.backstop_timer is not None:
            self.reactor.unregister_timer(self.backstop_timer)
            self.backstop_timer = None

    def _backstop(self, eventtime):
        self.backstop_timer = None
        if not self.pending or self.purge_temp is None:
            return self.reactor.NEVER
        temp, target = self._heater().get_temp(eventtime)
        if abs(target - self.purge_temp) < 0.01:
            logging.warning("hot_purge: no HOT_PURGE_COOL or HOT_PURGE_END"
                            " %.0f s after the hand-over: back to the print"
                            " temperature %.1f", self.backstop_time,
                            self.print_temp)
            self._set_target(self.print_temp)
            self.gcode.respond_info(
                "hot_purge: the start G-code never ended the hot purge;"
                " the nozzle is back at %.0f C" % (self.print_temp,))
        self.pending = False
        return self.reactor.NEVER

    def get_status(self, eventtime=None):
        temp, material = self._saved()
        return {'pending': self.pending, 'purge_temp': self.purge_temp,
                'print_temp': self.print_temp, 'material': self.material,
                'nozzle_temp': temp, 'nozzle_material': material,
                'last': self.last}

    # ---- commands
    cmd_HOT_PURGE_BEGIN_help = (
        "PRINT_START: note the print, and with ENABLE=1 heat to the hotter of"
        " the nozzle's material and the print temperature for the purge")

    def cmd_HOT_PURGE_BEGIN(self, gcmd):
        self._cancel_backstop()
        print_temp = gcmd.get_float('EXTRUDER', above=0.)
        material = _material(gcmd.get('MATERIAL', ''))
        enable = gcmd.get_int('ENABLE', 0, minval=0, maxval=1)
        self.print_temp, self.material = print_temp, material
        self.purge_temp, self.pending, self.recorded = None, False, False
        saved_temp, saved_material = self._saved()
        if not enable:
            self.last = 'off'
            return
        if saved_temp is None or saved_temp < print_temp + self.margin:
            self.last = 'not needed'
            logging.info("hot_purge: purge at the print temperature %.1f"
                         " (nozzle: %s, %s)", print_temp, saved_material,
                         saved_temp)
            return
        max_temp = self._heater().max_temp - self.max_temp_margin
        purge_temp = min(saved_temp, max_temp)
        if purge_temp < print_temp + self.margin:
            self.last = 'not needed'
            return
        self.purge_temp, self.pending = purge_temp, True
        self.last = 'heating'
        self._respond("the nozzle holds %s (%.0f C): purging %s from %.0f C,"
                      " then down to %.0f C"
                      % (saved_material, saved_temp, material, purge_temp,
                         print_temp))
        self._set_target(purge_temp)
        if not self._wait(lambda t: t >= purge_temp - 1., self.heat_timeout):
            self._set_target(print_temp)
            self.purge_temp, self.pending = None, False
            self.last = 'heat timeout'
            raise gcmd.error(
                "hot_purge: the nozzle did not reach %.0f C in %.0f s"
                % (purge_temp, self.heat_timeout))
        self.backstop_timer = self.reactor.register_timer(
            self._backstop, self.reactor.monotonic() + self.backstop_time)

    cmd_HOT_PURGE_COOL_help = (
        "Start purge: set the print temperature (no wait), halfway through"
        " the purge")

    def cmd_HOT_PURGE_COOL(self, gcmd):
        if not self.pending:
            return
        self._set_target(self.print_temp)
        self.last = 'cooling'

    cmd_HOT_PURGE_END_help = (
        "Start purge: settle within the band of the print temperature (part"
        " fan on) before the PA lanes, and record the nozzle's material")

    def cmd_HOT_PURGE_END(self, gcmd):
        self._cancel_backstop()
        if self.print_temp is None:
            # No HOT_PURGE_BEGIN this print (an older PRINT_START)
            return
        material = _material(gcmd.get('MATERIAL', self.material))
        if self.pending:
            self.pending = False
            self._set_target(self.print_temp)
            toolhead = self.printer.lookup_object('toolhead')
            toolhead.wait_moves()
            limit = self.print_temp + self.settle_band
            temp, target = self._heater().get_temp(self.reactor.monotonic())
            if temp > limit:
                # The part fan speeds it up: the hot end is well insulated
                # (Harry). M106 goes through the print mode's curve
                # (fan_modes), so the speed put back is the commanded one.
                was = self._commanded_fan()
                self.gcode.run_script_from_command(
                    "M106 S%d" % (round(self.fan_speed * 255),))
                start = self.reactor.monotonic()
                try:
                    settled = self._wait(lambda t: t <= limit,
                                         self.settle_timeout)
                finally:
                    self.gcode.run_script_from_command(
                        "M106 S%d" % (round(was * 255),) if was > 0.
                        else "M107")
                if settled:
                    logging.info("hot_purge: settled to %.1f C in %.1f s",
                                 limit, self.reactor.monotonic() - start)
                else:
                    self._respond("the nozzle was still above %.0f C after"
                                  " %.0f s; going on" % (
                                      limit, self.settle_timeout))
            self.last = 'done'
        self._record(self.print_temp, material)

    cmd_HOT_PURGE_RECORD_help = (
        "PRINT_END: record the print's material as the nozzle's, once enough"
        " filament went through")

    def cmd_HOT_PURGE_RECORD(self, gcmd):
        self._cancel_backstop()
        self.pending = False
        if self.print_temp is None or self.recorded:
            return
        stats = self.printer.lookup_object('print_stats', None)
        used = 0.
        if stats is not None:
            used = stats.get_status(
                self.reactor.monotonic()).get('filament_used', 0.)
        if used >= self.min_record_filament:
            self._record(self.print_temp, self.material)
        else:
            logging.info("hot_purge: %.1f mm of filament went through, under"
                         " %.1f: the nozzle's material is unchanged", used,
                         self.min_record_filament)


def load_config(config):
    return HotPurge(config)
