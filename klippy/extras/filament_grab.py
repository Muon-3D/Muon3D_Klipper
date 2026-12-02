# Filament grab stopped by the load cell
#
# Copyright (C) 2026  Muon 3D
#
# This file may be distributed under the terms of the GNU GPLv3 license.
#
# The insert flow winds new filament in until it reaches the end of its path.
# That used to stop on a TMC StallGuard stall ([extruder_homing
# sensorless_extruder]), which stopped early: after 1.7 mm on bradawl, with
# the filament nowhere near the end, and once with no filament loaded at all.
# The grab still said "Filament grabbed" (Harry, 2026-12-02).
#
# On the M1 the filament ramming into the end of its path presses the hot end
# down on the load cell, as a tap does.  Bradawl, 11 inserts at 30 mm/s and
# 0.4 A, hot end cold, 2026-12-02 (load-cell-report/filament-load):
#
#   contact                    12.9-14.4 mm into the grab
#   press while the motor pushes   1.09M-1.46M counts
#   anything else in the grab      within +-0.22M counts (motor reaction,
#                                  filament drag)
#   resting noise                  21-39k counts p2-p98
#   press left after the motor
#   stops, with no back-off        1.2M-2.8M counts
#
# FILAMENT_GRAB therefore runs the extruder as a homing move whose endstop is
# the load cell probe's own MCU trigger (trigger_analog), armed at
# trigger_counts from a zero taken just before the move.  The trigger and the
# extruder stepper are on the toolhead MCU, so the stop is the same one a tap
# makes.  Then:
#
#   1. Confirm: confirm_time after the stop the press must still be at least
#      confirm_counts.  A real ram stays loaded while the motor holds it; a
#      knock on the toolhead or a hand on the filament does not.  A press
#      that does not hold is zeroed again and the grab goes on, up to
#      `retries` times.
#   2. Back off back_off mm, so the filament is not left jammed against the
#      end and the next tap's zero is not taken under that load.
#
# The speed sets how hard it hits: the trigger fires at 0.5M but the press
# overshoots while the move stops, to 2.0M-2.8M at 30 mm/s and 1.3M-1.5M at
# 15 mm/s.  After a 30 mm/s ram a 1.5 mm back-off left 0.4M-0.6M; after a
# 15 mm/s ram a 2 mm back-off left under 0.1M.  Hence 15 mm/s and 2 mm.
# These loads were cold: the new filament pushed on the cut end of the old
# one in the heatsink, not into the hot end.  What is left after the
# back-off is most likely the hot end not reseating to the same preload
# against the silicone sock's friction (Harry), not filament still
# pressing.  The next tap copes with it: it zeroes before every descent,
# and forget_zero() stops MCUTARE reusing the zero taken before the ram.
#
# The result is in the status (result: grabbed / no_contact / unconfirmed /
# error) with the contact distance.  The contact distance is information, not
# a pass mark: a cut filament stops after 12-15 mm, but the first load of an
# empty hot end can run 60 mm (Harry), so the default grab is 75 mm.
import logging

from . import load_cell_probe

RESULTS = ('none', 'grabbed', 'no_contact', 'unconfirmed', 'error')


class GrabSteppers(object):
    """Point the load cell trigger at the extruder stepper for one grab.

    The probe's trigger dispatch stops the Z steppers.  A trsync sends its
    stepper_stop_on_trigger list at every start (mcu.MCU_trsync.start), so
    swapping the lists for the length of the grab stops the extruder instead
    and leaves Z alone.  Z must not stay in: homing.HomingMove would call a
    Z stepper that did not move a trigger before movement.  The lists are
    restored whatever way the grab ends."""

    def __init__(self, dispatch, stepper):
        self.dispatch = dispatch
        self.stepper = stepper
        self.saved = None

    def __enter__(self):
        trsyncs = self.dispatch._trsyncs
        self.saved = [(t, t._steppers) for t in trsyncs]
        for t in trsyncs:
            t._steppers = ([self.stepper]
                           if t.get_mcu() is self.stepper.get_mcu() else [])
        return self

    def __exit__(self, *exc):
        for t, steppers in self.saved:
            t._steppers = steppers
        self.saved = None
        logging.info("filament_grab: the load cell trigger stops %s again",
                     [s.get_name() for t in self.dispatch._trsyncs
                      for s in t._steppers])
        return False


class FilamentGrab:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.homing_name = config.get('extruder_homing')
        self.distance = config.getfloat('distance', 75., above=0.)
        self.speed = config.getfloat('speed', 15., above=0.)
        self.accel = config.getfloat('accel', 200., minval=0.)
        self.current = config.getfloat('current', 0.4, above=0.)
        self.trigger_counts = config.getint('trigger_counts', 500000,
                                            minval=100000)
        self.confirm_time = config.getfloat('confirm_time', 0.15, minval=0.,
                                            maxval=2.)
        self.confirm_counts = config.getint('confirm_counts', 300000,
                                            minval=0)
        self.back_off = config.getfloat('back_off', 2., minval=0.,
                                        maxval=10.)
        self.back_off_speed = config.getfloat('back_off_speed', 10.,
                                              above=0.)
        self.retries = config.getint('retries', 1, minval=0, maxval=3)
        self.homing = self.probing_move = self.trigger = None
        self.status = self._new_status()
        self.printer.register_event_handler("klippy:connect",
                                            self._handle_connect)
        gcode = self.printer.lookup_object('gcode')
        gcode.register_command('FILAMENT_GRAB', self.cmd_FILAMENT_GRAB,
                               desc=self.cmd_FILAMENT_GRAB_help)

    def _new_status(self):
        return {'result': 'none', 'grabbed': False, 'contact_mm': -1.,
                'moved_mm': 0., 'press_counts': 0, 'held_counts': 0,
                'after_counts': 0, 'attempts': 0, 'message': ''}

    def _handle_connect(self):
        self.homing = self.printer.lookup_object(
            'extruder_homing ' + self.homing_name)
        # the section's own object: 'probe' may be a wrapper around it
        probe = self.printer.lookup_object('load_cell_probe', None)
        if not hasattr(probe, 'get_probing_move'):
            raise self.printer.config_error(
                "[filament_grab] needs a load_cell_probe (found %s)"
                % (type(probe).__name__,))
        self.probing_move = probe.get_probing_move()
        self.trigger = self.probing_move.get_mcu_trigger_analog()
        if self.trigger.get_mcu() is not self.homing.stepper.get_mcu():
            raise self.printer.config_error(
                "[filament_grab] the extruder stepper and the load cell must"
                " be on the same MCU")

    # --- helpers ---------------------------------------------------------
    def _tmc(self):
        sname = self.homing.stepper.get_name()
        for name, obj in self.printer.lookup_objects():
            if name.startswith('tmc') and name.endswith(' ' + sname):
                return obj
        return None

    def _set_current(self, current):
        gcode = self.printer.lookup_object('gcode')
        gcode.run_script_from_command(
            "SET_TMC_CURRENT STEPPER=%s CURRENT=%.3f"
            % (self.homing.stepper.get_name(), current))

    def _press(self, tare, wait):
        """The press on the cell (counts, + = pressing) after `wait` s."""
        load_cell = self.probing_move.get_load_cell()
        mcu = load_cell.get_sensor().get_mcu()
        reactor = self.printer.get_reactor()
        start = mcu.estimated_print_time(reactor.monotonic()) + wait
        collector = load_cell.get_collector()
        collector.start_collecting(min_time=start)
        samples = load_cell_probe.check_sensor_errors(
            collector.collect_min(20), self.printer)
        counts = sorted(s[2] for s in samples)
        press_dir = self.probing_move.get_press_direction()
        return int((counts[len(counts) // 2] - tare) * press_dir)

    # --- the grab --------------------------------------------------------
    def grab(self, distance, speed, accel, trigger_counts, respond,
             back_off=None):
        """Run one grab.  Returns the status dict."""
        if back_off is None:
            back_off = self.back_off
        st = self._new_status()
        eh = self.homing
        step = eh.stepper.get_step_dist()
        did_enable = eh._force_enable()
        old_trapq = eh._begin_manual_session()
        start = eh.commanded_pos
        try:
            while True:
                st['attempts'] += 1
                tare = self.probing_move.arm_for_grab(trigger_counts)
                seg_start = eh.commanded_pos
                remaining = distance - (seg_start - start)
                if remaining <= step:
                    st['result'] = 'no_contact'
                    break
                with GrabSteppers(self.trigger.get_dispatch(), eh.stepper):
                    eh._do_homing_move(remaining, speed, accel, 2,
                                       mcu_endstop=self.trigger,
                                       endstop_name='load_cell')
                st['moved_mm'] = eh.commanded_pos - start
                if not eh._did_stop_early(remaining,
                                          eh.commanded_pos - seg_start):
                    st['result'] = 'no_contact'
                    break
                st['contact_mm'] = st['moved_mm']
                st['press_counts'] = self._press(tare, 0.)
                st['held_counts'] = held = self._press(tare,
                                                       self.confirm_time)
                if held >= self.confirm_counts:
                    st['result'] = 'grabbed'
                    break
                if st['attempts'] > self.retries:
                    st['result'] = 'unconfirmed'
                    break
                respond("Filament grab: the press at %.1f mm did not hold"
                        " (%d counts), zeroing again and going on"
                        % (st['contact_mm'], held))
            if st['result'] == 'grabbed' and back_off > 0.:
                eh.plain_move(-back_off, self.back_off_speed, accel)
                st['after_counts'] = self._press(tare, 0.2)
        except self.printer.command_error as e:
            st['result'] = 'error'
            st['message'] = str(e)
            raise
        finally:
            self.probing_move.forget_zero()
            eh._end_manual_session(old_trapq)
            eh._restore_enable(did_enable)
            st['grabbed'] = st['result'] == 'grabbed'
            self.status = st
            logging.info("filament_grab: %s", st)
        return st

    cmd_FILAMENT_GRAB_help = (
        "Wind filament in until the load cell feels it reach the end of its"
        " path, then back off")

    def cmd_FILAMENT_GRAB(self, gcmd):
        distance = gcmd.get_float('DISTANCE', self.distance, above=0.)
        speed = gcmd.get_float('SPEED', self.speed, above=0.)
        accel = gcmd.get_float('ACCEL', self.accel, minval=0.)
        current = gcmd.get_float('CURRENT', self.current, above=0.)
        trigger = gcmd.get_int('TRIGGER_COUNTS', self.trigger_counts,
                               minval=100000)
        back_off = gcmd.get_float('BACK_OFF', self.back_off, minval=0.,
                                  maxval=10.)
        tmc = self._tmc()
        run_current = None
        if tmc is not None:
            eventtime = self.printer.get_reactor().monotonic()
            run_current = tmc.get_status(eventtime).get('run_current')
        self._set_current(current)
        try:
            st = self.grab(distance, speed, accel, trigger,
                           gcmd.respond_info, back_off)
        except self.printer.command_error as e:
            # A grab that fails (a load cell fault, an overload stop) is a
            # result, not an abort: the insert flow then shows its "not
            # grabbed" prompt instead of leaving "Loading filament" up.
            if self.printer.is_shutdown():
                raise
            gcmd.respond_info("Filament grab stopped: %s" % (e,))
            return
        finally:
            if run_current is not None and not self.printer.is_shutdown():
                self._set_current(run_current)
        if st['result'] == 'grabbed':
            gcmd.respond_info(
                "Filament grabbed: contact at %.1f mm (press %d, held %d,"
                " %d after a %.1f mm back-off)"
                % (st['contact_mm'], st['press_counts'], st['held_counts'],
                   st['after_counts'], back_off))
        elif st['result'] == 'no_contact':
            gcmd.respond_info("Filament not grabbed: no contact in %.1f mm"
                              % (st['moved_mm'],))
        else:
            gcmd.respond_info(
                "Filament not grabbed: the press at %.1f mm did not hold"
                % (st['contact_mm'],))

    def get_status(self, eventtime):
        # spelt out: scripts/check_macro_status_keys.py reads the keys here
        st = self.status
        return {'result': st['result'], 'grabbed': st['grabbed'],
                'contact_mm': st['contact_mm'], 'moved_mm': st['moved_mm'],
                'press_counts': st['press_counts'],
                'held_counts': st['held_counts'],
                'after_counts': st['after_counts'],
                'attempts': st['attempts'], 'message': st['message']}


def load_config(config):
    return FilamentGrab(config)
