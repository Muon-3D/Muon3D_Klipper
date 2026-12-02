import logging
import math

import chelper
from . import force_move
from . import homing as homing_mod

FORCE_ENABLE_SETTLE_TIME = 0.050


def blank_time(distance, speed, accel, blank):
    """Seconds from the start of a move until it has covered `blank` mm.

    The move is the trapezoid force_move.calc_move_time() describes. A blank
    at or past the end of the move gives the whole move's duration.
    """
    distance = abs(distance)
    if blank <= 0. or not distance:
        return 0.
    axis_r, accel_t, cruise_t, cruise_v = force_move.calc_move_time(
        distance, speed, accel)
    accel_d = .5 * cruise_v * accel_t
    cruise_d = cruise_v * cruise_t
    if blank >= distance:
        return 2. * accel_t + cruise_t
    if blank <= accel_d:
        return math.sqrt(2. * blank / accel)
    if blank <= accel_d + cruise_d:
        return accel_t + (blank - accel_d) / cruise_v
    # In the deceleration: solve d = v*t - a*t^2/2 for the time into it.
    rem = blank - accel_d - cruise_d
    t = (cruise_v - math.sqrt(max(0., cruise_v**2 - 2. * accel * rem))) / accel
    return accel_t + cruise_t + t


class ExtruderHoming:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.name = config.get_name().split()[1]
        self.query_name = config.get_name()
        self.target_name = config.get('extruder')
        self.endstop_pin = config.get('endstop_pin')
        self.velocity = config.getfloat('velocity', 5., above=0.)
        self.accel = self.homing_accel = config.getfloat(
            'accel', 0., minval=0.)
        self.min_extrude_temp_override = config.getfloat(
            'min_extrude_temp_override', None)
        self.blank_distance = config.getfloat('blank_distance', 0.,
                                              minval=0.)
        self.next_cmd_time = 0.
        self.commanded_pos = 0.
        self.last_halt_position = 0.
        self.last_move_distance = 0.
        self.last_requested_distance = 0.
        self.last_stop_on_endstop = 0
        self.last_triggered = False
        self.mcu_endstop = None
        self.target = self.printer_extruder = self.extruder_stepper = None
        self.stepper = None
        self.motion_queuing = self.printer.load_object(config, 'motion_queuing')
        self.query_endstops = self.printer.load_object(config, 'query_endstops')
        ppins = self.printer.lookup_object('pins')
        self.mcu_endstop = ppins.setup_pin('endstop', self.endstop_pin)
        self.query_endstops.register_endstop(self.mcu_endstop, self.query_name)
        self.trapq = self.motion_queuing.allocate_trapq()
        self.trapq_append = self.motion_queuing.lookup_trapq_append()
        self.printer.register_event_handler("klippy:connect",
                                            self._handle_connect)
        gcode = self.printer.lookup_object('gcode')
        gcode.register_mux_command('EXTRUDER_HOMING_MOVE', "EXTRUDER",
                                   self.name, self.cmd_EXTRUDER_HOMING_MOVE,
                                   desc=self.cmd_EXTRUDER_HOMING_MOVE_help)

    def _handle_connect(self):
        target = self.printer.lookup_object(self.target_name, None)
        if target is None or not hasattr(target, 'extruder_stepper'):
            raise self.printer.config_error(
                "Section '%s' references unknown extruder object '%s'"
                % (self.query_name, self.target_name))
        if target.extruder_stepper is None:
            raise self.printer.config_error(
                "Extruder object '%s' does not have a stepper"
                % (self.target_name,))
        self.target = target
        self.printer_extruder = None
        if hasattr(target, 'last_position'):
            self.printer_extruder = target
        self.extruder_stepper = target.extruder_stepper
        self.stepper = self.extruder_stepper.stepper
        ffi_main, ffi_lib = chelper.get_ffi()
        self._session_sk = ffi_main.gc(
            ffi_lib.cartesian_stepper_alloc(b'x'), ffi_lib.free)
        self._saved_sk = None
        self.mcu_endstop.add_stepper(self.stepper)
        self.commanded_pos = self._get_target_position()

    def _get_target_position(self):
        if self.printer_extruder is not None:
            return self.printer_extruder.last_position
        return self.stepper.get_commanded_position()

    def _set_stepper_position(self, position):
        self.commanded_pos = position
        self.stepper.set_position([position, 0., 0.])

    def _sync_target_position(self, position):
        self.commanded_pos = position
        if self.printer_extruder is None:
            return
        self.printer_extruder.last_position = position
        toolhead = self.printer.lookup_object('toolhead')
        if toolhead.get_extruder() is not self.printer_extruder:
            return
        toolhead.flush_step_generation()
        toolhead.set_extruder(self.printer_extruder, position)
        gcode_move = self.printer.lookup_object('gcode_move', None)
        if gcode_move is not None:
            gcode_move.reset_last_position()

    def _force_enable(self):
        stepper_name = self.stepper.get_name()
        stepper_enable = self.printer.lookup_object('stepper_enable')
        did_enable = stepper_enable.set_motors_enable([stepper_name], True)
        if did_enable:
            toolhead = self.printer.lookup_object('toolhead')
            toolhead.dwell(FORCE_ENABLE_SETTLE_TIME)
        return did_enable

    def _restore_enable(self, did_enable):
        if not did_enable:
            return
        stepper_name = self.stepper.get_name()
        stepper_enable = self.printer.lookup_object('stepper_enable')
        stepper_enable.set_motors_enable([stepper_name], False)

    # A manual session drives the stepper from this section's own trapq
    # through a plain cartesian step generator, as manual_stepper does, not
    # through the extruder's.  The extruder's generator (kin_extruder.c)
    # reads every move as start + distance and ignores axes_r, because the
    # extruder's own trapq always carries axes_r 1 with signed velocities.
    # This section queues a reverse move as axes_r -1 with positive
    # velocities, so the extruder's generator ran it forward.  With its
    # pressure advance smoothing it also blended the position resets of
    # this trapq into the motion.  On bradawl (2026-12-02) a "retract" went
    # forward, a back-off did not move, and a 10 mm retract at 10 mm/s
    # sent its steps 8 ticks apart and shut the toolhead MCU down ("Timer
    # too close").  With SMOOTH_TIME=0 a -2 mm move ran +402 steps forward.
    def _begin_manual_session(self):
        toolhead = self.printer.lookup_object('toolhead')
        toolhead.wait_moves()
        self.motion_queuing.wipe_trapq(self.trapq)
        self.commanded_pos = self._get_target_position()
        self._saved_sk = self.stepper.set_stepper_kinematics(self._session_sk)
        self._set_stepper_position(self.commanded_pos)
        old_trapq = self.stepper.set_trapq(self.trapq)
        self.motion_queuing.check_step_generation_scan_windows()
        return old_trapq

    def _end_manual_session(self, old_trapq):
        self.stepper.set_trapq(old_trapq)
        self.motion_queuing.wipe_trapq(self.trapq)
        saved_sk, self._saved_sk = self._saved_sk, None
        if saved_sk is not None:
            # Give the extruder's generator back at the new position, and
            # mark the position in its trapq as toolhead.set_position does,
            # so its smoothing never spans the jump.
            toolhead = self.printer.lookup_object('toolhead')
            toolhead.flush_step_generation()
            self.stepper.set_stepper_kinematics(saved_sk)
            if old_trapq is not None:
                ffi_main, ffi_lib = chelper.get_ffi()
                ffi_lib.trapq_set_position(old_trapq,
                                           toolhead.get_last_move_time(),
                                           self.commanded_pos, 0., 0.)
            self.stepper.set_position([self.commanded_pos, 0., 0.])
            self.motion_queuing.check_step_generation_scan_windows()
        self._sync_target_position(self.commanded_pos)
        self._sync_fileoutput_stepper()

    def _sync_fileoutput_stepper(self):
        mcu = self.stepper.get_mcu()
        if not mcu.is_fileoutput():
            return
        # File-output tests skip the MCU position query that a real home_end
        # performs, so resync the simulated step queue explicitly.
        self.sync_print_time()
        mcu_pos = self.stepper.get_mcu_position(self.commanded_pos)
        clock = mcu.print_time_to_clock(self.next_cmd_time)
        ffi_main, ffi_lib = chelper.get_ffi()
        ret = ffi_lib.stepcompress_set_last_position(
            self.stepper._stepqueue, clock, mcu_pos)
        if ret:
            raise self.printer.command_error("Internal error in stepcompress")
        self.stepper._set_mcu_position(mcu_pos)

    def _check_can_move(self, distance):
        if not distance or self.printer_extruder is None:
            return
        heater = self.printer_extruder.get_heater()
        if heater.can_extrude:
            return
        if self.min_extrude_temp_override is not None:
            eventtime = self.printer.get_reactor().monotonic()
            temp, target = heater.get_temp(eventtime)
            if temp >= self.min_extrude_temp_override:
                return
            raise self.printer.command_error(
                "Extruder temperature %.1f below"
                " extruder_homing min_extrude_temp_override %.1f"
                % (temp, self.min_extrude_temp_override))
        raise self.printer.command_error(
            "Extrude below minimum temp\n"
            "See the 'min_extrude_temp' config option for details")

    def _did_stop_early(self, requested_distance, actual_distance):
        tolerance = self.stepper.get_step_dist()
        if requested_distance > 0.:
            return actual_distance < requested_distance - tolerance
        return actual_distance > requested_distance + tolerance

    def sync_print_time(self):
        toolhead = self.printer.lookup_object('toolhead')
        print_time = toolhead.get_last_move_time()
        if self.next_cmd_time > print_time:
            toolhead.dwell(self.next_cmd_time - print_time)
        else:
            self.next_cmd_time = print_time

    def _submit_move(self, movetime, movepos, speed, accel):
        current_pos = self.commanded_pos
        dist = movepos - current_pos
        axis_r, accel_t, cruise_t, cruise_v = force_move.calc_move_time(
            dist, speed, accel)
        self.trapq_append(self.trapq, movetime,
                          accel_t, cruise_t, accel_t,
                          current_pos, 0., 0.,
                          axis_r, 0., 0.,
                          0., cruise_v, accel)
        self.commanded_pos = movepos
        return movetime + accel_t + cruise_t + accel_t

    def _do_homing_move(self, distance, speed, accel, stop_on_endstop,
                        blank=0., mcu_endstop=None, endstop_name=None):
        # mcu_endstop: another endstop than this section's own, such as the
        # load cell's trigger for FILAMENT_GRAB (filament_grab.py).  BLANK
        # only applies to this section's endstop.
        if mcu_endstop is not None:
            blank = 0.
        self.homing_accel = accel
        pos = [self.commanded_pos + distance, 0., 0., 0.]
        endstops = [(mcu_endstop or self.mcu_endstop,
                     endstop_name or self.query_name)]
        hmove = homing_mod.HomingMove(self.printer, endstops, self)
        # BLANK: the endstop is not watched until the move has covered that
        # many mm. The move starts HOMING_START_DELAY after the endstop is
        # armed (homing.py), so the check starts that much later too. The
        # endstop object itself is kept, not wrapped: tmc.py's virtual
        # endstop recognises its own homing moves by identity.
        delay = blank_time(distance, speed, accel, blank)
        if delay:
            delay += homing_mod.HOMING_START_DELAY
            home_start = self.mcu_endstop.home_start
            def blanked_home_start(print_time, *args, **kwargs):
                return home_start(print_time + delay, *args, **kwargs)
            self.mcu_endstop.home_start = blanked_home_start
        try:
            hmove.homing_move(pos, speed, probe_pos=True,
                              triggered=stop_on_endstop > 0,
                              check_triggered=abs(stop_on_endstop) == 1)
        except self.printer.command_error:
            if self.printer.is_shutdown():
                raise self.printer.command_error(
                    "Homing failed due to printer shutdown")
            raise
        finally:
            if delay:
                del self.mcu_endstop.home_start
        return self.commanded_pos

    # A plain move inside a manual session (no endstop), waited out before
    # it returns so _end_manual_session cannot wipe steps not yet made.
    # FILAMENT_GRAB's back-off.  A G1 E move would be refused by
    # min_extrude_temp with the hot end cold.
    def plain_move(self, distance, speed, accel):
        self.sync_print_time()
        self.next_cmd_time = self._submit_move(
            self.next_cmd_time, self.commanded_pos + distance, speed, accel)
        self.motion_queuing.note_mcu_movequeue_activity(self.next_cmd_time)
        self.sync_print_time()
        self.printer.lookup_object('toolhead').wait_moves()

    cmd_EXTRUDER_HOMING_MOVE_help = (
        "Run a bounded extruder move and stop early on an endstop/stall")
    def cmd_EXTRUDER_HOMING_MOVE(self, gcmd):
        distance = gcmd.get_float('DISTANCE')
        if not distance:
            raise gcmd.error("DISTANCE must be non-zero")
        stop_on_endstop = gcmd.get_int('STOP_ON_ENDSTOP', 1)
        if stop_on_endstop not in (1, 2, -1, -2):
            raise gcmd.error("STOP_ON_ENDSTOP must be one of 1, 2, -1, -2")
        speed = gcmd.get_float('SPEED', self.velocity, above=0.)
        accel = gcmd.get_float('ACCEL', self.accel, minval=0.)
        set_position = gcmd.get_float('SET_POSITION', None)
        blank = gcmd.get_float('BLANK', self.blank_distance, minval=0.)
        self._check_can_move(distance)
        logging.info("EXTRUDER_HOMING_MOVE %s distance=%.6f speed=%.6f"
                     " accel=%.6f stop=%d set_position=%s blank=%.3f",
                     self.target_name, distance, speed, accel,
                     stop_on_endstop, set_position, blank)
        did_enable = self._force_enable()
        old_trapq = self._begin_manual_session()
        start_pos = self.commanded_pos
        try:
            move_end_pos = self._do_homing_move(distance, speed, accel,
                                                stop_on_endstop, blank)
            if set_position is not None:
                self._set_stepper_position(set_position)
        finally:
            move_end_pos = locals().get('move_end_pos', self.commanded_pos)
            self.last_halt_position = move_end_pos
            self.last_requested_distance = distance
            self.last_move_distance = move_end_pos - start_pos
            self.last_stop_on_endstop = stop_on_endstop
            self.last_triggered = (
                stop_on_endstop > 0
                and self._did_stop_early(distance, self.last_move_distance))
            self._end_manual_session(old_trapq)
            self._restore_enable(did_enable)
        gcmd.respond_info("Extruder '%s' moved %.6fmm to %.6f"
                          % (self.target_name, move_end_pos - start_pos,
                             self.commanded_pos), log=False)

    def get_status(self, eventtime):
        return {
            'position': self.commanded_pos,
            'last_halt_position': self.last_halt_position,
            'last_move_distance': self.last_move_distance,
            'last_requested_distance': self.last_requested_distance,
            'last_stop_on_endstop': self.last_stop_on_endstop,
            'last_triggered': self.last_triggered,
        }

    # Toolhead wrappers to support homing
    def flush_step_generation(self):
        toolhead = self.printer.lookup_object('toolhead')
        toolhead.flush_step_generation()

    def get_position(self):
        return [self.commanded_pos, 0., 0., 0.]

    def set_position(self, newpos, homing_axes=""):
        self._set_stepper_position(newpos[0])

    def get_last_move_time(self):
        self.sync_print_time()
        return self.next_cmd_time

    def dwell(self, delay):
        self.next_cmd_time += max(0., delay)

    def drip_move(self, newpos, speed, drip_completion):
        self.sync_print_time()
        start_time = self.next_cmd_time
        end_time = self._submit_move(start_time, newpos[0],
                                     speed, self.homing_accel)
        self.motion_queuing.drip_update_time(start_time, end_time,
                                             drip_completion)
        self.motion_queuing.wipe_trapq(self.trapq)
        self._set_stepper_position(self.commanded_pos)
        self.sync_print_time()

    def get_kinematics(self):
        return self

    def get_steppers(self):
        return [self.stepper]

    def calc_position(self, stepper_positions):
        return [stepper_positions[self.stepper.get_name()], 0., 0.]


def load_config_prefix(config):
    return ExtruderHoming(config)
