# Best-effort M1 end-of-print parking. Cleanup remains in PRINT_END.
#
# The rise (Harry, 2026-12-07): after its first lift the park does not stop
# to climb. Z_RISE_BEGIN sets where Z is going (the stow height), and each
# XY move of the cut and the park made with Z_RISE_MOVE carries part of the
# climb, as much as Z can do in the time the XY move takes at its own speed.
# Klipper moves X, Y and Z together in one move, so this is how Z keeps
# climbing while the head travels. The last move (FINISH=1) takes what is
# left. The tap and the cut stroke are plain moves: Z stands still for them.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging
import math

# Below this the move is not worth a Z part, or not an XY move at all (mm)
EPSILON = 0.001


class PrintEndPark:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.gcode = self.printer.lookup_object('gcode')
        macro = self.printer.load_object(config, 'gcode_macro')
        self.template = macro.load_template(config, 'gcode')
        # What to do when the park above was refused (KAN-3813): park as far
        # as is safe from whatever state the refusal left.
        self.safe_template = macro.load_template(config, 'safe_gcode', '')
        # Whether the last _PRINT_END_PARK was refused, and why.
        self.failed = False
        self.error = ''
        # Nothing was homed, so the last park was not tried (KAN-13020)
        self.unhomed = False
        # The rise in progress: where Z is going, at what speed (mm/s)
        self.rise_target = None
        self.rise_speed = None
        self.gcode.register_command('_PRINT_END_PARK', self.cmd_PRINT_END_PARK)
        self.gcode.register_command('_PRINT_END_PARK_SAFE',
                                    self.cmd_PRINT_END_PARK_SAFE)
        self.gcode.register_command('Z_RISE_BEGIN', self.cmd_Z_RISE_BEGIN,
                                    desc=self.cmd_Z_RISE_BEGIN_help)
        self.gcode.register_command('Z_RISE_MOVE', self.cmd_Z_RISE_MOVE,
                                    desc=self.cmd_Z_RISE_MOVE_help)
        self.gcode.register_command('Z_RISE_END', self.cmd_Z_RISE_END,
                                    desc=self.cmd_Z_RISE_END_help)

    def get_status(self, eventtime=None):
        return {'failed': self.failed, 'error': self.error,
                'rising': self.rise_target is not None,
                'rise_target': self.rise_target}

    def _nothing_homed(self):
        status = self._status_of('toolhead')
        if status is None or status.get('homed_axes', 'xyz'):
            return False
        # A print that has laid plastic and then lost its axes is a real
        # failure: the head may be at the part. That takes the park's own
        # path, which reports it.
        stats = self._status_of('print_stats') or {}
        return not stats.get('filament_used', 0.)

    def cmd_PRINT_END_PARK(self, gcmd):
        self.failed = False
        self.error = ''
        # A print cancelled or failed before it ever homed or printed. Nothing can
        # move, and nothing is wrong: trying the park only raised "Must
        # home axis first" and a warning to check the printer (KAN-13020).
        self.unhomed = self._nothing_homed()
        if self.unhomed:
            gcmd.respond_info('PRINT_END: the printer is not homed, so the '
                              'head is not parked')
            return
        try:
            self.template.run_gcode_from_command()
        except self.printer.command_error as err:
            # Stop the park sequence on refusal, including CUT_FILAMENT.
            # Do not bypass the contact guard or catch unexpected errors.
            self.failed = True
            self.error = str(err)
            gcmd.respond_info('PRINT_END: parking skipped: %s; '
                              'cleanup will continue' % (err,))
        finally:
            # A rise never outlives the park: a later CUT_FILAMENT on its
            # own must move as it always has
            self._rise_clear()

    # The rise
    def _rise_clear(self):
        self.rise_target = None
        self.rise_speed = None

    def _status_of(self, name):
        obj = self.printer.lookup_object(name, None)
        if obj is None:
            return None
        eventtime = self.printer.get_reactor().monotonic()
        return obj.get_status(eventtime)

    def _default_rise_speed(self):
        # Rapid with the plate height known to the guard, else regular
        speeds = self._status_of('z_speeds')
        guard = self._status_of('contact_guard')
        known = guard is None or bool(guard.get('z_known', False))
        if speeds is None:
            return 10.
        return speeds['rapid'] if known else speeds['regular']

    def _gcode_position(self):
        gcode_move = self.printer.lookup_object('gcode_move')
        if not gcode_move.absolute_coord:
            raise self.gcode.error("Z_RISE_MOVE needs absolute moves (G90)")
        return gcode_move.get_status()['gcode_position']

    cmd_Z_RISE_BEGIN_help = ("Start a Z climb to Z= that the XY moves made"
                             " with Z_RISE_MOVE carry along")
    def cmd_Z_RISE_BEGIN(self, gcmd):
        target = gcmd.get_float('Z')
        speed = gcmd.get_float('SPEED', None, above=0.)
        toolhead = self.printer.lookup_object('toolhead')
        eventtime = self.printer.get_reactor().monotonic()
        homed = toolhead.get_status(eventtime)['homed_axes']
        if self.printer.lookup_object('gcode_move', None) is None:
            # No G-code position to climb from (a macro test rig): no
            # climb, the cut and the park move as they do on their own
            self._rise_clear()
            return
        if 'z' not in homed:
            # Z unknown: no climb, the moves stay plain XY moves
            self._rise_clear()
            gcmd.respond_info("Z_RISE_BEGIN: Z is not homed, no rise")
            return
        # Never down. The caller keeps Z= inside the axis (print_end_park's
        # gcode caps it at axis_maximum), as for any G1.
        z = self._gcode_position().z
        self.rise_target = max(target, z)
        self.rise_speed = speed if speed is not None \
            else self._default_rise_speed()

    cmd_Z_RISE_MOVE_help = ("An XY move at F that also climbs part of the"
                            " way to the Z_RISE_BEGIN target")
    def cmd_Z_RISE_MOVE(self, gcmd):
        pos = self._gcode_position()
        x = gcmd.get_float('X', pos.x)
        y = gcmd.get_float('Y', pos.y)
        feed = gcmd.get_float('F', above=0.)
        finish = bool(gcmd.get_int('FINISH', 0, minval=0, maxval=1))
        dxy = math.hypot(x - pos.x, y - pos.y)
        left = 0.
        if self.rise_target is not None:
            left = max(self.rise_target - pos.z, 0.)
        vz = self.rise_speed
        if dxy < EPSILON:
            # No XY to carry it. FINISH climbs what is left on its own.
            if finish:
                if left > EPSILON:
                    self.gcode.run_script_from_command(
                        "G1 Z%.3f F%.1f" % (pos.z + left, vz * 60.))
                self._rise_clear()
            return
        if left <= EPSILON:
            # Nothing (left) to climb: a plain move
            self.gcode.run_script_from_command(
                "G1 X%.3f Y%.3f F%.1f" % (x, y, feed))
            if finish:
                self._rise_clear()
            return
        vxy = feed / 60.
        # As much of the climb as Z does in the XY move's own time; all of
        # it on the last move, which then slows XY to Z's pace
        dz = left if finish else min(left, vz * dxy / vxy)
        if dz <= EPSILON:
            self.gcode.run_script_from_command(
                "G1 X%.3f Y%.3f F%.1f" % (x, y, feed))
            return
        path = math.hypot(dxy, dz)
        # Path speed with XY at vxy and Z at no more than vz
        speed = min(vxy * path / dxy, vz * path / dz)
        self.gcode.run_script_from_command(
            "G1 X%.3f Y%.3f Z%.3f F%.1f" % (x, y, pos.z + dz, speed * 60.))
        if finish:
            self._rise_clear()

    cmd_Z_RISE_END_help = "End a Z_RISE_BEGIN climb without moving"
    def cmd_Z_RISE_END(self, gcmd):
        self._rise_clear()

    def cmd_PRINT_END_PARK_SAFE(self, gcmd):
        # Run after _PRINT_END_PARK. Nothing to do if the park finished.
        # Otherwise park what is safe, then say what failed: after the
        # park, and as an error line ("!!") so that it does not read as a
        # clean end. It is a message, not a raised error: raising here
        # would end PRINT_END (and a CANCEL_PRINT around it) before its
        # cleanup, or fail a print that finished.
        if not self.failed and not self.unhomed:
            return
        try:
            self.safe_template.run_gcode_from_command()
        except self.printer.command_error as err:
            gcmd.respond_info('PRINT_END: the safe park was refused too: '
                              '%s; cleanup will continue' % (err,))
        if not self.failed:
            # Not homed: the safe park still puts back the homing current
            # and the contact guard, and there is nothing to report.
            return
        # The macro's own words: "Error evaluating 'gcode_macro X:gcode':
        # gcode.CommandError: <text>" is down to <text>.
        reason = self.error.rsplit('CommandError: ', 1)[-1].strip()
        msg = ('PRINT_END: the end-of-print park stopped early: %s'
               ' The head was parked as far as was safe and the motors'
               ' are off. Check the printer before the next print.'
               % (reason,))
        logging.warning(msg)
        gcmd.respond_raw('!! %s' % (msg,))


def load_config(config):
    return PrintEndPark(config)
