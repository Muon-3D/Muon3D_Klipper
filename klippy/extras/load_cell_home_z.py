# Z homing on the load cell, with a false first touch recovered
#
# Copyright (C) 2026  Muon3D
#
# This file may be distributed under the terms of the GNU GPLv3 license.
#
# The home is two taps: a fast approach from the top of the axis, which sets
# Z0 where it stops, then a 1 mm lift and a confirming probe at the normal
# speed. The confirming probe can only travel to position_min (a few mm), so
# when the first "touch" was not the bed -- a fan still winding down after a
# nozzle wipe, a knock on the frame -- it finds nothing, and the home used to
# fail and take PRINT_START with it.
#
# "No trigger" on the confirm says the first touch was false: the bed is
# further down. The home then repeats straight away (retry_settle, default
# 0: the first attempt has no pause either, and false touches came with the
# hotend cold and still), but a repeat is BOUNDED: it lifts at most
# retry_lift mm (never above where the failed attempt started), re-tares and
# searches down at most retry_lift + retry_reach mm, so it can reach only
# retry_reach mm below where the confirm ended.  A repeat that finds nothing
# there is an error and the home stops: the bed is not where any touch said.
# Until 2026-11-25 every repeat soft-homed at the top again and searched the
# whole travel (164 mm) from wherever the head was: on sloe a repeat with no
# contact drove the carriage into its bottom stop and kept going until the
# power was cut.  A fast approach that finds nothing over the full travel is
# still an error.  MAX_TRAVEL=<mm> bounds the first attempt the same way (it
# searches only that far down from where the head is): the bench check that
# a search with no contact stops where it should.
#
# Every home is the same: soft-home at the top, one descent at fast_speed
# with one tare (see ZLoadBackstop in load_cell_probe.py), then the
# confirming tap.  KAN-4682's fast approach (a home from a KNOWN Z kept its
# frame and ran longer legs above a margin) was removed with the legs on
# 2026-11-24: without legs there is nothing for it to shorten, and it was
# one more path a home could take.  fast_approach, fast_margin and
# fast_heater_settle are still accepted, with a deprecation warning, and
# ignored.
#
# TRIGGER_COUNTS=, when given, is passed to both taps; without it they use
# [load_cell_probe] trigger_counts, which is what the M1's G28 does.
#
# A probe that ZLoadBackstop stops because the load cell moved the wrong
# way (2026-11-25, smew: every PRINT_START, about 3 s into the first
# descent, with the hotend heating; Harry: the cell drifts a little, not a
# fault) is not the end of the home either: wait wrong_way_settle, re-tare
# and run the same probe again, at most wrong_way_retries times per home.
# The retry keeps the frame, so it ends at the same floor the stopped probe
# had: the retries together travel no further than that one probe could
# have.  Past the limit the home stops with an error.
#
# On sloe (2026-11-11) false touches also came on plain G28s, after 1.4-2.5 mm
# of the fast approach, three in a row after a restart and then about one in
# ten; 15 fast probes from Z40 had none. The cause is not known yet. Each
# false-touch attempt walks the head down ~6 mm (the short fast stop plus the
# 5 mm confirm), so a head far above the bed can need several.
import logging

class LoadCellHomeZ:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.attempts = config.getint('attempts', 5, minval=1)
        self.retry_settle = config.getfloat('retry_settle', 0., minval=0.)
        self.fast_speed = config.getfloat('fast_speed', 10., above=0.)
        self.fast_lift_speed = config.getfloat('fast_lift_speed', 10.,
                                               above=0.)
        self.confirm_lift = config.getfloat('confirm_lift', 1., above=0.)
        self.final_lift = config.getfloat('final_lift', 10., minval=0.)
        # A repeat after a false touch: lift this far (less if the attempt
        # had not come down that far), then search this much further down
        # than the confirm reached.  See the top.
        self.retry_lift = config.getfloat('retry_lift', 10., minval=0.,
                                          maxval=20.)
        self.retry_reach = config.getfloat('retry_reach', 10., above=0.,
                                           maxval=20.)
        # A probe stopped for a wrong-way load: settle, re-tare and run it
        # again, at most this many times per home.  See the top.
        self.wrong_way_retries = config.getint('wrong_way_retries', 3,
                                               minval=0, maxval=10)
        self.wrong_way_settle = config.getfloat('wrong_way_settle', 0.5,
                                                minval=0., maxval=5.)
        # The confirming tap (bradawl, 2026-12-01): three samples, the
        # median.  The first touch after a move or a temperature step reads
        # 10-25 um off, usually deep, and an average of two carried half of
        # it into Z0; the median of three drops it.  The tolerance stays the
        # probe's samples_tolerance (sloe's Z motor alternates taps by up to
        # 0.067 mm).
        self.confirm_samples = config.getint('confirm_samples', 3,
                                             minval=1, maxval=5)
        self.confirm_samples_result = config.get('confirm_samples_result',
                                                 'median')
        if self.confirm_samples_result not in ('median', 'average'):
            raise config.error(
                "confirm_samples_result must be median or average")
        # NOZZLE CHECK.  The confirm's taps are logged on every home, and
        # with NOZZLE_CHECK=1 (PRINT_START's home after the wipe) a confirm
        # whose samples will not agree within the tolerance, which is what
        # plastic on the nozzle does (its touches walk), does not end the
        # home: Z keeps the fast touch's frame, nozzle_check_failed is set,
        # and PRINT_START wipes again and homes once more.
        self.nozzle_check_failed = False
        self.nozzle_check_count = 0
        self.last_confirm_taps = []
        self.last_confirm_spread = 0.
        self.last_confirm_walk = 0.
        # removed with the fast approach (see the top): accepted, ignored
        for option in ('fast_approach', 'fast_margin', 'fast_heater_settle'):
            if hasattr(config, 'deprecate'):
                config.deprecate(option)
            config.get(option, None)
        self.false_touches = 0
        self.last_attempts = 0
        self.last_retry_travel = 0.
        self.wrong_way_soft_retries = 0
        self.last_wrong_way_retries = 0
        self.gcode = self.printer.lookup_object('gcode')
        self.gcode.register_command(
            'LOAD_CELL_HOME_Z', self.cmd_LOAD_CELL_HOME_Z,
            desc="Home Z on the load cell; retry if the first touch was"
                 " not the bed")

    def _run(self, script):
        self.gcode.run_script_from_command(script)

    def _home_from_last_probe(self):
        self._run("_HOME_Z_FROM_LAST_PROBE")

    TOLERANCE_MSG = "exceed samples_tolerance"

    # The probe's tap record (load_cell_probe), or None without one
    def _tap_count(self):
        probe = self.printer.lookup_object('probe', None)
        fn = getattr(probe, 'get_tap_count', None)
        return fn() if fn is not None else None

    # Log the confirm's taps: every one since `before`, and the spread and
    # walk of the last set (the one the result came from, or the last that
    # failed the tolerance).
    def _note_confirm(self, before, failed=False):
        if before is None:
            return
        probe = self.printer.lookup_object('probe', None)
        taps = probe.get_taps_since(before)
        last = taps[-self.confirm_samples:]
        self.last_confirm_taps = [round(z, 4) for z in taps]
        self.last_confirm_spread = (max(last) - min(last)) if last else 0.
        self.last_confirm_walk = (last[-1] - last[0]) if last else 0.
        logging.info("LOAD_CELL_HOME_Z: nozzle check %s: confirm taps %s,"
                     " spread %.4f mm, walk %.4f mm",
                     "FAILED" if failed else "ok",
                     " ".join("%.4f" % (z,) for z in taps),
                     self.last_confirm_spread, self.last_confirm_walk)

    def cmd_LOAD_CELL_HOME_Z(self, gcmd):
        tol = gcmd.get_float('SAMPLES_TOLERANCE', 0., minval=0.)
        max_travel = gcmd.get_float('MAX_TRAVEL', 0., minval=0.)
        trig = gcmd.get_int('TRIGGER_COUNTS', 0, minval=0)
        nozzle_check = gcmd.get_int('NOZZLE_CHECK', 0, minval=0, maxval=1)
        self.nozzle_check_failed = False
        trig_arg = " TRIGGER_COUNTS=%d" % (trig,) if trig else ""
        confirm = ("PROBE SAMPLES=%d SAMPLES_RESULT=%s%s"
                   % (self.confirm_samples, self.confirm_samples_result,
                      trig_arg))
        if tol > 0.:
            confirm += " SAMPLES_TOLERANCE=%.3f" % (tol,)
        toolhead = self.printer.lookup_object('toolhead')
        eventtime = self.printer.get_reactor().monotonic()
        z_top = toolhead.get_status(eventtime)['axis_maximum'][2]
        self.last_wrong_way_retries = 0
        self._run("SAVE_GCODE_STATE NAME=_LOAD_CELL_HOME_Z_STATE")
        try:
            for attempt in range(1, self.attempts + 1):
                self.last_attempts = attempt
                if attempt > 1 and self.retry_settle > 0.:
                    # G4 then M400: a queued dwell alone would not delay the
                    # tare, which reads the samples arriving now.
                    self._run("G4 P%d\nM400"
                              % (int(self.retry_settle * 1000.),))
                if attempt > 1:
                    # A repeat: bounded, from here (see the top)
                    start = self._retry_frame(start)
                elif max_travel:
                    start = self._bounded_frame(max_travel)
                else:
                    # Soft-home at the top so the axis can move down
                    self._run("SET_KINEMATIC_POSITION Z=%.3f" % (z_top,))
                    start = z_top
                self._set_lift_ceiling(start)
                # No LOAD_CELL_TARE here (removed 2026-12-01): it averaged
                # the cell for 1 s, and the probe takes its own zero.
                probe = ("PROBE PROBE_SPEED=%.3f LIFT_SPEED=%.3f SAMPLES=1%s"
                         % (self.fast_speed, self.fast_lift_speed, trig_arg))
                if attempt > 1 or max_travel:
                    self._run_bounded_probe(gcmd, probe, attempt)
                else:
                    self._run_probe(gcmd, probe)
                start = self._home_from_touch(
                    toolhead, start, attempt > 1 or bool(max_travel))
                # never above where the attempt began (a repeat may begin
                # back there, against the top stop)
                lift = min(self.confirm_lift, start - self._z(toolhead))
                if lift > 0.:
                    self._run("G91\nG1 Z%.3f F600" % (lift,))
                taps_before = self._tap_count()
                try:
                    self._run_probe(gcmd, confirm)
                except self.gcode.error as e:
                    if nozzle_check and self.TOLERANCE_MSG in str(e):
                        # Plastic on the nozzle, most likely: hand back
                        # to PRINT_START, which wipes and homes again.
                        self._note_confirm(taps_before, failed=True)
                        self.nozzle_check_failed = True
                        self.nozzle_check_count += 1
                        msg = ("LOAD_CELL_HOME_Z: the confirming taps did"
                               " not agree (spread %.3f mm): the nozzle may"
                               " not be clean. Z is set from the first"
                               " touch for now."
                               % (self.last_confirm_spread,))
                        logging.info(msg)
                        gcmd.respond_info(msg)
                        if self.final_lift > 0.:
                            self._run("G91\nG1 Z%.3f F600"
                                      % (self.final_lift,))
                        return
                    if "No trigger" not in str(e):
                        raise
                    self.false_touches += 1
                    msg = ("LOAD_CELL_HOME_Z: the confirming tap found no"
                           " bed within %.0f mm, so the first touch was not"
                           " the bed (attempt %d of %d)"
                           % (self.confirm_lift - self._z_min(eventtime),
                              attempt, self.attempts))
                    logging.info(msg)
                    if attempt >= self.attempts or max_travel:
                        # MAX_TRAVEL is a check of one bounded search: no
                        # repeat, which would search further
                        raise gcmd.error(
                            "%s. Z home gave up: check that nothing is"
                            " touching the nozzle and that the fan has"
                            " stopped." % (msg,))
                    gcmd.respond_info(
                        "%s. Homing Z again, lifting at most %.0f mm and"
                        " searching at most %.0f mm below here."
                        % (msg, self.retry_lift, self.retry_reach))
                    continue
                self._note_confirm(taps_before)
                self._home_from_last_probe()
                if self.final_lift > 0.:
                    self._run("G91\nG1 Z%.3f F600" % (self.final_lift,))
                return
        except Exception:
            # Z was declared, not found: a failed home must not leave it
            # homed in that frame (G28's homing_scope clears it too, but
            # LOAD_CELL_HOME_Z may be run on its own, e.g. MAX_TRAVEL)
            try:
                self._run("SET_KINEMATIC_POSITION CLEAR_HOMED=Z")
            except Exception:
                logging.exception("LOAD_CELL_HOME_Z: could not clear Z homed")
            raise
        finally:
            self._set_lift_ceiling(None)
            self._run("RESTORE_GCODE_STATE NAME=_LOAD_CELL_HOME_Z_STATE")

    # The probe's early-trigger lift is capped at the axis maximum, which a
    # bounded frame puts far above the head: cap it at the attempt's start.
    def _set_lift_ceiling(self, z):
        probe = self.printer.lookup_object('probe', None)
        if hasattr(probe, 'set_lift_ceiling'):
            probe.set_lift_ceiling(z)

    def _z(self, toolhead):
        eventtime = self.printer.get_reactor().monotonic()
        return toolhead.get_status(eventtime)['position'][2]

    # _HOME_Z_FROM_LAST_PROBE re-frames Z at the touch.  Returns `start` (the
    # Z this attempt began at, the highest the head has been in it) moved
    # into the new frame, so a repeat can tell how far it may lift.  In a
    # bounded search (keep_floor) a touch within position_min of its floor
    # keeps the old frame, so the confirm cannot go below that floor either.
    def _home_from_touch(self, toolhead, start, keep_floor=False):
        before = self._z(toolhead)
        self._home_from_last_probe()
        shift = self._z(toolhead) - before
        if keep_floor and shift > 0.:
            self._run("SET_KINEMATIC_POSITION Z=%.3f" % (before,))
            shift = 0.
        start += shift
        self._set_lift_ceiling(start)
        return start

    # A repeat after a false touch.  Lift min(retry_lift, how far this
    # attempt came down), so the head never goes above where the attempt
    # began (it may have begun against the top stop), then declare Z so that
    # the probe's floor, position_min, is retry_lift + retry_reach below:
    # the probe cannot travel further than that.  Returns the new start.
    def _retry_frame(self, start):
        toolhead = self.printer.lookup_object('toolhead')
        eventtime = self.printer.get_reactor().monotonic()
        lift = max(0., min(self.retry_lift,
                           start - self._z(toolhead)))
        if lift > 0.:
            self._run("G91\nG1 Z%.3f F600" % (lift,))
        return self._bounded_frame(lift + self.retry_reach)

    # Declare Z so that position_min, the probe's floor, is `travel` mm
    # below the head.  Returns the declared Z.
    def _bounded_frame(self, travel):
        eventtime = self.printer.get_reactor().monotonic()
        z = self._z_min(eventtime) + travel
        self._run("SET_KINEMATIC_POSITION Z=%.3f" % (z,))
        self.last_retry_travel = travel
        return z

    # A bounded fast probe (a repeat, or MAX_TRAVEL=).  No trigger within it
    # means the bed is not where it can be: stop here with an error.
    def _run_bounded_probe(self, gcmd, probe, attempt):
        try:
            self._run_probe(gcmd, probe)
        except self.gcode.error as e:
            if "No trigger" not in str(e):
                raise
            if attempt == 1:
                raise gcmd.error(
                    "LOAD_CELL_HOME_Z: no contact within MAX_TRAVEL %.1f mm,"
                    " so Z stopped there." % (self.last_retry_travel,))
            raise gcmd.error(
                "LOAD_CELL_HOME_Z: repeat %d of %d found no contact within"
                " %.1f mm (%.0f mm below where the confirming tap ended), so"
                " Z stopped there. Check the plate is fitted and nothing"
                " touches the nozzle, then home again."
                % (attempt, self.attempts, self.last_retry_travel,
                   self.retry_reach))

    # A probe, run again in the same frame after a wrong-way stop (see the
    # top).  Any other error, or one past the limit, is raised.
    WRONG_WAY = "the load cell moved the wrong way"

    def _run_probe(self, gcmd, probe):
        while True:
            try:
                self._run(probe)
                return
            except self.gcode.error as e:
                shutdown = getattr(self.printer, 'is_shutdown', None)
                if (self.WRONG_WAY not in str(e)
                        or (shutdown is not None and shutdown())):
                    raise
                if self.last_wrong_way_retries >= self.wrong_way_retries:
                    raise gcmd.error(
                        "LOAD_CELL_HOME_Z: the load cell moved the wrong way"
                        " %d times in this home (%d re-tares), so Z stopped"
                        " there. Check nothing presses on or pulls the hot"
                        " end, then home again."
                        % (self.last_wrong_way_retries + 1,
                           self.last_wrong_way_retries))
                self.last_wrong_way_retries += 1
                self.wrong_way_soft_retries += 1
                msg = ("LOAD_CELL_HOME_Z: the load cell drifted the wrong way"
                       " during the Z move; settling %.1f s, re-taring and"
                       " moving on to the same floor (retry %d of %d)"
                       % (self.wrong_way_settle, self.last_wrong_way_retries,
                          self.wrong_way_retries))
                logging.info(msg)
                gcmd.respond_info(msg)
                # The retried probe takes its own zero after the settle
                if self.wrong_way_settle > 0.:
                    self._run("G4 P%d\nM400"
                              % (int(self.wrong_way_settle * 1000.),))

    def _z_min(self, eventtime):
        toolhead = self.printer.lookup_object('toolhead')
        return toolhead.get_status(eventtime)['axis_minimum'][2]

    def get_status(self, eventtime):
        return {'false_touches': self.false_touches,
                'last_attempts': self.last_attempts,
                'last_retry_travel': self.last_retry_travel,
                'wrong_way_soft_retries': self.wrong_way_soft_retries,
                'last_wrong_way_retries': self.last_wrong_way_retries,
                'nozzle_check_failed': self.nozzle_check_failed,
                'nozzle_check_count': self.nozzle_check_count,
                'last_confirm_taps': list(self.last_confirm_taps),
                'last_confirm_spread': self.last_confirm_spread,
                'last_confirm_walk': self.last_confirm_walk}

def load_config(config):
    return LoadCellHomeZ(config)
