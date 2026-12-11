# The umbilical unlock retract, run by the toolhead MCU itself (KAN-9622)
#
# This file may be distributed under the terms of the GNU GPLv3 license.
#
# The M1's unlock button frees the umbilical, and unplugging the umbilical
# powers the toolhead off.  The host's COLD_RETRACT starts ~0.3 s after the
# press (50 ms button debounce plus the 250 ms move lead from idle), so a
# quick user could unplug before the 65 mm retract finished and leave
# filament caught in the gears.
#
# With this section the toolhead firmware (src/unlock_retract.c) watches
# the button and starts the retract itself a few ms after the press.  This
# module configures it (pin, extruder stepper, enable pin, direction and a
# precomputed speed profile), arms it only when a retract is allowed, and
# gives the press macro UNLOCK_RETRACT, which waits for the firmware's
# outcome and falls back to COLD_RETRACT when the firmware did not move.
#
# Arming: armed as soon as the toolhead MCU is configured and its extruder
# driver checks out (a hot-plugged TMC sits in reset until reprogrammed,
# and the firmware enables the motor without tmc.py's reset check), and
# never while a print is running (a paused print may still unlock, as
# with COLD_RETRACT).  The firmware disarms itself on a press; this module
# re-arms it after the move.  The firmware only starts on a press that
# began after the arm, and only when the extruder has no steps running or
# queued; a host move scheduled during the retract ends it at once (see
# stepper_inject_* in src/stepper.c), so the two never step together.
#
# Debounce: the firmware takes the debounce_delay of the gcode_button on
# the same pin, so it never retracts for a glitch that the press macro
# (heater off, stepper off, guard offset) never sees.
import logging
import math

(STATUS_NONE, STATUS_RUNNING, STATUS_DONE, STATUS_ABORTED,
 STATUS_BUSY) = range(5)
STATUS_NAMES = {STATUS_NONE: 'none', STATUS_RUNNING: 'running',
                STATUS_DONE: 'done', STATUS_ABORTED: 'aborted',
                STATUS_BUSY: 'busy'}

MAX_SEGMENTS = 1024    # the firmware takes up to 4096
RP2040_CLOCK_FREQ = 12000000.
MAX_COUNT = 0xffff     # one segment's step count is a uint16
ARM_CHECK_TIME = 0.1
DRIVER_RETRY_TIME = 0.5    # after a failed driver check
DRIVER_RECHECK_TIME = 5.   # while armed
QUERY_TIME = 0.02
PRESS_WAIT = 0.25      # the firmware sees a press well before klippy does
END_MARGIN = 0.5

CONFIG_FMT = ("config_unlock_retract oid=%c stepper_oid=%c button_pin=%u"
              " pull_up=%c invert=%c dir=%c has_enable=%c enable_oid=%c"
              " enable_value=%c sample_ticks=%u debounce_count=%c"
              " start_delay_ticks=%u segment_count=%hu")
QUERY_FMT = "unlock_retract_query oid=%c"
STATE_FMT = ("unlock_retract_state oid=%c seq=%c status=%c steps=%u"
             " clock=%u armed=%c")


######################################################################
# Speed profile
######################################################################

def step_times(steps, step_dist, velocity, accel):
    """The time (s) of each step of a rest-to-rest trapezoid move."""
    dist = steps * step_dist
    accel_d = velocity * velocity / (2. * accel)
    if 2. * accel_d > dist:
        accel_d = .5 * dist
        velocity = math.sqrt(accel * dist)
    t_accel = velocity / accel
    cruise_d = dist - 2. * accel_d
    t_end = 2. * t_accel + cruise_d / velocity
    times = []
    for n in range(1, steps + 1):
        x = n * step_dist
        if x <= accel_d:
            t = math.sqrt(2. * x / accel)
        elif x <= accel_d + cruise_d:
            t = t_accel + (x - accel_d) / velocity
        else:
            t = t_end - math.sqrt(max(0., 2. * (dist - x) / accel))
        times.append(t)
    return times

class _Windows:
    # Each step within max_err of its ideal time, either side, and no
    # interval under half the ideal one, so the step rate never spikes.
    # (klippy's stepcompress also keeps a step after the previous step's
    # ideal time; at 160k steps/s that window is one interval wide, and
    # the table here would need hundreds of segments.  Nothing else moves
    # with this stepper, so its steps need not line up with anything.)
    def __init__(self, ticks, max_err):
        prev = [0.] + ticks[:-1]
        self.mid = ticks
        self.lo = [t - max_err for t in ticks]
        self.hi = [t + max_err for t in ticks]
        self.min_iv = [.5 * (t - p) for t, p in zip(ticks, prev)]

def _fit(w, pos, base, count):
    # One segment of 'count' steps from 'pos', as the firmware runs it:
    # step k (1-based) at base + k*interval + add*k*(k-1)/2
    d1 = w.mid[pos] - base
    if count == 1:
        # The last segment may have ended early, up to max_err
        interval = max(int(round(d1)), int(math.ceil(w.min_iv[pos])))
        add = 0
    else:
        dc = w.mid[pos + count - 1] - base
        tri = count * (count - 1) / 2.
        add = int(round((dc - count * d1) / tri))
        interval = int(round((dc - add * tri) / count))
    if not -0x8000 <= add <= 0x7fff or interval <= 0:
        return None
    t, iv = base, interval
    lo, hi, min_iv = w.lo, w.hi, w.min_iv
    for j in range(pos, pos + count):
        t += iv
        if not lo[j] <= t <= hi[j] or iv < min_iv[j]:
            return None
        iv += add
    return (interval, count, add)

def compress(ticks, max_err):
    """Fit step times (in clock ticks, from the move's start) with
    (interval, count, add) segments, each step within max_err ticks."""
    w = _Windows(list(ticks), max_err)
    segs = []
    pos, base, total = 0, 0, len(ticks)
    while pos < total:
        limit = min(MAX_COUNT, total - pos)
        best = _fit(w, pos, base, 1)
        if best is None:
            raise ValueError("step %d cannot be timed" % (pos,))
        lo, hi, count = 1, None, 2
        while count <= limit:
            seg = _fit(w, pos, base, count)
            if seg is None:
                hi = count
                break
            lo, best = count, seg
            count *= 2
        if hi is None:
            hi = limit + 1
        while hi - lo > 1:
            mid = (lo + hi) // 2
            seg = _fit(w, pos, base, mid)
            if seg is None:
                hi = mid
            else:
                lo, best = mid, seg
        interval, count, add = best
        segs.append(best)
        base += count * interval + add * count * (count - 1) // 2
        pos += count
    return segs

def plan_segments(distance, step_dist, velocity, accel, clock_freq,
                  max_err):
    """The firmware profile for a retract: (steps, segments)."""
    steps = int(round(distance / step_dist))
    if steps < 1:
        raise ValueError("distance is less than one step")
    ticks = [t * clock_freq
             for t in step_times(steps, step_dist, velocity, accel)]
    return steps, compress(ticks, max_err * clock_freq)


######################################################################
# Printer object
######################################################################

class UnlockRetract:
    def __init__(self, config):
        self.printer = printer = config.get_printer()
        self.reactor = printer.get_reactor()
        self.name = config.get_name()
        self.stepper_name = config.get('stepper', 'extruder')
        self.distance = config.getfloat('distance', 16., above=0.)
        self.velocity = config.getfloat('velocity', 100., above=0.,
                                        maxval=200.)
        self.accel = config.getfloat('accel', 1000., above=0.,
                                     maxval=10000.)
        self.sample_time = config.getfloat('sample_time', .001,
                                           above=0., maxval=.01)
        self.start_delay = config.getfloat('start_delay', .001,
                                           minval=.0005, maxval=.1)
        self.arm_delay = config.getfloat('arm_delay', 0., minval=0.)
        self.driver_name = config.get('driver', None)
        self.max_error = config.getfloat('max_error', .000025,
                                         above=0., maxval=.001)
        # Bounded like COLD_RETRACT, which is the fallback for this move
        if not config.has_section('cold_retract'):
            raise config.error("[%s] needs [cold_retract], its fallback"
                               % (self.name,))
        cold = config.getsection('cold_retract')
        max_distance = cold.getfloat('max_distance', 16., above=0.)
        if self.distance > max_distance:
            raise config.error("[%s] distance %.3f is beyond [cold_retract]"
                               " max_distance %.3f" % (
                                   self.name, self.distance, max_distance))
        # The unlock button: the same pin as its gcode_button
        ppins = printer.lookup_object('pins')
        pin_desc = config.get('button_pin')
        ppins.allow_multi_use_pin(pin_desc.strip().lstrip('!^~'))
        self.button = ppins.lookup_pin(pin_desc, can_invert=True,
                                       can_pullup=True)
        self.debounce_time = self._button_debounce(config, pin_desc)
        self.mcu = self.button['chip']
        self.stepper = self.mcu_enable = self.tmc = None
        self.driver_checked_at = None
        self.driver_error = None
        self.driver_fault = None
        # Runtime state
        self.oid = None
        self.arm_cmd = self.query_cmd = None
        self.steps = 0
        self.segments = []
        self.clock_freq = 1.
        self.fw_armed = False
        self.connected_at = None
        self.consumed_seq = 0
        self.last = None
        self.outcomes = {}
        self.press_moved = False
        self.arm_timer = None
        printer.register_event_handler("klippy:mcu_identify",
                                       self._handle_identify)
        printer.register_event_handler("klippy:connect", self._handle_connect)
        printer.register_event_handler("klippy:shutdown",
                                       self._handle_shutdown)
        gcode = printer.lookup_object('gcode')
        self.gcode = gcode
        gcode.register_command('UNLOCK_RETRACT', self.cmd_UNLOCK_RETRACT,
                               desc=self.cmd_UNLOCK_RETRACT_help)

    def _button_debounce(self, config, pin_desc):
        # The firmware must not be more eager than the press macro's own
        # gcode_button: a glitch it retracted for, but klippy debounced
        # away, would leave the heater on, the stepper enabled and the
        # guard offset latched.  So the gcode_button on this pin sets it.
        want = ' '.join(pin_desc.split())
        for sect in config.get_prefix_sections('gcode_button '):
            pin = sect.get('pin', None, note_valid=False)
            if pin is not None and ' '.join(pin.split()) == want:
                return sect.getfloat('debounce_delay', 0., minval=0.,
                                     note_valid=False)
        return config.getfloat('debounce_time', .015, minval=0.,
                               maxval=.1)
    def _debounce_samples(self):
        # Pressed on that many consecutive samples: pressed for at least
        # debounce_time, as gcode_button's debounce requires
        return max(2, min(255, int(math.ceil(
            self.debounce_time / self.sample_time - 1e-9)) + 1))
    def _plan(self, freq):
        steps, segs = plan_segments(self.distance,
                                    self.stepper.get_step_dist(),
                                    self.velocity, self.accel, freq,
                                    self.max_error)
        if len(segs) > MAX_SEGMENTS:
            raise self.printer.config_error(
                "[%s] the profile needs %d segments (max %d); raise"
                " max_error or lower accel" % (self.name, len(segs),
                                                MAX_SEGMENTS))
        self.steps, self.segments, self.clock_freq = steps, segs, freq
    def _handle_identify(self):
        # The extruder loads after the extras, so it is looked up now.  The
        # config callback is registered now too, so it runs after the
        # stepper's and the enable pin's: config_unlock_retract refers to
        # both oids.
        force_move = self.printer.lookup_object('force_move')
        self.stepper = force_move.lookup_stepper(self.stepper_name)
        if self.stepper.get_mcu() is not self.mcu:
            raise self.printer.config_error(
                "[%s] button_pin must be on the stepper's MCU" % (self.name,))
        enable = self.printer.lookup_object('stepper_enable').lookup_enable(
            self.stepper_name).enable
        self.mcu_enable = enable.mcu_enable
        if (self.mcu_enable is not None
                and self.mcu_enable.get_mcu() is not self.mcu):
            raise self.printer.config_error(
                "[%s] the stepper's enable pin must be on the stepper's MCU"
                % (self.name,))
        self.tmc = self._lookup_driver()
        # Plan the profile now, not in _build_config: 104864 steps take
        # about a second on a CM4, and inside the config callbacks that
        # pushed buttons_query's clock (get_query_slot, handed out by an
        # earlier callback) into the past: "Timer too close" on connect.
        # The toolhead may not be identified yet: assume the rp2040's
        # 12 MHz and replan in _build_config if it differs.
        try:
            freq = float(self.mcu.seconds_to_clock(1.))
        except Exception:
            freq = 0.
        self._plan(freq or RP2040_CLOCK_FREQ)
        self.mcu.register_config_callback(self._build_config)
        if getattr(self.mcu, "is_non_critical", False):
            self.printer.register_event_handler(
                self.mcu.get_non_critical_reconnect_event_name(),
                self._handle_reconnect)
            self.printer.register_event_handler(
                self.mcu.get_non_critical_disconnect_event_name(),
                self._handle_disconnect)

    # MCU configuration (runs again on every toolhead reconnect)
    def _build_config(self):
        self.oid = None
        self.arm_cmd = self.query_cmd = None
        self.fw_armed = False
        self.consumed_seq = 0
        self.last = None
        self.outcomes = {}
        if self.mcu.try_lookup_command(CONFIG_FMT) is None:
            logging.warning("%s: the %s firmware has no unlock_retract;"
                            " the press uses COLD_RETRACT", self.name,
                            self.mcu.get_name())
            return
        freq = float(self.mcu.seconds_to_clock(1.))
        if freq != self.clock_freq or not self.segments:
            # Normally planned at identify: slow here (it delays the rest
            # of the config past query slots already handed out)
            logging.warning("%s: planning the profile during config"
                            " (%.0f Hz)", self.name, freq)
            self._plan(freq)
        segs = self.segments
        # Retract is the negative direction: set_next_step_dir sends
        # sdir ^ invert_dir with sdir 0 for negative steps
        invert_dir = self.stepper.get_dir_inverted()[0]
        if self.mcu_enable is not None:
            enable_oid = self.mcu_enable.get_oid()
            enable_value = int(not self.mcu_enable.get_invert())
        else:
            enable_oid = enable_value = 0
        sample_ticks = self.mcu.seconds_to_clock(self.sample_time)
        debounce = self._debounce_samples()
        self.oid = oid = self.mcu.create_oid()
        self.mcu.add_config_cmd(
            "config_unlock_retract oid=%d stepper_oid=%d button_pin=%s"
            " pull_up=%d invert=%d dir=%d has_enable=%d enable_oid=%d"
            " enable_value=%d sample_ticks=%d debounce_count=%d"
            " start_delay_ticks=%d segment_count=%d" % (
                oid, self.stepper.get_oid(), self.button['pin'],
                self.button['pullup'], self.button['invert'],
                int(bool(invert_dir)), int(self.mcu_enable is not None),
                enable_oid, enable_value, sample_ticks, debounce,
                self.mcu.seconds_to_clock(self.start_delay), len(segs)))
        # Config commands, not init ones: the config CRC then covers the
        # profile, and a reconnect to an MCU that kept its config (CRC
        # match, no reset) does not send them again
        for i, (interval, count, add) in enumerate(segs):
            self.mcu.add_config_cmd(
                "unlock_retract_set_segment oid=%d index=%d interval=%d"
                " count=%d add=%d" % (oid, i, interval, count, add))
        # That reconnect gets this instead: disarmed, press count 0,
        # matching the host's reset of its own state
        self.mcu.add_config_cmd("unlock_retract_reset oid=%d" % (oid,),
                                on_restart=True)
        cq = self.mcu.alloc_command_queue()
        self.arm_cmd = self.mcu.lookup_command(
            "unlock_retract_arm oid=%c enable=%c", cq=cq)
        self.query_cmd = self.mcu.lookup_query_command(
            QUERY_FMT, STATE_FMT, oid=oid, cq=cq)
        self.mcu.register_response(self._handle_event,
                                   "unlock_retract_event", oid)
        logging.info("%s: %d steps in %d segments, %.0f mm/s, %.0f mm/s^2",
                     self.name, self.steps, len(segs), self.velocity,
                     self.accel)

    # Connection lifecycle
    def _handle_connect(self):
        if self.arm_timer is None:
            self.arm_timer = self.reactor.register_timer(
                self._arm_check, self.reactor.NOW)
        if not getattr(self.mcu, "non_critical_disconnected", False):
            self.connected_at = self.reactor.monotonic()
    def _handle_reconnect(self):
        # The MCU was reset: the firmware starts disarmed with seq 0
        self.fw_armed = False
        self.driver_checked_at = None
        self.consumed_seq = 0
        self.last = None
        self.outcomes = {}
        self.connected_at = self.reactor.monotonic()
    def _handle_disconnect(self):
        self.fw_armed = False
        self.connected_at = None
        self.consumed_seq = 0
        self.last = None
        self.outcomes = {}
    def _handle_shutdown(self):
        self.fw_armed = False

    def _can_send(self):
        return (self.oid is not None and self.arm_cmd is not None
                and not self.printer.is_shutdown()
                and not getattr(self.mcu, "non_critical_disconnected",
                                False))
    def _is_printing(self, eventtime):
        print_stats = self.printer.lookup_object('print_stats', None)
        if print_stats is None:
            return False
        return print_stats.get_status(eventtime).get('state') == 'printing'
    def _want_armed(self, eventtime):
        if not self._can_send() or self.connected_at is None:
            return False
        if eventtime < self.connected_at + self.arm_delay:
            return False
        if self.last is not None and self.last['status'] == STATUS_RUNNING:
            return False
        return not self._is_printing(eventtime)
    def _arm_check(self, eventtime):
        want = self._want_armed(eventtime)
        if want and self._can_send():
            # Before every arm, and now and then while armed
            due = (not self.fw_armed or self.driver_checked_at is None
                   or eventtime >= self.driver_checked_at
                   + DRIVER_RECHECK_TIME)
            if due and not self._driver_ready(eventtime):
                if self.fw_armed:
                    self.arm_cmd.send([self.oid, 0])
                    self.fw_armed = False
                return eventtime + DRIVER_RETRY_TIME
        if want != self.fw_armed and self._can_send():
            self.arm_cmd.send([self.oid, int(want)])
            self.fw_armed = want
        return eventtime + ARM_CHECK_TIME

    # The extruder's TMC driver
    def _lookup_driver(self):
        if self.driver_name is not None:
            tmc = self.printer.lookup_object(self.driver_name, None)
            if tmc is None or not hasattr(tmc, 'ensure_initialized'):
                raise self.printer.config_error(
                    "[%s] driver '%s' is not a TMC driver that supports"
                    " ensure_initialized" % (self.name, self.driver_name))
            return tmc
        for name, obj in self.printer.lookup_objects():
            parts = name.split()
            if (len(parts) == 2 and parts[0].startswith('tmc')
                    and parts[1] == self.stepper_name
                    and hasattr(obj, 'ensure_initialized')):
                return obj
        logging.warning("%s: no TMC driver found for %s; arming without a"
                        " driver check", self.name, self.stepper_name)
        return None
    def _driver_ready(self, eventtime):
        if self.tmc is None:
            return True
        try:
            lost = self.tmc.ensure_initialized()
        except self.printer.command_error as e:
            if str(e) != self.driver_error:
                logging.warning("%s: extruder driver not ready, staying"
                                " disarmed: %s", self.name, e)
            self.driver_error = str(e)
            self.driver_checked_at = None
            return False
        self.driver_error = None
        self.driver_checked_at = eventtime
        if lost is not None:
            self.driver_fault = lost
            last = self.last
            if last is not None and last['status'] == STATUS_DONE:
                # Steps counted, motor still: never silent
                logging.error("%s: press %d counted %d steps, but the"
                              " extruder driver had lost its configuration"
                              " (%s); the motor may not have moved",
                              self.name, last['seq'], last['steps'], lost)
        return True

    # Firmware state, from unlock_retract_event and unlock_retract_query
    def _handle_event(self, params):
        # The serial thread: hand it to the reactor
        state = {k: params[k] for k in ('seq', 'status', 'steps', 'clock')}
        self.reactor.register_async_callback(
            lambda e, s=state: self._note_state(s, e))
    def _note_state(self, state, eventtime, armed=None):
        if self.oid is None:
            return
        prev = self.last
        self.last = state
        self.outcomes[state['seq']] = state
        if armed is not None:
            self.fw_armed = bool(armed)
        elif state['status'] in (STATUS_RUNNING, STATUS_BUSY):
            # The firmware disarms itself on every press it acts on
            self.fw_armed = False
        if prev is not None and prev['seq'] == state['seq'] \
                and prev['status'] == state['status']:
            return
        logging.info("%s: press %d %s, %d of %d steps", self.name,
                     state['seq'], STATUS_NAMES.get(state['status'], '?'),
                     state['steps'], self.steps)
        if state['seq'] != self.consumed_seq and self._is_printing(eventtime):
            # No press macro runs for this press (it refuses while
            # printing), so none will consume it
            self.consumed_seq = state['seq']
    def _query(self):
        if not self._can_send():
            return None
        try:
            params = self.query_cmd.send([self.oid])
        except Exception:
            logging.exception("%s: query failed", self.name)
            return None
        state = {k: params[k] for k in ('seq', 'status', 'steps', 'clock')}
        self._note_state(state, self.reactor.monotonic(),
                         armed=params['armed'])
        return state

    def _wait_press(self):
        # The firmware's state for this press: a seq not yet consumed
        deadline = self.reactor.monotonic() + PRESS_WAIT
        while 1:
            state = self._query()
            if state is None:
                return None
            if state['seq'] != self.consumed_seq:
                return state
            now = self.reactor.monotonic()
            if now >= deadline:
                return None
            self.reactor.pause(now + QUERY_TIME)
    def _wait_end(self, state):
        move_time = self._move_time()
        deadline = self.reactor.monotonic() + move_time + END_MARGIN
        while state is not None and state['status'] == STATUS_RUNNING:
            now = self.reactor.monotonic()
            if now >= deadline:
                break
            self.reactor.pause(now + QUERY_TIME)
            new = self._query()
            if new is None or new['seq'] != state['seq']:
                return new
            state = new
        return state
    def _move_time(self):
        ticks = 0
        for interval, count, add in self.segments:
            ticks += count * interval + add * count * (count - 1) // 2
        return ticks / self.clock_freq + self.start_delay

    def _fallback(self, gcmd, distance, why):
        gcmd.respond_info("Unlock retract: %s; host retract (COLD_RETRACT"
                          " DISTANCE=%.2f)" % (why, distance))
        self.gcode.run_script_from_command(
            "COLD_RETRACT DISTANCE=%.3f" % (distance,))

    cmd_UNLOCK_RETRACT_help = ("The unlock press's retract: the toolhead's"
                               " own if it ran, else COLD_RETRACT")
    def cmd_UNLOCK_RETRACT(self, gcmd):
        # FALLBACK=0: only account for a toolhead retract (the press macro
        # while its own arm is still off), never a host one
        fallback = gcmd.get_int('FALLBACK', 1, minval=0, maxval=1)
        # Whether the toolhead itself moved for this press: the press macro
        # reads it (press_moved) to clear the guard offset whatever arm
        # state it saw
        self.press_moved = False
        if self.oid is None:
            if fallback:
                self._fallback(gcmd, self.distance,
                               "toolhead firmware retract not configured")
            return
        if getattr(self.mcu, "non_critical_disconnected", False):
            gcmd.respond_info("Unlock retract: toolhead disconnected")
            return
        state = self._wait_press()
        if state is None:
            if fallback:
                self._fallback(gcmd, self.distance,
                               "the toolhead did not retract")
            return
        # Press macros run in press order, but may run late: this press
        # is the oldest one not yet consumed, not always the latest
        first = self.consumed_seq
        pending = (state['seq'] - first) & 0xff
        self.consumed_seq = seq = (first + 1) & 0xff
        if pending > 1:
            seqs = [(first + k) & 0xff for k in range(1, pending + 1)]
            if any(self._moved(self.outcomes.get(q)) for q in seqs):
                self.press_moved = True
                # Never a host retract on top of one the toolhead made;
                # but the latest may still be moving: let it finish
                # before the macro disables the stepper
                if state['status'] == STATUS_RUNNING:
                    self._wait_end(state)
                gcmd.respond_info("Unlock retract: the toolhead already"
                                  " retracted for a later press")
                return
            state = self.outcomes.get(seq, state)
        self.press_moved = self._moved(state)
        if state['status'] == STATUS_RUNNING:
            state = self._wait_end(state)
        if state is None:
            # Gone mid-move (the umbilical came off): nothing left to do
            gcmd.respond_info("Unlock retract: toolhead lost during the"
                              " retract")
            return
        status = state['status']
        done = state['steps'] * self.stepper.get_step_dist()
        if status == STATUS_DONE:
            gcmd.respond_info("Unlock retract: done by the toolhead"
                              " (%.2f mm)" % (done,))
            # The driver was checked at the arm; check it again so a
            # reset since then (steps counted, motor still) is never silent
            self.driver_fault = None
            self._driver_ready(self.reactor.monotonic())
            if self.driver_fault is not None:
                gcmd.respond_info(
                    "Unlock retract: WARNING the extruder driver had lost"
                    " its configuration (%s): the motor may not have moved"
                    % (self.driver_fault,))
        elif status == STATUS_ABORTED:
            rest = self.distance - done
            if rest > .05 and fallback:
                self._fallback(gcmd, rest, "toolhead retract cut short at"
                               " %.2f mm" % (done,))
        elif status == STATUS_BUSY:
            if fallback:
                self._fallback(gcmd, self.distance, "extruder was busy")
        else:
            # Still running past its time: never retract on top of it
            raise gcmd.error("Unlock retract: toolhead retract did not"
                             " finish (status %s)" % (
                                 STATUS_NAMES.get(status, status),))

    def _moved(self, state):
        if state is None:
            return True   # unknown: assume it moved, never retract twice
        return (state['status'] in (STATUS_RUNNING, STATUS_DONE)
                or state['steps'] > 0)

    def get_status(self, eventtime):
        last = self.last or {}
        return {
            'configured': self.oid is not None,
            'armed': self.fw_armed,
            'last_status': STATUS_NAMES.get(last.get('status'), 'none'),
            'last_steps': last.get('steps', 0),
            'press_moved': self.press_moved,
            'driver_error': self.driver_error,
            'driver_fault': self.driver_fault,
        }


def load_config(config):
    return UnlockRetract(config)
