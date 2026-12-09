    # Tracking of PWM controlled heaters and their temperature control
# -*- coding: utf-8 -*-
#
# Copyright (C) 2016-2025  Kevin O'Connor <kevin@koconnor.net>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math
import os, logging, threading

from .control_mpc import (
    ControlMPC,
    FILAMENT_TEMP_SRC_AMBIENT,
    FILAMENT_TEMP_SRC_FIXED,
    FILAMENT_TEMP_SRC_SENSOR,
)

######################################################################
# Heater
######################################################################

KELVIN_TO_CELSIUS = -273.15
MAX_HEAT_TIME = 3.0
AMBIENT_TEMP = 25.
PID_PARAM_BASE = 255.
MAX_MAINTHREAD_TIME = 5.0
QUELL_STALE_TIME = 7.0
# MUON: the least time from a pwm update still queued to a hold's "off".
# The host's serial queue holds a pwm command back until the mcu has reached
# the previous one's clock (minclock), so an "off" at that same clock leaves
# only when it is due and arrives late: "Timer too close" on the toolhead.
# A tap hold on sloe did this on 2026-11-12, when the tap began within 0.1 s
# of a PID update (the shutdown dump shows it). The gap gives the "off" the
# usual 0.1 s to arrive.
# set_pwm does not need it: its updates are a report interval apart.
PWM_QUEUE_GAP = 0.100

class Heater:
    def __init__(self, config, sensor):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.name = config.get_name()
        self.short_name = short_name = self.name.split()[-1]
        # Setup sensor
        self.sensor = sensor
        self.min_temp = config.getfloat('min_temp', minval=KELVIN_TO_CELSIUS)
        self.max_temp = config.getfloat('max_temp', above=self.min_temp)
        self.sensor.setup_minmax(self.min_temp, self.max_temp)
        self.sensor.setup_callback(self.temperature_callback)
        self.pwm_delay = self.sensor.get_report_time_delta()
        # Setup temperature checks
        self.min_extrude_temp = config.getfloat(
            'min_extrude_temp', 170.,
            minval=self.min_temp, maxval=self.max_temp)
        is_fileoutput = (self.printer.get_start_args().get('debugoutput')
                         is not None)
        self.can_extrude = self.min_extrude_temp <= 0. or is_fileoutput
        self.max_power = config.getfloat('max_power', 1., above=0., maxval=1.)
        self.smooth_time = config.getfloat('smooth_time', 1., above=0.)
        self.inv_smooth_time = 1. / self.smooth_time
        self.verify_mainthread_time = -999.
        self.lock = threading.Lock()
        self.last_temp = self.smoothed_temp = self.target_temp = 0.
        self.last_temp_time = 0.
        # pwm caching
        self.next_pwm_time = 0.
        self.last_pwm_value = 0.
        self.last_pwm_time = 0.
        # Named holds that force the heater off (see hold_pwm)
        self.pwm_holds = {}
        # Host time the last hold was released, for verify_heater, which
        # samples once a second and so would miss most short holds.
        self.last_hold_release = None
        # Setup control algorithm sub-class
        # algos = {'watermark': ControlBangBang, 'pid': ControlPID}
        # algo = config.getchoice('control', algos)
        # self.control = algo(self, config)
        # Setup control algorithm sub-class (add MPC)
        # Setup output heater pin
        heater_pin = config.get('heater_pin')
        ppins = self.printer.lookup_object('pins')
        self.mcu_pwm = ppins.setup_pin('pwm', heater_pin)
        pwm_cycle_time = config.getfloat('pwm_cycle_time', 0.100, above=0.,
                                         maxval=self.pwm_delay)
        # MUON: a hardware PWM pin keeps its duty (at most max_power) if the
        # mcu's core stops, where a software PWM pin freezes at 0% or 100%
        hardware_pwm = config.getboolean('hardware_pwm', False)
        self.mcu_pwm.setup_cycle_time(pwm_cycle_time, hardware_pwm)
        self.mcu_pwm.setup_max_duration(MAX_HEAT_TIME)

        ctrl = config.get('control')
        if ctrl == 'mpc':
            # Build the MPC “profile” exactly as in the PR
            profile = {
                "name": config.get_name(),
                "control": "mpc",
                "block_heat_capacity":   config.getfloat('block_heat_capacity', above=0.0, default=None),
                "ambient_transfer":      config.getfloat('ambient_transfer', minval=0.0, default=None),
                "target_reach_time":     config.getfloat('target_reach_time', above=0.0, default=2.0),
                "smoothing":            config.getfloat('smoothing', above=0.0, maxval=1.0, default=0.83),
                "heater_power":         config.getfloat('heater_power', above=0.0),
                "sensor_responsiveness": config.getfloat('sensor_responsiveness', above=0.0, default=None),
                "min_ambient_change":   config.getfloat('min_ambient_change', above=0.0, default=1.0),
                "steady_state_rate":    config.getfloat('steady_state_rate', above=0.0, default=0.5),
                "filament_diameter":    config.getfloat('filament_diameter', above=0.0, default=1.75),
                "filament_density":     config.getfloat('filament_density', above=0.0, default=1.2),
                "filament_heat_capacity": config.getfloat('filament_heat_capacity', above=0.0, default=0.0),
                "maximum_retract":      config.getfloat('maximum_retract', above=0.0, default=2.0),
            }
            # filament_temperature_source → tuple
            raw = config.get('filament_temperature_source', 'ambient').lower().strip()
            if raw == 'sensor':
                profile['filament_temp_src'] = (FILAMENT_TEMP_SRC_SENSOR,)
            elif raw == 'ambient':
                profile['filament_temp_src'] = (FILAMENT_TEMP_SRC_AMBIENT,)
            else:
                try:
                    val = float(raw)
                except ValueError:
                    raise config.error(f"Invalid filament_temperature_source '{raw}'")
                profile['filament_temp_src'] = (FILAMENT_TEMP_SRC_FIXED, val)
            # ambient_temp_sensor → object or None
            amb_name = config.get('ambient_temp_sensor', None)
            if amb_name:
                amb = self.printer.load_object(config, amb_name, None)
                if amb is None:
                    amb = self.printer.lookup_object(amb_name, None)
                if amb is None:
                    raise config.error(f"Unknown ambient_temp_sensor '{amb_name}'")
                profile['ambient_temp_sensor'] = amb
            else:
                profile['ambient_temp_sensor'] = None
            # cooling_fan → fan.set_speed or None
            fan_name = config.get('cooling_fan', None)
            if fan_name:
                fan_obj = self.printer.load_object(config, fan_name, None)
                if fan_obj is None:
                    fan_obj = self.printer.lookup_object(fan_name, None)
                if not hasattr(fan_obj, 'fan') or not hasattr(fan_obj.fan, 'set_speed'):
                    raise config.error(f"Invalid cooling_fan '{fan_name}'")
                profile['cooling_fan'] = fan_obj.fan
                profile['fan_ambient_transfer'] = config.getfloatlist('fan_ambient_transfer', [])
            else:
                profile['cooling_fan'] = None
                profile['fan_ambient_transfer'] = []
            # Finally instantiate MPC
            self.control = ControlMPC(profile, self)
        else:
            # Legacy modes
            algos = {
                'watermark': ControlBangBang,
                'pid':       ControlPID,
            }
            algo = config.getchoice('control', algos)
            self.control = algo(self, config)

        # Load additional modules
        self.printer.load_object(config, "verify_heater %s" % (short_name,))
        self.printer.load_object(config, "pid_calibrate")
        gcode = self.printer.lookup_object("gcode")
        gcode.register_mux_command("SET_HEATER_TEMPERATURE", "HEATER",
                                   short_name, self.cmd_SET_HEATER_TEMPERATURE,
                                   desc=self.cmd_SET_HEATER_TEMPERATURE_help)
        self.printer.register_event_handler("klippy:shutdown",
                                            self._handle_shutdown)
    def set_pwm(self, read_time, value):
        if (self.target_temp <= 0. or read_time > self.verify_mainthread_time
                or self.pwm_holds):
            value = 0.
        if ((read_time < self.next_pwm_time or not self.last_pwm_value)
            and abs(value - self.last_pwm_value) < 0.05):
            # No significant change in value - can suppress update
            return
        pwm_time = max(read_time + self.pwm_delay, self.last_pwm_time)
        self.last_pwm_time = pwm_time
        self.next_pwm_time = (pwm_time + MAX_HEAT_TIME
                              - (3. * self.pwm_delay + 0.001))
        self.last_pwm_value = value
        self.mcu_pwm.set_pwm(pwm_time, value)
        #logging.debug("%s: pwm=%.3f@%.3f (from %.3f@%.3f [%.3f])",
        #              self.name, value, pwm_time,
        #              self.last_temp, self.last_temp_time, self.target_temp)
    def temperature_callback(self, read_time, temp):
        with self.lock:
            # ---- glitch guard: drop clearly bogus samples ----
            #  a) non-finite or wildly out of bounds
            if (not math.isfinite(temp)
                    or temp < self.min_temp - 50.0
                    or temp > self.max_temp + 200.0):
                logging.debug("%s: drop out-of-range sample %.1f°C", self.name, temp)
                return
            #  b) single-sample jump that can’t be physical
            if self.last_temp_time and abs(temp - self.last_temp) > 200.0:
                logging.debug("%s: drop temp jump %.1f→%.1f°C",
                            self.name, self.last_temp, temp)
                return
            time_diff = read_time - self.last_temp_time
            self.last_temp = temp
            self.last_temp_time = read_time
            self.control.temperature_update(read_time, temp, self.target_temp)
            temp_diff = temp - self.smoothed_temp
            adj_time = min(time_diff * self.inv_smooth_time, 1.)
            self.smoothed_temp += temp_diff * adj_time
            self.can_extrude = (self.smoothed_temp >= self.min_extrude_temp)
        #logging.debug("temp: %.3f %f = %f", read_time, temp)
    def _handle_shutdown(self):
        self.verify_mainthread_time = -999.
    # MUON: a hold forces the heater off from print_time until it is
    # released, without changing target_temp, so control resumes where it
    # was. A sensor uses it to keep heater switching out of a measurement,
    # or (with refuse_msg) to refuse heating while it cannot be trusted.
    # print_time=None only records the hold: for a heater whose mcu is
    # gone and so has already turned the pin off itself.
    def hold_pwm(self, name, print_time=None, refuse_msg=None):
        with self.lock:
            self.pwm_holds[name] = refuse_msg
            if print_time is None:
                self.last_pwm_value = 0.
                return
            if not self.last_pwm_value:
                return
            pwm_time = max(print_time, self.last_pwm_time + PWM_QUEUE_GAP)
            if pwm_time > print_time:
                logging.info("%s: hold '%s' off moved %.0f ms to go after"
                             " a queued update", self.name, name,
                             (pwm_time - print_time) * 1000.)
            self.last_pwm_time = pwm_time
            self.last_pwm_value = 0.
            self.next_pwm_time = 0.
            self.mcu_pwm.set_pwm(pwm_time, 0.)
    def release_pwm(self, name):
        with self.lock:
            if name in self.pwm_holds:
                del self.pwm_holds[name]
                self.last_hold_release = self.printer.get_reactor().monotonic()
    def get_last_hold_release(self):
        return self.last_hold_release
    def get_pwm_holds(self):
        return dict(self.pwm_holds)
    # External commands
    def get_name(self):
        return self.name
    def get_pwm_delay(self):
        return self.pwm_delay
    def get_max_power(self):
        return self.max_power
    def get_smooth_time(self):
        return self.smooth_time
    def set_temp(self, degrees):
        if degrees and (degrees < self.min_temp or degrees > self.max_temp):
            raise self.printer.command_error(
                "Requested temperature (%.1f) out of range (%.1f:%.1f)"
                % (degrees, self.min_temp, self.max_temp))
        if degrees:
            for refuse_msg in self.pwm_holds.values():
                if refuse_msg:
                    raise self.printer.command_error(refuse_msg)
        with self.lock:
            if degrees != 0.0 and hasattr(self.control, "check_valid"):
                self.control.check_valid()
            self.target_temp = degrees
            # self.target_temp = degrees
    def get_temp(self, eventtime):
        est_print_time = self.mcu_pwm.get_mcu().estimated_print_time(eventtime)
        quell_time = est_print_time - QUELL_STALE_TIME
        with self.lock:
            if self.last_temp_time < quell_time:
                return 0., self.target_temp
            return self.smoothed_temp, self.target_temp
    def check_busy(self, eventtime):
        with self.lock:
            return self.control.check_busy(
                eventtime, self.smoothed_temp, self.target_temp)
    def set_control(self, control):
        with self.lock:
            old_control = self.control
            self.control = control
            self.target_temp = 0.
        return old_control
    def alter_target(self, target_temp):
        if target_temp:
            target_temp = max(self.min_temp, min(self.max_temp, target_temp))
        self.target_temp = target_temp
    def stats(self, eventtime):
        est_print_time = self.mcu_pwm.get_mcu().estimated_print_time(eventtime)
        if not self.printer.is_shutdown():
            self.verify_mainthread_time = est_print_time + MAX_MAINTHREAD_TIME
        with self.lock:
            target_temp = self.target_temp
            last_temp = self.last_temp
            last_pwm_value = self.last_pwm_value
        is_active = target_temp or last_temp > 50.
        return is_active, '%s: target=%.0f temp=%.1f pwm=%.3f' % (
            self.short_name, target_temp, last_temp, last_pwm_value)
    def is_adc_faulty(self):
        return (self.last_temp > self.max_temp or
            self.last_temp < self.min_temp)
    def get_status(self, eventtime):
        control_stats = None
        with self.lock:
            target_temp    = self.target_temp
            smoothed_temp  = self.smoothed_temp
            last_pwm_value = self.last_pwm_value
        # If our controller exposes extra state, grab it
        if hasattr(self.control, 'get_status'):
            control_stats = self.control.get_status(eventtime)
        ret = {
            'temperature' : round(smoothed_temp, 2),
            'target'      : target_temp,
            'power'       : last_pwm_value,
            'pid_profile' : getattr(self.control, 'get_profile', lambda: {'name': ''})()['name'],
        }
        if control_stats is not None:
            ret['control_stats'] = control_stats
        return ret
    cmd_SET_HEATER_TEMPERATURE_help = "Sets a heater temperature"
    def cmd_SET_HEATER_TEMPERATURE(self, gcmd):
        temp = gcmd.get_float('TARGET', 0.)
        pheaters = self.printer.lookup_object('heaters')
        pheaters.set_temperature(self, temp)


######################################################################
# Bang-bang control algo
######################################################################

class ControlBangBang:
    def __init__(self, heater, config):
        self.heater = heater
        self.heater_max_power = heater.get_max_power()
        self.max_delta = config.getfloat('max_delta', 2.0, above=0.)
        self.heating = False
    def temperature_update(self, read_time, temp, target_temp):
        if self.heating and temp >= target_temp+self.max_delta:
            self.heating = False
        elif not self.heating and temp <= target_temp-self.max_delta:
            self.heating = True
        if self.heating:
            self.heater.set_pwm(read_time, self.heater_max_power)
        else:
            self.heater.set_pwm(read_time, 0.)
    def check_busy(self, eventtime, smoothed_temp, target_temp):
        return smoothed_temp < target_temp-self.max_delta


######################################################################
# Proportional Integral Derivative (PID) control algo
######################################################################

PID_SETTLE_DELTA = 1.
PID_SETTLE_SLOPE = .1

class ControlPID:
    def __init__(self, heater, config):
        self.heater = heater
        self.heater_max_power = heater.get_max_power()
        self.Kp = config.getfloat('pid_Kp') / PID_PARAM_BASE
        self.Ki = config.getfloat('pid_Ki') / PID_PARAM_BASE
        self.Kd = config.getfloat('pid_Kd') / PID_PARAM_BASE
        self.min_deriv_time = heater.get_smooth_time()
        self.temp_integ_max = 0.
        if self.Ki:
            self.temp_integ_max = self.heater_max_power / self.Ki
        self.prev_temp = AMBIENT_TEMP
        self.prev_temp_time = 0.
        self.prev_temp_deriv = 0.
        self.prev_temp_integ = 0.
    def temperature_update(self, read_time, temp, target_temp):
        time_diff = read_time - self.prev_temp_time
        # Calculate change of temperature
        temp_diff = temp - self.prev_temp
        if time_diff >= self.min_deriv_time:
            temp_deriv = temp_diff / time_diff
        else:
            temp_deriv = (self.prev_temp_deriv * (self.min_deriv_time-time_diff)
                          + temp_diff) / self.min_deriv_time
        # Calculate accumulated temperature "error"
        temp_err = target_temp - temp
        temp_integ = self.prev_temp_integ + temp_err * time_diff
        temp_integ = max(0., min(self.temp_integ_max, temp_integ))
        # Calculate output
        co = self.Kp*temp_err + self.Ki*temp_integ - self.Kd*temp_deriv
        #logging.debug("pid: %f@%.3f -> diff=%f deriv=%f err=%f integ=%f co=%d",
        #    temp, read_time, temp_diff, temp_deriv, temp_err, temp_integ, co)
        bounded_co = max(0., min(self.heater_max_power, co))
        self.heater.set_pwm(read_time, bounded_co)
        # Store state for next measurement
        self.prev_temp = temp
        self.prev_temp_time = read_time
        self.prev_temp_deriv = temp_deriv
        if co == bounded_co:
            self.prev_temp_integ = temp_integ
    def check_busy(self, eventtime, smoothed_temp, target_temp):
        temp_diff = target_temp - smoothed_temp
        return (abs(temp_diff) > PID_SETTLE_DELTA
                or abs(self.prev_temp_deriv) > PID_SETTLE_SLOPE)


######################################################################
# Sensor and heater lookup
######################################################################

class PrinterHeaters:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.sensor_factories = {}
        self.heaters = {}
        self.gcode_id_to_sensor = {}
        self.available_heaters = []
        self.available_sensors = []
        self.available_monitors = []
        self.has_started = self.have_load_sensors = False
        self.printer.register_event_handler("klippy:ready", self._handle_ready)
        self.printer.register_event_handler("gcode:request_restart",
                                            self.turn_off_all_heaters)
        # Register commands
        gcode = self.printer.lookup_object('gcode')
        gcode.register_command("TURN_OFF_HEATERS", self.cmd_TURN_OFF_HEATERS,
                               desc=self.cmd_TURN_OFF_HEATERS_help)
        gcode.register_command("M105", self.cmd_M105, when_not_ready=True)
    def load_config(self, config):
        self.have_load_sensors = True
        # Load default temperature sensors
        pconfig = self.printer.lookup_object('configfile')
        dir_name = os.path.dirname(__file__)
        filename = os.path.join(dir_name, 'temperature_sensors.cfg')
        try:
            dconfig = pconfig.read_config(filename)
        except Exception:
            logging.exception("Unable to load temperature_sensors.cfg")
            raise config.error("Cannot load config '%s'" % (filename,))
        for c in dconfig.get_prefix_sections(''):
            self.printer.load_object(dconfig, c.get_name())
    def add_sensor_factory(self, sensor_type, sensor_factory):
        self.sensor_factories[sensor_type] = sensor_factory
    def setup_heater(self, config, gcode_id=None):
        heater_name = config.get_name().split()[-1]
        if heater_name in self.heaters:
            raise config.error("Heater %s already registered" % (heater_name,))
        # Setup sensor
        sensor = self.setup_sensor(config)
        # Create heater
        self.heaters[heater_name] = heater = Heater(config, sensor)
        self.register_sensor(config, heater, gcode_id)
        self.available_heaters.append(config.get_name())
        return heater
    def get_all_heaters(self):
        return self.available_heaters
    def lookup_heater(self, heater_name):
        if heater_name not in self.heaters:
            raise self.printer.config_error(
                "Unknown heater '%s'" % (heater_name,))
        return self.heaters[heater_name]
    def setup_sensor(self, config):
        if not self.have_load_sensors:
            self.load_config(config)
        sensor_type = config.get('sensor_type')
        if sensor_type not in self.sensor_factories:
            raise self.printer.config_error(
                "Unknown temperature sensor '%s'" % (sensor_type,))
        return self.sensor_factories[sensor_type](config)
    def register_sensor(self, config, psensor, gcode_id=None):
        sensor_name = config.get_name()
        self.available_sensors.append(sensor_name)
        gcode = self.printer.lookup_object('gcode')
        gcode.register_mux_command('TEMPERATURE_WAIT', "SENSOR", sensor_name,
                                   self.cmd_TEMPERATURE_WAIT,
                                   desc=self.cmd_TEMPERATURE_WAIT_help)
        if gcode_id is None:
            gcode_id = config.get('gcode_id', None)
            if gcode_id is None:
                return
        if gcode_id in self.gcode_id_to_sensor:
            raise self.printer.config_error(
                "G-Code sensor id %s already registered" % (gcode_id,))
        self.gcode_id_to_sensor[gcode_id] = psensor
    def register_monitor(self, config):
        self.available_monitors.append(config.get_name())
    def get_status(self, eventtime):
        return {'available_heaters': self.available_heaters,
                'available_sensors': self.available_sensors,
                'available_monitors': self.available_monitors}
    def turn_off_all_heaters(self, print_time=0.):
        for heater in self.heaters.values():
            heater.set_temp(0.)
    cmd_TURN_OFF_HEATERS_help = "Turn off all heaters"
    def cmd_TURN_OFF_HEATERS(self, gcmd):
        self.turn_off_all_heaters()
    # G-Code M105 temperature reporting
    def _handle_ready(self):
        self.has_started = True
    def _get_temp(self, eventtime):
        # Tn:XXX /YYY B:XXX /YYY
        out = []
        if self.has_started:
            for gcode_id, sensor in sorted(self.gcode_id_to_sensor.items()):
                cur, target = sensor.get_temp(eventtime)
                out.append("%s:%.1f /%.1f" % (gcode_id, cur, target))
        if not out:
            return "T:0"
        return " ".join(out)
    def cmd_M105(self, gcmd):
        # Get Extruder Temperature
        reactor = self.printer.get_reactor()
        msg = self._get_temp(reactor.monotonic())
        did_ack = gcmd.ack(msg)
        if not did_ack:
            gcmd.respond_raw(msg)
    def _wait_for_temperature(self, heater):
        # Helper to wait on heater.check_busy() and report M105 temperatures
        if self.printer.get_start_args().get('debugoutput') is not None:
            return
        toolhead = self.printer.lookup_object("toolhead")
        gcode = self.printer.lookup_object("gcode")
        reactor = self.printer.get_reactor()
        eventtime = reactor.monotonic()
        while not self.printer.is_shutdown() and heater.check_busy(eventtime):
            gcode.check_abort()
            print_time = toolhead.get_last_move_time()
            gcode.respond_raw(self._get_temp(eventtime))
            eventtime = reactor.pause(eventtime + 1.)
    def set_temperature(self, heater, temp, wait=False):
        toolhead = self.printer.lookup_object('toolhead')
        toolhead.register_lookahead_callback((lambda pt: None))
        heater.set_temp(temp)
        if wait and temp:
            self._wait_for_temperature(heater)
    cmd_TEMPERATURE_WAIT_help = "Wait for a temperature on a sensor"
    def cmd_TEMPERATURE_WAIT(self, gcmd):
        sensor_name = gcmd.get('SENSOR')
        min_temp = gcmd.get_float('MINIMUM', float('-inf'))
        max_temp = gcmd.get_float('MAXIMUM', float('inf'), above=min_temp)
        if min_temp == float('-inf') and max_temp == float('inf'):
            raise gcmd.error(
                "Error on 'TEMPERATURE_WAIT': missing MINIMUM or MAXIMUM.")
        if self.printer.get_start_args().get('debugoutput') is not None:
            return
        if sensor_name in self.heaters:
            sensor = self.heaters[sensor_name]
        else:
            sensor = self.printer.lookup_object(sensor_name)
        toolhead = self.printer.lookup_object("toolhead")
        gcode = self.printer.lookup_object("gcode")
        reactor = self.printer.get_reactor()
        eventtime = reactor.monotonic()
        while not self.printer.is_shutdown():
            temp, target = sensor.get_temp(eventtime)
            if temp >= min_temp and temp <= max_temp:
                return
            gcode.check_abort()
            print_time = toolhead.get_last_move_time()
            gcmd.respond_raw(self._get_temp(eventtime))
            eventtime = reactor.pause(eventtime + 1.)

def load_config(config):
    return PrinterHeaters(config)
