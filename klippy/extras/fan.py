# Printer cooling fan
#
# Copyright (C) 2016-2024  Kevin O'Connor <kevin@koconnor.net>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from . import pulse_counter, output_pin

# MUON (KAN-15203): how far ahead a reconnected mcu is sent its fan speed.
# MCU_pwm._build_config may have scheduled the start value .200 ahead, and a
# later command must come after that one.
RECONNECT_RESEND_TIME = 0.500

class Fan:
    def __init__(self, config, default_shutdown_speed=0.):
        self.printer = config.get_printer()
        self.last_fan_value = self.last_req_value = 0.
        self.wanted_value = 0.
        # Read config
        self.max_power = config.getfloat('max_power', 1., above=0., maxval=1.)
        self.kick_start_time = config.getfloat('kick_start_time', 0.1,
                                               minval=0.)
        self.off_below = config.getfloat('off_below', default=0.,
                                         minval=0., maxval=1.)
        cycle_time = config.getfloat('cycle_time', 0.010, above=0.)
        hardware_pwm = config.getboolean('hardware_pwm', False)
        shutdown_speed = config.getfloat(
            'shutdown_speed', default_shutdown_speed, minval=0., maxval=1.)
        # Setup pwm object
        ppins = self.printer.lookup_object('pins')
        self.mcu_fan = ppins.setup_pin('pwm', config.get('pin'))
        self.mcu_fan.setup_max_duration(0.)
        self.mcu_fan.setup_cycle_time(cycle_time, hardware_pwm)
        shutdown_power = max(0., min(self.max_power, shutdown_speed))
        self.mcu_fan.setup_start_value(0., shutdown_power)

        self.enable_pin = None
        enable_pin = config.get('enable_pin', None)
        if enable_pin is not None:
            self.enable_pin = ppins.setup_pin('digital_out', enable_pin)
            self.enable_pin.setup_max_duration(0.)

        # Create gcode request queue
        self.gcrq = output_pin.GCodeRequestQueue(config, self.mcu_fan.get_mcu(),
                                                 self._apply_speed)

        # Setup tachometer
        self.tachometer = FanTachometer(config)

        # Register callbacks
        self.printer.register_event_handler("gcode:request_restart",
                                            self._handle_request_restart)
        # MUON (KAN-15203): a non-critical mcu (the M1 toolhead) comes back
        # from a reconnect with this pwm at its start value, off
        mcu = self.mcu_fan.get_mcu()
        if hasattr(mcu, "get_non_critical_reconnect_event_name"):
            self.printer.register_event_handler(
                mcu.get_non_critical_reconnect_event_name(),
                self._handle_mcu_reconnect)

    def get_mcu(self):
        return self.mcu_fan.get_mcu()
    def _handle_mcu_reconnect(self):
        # The mcu is configured again and its fan is off. Forget the speed
        # sent before, or _apply_speed discards an unchanged one, and send
        # the wanted speed. No later request may be scheduled before
        # print_time either, nor one still queued from before the reconnect:
        # it would reach the mcu late ("Timer too close").
        self.last_fan_value = self.last_req_value = 0.
        mcu = self.mcu_fan.get_mcu()
        systime = self.printer.get_reactor().monotonic()
        print_time = mcu.estimated_print_time(systime) + RECONNECT_RESEND_TIME
        self.gcrq.next_min_flush_time = max(self.gcrq.next_min_flush_time,
                                            print_time)
        self.set_speed(self.wanted_value, print_time)
        # Keep flushing until such a queued request is due, or it would wait
        # for the next move and go out in the past then
        self.gcrq.motion_queuing.note_mcu_movequeue_activity(
            self.gcrq.next_min_flush_time, is_step_gen=False)
    def _note_sent_speed(self, value):
        # MUON: MCU_pwm drops a command for a disconnected mcu, so status
        # keeps the last speed that was really sent
        if not getattr(self.mcu_fan.get_mcu(), "non_critical_disconnected",
                       False):
            self.last_req_value = value
    def _apply_speed(self, print_time, value):
        value = self.wanted_value = float(value)
        if value < self.off_below:
            value = 0.
        value = max(0., min(self.max_power, value * self.max_power))
        if value == self.last_fan_value:
            return "discard", 0.
        if self.enable_pin:
            if value > 0 and self.last_fan_value == 0:
                self.enable_pin.set_digital(print_time, 1)
            elif value == 0 and self.last_fan_value > 0:
                self.enable_pin.set_digital(print_time, 0)
        if (value and self.kick_start_time
            and (not self.last_fan_value or value - self.last_fan_value > .5)):
            # Run fan at full speed for specified kick_start_time
            self._note_sent_speed(value)
            self.last_fan_value = self.max_power
            self.mcu_fan.set_pwm(print_time, self.max_power)
            return "repeat", print_time + self.kick_start_time
        self.last_fan_value = value
        self._note_sent_speed(value)
        self.mcu_fan.set_pwm(print_time, value)
    def set_speed(self, value, print_time=None):
        self.gcrq.send_async_request(value, print_time)
    def set_speed_from_command(self, value):
        self.gcrq.queue_gcode_request(value)
    def _handle_request_restart(self, print_time):
        self.set_speed(0., print_time)

    def get_status(self, eventtime):
        tachometer_status = self.tachometer.get_status(eventtime)
        return {
            'speed': float(self.last_req_value),
            'rpm': tachometer_status['rpm'],
        }

class FanTachometer:
    def __init__(self, config):
        printer = config.get_printer()
        self._freq_counter = None

        pin = config.get('tachometer_pin', None)
        if pin is not None:
            self.ppr = config.getint('tachometer_ppr', 2, minval=1)
            poll_time = config.getfloat('tachometer_poll_interval',
                                        0.0015, above=0.)
            sample_time = 1.
            self._freq_counter = pulse_counter.FrequencyCounter(
                printer, pin, sample_time, poll_time)

    def get_status(self, eventtime):
        if self._freq_counter is not None:
            rpm = self._freq_counter.get_frequency() * 30. / self.ppr
        else:
            rpm = None
        return {'rpm': rpm}

class PrinterFan:
    def __init__(self, config):
        self.fan = Fan(config)
        # Register commands
        gcode = config.get_printer().lookup_object('gcode')
        gcode.register_command("M106", self.cmd_M106)
        gcode.register_command("M107", self.cmd_M107)
    def get_status(self, eventtime):
        return self.fan.get_status(eventtime)
    def cmd_M106(self, gcmd):
        # Set fan speed
        value = gcmd.get_float('S', 255., minval=0.) / 255.
        self.fan.set_speed_from_command(value)
    def cmd_M107(self, gcmd):
        # Turn fan off
        self.fan.set_speed_from_command(0.)

def load_config(config):
    return PrinterFan(config)
