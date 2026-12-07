# M1 Z speeds: one place for how fast the printer's own Z moves run.
#
# Two kinds of Z move (Harry, 2026-12-07, measured on the B1 Z column):
#   regular - near the plate or the part, and anything that should be calm.
#             10 mm/s is quiet. 15 mm/s rings a resonance, so nothing uses it.
#   rapid   - long travel in clear air with the plate height known: the stow
#             to Z140 and the climb at the end of a print. 25 mm/s normally;
#             in a quiet print mode (fan_modes) 12 mm/s, which is quieter.
# The Z column itself runs to 100 mm/s, but the gears at the back are loud
# well before that.
#
# Sensed moves keep their own speeds: the load cell home and probe, and the
# StallGuard Z stall home in [advanced_homing_movement]. Their speed decides
# what they detect, so they change only with fresh captures.
#
# Macros read printer.z_speeds: regular, rapid (mm/s) and regular_f, rapid_f
# (mm/min, for a G-code F). Neither ever goes above [printer] max_z_velocity.
#
# This file may be distributed under the terms of the GNU GPLv3 license.


class ZSpeeds:
    def __init__(self, config):
        self.printer = config.get_printer()
        pconfig = config.getsection('printer')
        self.max_z_velocity = pconfig.getfloat('max_z_velocity', None,
                                               above=0.)
        self.regular = config.getfloat('regular_speed', 10., above=0.)
        self.rapid = config.getfloat('rapid_speed', 25., above=0.)
        self.quiet_rapid = config.getfloat('quiet_rapid_speed', 12.,
                                           above=0.)
        self.quiet_modes = [m.strip().lower() for m in config.getlist(
            'quiet_modes', ('quiet',))]
        self.fan_modes = None
        self.printer.register_event_handler('klippy:connect',
                                            self._handle_connect)

    def _handle_connect(self):
        self.fan_modes = self.printer.lookup_object('fan_modes', None)

    def _cap(self, speed):
        if self.max_z_velocity is None:
            return speed
        return min(speed, self.max_z_velocity)

    def mode(self):
        if self.fan_modes is None:
            return None
        return getattr(self.fan_modes, 'mode', None)

    def regular_speed(self):
        return self._cap(self.regular)

    def rapid_speed(self):
        speed = self.rapid
        if self.mode() in self.quiet_modes:
            speed = min(speed, self.quiet_rapid)
        return self._cap(speed)

    def get_status(self, eventtime=None):
        regular = self.regular_speed()
        rapid = self.rapid_speed()
        return {'regular': regular, 'rapid': rapid,
                'regular_f': regular * 60., 'rapid_f': rapid * 60.,
                'mode': self.mode()}


def load_config(config):
    return ZSpeeds(config)
