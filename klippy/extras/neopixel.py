# Support for "neopixel" leds
#
# Copyright (C) 2019-2022  Kevin O'Connor <kevin@koconnor.net>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging
from . import led

BACKGROUND_PRIORITY_CLOCK = 0x7fffffff00000000

BIT_MAX_TIME=.000004
RESET_MIN_TIME=.000050

MAX_MCU_SIZE = 500  # Sanity check on LED chain length

# MUON: how long to wait before sending a frame again that the mcu could
# not clock out to the strip.
RESEND_DELAY = .250

class PrinterNeoPixel:
    def __init__(self, config):
        self.printer = printer = config.get_printer()
        # Configure neopixel
        ppins = printer.lookup_object('pins')
        pin_params = ppins.lookup_pin(config.get('pin'))
        self.mcu = pin_params['chip']
        self.oid = self.mcu.create_oid()
        self.pin = pin_params['pin']
        self.mcu.register_config_callback(self.build_config)
        self.neopixel_update_cmd = self.neopixel_send_cmd = None
        # Build color map
        chain_count = config.getint('chain_count', 1, minval=1)
        color_order = config.getlist("color_order", ["GRB"])
        if len(color_order) == 1:
            color_order = [color_order[0]] * chain_count
        if len(color_order) != chain_count:
            raise config.error("color_order does not match chain_count")
        color_indexes = []
        for lidx, co in enumerate(color_order):
            if sorted(co) not in (sorted("RGB"), sorted("RGBW")):
                raise config.error("Invalid color_order '%s'" % (co,))
            color_indexes.extend([(lidx, "RGBW".index(c)) for c in co])
        self.color_map = list(enumerate(color_indexes))
        if len(self.color_map) > MAX_MCU_SIZE:
            raise config.error("neopixel chain too long")
        # Initialize color data
        self.led_helper = led.LEDHelper(config, self.update_leds, chain_count)
        self.color_data = bytearray(len(self.color_map))
        self.update_color_data(self.led_helper.get_output_data())
        self.old_color_data = bytearray([d ^ 1 for d in self.color_data])
        # MUON: a frame the mcu could not clock out to the strip is sent
        # again until it goes, see _request_resend().
        self.resend_pending = False
        reactor = printer.get_reactor()
        self.resend_timer = reactor.register_timer(self._resend_event)
        # Register callbacks
        printer.register_event_handler("klippy:connect", self.send_data)
        # If this MCU is marked non-critical, also push LED state on reconnection
        if hasattr(self.mcu, "get_non_critical_reconnect_event_name"):
            printer.register_event_handler(
                self.mcu.get_non_critical_reconnect_event_name(),
                self.send_data
            )
    def build_config(self):
        bmt = self.mcu.seconds_to_clock(BIT_MAX_TIME)
        rmt = self.mcu.seconds_to_clock(RESET_MIN_TIME)
        self.mcu.add_config_cmd("config_neopixel oid=%d pin=%s data_size=%d"
                                " bit_max_ticks=%d reset_min_ticks=%d"
                                % (self.oid, self.pin, len(self.color_data),
                                   bmt, rmt))
        cmd_queue = self.mcu.alloc_command_queue()
        self.neopixel_update_cmd = self.mcu.lookup_command(
            "neopixel_update oid=%c pos=%hu data=%*s", cq=cmd_queue)
        self.neopixel_send_cmd = self.mcu.lookup_query_command(
            "neopixel_send oid=%c", "neopixel_result oid=%c success=%c",
            oid=self.oid, cq=cmd_queue)
    def update_color_data(self, led_state):
        color_data = self.color_data
        for cdidx, (lidx, cidx) in self.color_map:
            color_data[cdidx] = int(led_state[lidx][cidx] * 255. + .5)
    def send_data(self, print_time=None):
        old_data, new_data = self.old_color_data, self.color_data
        if new_data == old_data:
            return
        # Find the position of all changed bytes in this framebuffer
        diffs = [[i, 1] for i, (n, o) in enumerate(zip(new_data, old_data))
                 if n != o]
        # Batch together changes that are close to each other
        for i in range(len(diffs)-2, -1, -1):
            pos, count = diffs[i]
            nextpos, nextcount = diffs[i+1]
            if pos + 5 >= nextpos and nextcount < 16:
                diffs[i][1] = nextcount + (nextpos - pos)
                del diffs[i+1]
        # Transmit changes
        ucmd = self.neopixel_update_cmd.send
        for pos, count in diffs:
            ucmd([self.oid, pos, new_data[pos:pos+count]],
                 reqclock=BACKGROUND_PRIORITY_CLOCK)
        old_data[:] = new_data
        # Instruct mcu to update the LEDs
        minclock = 0
        if print_time is not None:
            minclock = self.mcu.print_time_to_clock(print_time)
        if self._send_frame(minclock):
            self.resend_pending = False
        else:
            logging.info("Neopixel update did not succeed")
            self._request_resend()
    def _send_frame(self, minclock):
        scmd = self.neopixel_send_cmd.send
        if self.printer.get_start_args().get('debugoutput') is not None:
            return True
        for i in range(8):
            params = scmd([self.oid], minclock=minclock,
                          reqclock=BACKGROUND_PRIORITY_CLOCK)
            if params['success']:
                return True
        return False
    # MUON: the mcu clocks the whole buffer out with interrupts enabled
    # between bits, and gives up at the first bit an interrupt stretched
    # (src/neopixel.c). The LEDs before that bit have the new colour and
    # the rest keep the old one. Upstream tries 8 times and then leaves it,
    # and with old_color_data already updated nothing sends that frame
    # again until the colours next change. That is often never: a progress
    # bar, a static user mode, or 'off'. On the M1 it fails while steppers
    # are busy (homing, print start), and left the LEDs part one colour,
    # part another. The mcu still holds the whole frame, so sending it is
    # enough: no neopixel_update.
    def _request_resend(self):
        self.resend_pending = True
        reactor = self.printer.get_reactor()
        reactor.update_timer(self.resend_timer,
                             reactor.monotonic() + RESEND_DELAY)
    def _resend_event(self, eventtime):
        if self.resend_pending:
            # As LEDHelper does, so it waits for a frame being sent now.
            self.printer.get_reactor().register_callback(self._resend)
        return self.printer.get_reactor().NEVER
    def _resend(self, eventtime):
        try:
            with self.led_helper.mutex:
                if not self.resend_pending:
                    return
                if self._send_frame(0):
                    self.resend_pending = False
                    logging.info("Neopixel update sent again")
                    return
        except self.printer.command_error:
            logging.exception("Neopixel resend error")
            return
        self._request_resend()
    def update_leds(self, led_state, print_time):
        self.update_color_data(led_state)
        self.send_data(print_time)
    def get_status(self, eventtime=None):
        return self.led_helper.get_status(eventtime)

def load_config_prefix(config):
    return PrinterNeoPixel(config)
