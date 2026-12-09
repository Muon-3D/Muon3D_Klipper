"""A non-critical MCU that answers but is shut down gets reset on reconnect.

On cutter (2026-12-09) a toolhead that rebooted itself after a fault took a
load cell status query meant for its previous configuration, shut down with
"Invalid oid type", and stayed shut down: every reconnect attempt identified
it, get_config refused ("as it is shutdown"), and nothing ever reset it.

Checks, without klippy's reactor or any hardware:

* get_config's two shutdown refusals raise mcu.shutdown_error.
* the reconnect loop resets the MCU on shutdown_error, and only then.
* reset_shutdown_mcu uses the "reset" command when it can, else swdio.
* the ADS1220 stops its load cell polling when its MCU disconnects.

    python3 test/serialqueue/test_noncritical_shutdown_reset.py
"""
import os
import sys

KLIPPY = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                      '..', '..', 'klippy')
sys.path.insert(0, KLIPPY)

import mcu  # noqa: E402
from extras import muon_ads1220  # noqa: E402


class Calls(list):
    def __call__(self, name):
        return lambda *a, **k: self.append(name)


# --- get_config ------------------------------------------------------------

class FakeQuery:
    def __init__(self, reply):
        self.reply = reply
    def send(self):
        return self.reply


def config_helper(reply, conn_shutdown=False):
    h = object.__new__(mcu.MCUConfigHelper)
    h._name = 'toolhead'
    h._mcu = type('M', (), {
        'lookup_query_command': lambda self, *a: FakeQuery(reply),
        'is_fileoutput': lambda self: False})()
    h._conn_helper = type('C', (), {
        'is_shutdown': lambda self: conn_shutdown,
        'get_shutdown_msg': lambda self: 'Invalid oid type'})()
    return h


def test_get_config_shutdown_raises_shutdown_error():
    reply = {'is_config': 0, 'crc': 0, 'is_shutdown': 1, 'move_count': 0}
    for h in (config_helper(reply),
              config_helper(dict(reply, is_shutdown=0), conn_shutdown=True)):
        try:
            h._send_get_config()
        except mcu.shutdown_error:
            pass
        else:
            raise AssertionError("no shutdown_error")
    ok = config_helper(dict(reply, is_shutdown=0))
    assert ok._send_get_config()['is_shutdown'] == 0


# --- the reconnect loop ----------------------------------------------------

def conn_helper(connect_error, calls):
    h = object.__new__(mcu.MCUConnectHelper)
    h._name = 'toolhead'
    h.reconnect_interval = 2.
    h.reconnect_max_interval = 30.
    h._reconnect_delay = 2.
    h._check_serial_exists = lambda: True
    h._mcu_identify = lambda: None
    def connect(allow_noncritical=False):
        raise connect_error
    cfg = type('CH', (), {'reset_to_initial_state': lambda self: None,
                          '_mcu_identify': lambda self: None,
                          '_connect': lambda self, **k: connect(**k)})()
    stats = type('SH', (), {'_mcu_identify': lambda self: None})()
    h._mcu = type('M', (), {'_connecting': False,
                            'non_critical_disconnected': True,
                            '_config_helper': cfg, '_stats_helper': stats})()
    h._serial = type('S', (), {'get_serialqueue': lambda self: object()})()
    h._restart_helper = type('R', (), {
        'reset_shutdown_mcu': lambda self: calls.append('reset')})()
    return h


def test_reconnect_resets_a_shut_down_mcu():
    calls = Calls()
    h = conn_helper(mcu.shutdown_error("as it is shutdown"), calls)
    nxt = h.non_critical_recon_event(100.)
    assert calls == ['reset'], calls
    assert nxt == 102., nxt
    assert h._mcu.non_critical_disconnected
    assert not h._mcu._connecting
    # One that shuts down again every time backs off like any other
    # failure, so it is not reset every interval for ever.
    assert h.non_critical_recon_event(200.) == 204.
    assert h.non_critical_recon_event(300.) == 308.
    assert calls == ['reset'] * 3, calls


def test_reconnect_other_errors_do_not_reset():
    calls = Calls()
    h = conn_helper(mcu.error("Unable to configure MCU"), calls)
    h.non_critical_recon_event(100.)
    assert calls == [], calls


# --- reset_shutdown_mcu ----------------------------------------------------

def restart_helper(reset_cmd, active, method):
    r = object.__new__(mcu.MCURestartHelper)
    r._name = 'toolhead'
    r._restart_method = method
    calls = Calls()
    def identify():
        r._reset_cmd = reset_cmd
        r._config_reset_cmd = None
    r._mcu_identify = identify
    r._clocksync = type('CS', (), {'is_active': lambda self: active})()
    r._restart_via_command = calls('command')
    r._restart_via_swdio = calls('swdio')
    return r, calls


def test_reset_prefers_the_reset_command():
    r, calls = restart_helper(object(), True, 'swdio')
    r.reset_shutdown_mcu()
    assert calls == ['command'], calls


def test_reset_falls_back_to_swdio():
    for cmd, active in ((None, True), (object(), False)):
        r, calls = restart_helper(cmd, active, 'swdio')
        r.reset_shutdown_mcu()
        assert calls == ['swdio'], (cmd, active, calls)
    r, calls = restart_helper(None, True, 'command')
    r.reset_shutdown_mcu()
    assert calls == [], calls


# --- ADS1220 ---------------------------------------------------------------

def test_ads1220_stops_polling_on_disconnect():
    calls = Calls()
    chip = object.__new__(muon_ads1220.MuonADS1220)
    chip.hotends = []
    chip.batch_bulk = type('B', (), {'mcu_lost': calls('mcu_lost')})()
    chip.ffreader = type('F', (), {'note_end': calls('note_end')})()
    chip._handle_disconnect()
    assert calls == ['mcu_lost', 'note_end'], calls


def main():
    test_get_config_shutdown_raises_shutdown_error()
    test_reconnect_resets_a_shut_down_mcu()
    test_reconnect_other_errors_do_not_reset()
    test_reset_prefers_the_reset_command()
    test_reset_falls_back_to_swdio()
    test_ads1220_stops_polling_on_disconnect()
    print("ok: a shut down non-critical MCU is reset on reconnect")


if __name__ == '__main__':
    main()
