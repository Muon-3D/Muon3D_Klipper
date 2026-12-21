"""KAN-11959: a hot-plugged toolhead with blank or old firmware is flashed.

Griddle's first provisioning (2026-12-18): the umbilical went in after boot,
as the setup steps say, so the MuonOS boot flasher found no toolhead and
skipped it. Nothing else ever wrote the board, and the reconnect loop then
failed every attempt until a manual flash. Now a reconnect that fails runs
hotplug_flash_command, which verifies the board and writes only a proven
mismatch.

Checks, without klippy's reactor or any hardware (a shell script stands in
for the MuonOS flasher):

* each flasher verdict maps to the right state and re-arm decision;
* it runs once per plug-in: a current or failed board is not checked on
  every tick, and a disconnect re-arms it, but an absent board stays armed;
* it never runs during a print;
* a command that cannot start is logged once and then ignored;
* the reconnect loop runs it only for a non-shutdown failure, and retries
  at once after a write.

Linux only (a shell script stands in for the flasher).

    python3 test/serialqueue/test_hotplug_flash.py
"""
import os
import shutil
import stat
import sys
import tempfile
import time

KLIPPY = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                      '..', '..', 'klippy')
sys.path.insert(0, KLIPPY)

import mcu  # noqa: E402


class FakeReactor:
    def monotonic(self):
        return time.monotonic()
    def pause(self, waketime):
        time.sleep(max(0., waketime - time.monotonic()))
        return time.monotonic()


class FakePrintStats:
    def __init__(self, state):
        self.state = state
    def get_status(self, eventtime):
        return {'state': self.state}


class FakeGcode:
    def __init__(self):
        self.messages = []
    def respond_info(self, msg):
        self.messages.append(msg)


class FakePrinter:
    def __init__(self, print_state='standby'):
        self.objects = {'print_stats': FakePrintStats(print_state),
                        'gcode': FakeGcode()}
    def lookup_object(self, name, default=None):
        return self.objects.get(name, default)


def flasher(tmpdir, verdict, rc=0):
    """A fake flasher that prints one verdict and counts its runs."""
    path = os.path.join(tmpdir, 'flasher')
    count = os.path.join(tmpdir, 'runs')
    with open(path, 'w') as f:
        f.write("#!/bin/sh\n"
                "echo run >> '%s'\n"
                "echo 'some openocd chatter'\n"
                "echo 'klipper-mcu-flash-result: toolhead=%s firmware=abc'\n"
                "exit %d\n" % (count, verdict, rc))
    os.chmod(path, os.stat(path).st_mode | stat.S_IEXEC)
    return path, count


def runs(count):
    if not os.path.exists(count):
        return 0
    with open(count) as f:
        return len(f.read().splitlines())


def make_flash(cmd, print_state='standby', timeout=10.):
    h = object.__new__(mcu.MCUHotplugFlash)
    h._printer = FakePrinter(print_state)
    h._reactor = FakeReactor()
    h._name = 'toolhead'
    h._cmd = cmd
    h._timeout = timeout
    h._armed = True
    h._state = 'idle'
    h._message = ''
    return h


def test_a_blank_board_is_flashed_once():
    with tempfile.TemporaryDirectory() as d:
        path, count = flasher(d, 'flashed')
        h = make_flash([path, '--toolhead-hotplug'])
        assert h.check() is True
        assert h.get_status() == {'state': 'flashed', 'message': ''}
        assert any('firmware updated' in m
                   for m in h._printer.objects['gcode'].messages)
        # Disarmed: a board that then fails to connect is not rewritten.
        assert h.check() is False
        assert runs(count) == 1


def test_a_current_board_is_left_alone_until_replugged():
    with tempfile.TemporaryDirectory() as d:
        path, count = flasher(d, 'current')
        h = make_flash([path])
        assert h.check() is False
        assert h.get_status()['state'] == 'current'
        for _ in range(3):
            h.check()
        assert runs(count) == 1, "re-verified on every tick"
        h.rearm()
        h.check()
        assert runs(count) == 2


def test_an_absent_board_stays_armed():
    with tempfile.TemporaryDirectory() as d:
        path, count = flasher(d, 'absent')
        h = make_flash([path])
        assert h.check() is False
        assert h.check() is False
        assert runs(count) == 2
        assert h.get_status()['state'] == 'idle'


def test_a_failure_is_reported_and_not_retried():
    with tempfile.TemporaryDirectory() as d:
        for verdict in ('failed', 'refused', 'unverified'):
            path, count = flasher(d, verdict, rc=1)
            h = make_flash([path])
            assert h.check() is False
            status = h.get_status()
            assert status == {'state': 'failed', 'message': verdict}, status
            assert any('could not be updated' in m
                       for m in h._printer.objects['gcode'].messages)
            before = runs(count)
            h.check()
            assert runs(count) == before


def test_a_verdict_with_a_failing_exit_is_not_trusted():
    with tempfile.TemporaryDirectory() as d:
        path, _ = flasher(d, 'flashed', rc=1)
        h = make_flash([path])
        assert h.check() is False
        assert h.get_status()['state'] == 'failed'


def test_never_during_a_print():
    with tempfile.TemporaryDirectory() as d:
        path, count = flasher(d, 'flashed')
        for state in ('printing', 'paused'):
            h = make_flash([path], print_state=state)
            assert h.check() is False
            assert h._armed, "a print must leave the check for later"
        assert runs(count) == 0


def test_a_missing_command_is_disabled():
    h = make_flash(['/nonexistent/klipper-mcu-flash', '--toolhead-hotplug'])
    assert h.check() is False
    assert not h.is_enabled()
    assert h.get_status()['state'] == 'unavailable'
    assert h.check() is False


def test_a_hung_command_times_out_as_a_failure():
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, 'hang')
        with open(path, 'w') as f:
            f.write("#!/bin/sh\nexec sleep 30\n")
        os.chmod(path, 0o755)
        h = make_flash([path], timeout=0.3)
        start = time.monotonic()
        assert h.check() is False
        assert time.monotonic() - start < 5.
        assert h.get_status() == {'state': 'failed', 'message': 'timed out'}


def test_a_timeout_kills_the_flashers_children_too():
    # The real flasher is a shell script and openocd is its child. Killing
    # only the shell would leave openocd writing the board.
    with tempfile.TemporaryDirectory() as d:
        pidfile = os.path.join(d, 'child.pid')
        path = os.path.join(d, 'flasher')
        with open(path, 'w') as f:
            f.write("#!/bin/sh\nsleep 30 &\necho $! > '%s'\nwait\n"
                    % (pidfile,))
        os.chmod(path, 0o755)
        h = make_flash([path], timeout=0.5)
        assert h.check() is False
        with open(pidfile) as f:
            child = int(f.read())
        for _ in range(50):
            try:
                os.kill(child, 0)
            except ProcessLookupError:
                break
            time.sleep(0.1)
        else:
            os.kill(child, 9)
            raise AssertionError("the flasher's child outlived the timeout")


# --- the reconnect loop ----------------------------------------------------

class FakeFlash:
    def __init__(self, wrote):
        self.wrote = wrote
        self.checks = 0
        self.rearms = 0
    def check(self):
        self.checks += 1
        return self.wrote
    def rearm(self):
        self.rearms += 1


def conn_helper(connect_error, flash):
    h = object.__new__(mcu.MCUConnectHelper)
    h._name = 'toolhead'
    h.reconnect_interval = 2.
    h.reconnect_max_interval = 30.
    h._reconnect_delay = 2.
    h._reactor = FakeReactor()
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
        'reset_shutdown_mcu': lambda self: None})()
    h._hotplug_flash = flash
    return h


def test_reconnect_retries_at_once_after_a_write():
    flash = FakeFlash(wrote=True)
    h = conn_helper(mcu.error("Unable to connect"), flash)
    nxt = h.non_critical_recon_event(100.)
    assert flash.checks == 1
    # Not the 2 s back-off from eventtime 100: half a second from now.
    assert abs(nxt - (time.monotonic() + 0.5)) < 0.2, nxt
    assert h._reconnect_delay == 2.


def test_reconnect_without_a_write_keeps_the_backoff():
    flash = FakeFlash(wrote=False)
    h = conn_helper(mcu.error("Unable to connect"), flash)
    assert h.non_critical_recon_event(100.) == 102.
    assert h.non_critical_recon_event(200.) == 204.
    assert flash.checks == 2


def test_a_shut_down_mcu_is_reset_not_flashed():
    # It answered, so it runs Klipper: the shutdown reset path owns it.
    flash = FakeFlash(wrote=True)
    h = conn_helper(mcu.shutdown_error("as it is shutdown"), flash)
    h.non_critical_recon_event(100.)
    assert flash.checks == 0


def main():
    if shutil.which('sh') is None:
        print("skip: needs sh")
        return
    test_a_blank_board_is_flashed_once()
    test_a_current_board_is_left_alone_until_replugged()
    test_an_absent_board_stays_armed()
    test_a_failure_is_reported_and_not_retried()
    test_a_verdict_with_a_failing_exit_is_not_trusted()
    test_never_during_a_print()
    test_a_missing_command_is_disabled()
    test_a_hung_command_times_out_as_a_failure()
    test_a_timeout_kills_the_flashers_children_too()
    test_reconnect_retries_at_once_after_a_write()
    test_reconnect_without_a_write_keeps_the_backoff()
    test_a_shut_down_mcu_is_reset_not_flashed()
    print("ok: a hot-plugged toolhead's firmware is settled once per plug-in")


if __name__ == '__main__':
    main()
