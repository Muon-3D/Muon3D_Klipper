# KAN-5663: a bulk sensor whose non-critical MCU (the toolhead) disconnects
# stops with one INFO line, not a traceback; any other error still logs one.
import os
import sys
import unittest

KLIPPY = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                      '..', '..', 'klippy')
sys.path.insert(0, KLIPPY)

from extras import bulk_sensor  # noqa: E402


class CommandError(Exception):
    pass


class Reactor:
    NEVER = 9e99
    def get_reactor(self):
        return self
    def unregister_timer(self, timer):
        pass


class Printer(Reactor):
    command_error = CommandError
    def __init__(self, disconnected):
        self.mcu = type('MCU', (), {'non_critical_disconnected':
                                    disconnected})()
    def lookup_objects(self, module=None):
        return [('mcu', object()), ('mcu toolhead', self.mcu)]


def helper(disconnected):
    def batch(eventtime):
        raise CommandError("Unable to obtain 'sensor_bulk_status' response")
    h = bulk_sensor.BatchBulkHelper(Printer(disconnected), batch)
    h.is_started = True
    return h


class TestBatchErrorOnDisconnect(unittest.TestCase):
    def test_disconnect_is_one_info_line_without_a_traceback(self):
        h = helper(True)
        with self.assertLogs(level='INFO') as logs:
            self.assertEqual(h._proc_batch(1.), Reactor.NEVER)
        self.assertEqual(len(logs.records), 1)
        self.assertEqual(logs.records[0].levelname, 'INFO')
        self.assertIsNone(logs.records[0].exc_info)
        self.assertIn('MCU disconnected', logs.output[0])
        self.assertFalse(h.is_started)

    def test_any_other_error_still_logs_the_traceback(self):
        h = helper(False)
        with self.assertLogs(level='INFO') as logs:
            h._proc_batch(1.)
        self.assertEqual(logs.records[0].levelname, 'ERROR')
        self.assertIsNotNone(logs.records[0].exc_info)


class TestMcuLost(unittest.TestCase):
    # The ADS1220 calls this on its MCU's disconnect event, so no poll can
    # reach the MCU between its reboot and the reconnect's config.
    def test_mcu_lost_stops_polling_without_the_stop_callback(self):
        unregistered, stopped = [], []
        printer = Printer(True)
        printer.unregister_timer = unregistered.append
        h = bulk_sensor.BatchBulkHelper(printer, lambda e: None,
                                        stop_cb=lambda: stopped.append(1))
        h.is_started = True
        h.batch_timer = 'timer'
        h.client_cbs.append(lambda msg: True)
        h.mcu_lost()
        self.assertEqual(unregistered, ['timer'])
        self.assertIsNone(h.batch_timer)
        self.assertFalse(h.is_started)
        self.assertEqual(h.client_cbs, [])
        self.assertEqual(stopped, [])

    def test_mcu_lost_when_not_running_is_harmless(self):
        h = bulk_sensor.BatchBulkHelper(Printer(True), lambda e: None)
        h.mcu_lost()
        self.assertFalse(h.is_started)

    def test_disconnect_during_a_batch_does_not_unregister_twice(self):
        # Cutter, 2026-12-11: the umbilical came out while a batch was
        # waiting on sensor_bulk_status. The disconnect event ran mcu_lost()
        # meanwhile, then the batch failed and _stop() unregistered the
        # timer again: the real reactor raises on None, and Klipper shut
        # down with "Unhandled exception during run".
        unregistered = []
        printer = Printer(True)
        def unregister_timer(timer):
            if timer is None:
                raise AttributeError("'NoneType' object has no attribute"
                                     " 'waketime'")
            unregistered.append(timer)
        printer.unregister_timer = unregister_timer
        def batch(eventtime):
            h.mcu_lost()
            raise CommandError("Unable to obtain 'sensor_bulk_status'"
                               " response")
        h = bulk_sensor.BatchBulkHelper(printer, batch)
        h.is_started = True
        h.batch_timer = 'timer'
        with self.assertLogs(level='INFO'):
            self.assertEqual(h._proc_batch(1.), Reactor.NEVER)
        self.assertEqual(unregistered, ['timer'])
        self.assertIsNone(h.batch_timer)
        self.assertFalse(h.is_started)


if __name__ == '__main__':
    unittest.main()
