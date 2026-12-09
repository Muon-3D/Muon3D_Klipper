"""A non-critical mcu's steppersync must stop using its serialqueue at
disconnect.

The steppersync holds a raw pointer to the mcu's serialqueue. A non-critical
disconnect frees that queue (SerialReader.disconnect drops the ffi.gc
reference). Before steppersync_detach_movequeue existed the next step flush
still went to the freed queue: on bradawl (2026-12-08) a toolhead that went
silent mid-print left klippy deadlocked in serialqueue_send_batch, or
segfaulted.

This builds the real c_helper.so via chelper.get_ffi(), so it needs gcc and
cffi (both in the CI python-env). The serialqueues write to plain files in
debug-file mode, so no hardware is involved.

    python3 test/serialqueue/test_steppersync_detach.py
"""
import os
import sys
import tempfile
import time

KLIPPY = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                      '..', '..', 'klippy')
sys.path.insert(0, KLIPPY)

import chelper  # noqa: E402

MCU_FREQ = 1000000.
SETTLE = 0.3


class Mcu:
    """One steppersync with one message-only syncemitter, on a debug-file
    serialqueue."""
    def __init__(self, ffi_main, ffi_lib):
        self.ffi_main, self.ffi_lib = ffi_main, ffi_lib
        self.ssm = ffi_lib.steppersyncmgr_alloc()
        self.ss = ffi_lib.steppersyncmgr_alloc_steppersync(self.ssm)
        self.se = ffi_lib.steppersync_alloc_syncemitter(
            self.ss, b"test", 0)
        self.file = tempfile.TemporaryFile()
        self.sq = ffi_lib.serialqueue_alloc(self.file.fileno(), b'f', 0,
                                            b"serialq test")
        assert self.sq != ffi_main.NULL
        self._clock_est(self.sq)
        ffi_lib.steppersync_setup_movequeue(self.ss, self.sq, 16)
        ffi_lib.steppersync_set_time(self.ss, 0., MCU_FREQ)
        self.next_clock = 1000

    def _clock_est(self, sq):
        # As SerialReader.connect_file: every message is due at once
        self.ffi_lib.serialqueue_set_clock_est(sq, 1000000000000., 0., 0, 0)

    def queue_and_flush(self, count=5):
        for _ in range(count):
            data = self.ffi_main.new('uint32_t[3]', [1, 2, 3])
            self.ffi_lib.syncemitter_queue_msg(self.se, self.next_clock,
                                               data, 3)
            self.next_clock += 1000
        flush_time = (self.next_clock + 1000) / MCU_FREQ
        ret = self.ffi_lib.steppersyncmgr_gen_steps(
            self.ssm, flush_time, flush_time, 0.)
        assert ret == 0

    def free_queue(self):
        """Stop and free the serialqueue; return the bytes it wrote."""
        # The queue's background thread writes on its own schedule and
        # serialqueue_exit() does not drain it, so give it time first
        time.sleep(SETTLE)
        self.ffi_lib.serialqueue_exit(self.sq)
        self.ffi_lib.serialqueue_free(self.sq)
        self.sq = None
        self.file.seek(0)
        return len(self.file.read())

    def close(self):
        if self.sq is not None:
            self.free_queue()
        self.ffi_lib.steppersyncmgr_free(self.ssm)
        self.file.close()


def test_attached_queue_transmits(ffi_main, ffi_lib):
    mcu = Mcu(ffi_main, ffi_lib)
    mcu.queue_and_flush()
    written = mcu.free_queue()
    mcu.close()
    assert written > 0, "an attached steppersync sent nothing"


def test_detached_queue_receives_nothing(ffi_main, ffi_lib):
    mcu = Mcu(ffi_main, ffi_lib)
    ffi_lib.steppersync_detach_movequeue(mcu.ss)
    mcu.queue_and_flush()
    written = mcu.free_queue()
    mcu.close()
    assert written == 0, ("a detached steppersync still wrote %d bytes to"
                          " its old serialqueue" % (written,))


def test_flush_after_queue_freed(ffi_main, ffi_lib):
    # The disconnect sequence: messages in flight, detach, free the queue,
    # then keep generating steps for the absent mcu (a print still running)
    mcu = Mcu(ffi_main, ffi_lib)
    mcu.queue_and_flush()
    ffi_lib.steppersync_detach_movequeue(mcu.ss)
    mcu.free_queue()
    for _ in range(50):
        mcu.queue_and_flush()
    mcu.close()


def test_reattach_after_detach(ffi_main, ffi_lib):
    # A reconnect gives the steppersync a new queue: it transmits again
    mcu = Mcu(ffi_main, ffi_lib)
    ffi_lib.steppersync_detach_movequeue(mcu.ss)
    mcu.free_queue()
    mcu.queue_and_flush()
    mcu.file.close()
    mcu.file = tempfile.TemporaryFile()
    mcu.sq = ffi_lib.serialqueue_alloc(mcu.file.fileno(), b'f', 0,
                                       b"serialq test")
    mcu._clock_est(mcu.sq)
    ffi_lib.steppersync_setup_movequeue(mcu.ss, mcu.sq, 16)
    mcu.queue_and_flush()
    written = mcu.free_queue()
    mcu.close()
    assert written > 0, "a re-attached steppersync sent nothing"


def main():
    ffi_main, ffi_lib = chelper.get_ffi()
    tests = [test_attached_queue_transmits,
             test_detached_queue_receives_nothing,
             test_flush_after_queue_freed,
             test_reattach_after_detach]
    for t in tests:
        t(ffi_main, ffi_lib)
        print("ok %s" % (t.__name__,))
    print("all %d passed" % (len(tests),))


if __name__ == '__main__':
    main()
