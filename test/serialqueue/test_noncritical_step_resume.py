"""A non-critical mcu's steppers must rejoin step generation cleanly after
the mcu reboots.

On bradawl (2026-12-08/09) a toolhead that dropped while the extruder was
moving shut klippy down at the first extruder move after the reconnect:
"stepcompress ... i=0 c=9680: Invalid sequence" (all the steps of the purge
at one clock) and "OverflowError: can't convert negative number to unsigned"
(the extruder enable timed before the rebooted mcu's clock zero).

The rebooted mcu's clock starts again from zero. MCU_stepper therefore holds
its stepper_kinematics off the trapq while the mcu is away, resets its step
queue on reconnect, and rejoins only where its trapq is at rest
(MCU_stepper._rest_position): a move under way at the resume point would
owe every step of the outage at one instant.

This builds the real c_helper.so via chelper.get_ffi(), so it needs gcc and
cffi (both in the CI python-env). The serialqueue writes to a plain file in
debug-file mode, so no hardware is involved.

    python3 test/serialqueue/test_noncritical_step_resume.py
"""
import os
import sys
import tempfile

KLIPPY = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                      '..', '..', 'klippy')
sys.path.insert(0, KLIPPY)

import chelper  # noqa: E402
import stepper  # noqa: E402

MCU_FREQ = 12000000.
STEP_DIST = .01
MARGIN = .1
# Timeline (print time, seconds): a 30 mm move at 1 mm/s from t=1 to t=31.
# The mcu drops at t=5 and comes back at t=15, its clock zero at t=12.
DROP, REBOOT_CLOCK0, BACK = 5., 12., 15.


class Rig:
    """One toolhead-like mcu: a cartesian 'x' stepper on a trapq."""
    def __init__(self, ffi_main, ffi_lib):
        self.ffi_main, self.ffi_lib = ffi_main, ffi_lib
        self.ssm = ffi_lib.steppersyncmgr_alloc()
        self.ss = ffi_lib.steppersyncmgr_alloc_steppersync(self.ssm)
        self.se = ffi_lib.steppersync_alloc_syncemitter(self.ss, b"extruder",
                                                        1)
        self.sc = ffi_lib.syncemitter_get_stepcompress(self.se)
        ffi_lib.stepcompress_fill(self.sc, 0, int(.000025 * MCU_FREQ), 1, 2)
        self.sk = ffi_main.gc(ffi_lib.cartesian_stepper_alloc(b'x'),
                              ffi_lib.free)
        ffi_lib.syncemitter_set_stepper_kinematics(self.se, self.sk)
        self.tq = ffi_main.gc(ffi_lib.trapq_alloc(), ffi_lib.trapq_free)
        ffi_lib.itersolve_set_trapq(self.sk, self.tq, STEP_DIST)
        self.file = tempfile.TemporaryFile()
        self.sq = ffi_lib.serialqueue_alloc(self.file.fileno(), b'f', 0,
                                            b"serialq test")
        ffi_lib.serialqueue_set_clock_est(self.sq, 1e12, 0., 0, 0)
        ffi_lib.steppersync_setup_movequeue(self.ss, self.sq, 64)
        ffi_lib.steppersync_set_time(self.ss, 0., MCU_FREQ)
        # Duck-typed stand-in for MCU_stepper, for _rest_position
        self._trapq = self.tq
        self.add_move(1., 0., 30.)

    def add_move(self, start_time, start_x, length):
        # A constant 1 mm/s cruise along x
        self.ffi_lib.trapq_append(self.tq, start_time, 0., length, 0.,
                                  start_x, 0., 0., 1., 0., 0., 1., 1., 0.)

    def gen(self, print_time):
        return self.ffi_lib.steppersyncmgr_gen_steps(self.ssm, print_time,
                                                     print_time, 0.)

    def drop_and_reboot(self):
        lib = self.ffi_lib
        assert self.gen(DROP) == 0
        # MCU_stepper._handle_noncritical_disconnect: reset, then park
        assert lib.stepcompress_reset(self.sc, 0) == 0
        lib.itersolve_set_trapq(self.sk, self.ffi_main.NULL, STEP_DIST)
        assert self.gen(BACK) == 0
        # Reconnect: the rebooted mcu's clock (calibrated at setup) and
        # MCU_stepper._handle_noncritical_reconnect's step queue reset
        lib.steppersync_set_time(self.ss, REBOOT_CLOCK0, MCU_FREQ)
        assert lib.stepcompress_reset(self.sc, 0) == 0

    def rest_position(self, resume_time):
        return stepper.MCU_stepper._rest_position(self, resume_time, MARGIN)

    def unpark(self, pos):
        lib = self.ffi_lib
        lib.itersolve_set_trapq(self.sk, self.tq, STEP_DIST)
        lib.itersolve_set_position(self.sk, pos[0], pos[1], pos[2])

    def close(self):
        self.ffi_lib.serialqueue_exit(self.sq)
        self.ffi_lib.serialqueue_free(self.sq)
        self.ffi_lib.steppersyncmgr_free(self.ssm)
        self.file.close()


def test_resume_mid_move_is_refused(ffi_main, ffi_lib):
    # Rejoining while the move is still under way is the failure seen on
    # bradawl: the outage's steps all land at one clock
    rig = Rig(ffi_main, ffi_lib)
    rig.drop_and_reboot()
    assert rig.rest_position(BACK) is None, (
        "_rest_position allowed a rejoin in the middle of a move")
    rig.unpark((DROP - 1., 0., 0.))
    ret = rig.gen(BACK + 1.)
    rig.close()
    assert ret != 0, ("resuming mid-move generated valid steps: the test no"
                      " longer reproduces the failure it guards against")


def test_rejoin_before_next_move(ffi_main, ffi_lib):
    # The interrupted move ends while parked; the next move is queued. The
    # stepper rejoins at that move's start and steps it normally
    rig = Rig(ffi_main, ffi_lib)
    rig.drop_and_reboot()
    assert rig.gen(32.) == 0
    rig.add_move(40., 30., 10.)
    pos = rig.rest_position(32.)
    assert pos is not None and abs(pos[0] - 30.) < 1e-9, pos
    rig.unpark(pos)
    ret = rig.gen(52.)
    rig.close()
    assert ret == 0, "steps after the rejoin were rejected (ret %d)" % (ret,)


def test_rejoin_at_rest_without_next_move(ffi_main, ffi_lib):
    # Nothing queued after the outage: rejoin at the end of the last move,
    # and a move added later steps normally
    rig = Rig(ffi_main, ffi_lib)
    rig.drop_and_reboot()
    assert rig.gen(32.) == 0
    pos = rig.rest_position(32.)
    assert pos is not None and abs(pos[0] - 30.) < 1e-9, pos
    rig.unpark(pos)
    assert rig.gen(35.) == 0
    rig.add_move(40., 30., 5.)
    ret = rig.gen(50.)
    rig.close()
    assert ret == 0, "steps after the rejoin were rejected (ret %d)" % (ret,)


def main():
    ffi_main, ffi_lib = chelper.get_ffi()
    tests = [test_resume_mid_move_is_refused,
             test_rejoin_before_next_move,
             test_rejoin_at_rest_without_next_move]
    for t in tests:
        t(ffi_main, ffi_lib)
        print("ok %s" % (t.__name__,))
    print("all %d passed" % (len(tests),))


if __name__ == '__main__':
    main()
