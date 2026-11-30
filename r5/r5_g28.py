"""R5-1 (new): a full G28's _HOME_Y protected move kills the lift re-zero."""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'test', 'contact_guard'))
import test_contact_guard as T
from test_contact_guard import Rig, replay_motion

def run(with_y):
    r = Rig(z=20.)
    trapq = replay_motion(r)
    r.feed(0, 0.5)
    for load, d in ((240000, .1), (480000, .1), (717295, 1.)):
        r.feed(load, d)                      # unlock tension, latched
    assert r.status()['contact']
    r.printer.toolhead.homed_axes = ''       # idle_timeout M84
    r.z_motor(False)
    # G28: SKP Z=100 SET_HOMED=Z; AXIS_PROTECTED_MOVE AXIS=Z DIST=10
    r.set_position()
    hm = T.FakeHomingMove('z', -10.)
    r.printer.send_event("homing:homing_move_begin", hm)
    trapq.add_move(r.t, 1., dz=10.)
    r.feed(717295, 1.)                       # ignored: inside the homing move
    r.printer.toolhead.print_time = r.t
    r.printer.send_event("homing:homing_move_end", hm)
    pending = r.guard.lift_zero is not None
    if with_y:
        # _HOME_Y: SKPs, then AXIS_PROTECTED_MOVE AXIS=Y DIST=-5 starts
        # before any post-lift batch has arrived
        r.set_position()
        hy = T.FakeHomingMove('y', 5.)
        r.printer.send_event("homing:homing_move_begin", hy)
        r.feed(717295, 0.2)
        r.printer.send_event("homing:homing_move_end", hy)
        # G28.1 Y (home_rails) ...
        hs = T.FakeHomingState([1])
        r.printer.send_event("homing:home_rails_begin", hs, [])
        r.printer.send_event("homing:homing_move_begin", hy)
        r.feed(717295, 0.5)
        r.printer.send_event("homing:homing_move_end", hy)
        r.printer.send_event("homing:home_rails_end", hs, [])
    r.feed(717295, 0.2)
    r.printer.toolhead.homed_axes = 'xyz'    # _HOME_X: SET_HOMED=YXZ
    r.guard.last_position = [50., 50., 110., 0.]
    res = r.refused(50, 60, 110.)            # _HOME_X: G1 Y10
    print("%-22s lift_zero pending after lift=%s; _HOME_X G1 Y10 refused=%r"
          % ("with _HOME_Y" if with_y else "lift then XY (R4 repro)",
             pending, res))

run(False)
run(True)
