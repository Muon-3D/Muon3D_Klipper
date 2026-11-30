import sys
sys.path.insert(0, sys.argv[1] + '/test/contact_guard')
import test_contact_guard as T
from test_contact_guard import Rig, replay_motion, THRESHOLD

def rz(r):
    try:
        r.guard._rezero()
        return None
    except T.CommandError as e:
        return str(e)

print("== (a) latched touch, then a 1.5 mm Z DESCENT with the cell at its"
      " plateau (preload overcome / out of range): reading flat")
for plateau in (1800000, 1826366):
    r = Rig(z=0.5)
    trapq = replay_motion(r)
    r.feed(0, 0.5)
    r.feed(350000, 0.3)
    assert r.status()['contact']
    trapq.add_move(r.t, 1.0, dz=-1.5)      # G1 Z-1.5: crash, motor skips
    r.feed(plateau, 1.2)
    print("  plateau %d: contact=%s load=%d XY refused=%r" % (
        plateau, r.status()['contact'], r.status()['load'],
        r.refused(100, 50, -1.0)))

print("== (a2) same with a 1 mm LIFT while still at the plateau"
      " (only if the hotend floats >1 mm)")
r = Rig(z=0.5)
trapq = replay_motion(r)
r.feed(0, 0.5); r.feed(350000, 0.3)
trapq.add_move(r.t, 0.5, dz=1.0)
r.feed(1800000, 0.6)
print("  contact=%s" % r.status()['contact'])

print("== (b) slow creep pressing the nozzle in, nothing else moving")
for rate in (5000., 10000., 15000., 20000., 22000., 30000.):
    r = Rig(z=0.5)
    r.feed(0, 1.)
    latched_at = None
    t = 0.
    while t < 120.:
        r.feed(0, 0.1, drift=-rate)        # raw falls = pressing on the M1
        t += 0.1
        if r.status()['contact']:
            latched_at = t
            break
    absorbed = rate * t
    print("  %6d counts/s (%.2f um/s at 20M counts/mm): %s" % (
        rate, rate / 20000., "contact after %.1f s" % latched_at
        if latched_at else "never latched; %d counts (%.0f um) absorbed in"
        " 120 s, load reads %d" % (absorbed, absorbed / 20000.,
                                   r.status()['load'])))

print("== (c) any G-code error drops the Z trust")
r = Rig(z=20.)
replay_motion(r, pos=(50., 50., 20.))
r.home_z()
r.feed(0, 0.5)
r.feed(200000, 1.)
print("  before error: REZERO ->", rz(r) or "accepted")
r = Rig(z=20.)
replay_motion(r, pos=(50., 50., 20.))
r.home_z()
r.feed(0, 0.5)
r.feed(200000, 1.)
print("  XY move ->", r.refused(60, 50, 20.))
r.printer.send_event("gcode:command_error")   # what gcode.py sends for it
r.feed(200000, 0.2)
print("  after the refusal's command_error: REZERO ->", rz(r) or "accepted")
