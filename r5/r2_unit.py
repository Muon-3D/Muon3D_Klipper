import sys
sys.path.insert(0, sys.argv[1] + '/test/contact_guard')
import test_contact_guard as T
from test_contact_guard import Rig, THRESHOLD

# 1. Time to false lockout under pressing-direction drift, nothing touching
for rate in (9000., 4500., 2000.):
    r = Rig(); r.feed(0, 1.)
    t = 0.
    while t < 600 and not r.status()['contact']:
        r.feed(0, 0.1, drift=-rate); t += 0.1
    print("pressing drift %5d counts/s, no touch: contact latched after %.1f s" % (rate, t) if r.status()['contact'] else "rate %d: no latch in 600 s" % rate)
    if r.status()['contact']:
        # Recovery attempts: lift Z (no fall), wait, REZERO
        r.printer.toolhead.position[2] = 30.
        r.feed(0, 1.0, drift=-rate)
        try:
            r.guard._rezero(); rz = "REZERO accepted"
        except T.CommandError as e:
            rz = "REZERO refused: %s" % e
        print("   still latched after lift:", r.status()['contact'], "|", rz)

# 2. Upward Z homing move (AXIS_PROTECTED_MOVE Z+10) started pressed, then a
#    quick descent back onto the plate before the 0.5 s negative relock
r = Rig(z=5.)
r.feed(0, 0.5)
r.feed(200000, 0.5)
assert r.status()['contact']
r.homing_move('z', 10.)        # abs() travel: an upward lift counts too
r.feed(0, 0.3)                 # lifted clear: reads -200000
r.feed(200000, 0.5)            # back down on the plate within 0.5 s
print("upward lift then descent: contact=%s load=%d refused=%s" % (
    r.status()['contact'], r.status()['load'], r.refused(100, 50, 5.)))
