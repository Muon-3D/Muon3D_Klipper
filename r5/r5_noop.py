"""No-motion alternative: does PRINT_END's own +6 mm lift (then M400) clear
the unlock tension latch before its XY move?"""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'test', 'contact_guard'))
from test_contact_guard import Rig, replay_motion
for z in (21.6, 0.3):
    r = Rig(z=z)
    trapq = replay_motion(r, pos=(50., 50., z))
    r.feed(0, 0.5)
    for load, d in ((240000, .1), (480000, .1), (717295, 2.)):
        r.feed(load, d)
    latched = r.status()['contact']
    r.move(50, 50, z + 6)                   # G0 Z{z_safe} F600
    trapq.add_move(r.t, 0.6, dz=6.)
    r.feed(717295, 0.65)                    # M400
    res = r.refused(195, 10, z + 6)         # G0 X195 Y10
    print("Z %.1f: latched=%s; after PRINT_END's lift XY refused=%r" % (z, latched, res))
