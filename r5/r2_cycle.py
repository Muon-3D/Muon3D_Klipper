import sys
sys.path.insert(0, sys.argv[1] + '/test/contact_guard')
from test_contact_guard import Rig
# Thermal-style cycle: raw drifts the unloading way, then back to where it
# started.  Nothing touches the nozzle at any point.
for out_s in (10., 20., 60.):
    r = Rig(); r.feed(0, 1.)
    t = 0.
    for _ in range(int(out_s * 10)):
        r.feed(0, 0.1, drift=9000.); t += .1
    back = 0.
    latched = None
    for _ in range(int(out_s * 10)):
        r.feed(0, 0.1, drift=-9000.); back += .1
        if latched is None and r.status()['contact']:
            latched = back
    print("out %4.0f s (+%6d counts) and back to the start: %s" % (
        out_s, out_s * 9000,
        "false contact %.1f s into the return" % latched if latched else "no contact"))
