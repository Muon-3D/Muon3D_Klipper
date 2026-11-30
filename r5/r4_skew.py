"""R4 skew: sample labels lead the trapq by D seconds.  Latched at
200000 at Z 0.5; G1 Z1.55 at 10 mm/s (0.105 s), hold 0.3 s, back down."""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                '..', 'test', 'contact_guard'))
import test_contact_guard as T

def run(D):
    r = T.Rig(z=0.5)
    trapq = T.replay_motion(r)
    cb = r.printer.probe.load_cell.clients[0]
    def phys(tau, t_up, t_dn):
        # load physically: pressing before the lift and after the return
        if tau < t_up or tau >= t_dn + 0.105:
            return 200000.
        return 0.
    t0 = 10.
    t_up = t0 + 1.0
    t_dn = t_up + 0.105 + 0.3
    trapq.add_move(t_up, 0.105, dz=1.05)
    trapq.add_move(t_dn, 0.105, dz=-1.05)
    rows = []
    n = 0
    tau = t0
    while tau < t_dn + 1.0:
        load = 0. if tau < t0 + 0.5 else phys(tau, t_up, t_dn)
        rows.append([tau + D, None, int(round(T.ZERO + T.PRESS * load)), None])
        n += 1
        tau = t0 + n / T.SPS
    for i in range(0, len(rows), 40):
        cb({'data': rows[i:i + 40], 'errors': 0, 'overflows': 0})
    return r.status()

for D in (0., 0.005, 0.02, 0.05, 0.08, 0.1, 0.12, 0.2):
    st = run(D)
    print("lead %.3f s: contact=%s load=%d" % (D, st['contact'], st['load']))
