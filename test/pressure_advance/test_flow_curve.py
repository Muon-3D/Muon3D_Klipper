# Flow dependent pressure advance in klippy/chelper/kin_extruder.c
#
# Compiles the real C file with a small shim and compares it with a numeric
# integration of the same formula.  Needs gcc; run:
#   python3 test/pressure_advance/test_flow_curve.py
import ctypes, math, os, shutil, subprocess, sys, tempfile, unittest

HERE = os.path.dirname(os.path.abspath(__file__))
CHELPER = os.path.join(HERE, '..', '..', 'klippy', 'chelper')
SHIM = r'''
#include "kin_extruder.c"
double shim_pos(struct stepper_kinematics *sk, struct trapq *tq, double t)
{
    struct move *m;
    trapq_check_sentinels(tq);
    list_for_each_entry(m, &tq->moves, node)
        if (t >= m->print_time && t < m->print_time + m->move_t)
            return sk->calc_position_cb(sk, m, t - m->print_time);
    return -1e9;
}
int shim_params(struct stepper_kinematics *sk)
{
    struct extruder_stepper *es = container_of(sk, struct extruder_stepper, sk);
    struct pa_params *pa; int n = 0;
    list_for_each_entry(pa, &es->pa_list, node) n++;
    return n * 100 + es->num_curves;
}
void shim_flushed(struct stepper_kinematics *sk, double t)
{ sk->last_flush_time = t; }
'''
D = ctypes.c_double
P = ctypes.c_void_p
SMOOTH = .040
AREA = math.pi * 1.75**2 / 4.
# (duration, start velocity, accel, extrudes with X/Y)
MOVES = [(.3, 0., 0., 0), (.01, 0., 415., 1), (.2, 4.15, 0., 1),
         (.008, 4.15, -415., 1), (.05, .83, 0., 1), (.015, .83, 415., 1),
         (.1, 7.055, 0., 1), (.017, 7.055, -415., 1), (.02, 0., -1500., 0),
         (.02, -30., 1500., 0), (.1, 0., 0., 0), (.01, 0., 415., 1),
         (.4, 4.15, 0., 1), (.3, 0., 0., 0)]


def build():
    tmp = tempfile.mkdtemp()
    c = os.path.join(tmp, 'shim.c')
    with open(c, 'w') as f:
        f.write(SHIM)
    so = os.path.join(tmp, 'shim.so')
    subprocess.check_call(
        ['gcc', '-Wall', '-Werror', '-g', '-O2', '-shared', '-fPIC', '-I',
         CHELPER, '-o', so, c, os.path.join(CHELPER, 'trapq.c'),
         os.path.join(CHELPER, 'pyhelper.c'), '-lm'])
    lib = ctypes.CDLL(so)
    lib.shim_pos.restype = D
    lib.shim_pos.argtypes = [P, P, D]
    lib.extruder_stepper_alloc.restype = lib.trapq_alloc.restype = P
    lib.shim_params.argtypes = lib.extruder_stepper_free.argtypes = [P]
    lib.trapq_free.argtypes = [P]
    lib.shim_flushed.argtypes = [P, D]
    lib.trapq_append.argtypes = [P] + [D] * 13
    lib.extruder_set_pressure_advance.argtypes = [P, D, D, D]
    lib.extruder_set_pressure_advance_curve.argtypes = [P] + [D] * 6
    shutil.rmtree(tmp, ignore_errors=True)
    return lib


@unittest.skipUnless(shutil.which('gcc'), "needs gcc")
class FlowCurve(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.lib = build()

    def setUp(self):
        self.tq = self.lib.trapq_alloc()
        self.sks = []
        self.moves, t, pos = [], 0., 0.
        for dur, v, a, pa in MOVES:
            # cruise as "accel" too: one move for each row
            self.lib.trapq_append(self.tq, t, dur, 0., 0., pos, 0., 0., 1.,
                                  float(pa), 0., v, v + a * dur, a)
            self.moves.append((t, dur, v, a, pa, pos))
            pos += v * dur + .5 * a * dur * dur
            t += dur
        self.end = t

    def tearDown(self):
        for sk in self.sks:
            self.lib.extruder_stepper_free(sk)
        self.lib.trapq_free(self.tq)

    def sk(self):
        sk = self.lib.extruder_stepper_alloc()
        self.sks.append(sk)
        return sk

    def curve_sk(self, q_min, q_max, a, b, t=0.):
        sk = self.sk()
        self.lib.extruder_set_pressure_advance_curve(
            sk, t, q_min / AREA, q_max / AREA, a, b / AREA, SMOOTH)
        return sk

    def times(self, n=4001):
        lo, hi = .1, self.end - .1
        return [lo + (hi - lo) * i / (n - 1.) for i in range(n)]

    def at(self, t):
        for m in self.moves:
            if t < m[0] + m[1]:
                break
        x = t - m[0]
        return m[5] + m[2] * x + .5 * m[3] * x * x, m[2] + m[3] * x, m[4]

    def smoothed(self, t, n=20000):
        h, pos, vel, wt = SMOOTH / 2., 0., 0., 0.
        for i in range(n):
            x = -h + (i + .5) * 2. * h / n
            w = h - abs(x)
            p, v, pa = self.at(t + x)
            pos += w * p
            vel += w * v * pa
            wt += w
        return pos / wt, vel / wt

    def test_constant_curve_is_ordinary_pressure_advance(self):
        lin = self.sk()
        self.lib.extruder_set_pressure_advance(lin, 0., .05, SMOOTH)
        cur = self.curve_sk(3., 20., .05, 0.)
        for t in self.times():
            self.assertAlmostEqual(self.lib.shim_pos(lin, self.tq, t),
                                   self.lib.shim_pos(cur, self.tq, t), 9)

    def test_matches_a_numeric_integration(self):
        a, b, q0, q1 = .0243, .2071, 3., 15.
        sk = self.curve_sk(q0, q1, a, b)

        def advance(v):
            q, n = v * AREA, 2000
            s = 0.
            for i in range(n):
                x = min(max((i + .5) * q / n, q0), q1)
                s += (a + b / x) * q / n
            return s / AREA
        for t in self.times(61):
            p, v = self.smoothed(t)
            self.assertAlmostEqual(self.lib.shim_pos(sk, self.tq, t),
                                   p + advance(v), 4)

    def test_steady_flow_holds_the_integral(self):
        sk = self.curve_sk(3., 20., .0174, .0943)
        m = self.moves[2]
        t = m[0] + .1
        q = m[2] * AREA
        want = (.0174 + .0943 / 3.) * 3. + .0174 * (q - 3.) \
            + .0943 * math.log(q / 3.)
        self.assertAlmostEqual(
            self.lib.shim_pos(sk, self.tq, t) - self.at(t)[0], want / AREA, 9)

    def test_no_advance_on_retraction_and_travel(self):
        sk = self.curve_sk(3., 20., .0174, .0943)
        m = self.moves[10]
        t = m[0] + m[1] / 2.
        self.assertAlmostEqual(self.lib.shim_pos(sk, self.tq, t),
                               self.at(t)[0], 9)

    def test_continuous_where_the_parameters_change(self):
        # linear -> curve -> other curve -> linear, each at a move start
        sk = self.sk()
        self.lib.extruder_set_pressure_advance(sk, 0., .0525, SMOOTH)
        for i, c in ((4, (3., 20., .0243, .2071)), (5, (3., 8., .01, .09))):
            self.lib.extruder_set_pressure_advance_curve(
                sk, self.moves[i][0], c[0] / AREA, c[1] / AREA, c[2],
                c[3] / AREA, SMOOTH)
        self.lib.extruder_set_pressure_advance(sk, self.moves[7][0], .0525,
                                               SMOOTH)
        self.assertEqual(self.lib.shim_params(sk), 502)
        dt = 1e-5
        t, last = self.moves[2][0], None
        while t < self.moves[8][0] - SMOOTH:
            p = self.lib.shim_pos(sk, self.tq, t)
            if last is not None:
                self.assertLess(abs(p - last), 100. * dt)
            last = p
            t += dt

    def test_old_parameters_are_dropped(self):
        sk = self.curve_sk(3., 20., .0174, .0943)
        self.lib.extruder_set_pressure_advance(sk, 1., .05, SMOOTH)
        self.assertEqual(self.lib.shim_params(sk), 301)
        self.lib.shim_flushed(sk, 10.)
        self.lib.extruder_set_pressure_advance(sk, 10., .06, SMOOTH)
        self.assertEqual(self.lib.shim_params(sk) % 100, 0)


if __name__ == '__main__':
    unittest.main()
