"""bed_mesh fills nodes it could not probe from a surface fit.

A grid node inside a no_go_region is dropped, and with
no_go_boundary_tolerance it is probed at the region edge instead. Both used
to be filled crudely: a dropped node from the 4 nearest probes (inverse
distance), which flattens the bed tilt, and a snapped node with the Z from
the edge, as if it had been measured at the node. Replayed against
bradawl's 40x40 bed maps (2 Dec 2026) the M1's 4x3 mesh was 135 um RMS
from the bed with the old fill and 24 um with the fit.

Now every probe goes into a thin-plate spline at its real X/Y
(bed_mesh_fit.py) and the node is read off it. extra_points adds probes
that only feed the fit, and fit_resample_count saves the fitted surface on
a denser grid.

    python3 test/bed_mesh/test_mesh_fit.py
"""
import collections
import math
import os
import sys
import unittest

KLIPPY = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                      '..', '..', 'klippy')
sys.path.insert(0, KLIPPY)

from extras import bed_mesh, bed_mesh_fit  # noqa: E402


def bed(x, y):
    # A tilted bed with a dome, roughly bradawl's: 1 mm/100 mm in x and
    # y and 0.15 mm of dome.
    return (0.0096 * x - 0.0126 * y
            + 0.15 * math.exp(-((x - 100.) ** 2 + (y - 95.) ** 2) / 4000.))


class TPSTest(unittest.TestCase):
    def test_plane_is_reproduced_everywhere(self):
        pts = [(x, y, 0.3 + 0.01 * x - 0.02 * y)
               for x, y in [(0, 0), (100, 0), (0, 80), (100, 80), (40, 30)]]
        tps = bed_mesh_fit.ThinPlateSpline(pts)
        for x, y in [(50, 40), (-30, 120), (250, -40)]:
            self.assertAlmostEqual(tps(x, y), 0.3 + 0.01 * x - 0.02 * y,
                                   places=9)
        c, gx, gy = tps.plane()
        self.assertAlmostEqual(gx, 0.01, places=9)
        self.assertAlmostEqual(gy, -0.02, places=9)

    def test_passes_through_every_point(self):
        pts = [(x, y, bed(x, y)) for x in (10, 47, 130, 190)
               for y in (13, 61, 176)]
        tps = bed_mesh_fit.ThinPlateSpline(pts)
        for x, y, z in pts:
            self.assertAlmostEqual(tps(x, y), z, places=9)
        self.assertLess(max(abs(r) for r in tps.residuals()), 1e-9)

    def test_smoothing_passes_near_the_points(self):
        pts = [(x, y, bed(x, y) + (0.02 if (x + y) % 2 else -0.02))
               for x in (10, 40, 70, 100, 130) for y in (13, 50, 90)]
        exact = bed_mesh_fit.ThinPlateSpline(pts)
        smooth = bed_mesh_fit.ThinPlateSpline(pts, smoothing=0.01)
        self.assertLess(max(abs(r) for r in exact.residuals()), 1e-9)
        self.assertGreater(max(abs(r) for r in smooth.residuals()), 1e-4)

    def test_collinear_and_too_few_points_are_refused(self):
        with self.assertRaises(bed_mesh_fit.FitError):
            bed_mesh_fit.ThinPlateSpline([(0, 0, 0), (10, 10, 1),
                                          (20, 20, 2)])
        with self.assertRaises(bed_mesh_fit.FitError):
            bed_mesh_fit.ThinPlateSpline([(0, 0, 0), (10, 0, 1),
                                          (10.01, 0.01, 1)])

    def test_repeated_point_is_averaged(self):
        pts = [(0, 0, 0.), (100, 0, 1.), (0, 100, 1.), (50, 50, 0.4),
               (50, 50, 0.6)]
        tps = bed_mesh_fit.ThinPlateSpline(pts)
        self.assertEqual(len(tps.points), 4)
        self.assertAlmostEqual(tps(50, 50), 0.5, places=9)


class PointListTest(unittest.TestCase):
    def test_parse(self):
        self.assertEqual(bed_mesh.parse_point_list("40,13/135, 13"),
                         [(40., 13.), (135., 13.)])
        self.assertEqual(bed_mesh.parse_point_list("\n40, 13\n135, 13\n"),
                         [(40., 13.), (135., 13.)])
        self.assertEqual(bed_mesh.parse_point_list(" none "), [])
        self.assertEqual(bed_mesh.parse_point_list(""), [])
        for bad in ("40", "40,13,2", "a,b"):
            with self.assertRaises(ValueError):
                bed_mesh.parse_point_list(bad)


# M1 [bed_mesh] (core/M1/core.cfg)
MESH_MIN, MESH_MAX = (10., 13.), (190., 176.)
NOTCH = ([45., 6.], [130., 32.])


class FakeProbeHelper:
    def update_probe_points(self, points, min_points):
        self.points = points


class FakeGcode:
    def error(self, msg):
        return AssertionError(msg)

    def respond_info(self, msg):
        pass


class FakeBedMesh:
    def __init__(self):
        self.mesh = None

    def set_mesh(self, mesh):
        self.mesh = mesh


Pos = collections.namedtuple('Pos', 'bed_x bed_y bed_z')


def make_calibrate(tolerance=0., extra=(), resample=None, smoothing=0.):
    pm = bed_mesh.ProbeManager.__new__(bed_mesh.ProbeManager)
    pm.zero_ref_pos = None
    pm.zref_mode = bed_mesh.ZrefMode.DISABLED
    pm.no_go_regions = [NOTCH]
    pm.no_go_boundary_tolerance = tolerance
    # core/M1/core.cfg: travel at 3, a leg over the notch needs 6
    pm.default_horizontal_move_z = 3.
    pm.no_go_traverse_z = 6.
    pm.no_go_route_clearance = 2.
    pm.faulty_regions = []
    pm.cfg_overshoot = pm.overshoot = 0.
    pm.orig_config = {"mesh_min": MESH_MIN, "mesh_max": MESH_MAX,
                      "radius": None, "origin": None}
    pm.base_points = []
    pm.canceled_points = set()
    pm.adjusted_points = {}
    pm.extra_points = []
    pm.extra_path_indices = []
    pm.extras_at_end = False
    pm.substitutes = collections.OrderedDict()
    pm.is_round = False
    pm.probe_helper = FakeProbeHelper()
    cal = bed_mesh.BedMeshCalibrate.__new__(bed_mesh.BedMeshCalibrate)
    cal.probe_mgr = pm
    cal.radius = cal.origin = None
    cal.mesh_min, cal.mesh_max = MESH_MIN, MESH_MAX
    cal.mesh_config = collections.OrderedDict(
        x_count=4, y_count=3, mesh_x_pps=2, mesh_y_pps=2, algo='lagrange',
        tension=.2)
    cal.fit_smoothing = smoothing
    cal.fit_resample = resample
    cal.extra_points = list(extra)
    cal.gcode = FakeGcode()
    cal.bedmesh = FakeBedMesh()
    cal._profile_name = None
    pm.generate_points(cal.mesh_config, MESH_MIN, MESH_MAX, None, None,
                       extra_points=extra)
    return cal


def run_mesh(cal, surface=bed):
    path = cal.probe_mgr.probe_helper.points
    cal.probe_finalize([Pos(x, y, surface(x, y)) for x, y in path])
    return cal.bedmesh.mesh


class FinalizeTest(unittest.TestCase):
    def test_dropped_node_follows_the_tilt(self):
        cal = make_calibrate()
        pm = cal.probe_mgr
        # (70, 13) and (130, 13) are in the notch and dropped
        self.assertEqual(sorted(pm.canceled_points), [1, 2])
        mesh = run_mesh(cal)
        m = mesh.get_probed_matrix()
        # The front row is a plane in x away from the dome: the fit
        # continues it, the old 4-nearest average did not.
        # The dome is narrower than the 60 x 81.5 mm grid, so the fit is
        # not exact; the 4-nearest average misses by ten times more.
        src = [(x, y, bed(x, y)) for x, y in pm.get_std_path()]
        for i, x in ((1, 70.), (2, 130.)):
            fit_err = abs(m[0][i] - bed(x, 13.))
            idw_err = abs(cal._estimate_point_z((x, 13.), src) - bed(x, 13.))
            self.assertLess(fit_err, 0.05,
                            "node %d: %.4f vs bed %.4f"
                            % (i, m[0][i], bed(x, 13.)))
            self.assertGreater(idw_err, 5 * fit_err)

    def test_measured_nodes_keep_their_value(self):
        cal = make_calibrate()
        m = run_mesh(cal).get_probed_matrix()
        xs = [10., 70., 130., 190.]
        ys = [13., 94.5, 176.]
        for j, y in enumerate(ys):
            for i, x in enumerate(xs):
                if j == 0 and i in (1, 2):
                    continue
                self.assertAlmostEqual(m[j][i], bed(x, y), places=5)

    def test_snapped_probe_is_fitted_where_it_was_taken(self):
        # Tolerance 20: (70, 13) is probed at the notch's top edge, y=32.
        # (130, 13) is on the notch's right edge and is probed where it is.
        cal = make_calibrate(tolerance=20.)
        pm = cal.probe_mgr
        self.assertEqual(pm.adjusted_points,
                         {1: (70., 32.), 2: (130., 13.)})
        m = run_mesh(cal).get_probed_matrix()
        # The node is at y=13, 19 mm in front of the probe: with ~1.3 mm
        # per 100 mm of y tilt the edge value is ~0.24 mm off the node.
        self.assertGreater(abs(bed(70., 32.) - bed(70., 13.)), 0.2)
        self.assertLess(abs(m[0][1] - bed(70., 13.)), 0.03)

    def test_extra_points_are_probed_on_the_way(self):
        # Harry, 4 Dec 2026: probing them after the grid sent the head
        # back across the bed. Each goes where it adds the least travel.
        extra = [(40., 32.), (135., 13.), (87.5, 37.), (100., 150.)]
        cal = make_calibrate(extra=extra)
        pm = cal.probe_mgr
        path = pm.probe_helper.points
        self.assertEqual(len(path), 10 + 4)
        self.assertEqual(sorted(path[i] for i in pm.extra_path_indices),
                         sorted(extra))
        grid = [p for i, p in enumerate(path)
                if i not in pm.extra_path_indices]
        self.assertEqual(grid, make_calibrate().probe_mgr.probe_helper.points)
        self.assertNotEqual(path[-4:], extra)

        def travel(pts):
            return sum(pm._leg_cost(a, b) for a, b in zip(pts, pts[1:]))
        self.assertLess(travel(path), travel(grid + extra) - 100.)
        # (100, 150) sits on the way along the back row
        i = path.index((100., 150.))
        self.assertEqual(path[i - 1][1], 176.)

    def test_m1_notch_points_are_probed_in_one_sweep(self):
        # Harry, 4 Dec 2026: the two in front of the notch were reached by
        # a dip from the middle row, because a leg clipping the notch was
        # costed as a lift over it. Legs now go round its corners, so the
        # back row takes all four in one pass.
        extra = [(40., 15.), (73., 35.), (102., 35.), (135., 15.)]
        pm = make_calibrate(extra=extra).probe_mgr
        path = pm.probe_helper.points
        self.assertEqual(path[:6], [(10., 13.), (40., 15.), (73., 35.),
                                    (102., 35.), (135., 15.), (190., 13.)])
        for a, b in zip(path, path[1:]):
            wps, length = pm.route_around_no_go(a, b)
            self.assertIsNotNone(length, "no route %r -> %r" % (a, b))

    def test_route_goes_round_the_notch_corners(self):
        pm = make_calibrate().probe_mgr
        # clear of the notch: straight
        self.assertEqual(pm.route_around_no_go((10., 13.), (10., 94.5)),
                         ([], 81.5))
        # clips its back left corner: one waypoint 2 mm off the corner
        wps, _d = pm.route_around_no_go((40., 15.), (73., 35.))
        self.assertEqual(wps, [(43., 34.)])
        # straight across it: round both front corners; the back ones are
        # outside the mesh area (y < 13)
        wps, d = pm.route_around_no_go((10., 13.), (190., 13.))
        self.assertEqual(wps, [(43., 34.), (132., 34.)])
        self.assertLess(d, 200.)
        pm.no_go_route_clearance = 0.
        self.assertEqual(pm.route_around_no_go((10., 13.), (190., 13.)),
                         (None, None))

    def test_travel_rounds_the_notch_at_travel_height(self):
        pm = make_calibrate().probe_mgr
        moves = []

        class Toolhead:
            def manual_move(self, coord, speed):
                moves.append(list(coord))
        pm.printer = type('P', (), {'lookup_object':
                                    lambda self, name: Toolhead()})()
        # From a tap at (10, 13), 0.2 mm up, to (190, 13), travel at 3
        self.assertTrue(pm._move_to_next_probe(
            [10., 13., 0.2], [190., 13., 3.], 400., 3., 10.))
        self.assertEqual([m[2] for m in moves], [3., 3., 3., 3.])
        self.assertEqual([tuple(m[:2]) for m in moves[1:3]],
                         [(43., 34.), (132., 34.)])
        # the first 10 mm of the first leg carries the lift
        self.assertAlmostEqual(math.hypot(moves[0][0] - 10.,
                                          moves[0][1] - 13.), 10.)
        # with routing off it lifts to no_go_traverse_z over the notch
        del moves[:]
        pm.no_go_route_clearance = 0.
        pm._move_to_next_probe([10., 13., 3.], [190., 13., 3.], 400., 3., 10.)
        self.assertEqual(moves, [[None, None, 6.], [190., 13., 3.],
                                 [None, None, 3.]])

    def test_extra_results_are_split_out_wherever_they_were_probed(self):
        extra = [(40., 13.), (135., 13.), (87.5, 37.)]
        cal = make_calibrate(extra=extra)
        path = cal.probe_mgr.probe_helper.points
        pos = [Pos(x, y, bed(x, y)) for x, y in path]
        grid, ext = cal.probe_mgr.split_extra_results(pos)
        self.assertEqual([(p.bed_x, p.bed_y) for p in ext],
                         [path[i] for i in cal.probe_mgr.extra_path_indices])
        self.assertEqual(len(grid), 10)
        # The rapid scan puts them at the end
        cal.probe_mgr.extras_at_end = True
        grid, ext = cal.probe_mgr.split_extra_results(pos)
        self.assertEqual(ext, pos[-3:])

    def test_extra_points_feed_the_fit(self):
        extra = [(40., 13.), (135., 13.), (87.5, 37.)]
        cal = make_calibrate(extra=extra)
        plain = run_mesh(make_calibrate()).get_probed_matrix()
        fitted = run_mesh(cal).get_probed_matrix()
        self.assertEqual(len(fitted), 3)
        self.assertEqual(len(fitted[0]), 4)
        for i, x in ((1, 70.), (2, 130.)):
            self.assertLessEqual(abs(fitted[0][i] - bed(x, 13.)),
                                 abs(plain[0][i] - bed(x, 13.)) + 1e-6)

    def test_extra_point_in_no_go_region_is_refused(self):
        with self.assertRaises(bed_mesh.BedMeshError):
            make_calibrate(extra=[(80., 20.)])
        with self.assertRaises(bed_mesh.BedMeshError):
            make_calibrate(extra=[(5., 20.)])

    def test_resample_saves_the_fit_on_a_denser_grid(self):
        cal = make_calibrate(extra=[(40., 13.), (135., 13.)],
                             resample=(12, 9))
        mesh = run_mesh(cal)
        m = mesh.get_probed_matrix()
        self.assertEqual((len(m[0]), len(m)), (12, 9))
        params = mesh.get_mesh_params()
        self.assertEqual(params['algo'], 'bicubic')
        self.assertEqual((params['min_x'], params['max_x']), (10., 190.))
        # A measured probe stays on the surface
        self.assertAlmostEqual(mesh.calc_z(190., 176.), bed(190., 176.),
                               places=4)

    def test_without_no_go_nodes_the_mesh_is_unchanged(self):
        cal = make_calibrate()
        cal.probe_mgr.no_go_regions = []
        cal.probe_mgr.generate_points(cal.mesh_config, MESH_MIN, MESH_MAX,
                                      None, None)
        m = run_mesh(cal).get_probed_matrix()
        self.assertAlmostEqual(m[0][1], bed(70., 13.), places=5)

    def test_fit_failure_falls_back_to_nearest_points(self):
        cal = make_calibrate()

        def fail(*args, **kw):
            raise bed_mesh_fit.FitError("forced")
        orig = bed_mesh_fit.ThinPlateSpline
        bed_mesh_fit.ThinPlateSpline = fail
        try:
            m = run_mesh(cal).get_probed_matrix()
        finally:
            bed_mesh_fit.ThinPlateSpline = orig
        self.assertIsNotNone(m[0][1])


if __name__ == '__main__':
    unittest.main()
