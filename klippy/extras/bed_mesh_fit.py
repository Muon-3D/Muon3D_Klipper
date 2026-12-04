# Scattered-point surface fit for bed_mesh
#
# Copyright (C) 2026  Muon3D
#
# This file may be distributed under the terms of the GNU GPLv3 license.
"""A thin-plate spline through bed probe points at their real X/Y.

bed_mesh builds its mesh from a rectangular grid of Z values. Some grid
nodes cannot be probed where they sit: a no_go_region drops them, or a
no_go_boundary_tolerance moves the probe to the region edge. This module
fits one smooth surface through every point that was probed, wherever it
was, and reads the grid off that surface.

The surface is

    z(x, y) = a0 + a1*x + a2*y + sum_i w_i * phi(|p - p_i|)

with phi(r) = r^2 log r. The plane term carries the bed tilt. The bending
term is the smoothest surface that passes through the points, and it fades
away from them, so outside the probed area the fit continues the plane.

smoothing = 0 passes exactly through every point. A small positive value
lets the fit pass near each point, which keeps probe noise from making the
surface ripple between points that sit close together. It is in units of
the normalised coordinates (the larger probed extent maps to 1).

Pure Python: the systems here are tens of points, and the module is
imported by bed_mesh on every Klipper start.
"""
import math


class FitError(Exception):
    pass


def _phi(r2):
    # r^2 log r, written with r^2 to skip the square root
    if r2 <= 0.:
        return 0.
    return 0.5 * r2 * math.log(r2)


def _solve(a, b):
    # Gaussian elimination with partial pivoting.  a is n x n, b is n.
    n = len(b)
    m = [list(row) + [bv] for row, bv in zip(a, b)]
    for col in range(n):
        piv = max(range(col, n), key=lambda r: abs(m[r][col]))
        if abs(m[piv][col]) < 1e-12:
            raise FitError("bed_mesh_fit: singular system (points collinear"
                           " or duplicated)")
        if piv != col:
            m[col], m[piv] = m[piv], m[col]
        pivrow = m[col]
        inv = 1. / pivrow[col]
        for r in range(col + 1, n):
            row = m[r]
            f = row[col] * inv
            if f == 0.:
                continue
            for c in range(col, n + 1):
                row[c] -= f * pivrow[c]
    x = [0.] * n
    for r in range(n - 1, -1, -1):
        row = m[r]
        s = row[n]
        for c in range(r + 1, n):
            s -= row[c] * x[c]
        x[r] = s / row[r]
    return x


def _collinear(pts):
    x0, y0 = pts[0][0], pts[0][1]
    far = max(pts, key=lambda p: (p[0] - x0) ** 2 + (p[1] - y0) ** 2)
    dx, dy = far[0] - x0, far[1] - y0
    length = math.sqrt(dx * dx + dy * dy)
    if length < 1e-6:
        return True
    return all(abs((p[0] - x0) * dy - (p[1] - y0) * dx) / length < 1e-3
               for p in pts)


class ThinPlateSpline:
    """Fit z over (x, y) from scattered points.

    points: list of (x, y, z).  Points closer than merge_dist (mm) are
    averaged into one, so a point probed twice does not make the system
    singular.
    """
    def __init__(self, points, smoothing=0., merge_dist=0.05):
        if smoothing < 0.:
            raise FitError("bed_mesh_fit: smoothing must be >= 0")
        pts = self._merge(points, merge_dist)
        if len(pts) < 3:
            raise FitError("bed_mesh_fit: at least 3 distinct points are"
                           " needed, got %d" % (len(pts),))
        if _collinear(pts):
            raise FitError("bed_mesh_fit: the points are on one line, so"
                           " they do not define a surface")
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        self._cx = (min(xs) + max(xs)) / 2.
        self._cy = (min(ys) + max(ys)) / 2.
        self._scale = max(max(xs) - min(xs), max(ys) - min(ys)) or 1.
        self.smoothing = smoothing
        self.points = pts
        self._nodes = [self._norm(p[0], p[1]) for p in pts]
        n = len(pts)
        size = n + 3
        a = [[0.] * size for _ in range(size)]
        for i in range(n):
            xi, yi = self._nodes[i]
            for j in range(i + 1, n):
                xj, yj = self._nodes[j]
                v = _phi((xi - xj) ** 2 + (yi - yj) ** 2)
                a[i][j] = a[j][i] = v
            a[i][i] = smoothing
            a[i][n] = a[n][i] = 1.
            a[i][n + 1] = a[n + 1][i] = xi
            a[i][n + 2] = a[n + 2][i] = yi
        b = [p[2] for p in pts] + [0., 0., 0.]
        sol = _solve(a, b)
        self._w = sol[:n]
        self._a = sol[n:]

    @staticmethod
    def _merge(points, merge_dist):
        out = []
        md2 = merge_dist * merge_dist
        for p in points:
            x, y, z = float(p[0]), float(p[1]), float(p[2])
            for q in out:
                if (q[0] - x) ** 2 + (q[1] - y) ** 2 <= md2:
                    q[2] += z
                    q[3] += 1
                    break
            else:
                out.append([x, y, z, 1])
        return [(q[0], q[1], q[2] / q[3]) for q in out]

    def _norm(self, x, y):
        return ((x - self._cx) / self._scale, (y - self._cy) / self._scale)

    def __call__(self, x, y):
        u, v = self._norm(x, y)
        a0, a1, a2 = self._a
        z = a0 + a1 * u + a2 * v
        for (xi, yi), w in zip(self._nodes, self._w):
            z += w * _phi((u - xi) ** 2 + (v - yi) ** 2)
        return z

    def residuals(self):
        # measured minus fitted, per merged point (all 0 when smoothing=0)
        return [p[2] - self(p[0], p[1]) for p in self.points]

    def plane(self):
        # The plane term in machine units: z = c + gx*x + gy*y
        a0, a1, a2 = self._a
        gx = a1 / self._scale
        gy = a2 / self._scale
        return (a0 - gx * self._cx - gy * self._cy, gx, gy)

    def nearest_distance(self, x, y):
        return min(math.sqrt((p[0] - x) ** 2 + (p[1] - y) ** 2)
                   for p in self.points)

    def sample_grid(self, xs, ys):
        # rows follow ys, columns follow xs (bed_mesh's z_matrix layout)
        return [[self(x, y) for x in xs] for y in ys]
