// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Concurrent;
using System.Collections.Generic;

namespace g3
{
    // placing a vertex by the quadratic error function
    public partial class DualContouring
    {
        /// <summary> solve the QEF of one cell with the eigen solver of the caller (a 3x3 solver with 64 iterations, used by one thread at a time; Solve resets it, so it can serve any number of calls) </summary>
        internal Vector3d solve_qef(SymmetricEigenSolver solver, Vector3d cellMin, double cellSize, List<int> edges, Vector3d[] points, Vector3d[] normals, out Vector3d massPoint, out Vector3d planeNormal, out bool isFeature, double marginSize = -1)
        {
            // marginSize: the length QEFCellMargin is relative to (default the cell size). A block of merged cells passes the size of one
            // cell, so a feature on the block's boundary (a box face on a grid plane) is not pushed 1 % of the block inside (#1598).
            double marginBase = marginSize >= 0 ? marginSize : cellSize;
            Vector3d mass = Vector3d.Zero;
            foreach (int ci in edges)
                mass += points[ci];
            mass /= edges.Count;

            double[] A = new double[9];
            Vector3d b = Vector3d.Zero;
            foreach (int ci in edges) {
                Vector3d n = normals[ci];
                double d = n.Dot(points[ci] - mass);
                for (int r = 0; r < 3; ++r)
                    for (int c = 0; c < 3; ++c)
                        A[3 * r + c] += n[r] * n[c];
                b += d * n;
            }

            solver.Solve(A, SymmetricEigenSolver.SortType.Decreasing);
            double[] evals = solver.GetEigenvalues();
            Vector3d x = Vector3d.Zero;
            double maxEval = Math.Max(evals[0], MathUtil.Epsilon);
            for (int c = 0; c < 3; ++c) {
                if (evals[c] < QEFEigenTolerance * maxEval)
                    continue;
                double[] ev = solver.GetEigenvector(c);
                Vector3d e = new Vector3d(ev[0], ev[1], ev[2]);
                x += (e.Dot(b) / evals[c]) * e;
            }
            // the fallback for resolving self-intersections: on the dominant plane only (rank 1), so the
            // vertex stays on one of the input surfaces
            {
                double[] ev0 = solver.GetEigenvector(0);
                Vector3d e0 = new Vector3d(ev0[0], ev0[1], ev0[2]);
                Vector3d x1 = (evals[0] > MathUtil.Epsilon) ? (e0.Dot(b) / evals[0]) * e0 : Vector3d.Zero;
                Vector3d cmin = cellMin + QEFCellMargin * marginBase * Vector3d.One, cmax = marginSize >= 0 ? cellMin + cellSize * Vector3d.One - QEFCellMargin * marginBase * Vector3d.One : cellMin + (1 - QEFCellMargin) * cellSize * Vector3d.One;
                massPoint = mass + x1;
                planeNormal = (evals[0] > MathUtil.Epsilon) ? e0.Normalized : Vector3d.Zero;
                for (int c = 0; c < 3; ++c)
                    massPoint[c] = MathUtil.Clamp(massPoint[c], cmin[c], cmax[c]);
            }
            int rank = 0;
            for (int c = 0; c < 3; ++c)
                if (evals[c] >= QEFEigenTolerance * maxEval) rank++;
            isFeature = rank >= 2;

            // the vertex must stay in the cell, otherwise faces can fold over. Clamping the solution per
            // coordinate moves it off the planes (a corner of the input outside the cell would pull the
            // vertex off the edge leading to it): minimize the QEF over the cell instead. It is convex, so
            // the minimum is the best feasible one of the unconstrained solution and the solutions with
            // 1, 2 or 3 coordinates fixed at the cell bounds (faces, edges, corners of the cell).
            // (slightly inside: vertices of neighbouring cells on their common face would coincide)
            double margin = QEFCellMargin * marginBase;
            Vector3d lo = cellMin - mass + margin * Vector3d.One, hi = lo + (cellSize - 2 * margin) * Vector3d.One;
            double eps = 1e-9 * cellSize;
            if (inside(x, lo, hi, eps))
                return mass + x;
            double[] Am = A;
            double evalTol = QEFEigenTolerance * maxEval;
            Vector3d best = Vector3d.Zero;
            double bestErr = double.MaxValue;
            // fixed[c]: -1 free, 0 at lo, 1 at hi
            int[] fixedState = new int[3];
            for (int code = 1; code < 27; ++code) {
                int t = code;
                for (int c = 0; c < 3; ++c) { fixedState[c] = (t % 3) - 1; t /= 3; }
                Vector3d y;
                if (solve_restricted(Am, b, fixedState, lo, hi, evalTol, out y) == false || inside(y, lo, hi, eps) == false)
                    continue;
                double err = qef_error(Am, b, y);
                // ties within rounding (err is a squared length: relative to the cell, not absolute, so that
                // the choice does not depend on the scale of the input; its terms reach about cellSize^2 per
                // plane, so the window lies clearly above their rounding)
                double tie = 1e-12 * (cellSize * cellSize * edges.Count + Math.Abs(err));
                if (err < bestErr - tie || (Math.Abs(err - bestErr) <= tie && y.LengthSquared < best.LengthSquared)) {
                    bestErr = err; best = y;
                }
            }
            if (bestErr == double.MaxValue) {
                for (int c = 0; c < 3; ++c)
                    best[c] = MathUtil.Clamp(x[c], lo[c], hi[c]);
            }
            return mass + best;
        }

        static bool inside(Vector3d y, Vector3d lo, Vector3d hi, double eps)
        {
            return y.x >= lo.x - eps && y.x <= hi.x + eps && y.y >= lo.y - eps && y.y <= hi.y + eps && y.z >= lo.z - eps && y.z <= hi.z + eps;
        }

        // y^T A y - 2 b.y (the QEF up to a constant)
        static double qef_error(double[] A, Vector3d b, Vector3d y)
        {
            double e = 0;
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 3; ++c)
                    e += y[r] * A[3 * r + c] * y[c];
            return e - 2 * b.Dot(y);
        }

        // minimize the QEF with the coordinates in fixedState (0 = lo, 1 = hi) fixed: A_FF y_F = b_F - A_FX y_X,
        // solved with a truncated eigen decomposition (directions the planes do not constrain stay at the
        // mass point, ie 0)
        static bool solve_restricted(double[] A, Vector3d b, int[] fixedState, Vector3d lo, Vector3d hi, double evalTol, out Vector3d y)
        {
            y = Vector3d.Zero;
            int[] free = new int[3];
            int nf = 0;
            for (int c = 0; c < 3; ++c) {
                if (fixedState[c] < 0) free[nf++] = c;
                else y[c] = (fixedState[c] == 0) ? lo[c] : hi[c];
            }
            if (nf == 0)
                return true;
            double[] r = new double[nf];
            for (int i = 0; i < nf; ++i) {
                int fi = free[i];
                double v = b[fi];
                for (int c = 0; c < 3; ++c)
                    if (fixedState[c] >= 0) v -= A[3 * fi + c] * y[c];
                r[i] = v;
            }
            if (nf == 1) {
                double a = A[3 * free[0] + free[0]];
                y[free[0]] = (a > evalTol) ? r[0] / a : 0;
                return true;
            }
            if (nf == 2) {
                double a = A[3 * free[0] + free[0]], c2 = A[3 * free[1] + free[1]], bb = A[3 * free[0] + free[1]];
                // eigen decomposition of [[a, bb], [bb, c2]]
                double tr = 0.5 * (a + c2), det = Math.Sqrt(Math.Max(0, 0.25 * (a - c2) * (a - c2) + bb * bb));
                double l1 = tr + det, l2 = tr - det;
                Vector2d e1 = (Math.Abs(bb) > 1e-300) ? new Vector2d(l1 - c2, bb).Normalized : (a >= c2 ? Vector2d.AxisX : Vector2d.AxisY);
                Vector2d e2 = new Vector2d(-e1.y, e1.x);
                Vector2d rv = new Vector2d(r[0], r[1]), sol = Vector2d.Zero;
                if (l1 > evalTol) sol += (e1.Dot(rv) / l1) * e1;
                if (l2 > evalTol) sol += (e2.Dot(rv) / l2) * e2;
                y[free[0]] = sol.x; y[free[1]] = sol.y;
                return true;
            }
            return false;       // all free: the unconstrained solution, handled by the caller
        }
    }
}
