// Copyright (c) geometry3Sharp contributors. Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Threading;
using g3;

namespace gs
{
    // Is an inset by a = |d| empty? It is where no point inside the input is farther than a from its surface, so where the largest inscribed ball has
    // a radius below a. A grid of cell h decides that only where the radius is below a - 0.866 h, and pays that resolution everywhere. This is a branch and bound on cubes
    // instead. With u the distance from the surface, a cube of half-diagonal R around c is done where
    //  - u(c) + R < a: u is 1-Lipschitz, so no point of the cube is farther than a;
    //  - c is outside and u(c) >= R: the surface does not meet the cube, all of it is outside;
    //  - sum w_i d_i < a at its 8 corners, for some triangles with distances d_i and weights w_i >= 0 of sum 1. u is at most every d_i, so at most that sum, and the
    //    sum is convex (the distance from a convex set is), so its largest value in the cube is at a corner. Between two parallel faces the sum with 1/2 and 1/2 is half the thickness
    //    everywhere: a few cubes decide what the first rule needs very many for. Any weights give a valid bound; those used make the gradients of the d_i cancel.
    // Else the cube is split in 8. A centre inside with u(c) > a is a part that is left: no proof. What this cannot decide goes on to the grids. (#3201)
    public partial class MeshOffset
    {
        /// <summary> (internal) cubes that the emptiness proof of the last Compute() looked at </summary>
        internal long EmptyProofEvaluations;
        /// <summary> (internal) the last Compute() ended with Status.Empty by the proof on cubes, not by a grid </summary>
        internal bool EmptyByCubes;
        /// <summary> (tests) without the proof on cubes on this thread: the grids alone decide, as before </summary>
        [ThreadStatic] internal static bool SkipCubeProofForTests;

        // at most this many cubes, and at most twice the nodes of the grid that found nothing (a 32nd of those of the retry at a quarter of its cell); cubes not smaller than
        // |d| / 2^EmptyProofDepth: there the inset is empty by less than 0.1 % of |d|
        internal const long EmptyProofMaxEvaluations = 2000000;
        const int EmptyProofDepth = 10;

        /// <summary>
        /// (internal) true: no point inside the closed input of the tree is farther than ad from its surface (proven, with a margin for the rounding of the
        /// distances). false: such a point was found, or the limits were reached, or cancelled.
        /// </summary>
        internal static bool no_point_deeper_than(DMeshAABBTree3 tree, AxisAlignedBox3d box, double ad, Func<bool> cancelF, long maxEvaluations, bool parallel, ref long evaluations)
        {
            Vector3d mid = 0.5 * box.Min + 0.5 * box.Max;
            double half = 0.5 * box.MaxDim;
            if (!(half > 0) || !(ad > 0) || maxEvaluations < 1)
                return false;
            // the distances to the closest points and the centres are off by a few ulps of the coordinates
            double reach = half + Math.Max(mid.MaxAbs, half);
            double margin = 1e-12 * reach;
            double smallest = ad / (1 << EmptyProofDepth);
            var level = new List<Vector3d>() { mid };
            var next = new List<Vector3d>();
            for (long used = 0; level.Count > 0; half *= 0.5) {
                used += level.Count;
                if (half < smallest)
                    return false;
                evaluations += level.Count;
                double R = Math.Sqrt(3) * half * (1 + 1e-12), h = half;
                // each cube of the level by itself, so the order and the number of threads do not matter
                var verdict = new sbyte[level.Count];     // 0: done, 1: split, -1: a part is left here
                List<Vector3d> cubes = level;
                int found = 0;
                Action<int> examine = (i) => {
                    if (((i & 255) == 0 && cancelF()) || Volatile.Read(ref found) != 0) {
                        Volatile.Write(ref found, 1);
                        return;
                    }
                    verdict[i] = examine_cube(tree, cubes[i], h, R, ad, margin);
                    if (verdict[i] < 0)
                        Volatile.Write(ref found, 1);
                };
                if (parallel && level.Count >= 64) gParallel.ForEach(Interval1i.Range(level.Count), examine);
                else for (int i = 0; i < level.Count; ++i) examine(i);
                if (found != 0)
                    return false;
                next.Clear();
                long splits = 0;
                for (int i = 0; i < level.Count; ++i)
                    if (verdict[i] > 0)
                        ++splits;
                if (used + 8 * splits > maxEvaluations)
                    return false;
                for (int i = 0; i < level.Count; ++i)
                    if (verdict[i] > 0)
                        for (int k = 0; k < 8; ++k)
                            next.Add(corner(level[i], 0.5 * half, k));
                var t = level; level = next; next = t;
            }
            return true;
        }

        static sbyte examine_cube(DMeshAABBTree3 tree, Vector3d c, double half, double R, double ad, double margin)
        {
            // (not the root of the squared distance of FindNearestTriangle: until #3898 that cancelled near the surface and could be some 1e-8 of a triangle's size too small)
            tree.FindNearestTriangleByClosestPoint(c, out double u);
            if (u + R + margin < ad)
                return 0;
            bool clear = u >= R + margin;
            if (clear || u > ad) {
                bool inside = tree.IsInside(c);
                if (inside && u > ad)
                    return -1;
                if (!inside && clear)
                    return 0;
            }
            if (R <= ad && weighted_distances_below(tree, c, half, ad - margin))
                return 0;
            return 1;
        }

        // the third rule: a weighted sum of the distances from the triangles nearest to the centre and to the corners is below the limit at the 8 corners
        static bool weighted_distances_below(DMeshAABBTree3 tree, Vector3d c, double half, double limit)
        {
            var tri = new int[9];
            int n = 0;
            for (int k = 0; k < 9; ++k) {
                int t = tree.FindNearestTriangle(k == 8 ? c : corner(c, half, k), out _);
                bool known = t == DMesh3.InvalidID;
                for (int i = 0; i < n && !known; ++i)
                    known = tri[i] == t;
                if (!known)
                    tri[n++] = t;
            }
            if (n < 2)
                return false;
            // the gradients of the distances at the centre
            var w = new double[9];
            var g = new Vector3d[9];
            Vector3d sum = Vector3d.Zero;
            for (int i = 0; i < n; ++i) {
                Vector3d v = c - nearest_point(tree.Mesh, tri[i], c);
                double length = v.Length;
                g[i] = length > 0 ? v / length : Vector3d.Zero;
                w[i] = 1.0 / n;
                sum += w[i] * g[i];
            }
            // the weights: minimise |sum w g| by moving weight between pairs. Where it gets 0 the sum of the distances is flat to first order, and the value at the
            // corners is at most second order in R above that at the centre
            for (int sweep = 0; sweep < 12; ++sweep)
                for (int i = 0; i < n; ++i)
                    for (int j = 0; j < i; ++j) {
                        Vector3d e = g[i] - g[j];
                        double curve = e.LengthSquared;
                        if (!(curve > 0))
                            continue;
                        double move = Math.Max(-w[i], Math.Min(w[j], -sum.Dot(e) / curve));
                        w[i] += move; w[j] -= move;
                        sum += move * e;
                    }
            double total = 0;
            for (int i = 0; i < n; ++i)
                total += w[i] = Math.Max(0, w[i]);
            if (!(total > 0))
                return false;
            for (int k = 0; k < 8; ++k) {
                Vector3d p = corner(c, half, k);
                double d = 0;
                for (int i = 0; i < n; ++i)
                    if (w[i] > 0)
                        d += w[i] * p.Distance(nearest_point(tree.Mesh, tri[i], p));
                if (!(d < limit * total))
                    return false;
            }
            return true;
        }

        static Vector3d corner(Vector3d c, double half, int k)
        {
            return new Vector3d(c.x + ((k & 1) != 0 ? half : -half), c.y + ((k & 2) != 0 ? half : -half), c.z + ((k & 4) != 0 ? half : -half));
        }

        static Vector3d nearest_point(DMesh3 mesh, int t, Vector3d p)
        {
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            mesh.GetTriVertices(t, ref a, ref b, ref c);
            var q = new DistPoint3Triangle3(p, new Triangle3d(a, b, c));
            q.GetSquared();
            return q.TriangleClosest;
        }
    }
}
