using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace gs
{
    /// <summary>
    /// What is wrong with a repair result against its input as given, without a reading of the input that could be wrong itself (MeshRobustRepair.apply_reported decides by it which of two readings gave the
    /// better result): the larger of two shares.
    /// - Surface: the area of the input farther than the tolerance from the result and outside its solid (MeshRobustRepairLostArea). Not within Layer of the result where nothing is gone: a surface
    ///   that moved while its solid is still there, and an open sheet on top of another surface. A thin wall that is gone counts however near another surface is.
    /// - Solid: of the points at random in the input's box with a winding number above 0.9 in size, those outside the result. The size, because an input can be inside out. A point outside
    ///   the result counts only if at least half of 32 rays from it cross the input an odd number of times: between walls that run in mixed directions the winding number can be 1 where no
    ///   solid is. Added to them the points inside the result with a winding number below 0.1 in size and at most a quarter of such rays: space that the result fills, eg a hollow.
    /// - Where two solids that run the same way overlap, or between two walls of which one is inside the other, the winding number is 2 in size and the rays are even: a body in a body, or a hollow
    ///   whose wall is the wrong way round. The input does not say which, so by itself a result lacks nothing there, empty or solid. But the full reading may not empty what the plain one has solid
    ///   there: nestedSolid says where a result has to be solid, and one that has more than MaxShare of the solid empty there counts as lost (1), whatever it gains elsewhere.
    /// </summary>
    internal static class MeshRobustRepairLoss
    {
        /// <summary> a result with more than this share is not good enough </summary>
        internal const double MaxShare = 0.01;
        /// <summary> how near the result a surface may lie, as a share of the largest part's diagonal, for the question whether anything is gone there </summary>
        internal const double Layer = 1e-4;
        /// <summary> of two results that are both successes the second is taken if it has at most this part of the first one's share </summary>
        internal const double ClearlyBetter = 0.75;
        /// <summary> a success that lacks more than this share of the solid is refused where the other reading shows that a part is missing </summary>
        internal const double ClearlyLost = 0.05;
        const double Winding = 0.9, NestedWinding = 1.5, Empty = 0.1;
        const int Points = 1 << 14, Block = 256, Rays = 32;
        // (fewer wrong points say nothing: a point on the surface, of a solid that few points hit)
        const int MinPoints = 3;

        /// <summary> is a second result, a success with this loss, taken over the first one? Over a success only if it is clearly better, over a refusal (ok false) if it is good enough </summary>
        internal static bool IsBetter(bool ok, double loss, double lossAgain)
        {
            return lossAgain <= (ok ? ClearlyBetter * loss : MaxShare);
        }

        /// <summary> nestedSolid for the second result: where the first one is solid, if that is a success; over a refusal everywhere, as closed shells that run the same way are read (#2609) </summary>
        internal static Func<Vector3d, bool> HasToBeSolid(bool ok, DMesh3 first)
        {
            return ok ? MeshRepairMetrics.SolidInside(first) : (p) => true;
        }

        /// <summary>
        /// the second reading refuses its result because a part that is inside out is lost: does that count for the first result too, a success that lacks this share of the solid (Solid without filled)? Only if it
        /// clearly lacks something; else the refusal says more about the reading than about the result
        /// </summary>
        internal static bool RefusalStands(double lacking)
        {
            return lacking > ClearlyLost;
        }

        /// <summary>
        /// does the input run inward as a whole: of the random points in its box with a winding number above 1/2 in size, less than a tenth have a positive one? Not by the signed volume: the
        /// holes of an open input can turn its sign (78533 of Thingi10K: -9,787 against 7,591 points with 1 and 2,356 with -1)
        /// </summary>
        internal static bool RunsInward(DMesh3 given)
        {
            AxisAlignedBox3d box = MeshRepairMetrics.TriangleBounds(given);
            if (!(box.Volume > 0))
                return false;
            var tree = new DMeshAABBTree3(given, true);
            tree.FastWindingNumber(box.Center);
            var rnd = new Random(1);
            int inward = 0, outward = 0;
            for (int i = 0; i < Points / 4; ++i) {
                double w = tree.FastWindingFor(box.Min + new Vector3d(rnd.NextDouble() * box.Width, rnd.NextDouble() * box.Height, rnd.NextDouble() * box.Depth), 0.5);
                if (w < -0.5) ++inward;
                if (w > 0.5) ++outward;
            }
            return inward >= MinPoints && 9 * outward < inward;
        }

        /// <summary> the share (0 to 1). layer: Layer as a length (0: every surface farther than the tolerance counts). NaN counts as nothing measured, so as no loss: an input without area or box. Cancelled: 0 </summary>
        internal static double Share(DMesh3 given, DMesh3 result, double tolerance, Func<bool> cancelF, bool parallel = true, Func<Vector3d, bool> nestedSolid = null, double layer = 0)
        {
            if (given.TriangleCount == 0)
                return 0;
            if (result == null || result.TriangleCount == 0)
                return 1;
            double surface = Surface(given, result, tolerance, cancelF, parallel, layer);
            if (double.IsNaN(surface))
                return 0;
            // (of the first result only: is it good enough? Of the second one the solid counts too, where the surface alone would already say no)
            return surface > MaxShare && nestedSolid == null ? surface : Math.Max(surface, Solid(given, result, parallel, true, nestedSolid));
        }

        /// <summary> the part of Share that asks for the surface; NaN if cancelled </summary>
        internal static double Surface(DMesh3 given, DMesh3 result, double tolerance, Func<bool> cancelF, bool parallel, double layer)
        {
            double surface = 0;
            if (tolerance > 0) {
                MeshRobustRepairLostArea.Report rep = MeshRobustRepairLostArea.Measure(given, result, tolerance, parallel, cancelF, farthest: false);
                if (rep == null)
                    return double.NaN;
                if (rep.InputArea > 0 && rep.InputArea < double.PositiveInfinity)
                    surface = rep.LostOutsideArea / rep.InputArea;
                // (asked only where it can matter: it takes longer)
                if (surface > MaxShare && layer > tolerance) {
                    rep = MeshRobustRepairLostArea.Measure(given, result, tolerance, parallel, cancelF, true, layer, farthest: false);
                    if (rep == null)
                        return double.NaN;
                    surface = (rep.LostOutsideArea - rep.MovedArea - rep.LayerArea) / rep.InputArea;
                }
            }
            return surface;
        }

        /// <summary> what the result lacks of the input's solid and, with filled, fills of its empty space, as a share of that solid (0 if no point is in it). nestedSolid: see the class; null: nowhere </summary>
        internal static double Solid(DMesh3 given, DMesh3 result, bool parallel = true, bool filled = true, Func<Vector3d, bool> nestedSolid = null)
        {
            AxisAlignedBox3d box = MeshRepairMetrics.TriangleBounds(given);
            if (!(box.Volume > 0))
                return 0;
            var tree = new DMeshAABBTree3(given, true);
            tree.FastWindingNumber(box.Center);       // (builds its cache before the parallel queries)
            Func<Vector3d, bool> solid = MeshRepairMetrics.SolidInside(result);
            solid(box.Center);
            Vector3d[] rays = Directions();
            var wrong = new int[Points / Block];
            var all = new int[Points / Block];
            var emptied = new int[Points / Block];
            // (counts per block, summed in order: the same in parallel and in series)
            Action<int> count = (b) => {
                var rnd = new Random(1 + b);
                for (int i = 0; i < Block; ++i) {
                    Vector3d p = box.Min + new Vector3d(rnd.NextDouble() * box.Width, rnd.NextDouble() * box.Height, rnd.NextDouble() * box.Depth);
                    double w = Math.Abs(tree.FastWindingFor(p, Winding, NestedWinding, Empty));
                    bool inside = solid(p);
                    if (w > Winding) {
                        if (inside)
                            all[b]++;
                        else if (2 * crossed_oddly(tree, p, rays) >= Rays) {
                            all[b]++;
                            wrong[b]++;
                        } else if (w >= NestedWinding && nestedSolid != null && nestedSolid(p)) {
                            all[b]++;
                            emptied[b]++;
                        }
                    } else if (filled && w < Empty && inside && 4 * crossed_oddly(tree, p, rays) <= Rays)
                        wrong[b]++;
                }
            };
            if (parallel)
                gParallel.ForEach(Interval1i.Range(all.Length), count);
            else
                for (int b = 0; b < all.Length; ++b)
                    count(b);
            int n = 0, m = 0, e = 0;
            for (int b = 0; b < all.Length; ++b) {
                n += wrong[b];
                m += all[b];
                e += emptied[b];
            }
            if (e >= MinPoints && e > MaxShare * m)
                return 1;
            return n < MinPoints ? 0 : m == 0 ? 1 : n / (double)m;
        }

        // Winding numbers of the input, signed so that a solid has a positive one, that speak against a solid: below 0, but not of a part that is inside out (-1)
        const double Reversed = -MeshRobustRepairLostArea.SolidWinding;
        const int PartPoints = 1 << 10, MaxParts = 64;
        // (the middle of a wall that a grid loses, thinner than its cell, lies nearer to the surface than this share of the tolerance; that of a small hollow space does not)
        const double WallShare = 0.25;

        /// <summary>
        /// KeepExactOnLoss: does the result, or one of its parts, have more than MaxShare of its solid where fallback has none and the input's winding number speaks against one? A hollow space whose wall has holes and
        /// repeated triangles: the winding number in it is some -0.3 there, neither empty (0) nor solid (1). Not near the input's surface, within a share of tolerance: there lies a thin wall that the fallback lost
        /// </summary>
        internal static bool FillsEmpty(DMesh3 given, DMesh3 result, DMesh3 fallback, double tolerance)
        {
            var tree = new DMeshAABBTree3(given, true);
            tree.FastWindingNumber(Vector3d.Zero);
            Func<Vector3d, bool> inResult = MeshRepairMetrics.SolidInside(result), inFallback = MeshRepairMetrics.SolidInside(fallback);
            var boxes = new List<AxisAlignedBox3d>() { MeshRepairMetrics.TriangleBounds(result) };
            List<AxisAlignedBox3d> parts = part_bounds(result);
            if (parts.Count > 1)
                boxes.AddRange(parts);
            // (an input that runs inward as a whole has solid at -1)
            double sign = 0;
            for (int k = 0; k < boxes.Count; ++k) {
                Vector3d[] p = points_in(boxes[k], k == 0 ? Points / 4 : PartPoints, 1 + k);
                var w = new double[p.Length];
                var solid = new bool[p.Length];
                var only = new bool[p.Length];
                gParallel.ForEach(Interval1i.Range(p.Length), (i) => {
                    solid[i] = inResult(p[i]);
                    if (solid[i] == false)
                        return;
                    w[i] = tree.FastWindingNumber(p[i]);
                    only[i] = inFallback(p[i]) == false;
                });
                int n = 0, filled = 0, reversed = 0;
                double sum = 0;
                for (int i = 0; i < p.Length; ++i) {
                    n += solid[i] ? 1 : 0;
                    sum += solid[i] && only[i] == false ? w[i] : 0;
                }
                if (k == 0)
                    sign = sum < 0 ? -1 : 1;
                for (int i = 0; i < p.Length; ++i) {
                    if (only[i] && sign * w[i] <= Reversed)
                        ++reversed;
                    if (only[i] && sign * w[i] < 0 && sign * w[i] > Reversed && (tolerance > 0 == false || tree.FindNearestTriangle(p[i], WallShare * tolerance) == DMesh3.InvalidID))
                        ++filled;
                }
                // (more of it at about -1: a part that is inside out, with less near its holes)
                if (filled >= MinPoints && filled > MaxShare * n && filled > reversed)
                    return true;
            }
            return false;
        }

        // each triangle once: the winding number in a hollow space whose wall is stored twice is about -1, as in a part that is inside out.
        static DMesh3 without_repeats(DMesh3 given)
        {
            if (MeshRobustRepairRepeats.HasRepeats(given) == false)
                return given;
            var once = new DMesh3(given);
            MeshRobustRepairRepeats.Drop(once);
            return once;
        }

        /// <summary> KeepExactOnLoss: the share of OpenSpace up to which it does not count against a kept result (made-up shapes: from 0.059 on with a filled hollow space; one of 180 better results, too, has 0.052) </summary>
        internal const double MaxOpen = 0.05;
        /// <summary>
        /// KeepExactOnLoss: the solid of the result that fallback does not have, where the winding number of the input decides nothing (between -1/2 and 1/2) and its surface is not near (as in FillsEmpty): a hollow space with a badly
        /// damaged wall, or an opening closed another way. The share of the result's solid, and the largest share of one of its parts
        /// </summary>
        internal static double OpenSpace(DMesh3 given, DMesh3 result, DMesh3 fallback, double tolerance, out double largest)
        {
            var tree = new DMeshAABBTree3(without_repeats(given), true);
            tree.FastWindingNumber(Vector3d.Zero);
            Func<Vector3d, bool> inResult = MeshRepairMetrics.SolidInside(result), inFallback = MeshRepairMetrics.SolidInside(fallback);
            var boxes = new List<AxisAlignedBox3d>() { MeshRepairMetrics.TriangleBounds(result) };
            List<AxisAlignedBox3d> parts = part_bounds(result);
            if (parts.Count > 1)
                boxes.AddRange(parts);
            double whole = 0;
            largest = 0;
            for (int k = 0; k < boxes.Count; ++k) {
                Vector3d[] p = points_in(boxes[k], k == 0 ? Points / 4 : PartPoints, 1 + k);
                var solid = new bool[p.Length];
                var open = new bool[p.Length];
                gParallel.ForEach(Interval1i.Range(p.Length), (i) => {
                    solid[i] = inResult(p[i]);
                    if (solid[i] == false || inFallback(p[i]))
                        return;
                    open[i] = Math.Abs(tree.FastWindingNumber(p[i])) < 0.5 && (tolerance > 0 == false || tree.FindNearestTriangle(p[i], WallShare * tolerance) == DMesh3.InvalidID);
                });
                int n = solid.Count(b => b), o = open.Count(b => b);
                double share = o >= MinPoints ? o / (double)n : 0;
                if (k == 0)
                    whole = share;
                largest = Math.Max(largest, share);
            }
            return whole;
        }

        // of a part of the fallback's solid the result may lack this share where the input has a solid, too
        const double MaxEmptied = 0.2;

        /// <summary>
        /// KeepExactOnLoss: does the result lack more than MaxEmptied of the solid of one part of fallback, where the input has solid too? The shares over the whole do not see that of a small part. By three quarters of the rays (see the class; half of them can be odd in
        /// a hollow space whose wall has holes), as the
        /// winding number says nothing about a part whose triangles run both ways, and such a part is the one an exact result empties
        /// </summary>
        internal static bool EmptiesAPart(DMesh3 given, DMesh3 result, DMesh3 fallback)
        {
            var tree = new DMeshAABBTree3(given, true);
            Func<Vector3d, bool> inResult = MeshRepairMetrics.SolidInside(result), inFallback = MeshRepairMetrics.SolidInside(fallback);
            Vector3d[] rays = Directions();
            foreach (AxisAlignedBox3d box in part_bounds(fallback)) {
                Vector3d[] p = points_in(box, PartPoints, 1);
                var solid = new bool[p.Length];
                var emptied = new bool[p.Length];
                gParallel.ForEach(Interval1i.Range(p.Length), (i) => {
                    solid[i] = inFallback(p[i]);
                    emptied[i] = solid[i] && inResult(p[i]) == false && 4 * crossed_oddly(tree, p[i], rays) >= 3 * Rays;
                });
                int n = solid.Count(b => b), e = emptied.Count(b => b);
                if (e >= MinPoints && e > MaxEmptied * n)
                    return true;
            }
            return false;
        }

        // the boxes of the connected parts, the MaxParts largest
        static List<AxisAlignedBox3d> part_bounds(DMesh3 mesh)
        {
            var parts = new MeshConnectedComponents(mesh);
            parts.FindConnectedT();
            return parts.Components.Select(c => {
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                foreach (int t in c.Indices)
                    box.Contain(mesh.GetTriBounds(t));
                return box;
            }).OrderByDescending(b => b.DiagonalLength).Take(MaxParts).ToList();
        }

        static Vector3d[] points_in(AxisAlignedBox3d box, int n, int seed)
        {
            var rnd = new Random(seed);
            var p = new Vector3d[n];
            for (int i = 0; i < n; ++i)
                p[i] = box.Min + new Vector3d(rnd.NextDouble() * box.Width, rnd.NextDouble() * box.Height, rnd.NextDouble() * box.Depth);
            return p;
        }

        static int crossed_oddly(DMeshAABBTree3 tree, Vector3d p, Vector3d[] rays)
        {
            int odd = 0;
            foreach (Vector3d r in rays)
                odd += tree.FindAllHitTriangles(new Ray3d(p, r)) & 1;
            return odd;
        }

        // evenly spread directions (Fibonacci sphere), none along an axis
        internal static Vector3d[] Directions()
        {
            var d = new Vector3d[Rays];
            for (int i = 0; i < d.Length; ++i) {
                double z = 1 - 2 * (i + 0.5) / d.Length, f = i * Math.PI * (3 - Math.Sqrt(5)), s = Math.Sqrt(1 - z * z);
                d[i] = new Vector3d(s * Math.Cos(f), s * Math.Sin(f), z);
            }
            return d;
        }
    }
}
