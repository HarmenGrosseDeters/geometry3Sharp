using System;
using g3;

namespace gs
{
    /// <summary>
    /// The share of an input's solid that an alpha wrap of it leaves out (MeshRobustRepair.RefuseWrapMissingVolume, #3494). A wrap encloses its input, so a
    /// point inside the input and outside the wrap is lost volume: the ball passed openings wider than alpha, and the wrap covers both sides of the surface.
    ///
    /// Inside the input is judged at the centers of Grid^3 cells of its bounding box. An open input with parts turned both ways has no exact inside, so a point
    /// counts only where three readings agree:
    /// - |generalized winding number| of the input as given above Winding,
    /// - the same for the oriented reference: between walls wound in mixed directions the two contradict each other,
    /// - at least half of the rays in Directions cross the input an odd number of times: the space between double walls gives an even number. Not asked
    ///   where the winding number is 1.5 or more (bodies in one another: an even number is right there).
    /// The rays are only shot from points outside the wrap. Measured on the 9 real files of #3494 that end in the wrap: 0 to 3.5 % for the right results, 75 to
    /// 96 % for the thin skins; the winding number alone gives 30 % for a right one.
    /// </summary>
    internal static class MeshRobustRepairWrapVolume
    {
        /// <summary> a wrap that leaves out more than this share is refused </summary>
        internal const double MaxMissingShare = 0.05;
        internal const double Winding = 0.6;
        internal const double NestedWinding = 1.5;
        internal const int Grid = 24;
        internal const int Directions = 32;

        /// <summary> the share (0 to 1); NaN if no sample is inside the input </summary>
        internal static double MissingShare(DMesh3 given, DMesh3 reference, DMesh3 wrap)
        {
            AxisAlignedBox3d box = MeshRepairMetrics.TriangleBounds(given);
            if (given.TriangleCount == 0 || wrap.TriangleCount == 0 || !(box.Volume > 0))
                return double.NaN;
            var givenTree = tree(given, box.Center);
            var referenceTree = ReferenceEquals(given, reference) ? givenTree : tree(reference, box.Center);
            var wrapTree = tree(wrap, box.Center);
            var rays = directions();
            const int n = Grid;
            Vector3d d = new Vector3d(box.Width / n, box.Height / n, box.Depth / n);
            var kept = new int[n];
            var missing = new int[n];
            // (counted per slab in parallel, summed in order: deterministic)
            gParallel.ForEach(Interval1i.Range(n), (i) => {
                for (int j = 0; j < n; ++j)
                    for (int k = 0; k < n; ++k) {
                        Vector3d q = new Vector3d(box.Min.x + (i + 0.5) * d.x, box.Min.y + (j + 0.5) * d.y, box.Min.z + (k + 0.5) * d.z);
                        double w = Math.Abs(givenTree.FastWindingNumber(q));
                        if (!(w > Winding))
                            continue;
                        if (referenceTree != givenTree && !(Math.Abs(referenceTree.FastWindingNumber(q)) > Winding))
                            continue;
                        if (wrapTree.FastWindingNumber(q) > 0.5)
                            kept[i]++;
                        else if (w >= NestedWinding || crossed_oddly(givenTree, q, rays))
                            missing[i]++;
                    }
            });
            long k0 = 0, m0 = 0;
            for (int i = 0; i < n; ++i) {
                k0 += kept[i];
                m0 += missing[i];
            }
            return k0 + m0 == 0 ? double.NaN : m0 / (double)(k0 + m0);
        }

        static bool crossed_oddly(DMeshAABBTree3 tree, Vector3d q, Vector3d[] rays)
        {
            int odd = 0;
            foreach (Vector3d r in rays)
                odd += tree.FindAllHitTriangles(new Ray3d(q, r)) & 1;
            return 2 * odd >= rays.Length;
        }

        // (builds the cache of the winding number before the parallel queries)
        internal static DMeshAABBTree3 tree(DMesh3 mesh, Vector3d at)
        {
            var t = new DMeshAABBTree3(mesh, true);
            t.FastWindingNumber(at);
            return t;
        }

        // evenly spread directions (Fibonacci sphere), none along an axis
        internal static Vector3d[] directions()
        {
            var r = new Vector3d[Directions];
            for (int i = 0; i < r.Length; ++i) {
                double z = 1 - 2 * (i + 0.5) / r.Length, f = i * Math.PI * (3 - Math.Sqrt(5)), s = Math.Sqrt(1 - z * z);
                r[i] = new Vector3d(s * Math.Cos(f), s * Math.Sin(f), z);
            }
            return r;
        }
    }
}
