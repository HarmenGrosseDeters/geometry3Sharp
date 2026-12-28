// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary>
    /// The self-join for many long thin triangles in different directions (#4050): the box of one covers much of the mesh, so nearly
    /// every pair of boxes overlaps. Each long triangle gets several boxes, one per slab along the longest side of its box (spatial
    /// splits, Ernst and Greiner, Early Split Clipping for Bounding Volume Hierarchies, 2007), and the join runs over these.
    ///
    /// Soundness (the pairs are those of the join over whole boxes). The exact test decides every pair, so only the candidates
    /// matter: every two triangles with a common point P must have two boxes that overlap. Let B be the computed box of a
    /// triangle, [min, max] its side along the chosen axis and k the number of slabs. Slab s ends at min, at
    /// min + (max - min) (s / k) for 0 &lt; s &lt; k and at max; neighbours share the computed number and rounding is monotone, so
    /// the slabs cover [min, max] without a gap and P lies in one of them. The part of a triangle in a slab is the convex hull
    /// of the corners in the slab and of the points where edges cross its two ends, so the box of these points holds P. A corner
    /// is exact. A crossing point u + (v - u) t with t = (x - u_a) / (v_a - u_a), x strictly between the ends u_a and v_a of the
    /// edge: t is in [0, 1] with a relative error below 4 ulp(1) (two differences and a quotient), and every coordinate of the
    /// computed point is within 16 ulp(1) m of the exact one, m the largest magnitude of a coordinate of the box; the box of
    /// the part is widened by that. Outside 1e-100 &lt; m &lt; 1e100, where a product could underflow or a difference overflow,
    /// every slab takes the whole box. Which slabs exist, and how many, changes the time only.
    ///
    /// Each pair of triangles is reported once, from its first overlapping pair of boxes (First), and the list is sorted
    /// afterwards, so the result does not depend on the threads.
    /// </summary>
    internal sealed class SplitBoxPairs
    {
        internal const int MaxPieces = 128;
        // the boxes of all triangles together, which bounds the memory (about 150 bytes each while the tree is built)
        internal const int MaxBoxes = 6144000;      // 48,000 triangles at MaxPieces
        // the split is for boxes that overlap a large share of the others: at least this share of the sampled pairs
        const double MinOverlapShare = 0.02;
        const int Sample = 256;
        // one more piece per this many heights of the triangle in its longest edge
        const double HeightsPerPiece = 16;

        [ThreadStatic] internal static bool DisableOnThisThread;
        // for a test whose count runs on a thread of its own and needs the slow join (it runs while no other test does)
        internal static volatile bool DisabledForTests;
        [ThreadStatic] internal static long Activations;

        public readonly TriangleBoxTree Tree;
        /// <summary> the triangle of each box of the tree (an index of getTri) </summary>
        public readonly int[] Triangle;
        readonly OutlierBoxPartition.GetTriangleDelegate getTri;
        readonly int[] start;       // the boxes of triangle i: start[i] up to start[i + 1]

        /// <summary> null where the triangles are not long enough to gain: fewer than 4 boxes per triangle on average </summary>
        internal static SplitBoxPairs TryBuild(List<AxisAlignedBox3d> triangleBoxes, OutlierBoxPartition.GetTriangleDelegate getTri,
            System.Threading.CancellationToken cancel)
        {
            int n = triangleBoxes.Count;
            if (DisableOnThisThread || DisabledForTests || n < CloseLayerPairs.MinTriangles || n > MaxBoxes / 4)
                return null;
            int m = Math.Min(Sample, n);
            long overlaps = 0;
            for (int i = 0; i < m; ++i) {
                AxisAlignedBox3d x = triangleBoxes[ExactMeshAlignedBoxes.sample_index(i, m, n)];
                for (int j = i + 1; j < m; ++j)
                    if (x.Intersects(triangleBoxes[ExactMeshAlignedBoxes.sample_index(j, m, n)]))
                        overlaps++;
            }
            if (overlaps < MinOverlapShare * (m * (long)(m - 1) / 2))
                return null;
            var start = new int[n + 1];
            var count = new int[n];
            long total = 0;
            for (int i = 0; i < n; ++i) {
                getTri(i, out Vector3d a, out Vector3d b, out Vector3d c);
                total += count[i] = pieces(a, b, c);
            }
            if (total < 4L * n)
                return null;
            double keep = total > MaxBoxes ? (double)(MaxBoxes - n) / total : 1;
            for (int i = 0; i < n; ++i)
                start[i + 1] = start[i] + (keep < 1 ? Math.Max(1, (int)(count[i] * keep)) : count[i]);
            // (null if cancelled: the caller asks the token before it goes on)
            var split = new SplitBoxPairs(n, start, getTri, cancel);
            if (cancel.IsCancellationRequested)
                return null;
            Activations++;
            return split;
        }

        SplitBoxPairs(int n, int[] start, OutlierBoxPartition.GetTriangleDelegate getTri, System.Threading.CancellationToken cancel)
        {
            this.start = start;
            this.getTri = getTri;
            Triangle = new int[start[n]];
            var all = new List<AxisAlignedBox3d>(start[n]);
            var p = new Vector3d[3];
            for (int i = 0; i < n; ++i) {
                if ((i & 1023) == 0 && cancel.IsCancellationRequested)
                    return;
                getTri(i, out p[0], out p[1], out p[2]);
                int k = start[i + 1] - start[i];
                for (int s = 0; s < k; ++s) {
                    Triangle[start[i] + s] = i;
                    all.Add(piece_box(p, s, k));
                }
            }
            Tree = new TriangleBoxTree(all);
        }

        static int pieces(Vector3d a, Vector3d b, Vector3d c)
        {
            double longest = Math.Max((b - a).LengthSquared, Math.Max((c - b).LengthSquared, (a - c).LengthSquared));
            double area2 = (b - a).Cross(c - a).Length;     // (length times height)
            double k = longest / (HeightsPerPiece * area2);
            return k > MaxPieces ? MaxPieces : k > 1 ? (int)Math.Ceiling(k) : 1;
        }

        // The box of the part of the triangle in slab s of k along the longest side of its box. The slabs share their ends (the
        // same computed number), and the first and last end are those of the box. The part is the convex hull of the corners in
        // the slab and of the points where edges cross its ends; a crossing point is interpolated with t in [0, 1], three rounded
        // operations for t and two for each coordinate, so its error is below 16 units in the last place of the largest
        // magnitude of a coordinate, which widens the box.
        static AxisAlignedBox3d piece_box(Vector3d[] p, int s, int k)
        {
            var box = new AxisAlignedBox3d(p[0]); box.Contain(p[1]); box.Contain(p[2]);
            double m = Math.Max(Math.Abs(box.Min.x), Math.Max(Math.Abs(box.Min.y), Math.Abs(box.Min.z)));
            m = Math.Max(m, Math.Max(Math.Abs(box.Max.x), Math.Max(Math.Abs(box.Max.y), Math.Abs(box.Max.z))));
            // (the bound below is relative: not for coordinates whose products could underflow or whose differences overflow)
            if (k == 1 || !(m > 1e-100 && m < 1e100))
                return box;
            Vector3d size = box.Max - box.Min;
            int axis = size.x >= size.y && size.x >= size.z ? 0 : size.y >= size.z ? 1 : 2;
            double min = box.Min[axis], max = box.Max[axis];
            double lo = s == 0 ? min : min + (max - min) * ((double)s / k);
            double hi = s == k - 1 ? max : min + (max - min) * ((double)(s + 1) / k);
            var part = AxisAlignedBox3d.Empty;
            for (int i = 0; i < 3; ++i) {
                Vector3d u = p[i], v = p[(i + 1) % 3];
                double cu = u[axis], cv = v[axis];
                if (cu >= lo && cu <= hi)
                    part.Contain(u);
                for (int end = 0; end < 2; ++end) {
                    double x = end == 0 ? lo : hi;
                    if ((cu < x && x < cv) || (cv < x && x < cu))
                        part.Contain(u + (v - u) * ((x - cu) / (cv - cu)));
                }
            }
            part.Expand(m * (16 * MathUtil.Epsilon));
            return part;
        }

        /// <summary> is (i, j) (boxes of two triangles) the first overlapping pair of the boxes of these triangles? </summary>
        public bool First(int i, int j)
        {
            int a = Triangle[i], b = Triangle[j];
            if (a > b) { int t = a; a = b; b = t; t = i; i = j; j = t; }
            var p = new Vector3d[3];
            getTri(b, out p[0], out p[1], out p[2]);
            int kb = start[b + 1] - start[b];
            var other = new AxisAlignedBox3d[kb];
            for (int q = 0; q < kb; ++q)
                other[q] = piece_box(p, q, kb);
            getTri(a, out p[0], out p[1], out p[2]);
            for (int r = start[a]; r <= i; ++r) {
                AxisAlignedBox3d x = piece_box(p, r - start[a], start[a + 1] - start[a]);
                for (int q = 0, e = r == i ? j - start[b] : kb; q < e; ++q)
                    if (x.Intersects(other[q]))
                        return false;
            }
            return true;
        }
    }
}
