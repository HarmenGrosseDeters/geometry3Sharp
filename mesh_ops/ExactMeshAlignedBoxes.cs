using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;

namespace g3
{
    /// <summary>
    /// Boxes of a mesh's triangles in a frame aligned to the mesh, for the self-pair searches (#2230 step 2). The long thin
    /// triangles of a tilted fan cap or cylinder wall have fat boxes on the world axes, so nearly every pair of boxes overlaps
    /// and a box join is quadratic; on the axes of the solid the same boxes are flat.
    ///
    /// Soundness. The frame is three fixed double vectors r_0, r_1, r_2; they need not be orthonormal, and how they were chosen
    /// does not matter. For a point p let L(p) = (r_0 . p, r_1 . p, r_2 . p) in exact arithmetic. L is linear, so L of a triangle
    /// lies in the box of L of its corners, and a common point p of two triangles gives a common point L(p) of their boxes. Each
    /// box here contains the exact box of L of the corners (Interval below), so two triangles with a common point have
    /// overlapping (closed) boxes: the candidate pairs are a superset of the pairs that meet, and the exact pair test that every
    /// search runs on its candidates gives the same pairs as with any other such boxes.
    ///
    /// Bound. The coordinate x~ = fl(fl(fl(a x) + fl(b y)) + fl(c z)) and the magnitude s~ (the same with absolute values) are
    /// those of TriangleSeparatingAxes, whose class comment derives |x~ - r . p| &lt;= 8u s~ + Tiny with room to spare
    /// (4u S + 4 2^-1075 is needed). The ends lo = fl(min x~ - m) and hi = fl(max x~ + m) are one more rounding each. It is at
    /// most u (|x~| + m), and |x~| &lt;= s~, so with m = 16u s~ + 2 Tiny, twice the margin there, it is covered. A value that
    /// is not finite gives no boxes at all (TryBuild returns null).
    /// </summary>
    internal static class ExactMeshAlignedBoxes
    {
        // below this the plain join is fast anyway
        internal const int MinTriangles = 1024;
        // the triangles looked at to choose the frame
        const int FrameSample = 8192;
        // the triangles whose box pairs are counted to decide: the cost of the join, estimated
        const int PairSample = 512;
        // world boxes with fewer overlapping pairs per triangle (not counting neighbours) are good enough; and the least number of
        // pairs in the sample that says anything
        internal const double PairsFrom = 16;
        const int LeastPairs = 32;
        // cells per half axis of the cube map of the directions
        const int Cells = 32;
        internal const double Gamma = 16 * 1.1102230246251565e-16;
        internal const double Tiny = 2 * TriangleSeparatingAxes.Tiny;

        // tests: off, and always on (also for small or tight meshes); thread-local, so parallel test classes do not interfere
        [ThreadStatic] internal static bool DisableOnThisThread;
        [ThreadStatic] internal static bool ForceOnThisThread;
        // tests and the benchmark BooleanComparison: how often TryBuild gave boxes on this thread
        [ThreadStatic] internal static long Activations;

        /// <summary> the boxes of the triangles in a frame aligned to them, or null where the given boxes should be used (frame: that of the world axes then).
        /// alongEdges: where the frame across the largest faces does not pay, also try one along the long edges; only the
        /// self-intersection check asks for it (and the rounding repair where it uses that search, #4018), the other searches of repair and
        /// boolean can be slower with it (#2230, #4050) </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static List<AxisAlignedBox3d> TryBuild(IList<AxisAlignedBox3d> boxes, OutlierBoxPartition.GetTriangleDelegate getTri, out Matrix3d frame, bool alongEdges = false)
        {
            frame = Matrix3d.Identity;
            int count = boxes.Count;
            bool force = ForceOnThisThread;
            if (DisableOnThisThread || count < 2 || (force == false && count < MinTriangles))
                return null;
            Matrix3d chosen;
            if (choose_frame(boxes, getTri, force, alongEdges, out chosen) == false)
                return null;
            var result = new List<AxisAlignedBox3d>(count);
            for (int i = 0; i < count; ++i) {
                Vector3d v0, v1, v2;
                getTri(i, out v0, out v1, out v2);
                AxisAlignedBox3d b;
                if (Box(ref chosen, v0, v1, v2, out b) == false)
                    return null;
                result.Add(b);
            }
            Activations++;
            frame = chosen;
            return result;
        }

        /// <summary> a box that contains the triangle in the coordinates of the frame's rows; false if a value is not finite </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static bool Box(ref Matrix3d frame, Vector3d v0, Vector3d v1, Vector3d v2, out AxisAlignedBox3d box)
        {
            double x0, x1, y0, y1, z0, z1;
            interval(frame.Row0, v0, v1, v2, out x0, out x1);
            interval(frame.Row1, v0, v1, v2, out y0, out y1);
            interval(frame.Row2, v0, v1, v2, out z0, out z1);
            box = new AxisAlignedBox3d(x0, y0, z0, x1, y1, z1);
            double sum = (x1 - x0) + (y1 - y0) + (z1 - z0);
            return sum < double.PositiveInfinity;       // (false for NaN)
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void interval(Vector3d r, Vector3d v0, Vector3d v1, Vector3d v2, out double lo, out double hi)
        {
            double a = r.x * v0.x, b = r.y * v0.y, c = r.z * v0.z;
            double p0 = a + b + c, s = Math.Abs(a) + Math.Abs(b) + Math.Abs(c);
            a = r.x * v1.x; b = r.y * v1.y; c = r.z * v1.z;
            double p1 = a + b + c;
            s = Math.Max(s, Math.Abs(a) + Math.Abs(b) + Math.Abs(c));
            a = r.x * v2.x; b = r.y * v2.y; c = r.z * v2.z;
            double p2 = a + b + c;
            s = Math.Max(s, Math.Abs(a) + Math.Abs(b) + Math.Abs(c));
            double m = Gamma * s + Tiny;
            lo = Math.Min(p0, Math.Min(p1, p2)) - m;
            hi = Math.Max(p0, Math.Max(p1, p2)) + m;
        }

        /// <summary> a box around L(p) (infinite where a value is not finite) </summary>
        internal static AxisAlignedBox3d Corner(ref Matrix3d frame, Vector3d p)
        {
            AxisAlignedBox3d box;
            if (Box(ref frame, p, p, p, out box))
                return box;
            return new AxisAlignedBox3d(double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity,
                double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity);
        }

        // TriangleSeparatingAxes.Compute for a triangle with its corners somewhere in the boxes a, b, c: the axes of the boxes' centers (any axis is valid), and
        // on each the interval of all three boxes with the margin of that class, so that BoxApart is right for every such triangle
        internal static void AxesOf(ref AxisAlignedBox3d a, ref AxisAlignedBox3d b, ref AxisAlignedBox3d c, double[] data)
        {
            TriangleSeparatingAxes.Compute(a.Center, b.Center, c.Center, data, 0);
            for (int k = 0; k < 4; ++k) {
                var axis = new Vector3d(data[3 * k], data[3 * k + 1], data[3 * k + 2]);
                double lo, hi, lo1, hi1, lo2, hi2;
                box_interval(ref axis, ref a, out lo, out hi);
                box_interval(ref axis, ref b, out lo1, out hi1);
                box_interval(ref axis, ref c, out lo2, out hi2);
                // (NaN if an end is NaN: then nothing is apart along this axis)
                data[12 + 2 * k] = Math.Min(lo, Math.Min(lo1, lo2));
                data[13 + 2 * k] = Math.Max(hi, Math.Max(hi1, hi2));
            }
        }

        // the smallest and the largest projection of a box are those of two opposite corners
        static void box_interval(ref Vector3d axis, ref AxisAlignedBox3d b, out double lo, out double hi)
        {
            var first = new Vector3d(axis.x >= 0 ? b.Min.x : b.Max.x, axis.y >= 0 ? b.Min.y : b.Max.y, axis.z >= 0 ? b.Min.z : b.Max.z);
            var last = new Vector3d(axis.x >= 0 ? b.Max.x : b.Min.x, axis.y >= 0 ? b.Max.y : b.Min.y, axis.z >= 0 ? b.Max.z : b.Min.z);
            TriangleSeparatingAxes.Interval(axis.x, axis.y, axis.z, first, last, last, out lo, out hi);
        }

        /// <summary>
        /// For a triangle that is thin and lies slanted in the frame: its axes there, for QueryAgainstAxes on a tree of boxes of this frame (its box
        /// alone meets nearly all of them). False: a query with the box does as well. Only speed depends on that choice
        /// </summary>
        internal static bool ThinAxes(ref Matrix3d frame, ref AxisAlignedBox3d box, Vector3d v0, Vector3d v1, Vector3d v2, double[] axes)
        {
            AxisAlignedBox3d a = Corner(ref frame, v0), b = Corner(ref frame, v1), c = Corner(ref frame, v2);
            if (OutlierBoxPartition.IsSlantedThin(ref box, a.Center, b.Center, c.Center) == false)
                return false;
            AxesOf(ref a, ref b, ref c, axes);
            return true;
        }

        // the boxes per triangle that a run of queries may find before its thin triangles ask with their axes: a fan with a round rim finds fewer,
        // and the axes would only cost time there (#4050)
        internal const int BoxesPerTriangle = 8;
        // and the least number of triangles of the run's group: a smaller one finds at most as many boxes per triangle of the mesh as it has triangles
        internal const int LeastFan = 128;

        /// <summary>
        /// Query for one of a run of triangles, with ThinAxes where the run has found many boxes: found is their number so far (0 at first; the
        /// new ones are added), done the number of triangles before this one, fan that of the whole group. True: the hits are those by the axes. Speed only, as ThinAxes
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static bool Query(TriangleBoxTree tree, ref Matrix3d frame, AxisAlignedBox3d box, Vector3d v0, Vector3d v1, Vector3d v2, int fan, int done, ref long found,
            double[] axes, List<int> hits)
        {
            int before = hits.Count;
            bool thin = fan >= LeastFan && found > BoxesPerTriangle * (done + 8L) && ThinAxes(ref frame, ref box, v0, v1, v2, axes);
            if (thin)
                tree.QueryAgainstAxes(box, axes, 0, hits);
            else
                tree.Query(box, hits);
            found += hits.Count - before;
            return thin;
        }

        // Only speed depends on the choice. It is made on samples, serial: the same on every run and thread count. The world boxes stay
        // where few of the sampled ones overlap. The third axis is the direction with the most triangle area (the caps of a cylinder,
        // the largest faces of a machined part). The first is that of the long edges of the triangles that face the third axis (strips);
        // a thin triangle of a side face, along or across the third axis, is thin in this frame whatever the first axis is. The frame
        // is used if it saves a quarter of the overlapping pairs of the world boxes.
        [MethodImpl(JitHints.Optimize)]
        static bool choose_frame(IList<AxisAlignedBox3d> boxes, OutlierBoxPartition.GetTriangleDelegate getTri, bool force, bool alongEdges, out Matrix3d frame)
        {
            frame = Matrix3d.Identity;
            int count = boxes.Count, n = Math.Min(PairSample, Math.Max(2, count / 4));
            var corners = new Vector3d[3 * n];
            var sample = new AxisAlignedBox3d[n];
            for (int k = 0; k < n; ++k) {
                int i = sample_index(k, n, count);
                getTri(i, out corners[3 * k], out corners[3 * k + 1], out corners[3 * k + 2]);
                sample[k] = boxes[i];
            }
            long world = overlapping(sample, corners);
            if (force == false && (world < LeastPairs || world < PairsFrom * n * n / count))
                return false;

            double ext = 0;
            int m = Math.Min(FrameSample, count);
            for (int k = 0; k < m; ++k)
                ext = Math.Max(ext, boxes[sample_index(k, m, count)].MaxDim);
            double inv = 1 / ext;
            if (!(ext > 0 && ext < double.PositiveInfinity && inv < double.PositiveInfinity))
                return false;
            // (scaled first: the squares below neither overflow nor underflow)
            var normals = new Vector3d[m];
            var edges = new Vector3d[m];
            for (int k = 0; k < m; ++k) {
                Vector3d v0, v1, v2;
                getTri(sample_index(k, m, count), out v0, out v1, out v2);
                Vector3d a = (v1 - v0) * inv, b = (v2 - v0) * inv, c = b - a;
                normals[k] = a.Cross(b);
                double la = a.LengthSquared, lb = b.LengthSquared, lc = c.LengthSquared;
                edges[k] = la >= lb && la >= lc ? a : (lb >= lc ? b : c);
            }
            var longest = (Vector3d[])edges.Clone();
            Vector3d az = main_direction(normals);
            if (!(az.Normalize() > 0))
                return false;
            for (int k = 0; k < m; ++k)
                if (!(Math.Abs(normals[k].Dot(az)) > 0.99 * normals[k].Length))
                    edges[k] = Vector3d.Zero;
            if (!frame_around(az, main_direction(edges), corners, sample, out frame))
                return false;
            if (force || overlapping(sample, corners) <= world - world / 4)
                return true;
            if (!alongEdges)
                return false;
            // A turned tube beside a part with flat faces: its own wall spreads over many directions, so a small face of the other part is
            // the fullest one (#2230). Its long edges are all one direction: a second frame with that as the third axis
            az = main_direction(longest);
            if (!(az.Normalize() > 0) || !frame_around(az, main_direction(normals), corners, sample, out frame))
                return false;
            return overlapping(sample, corners) <= world - world / 4;
        }

        // the frame with the third axis az and the first one along ax as far as it is across az; sample: the boxes there of the sampled corners
        static bool frame_around(Vector3d az, Vector3d ax, Vector3d[] corners, AxisAlignedBox3d[] sample, out Matrix3d frame)
        {
            frame = Matrix3d.Identity;
            ax -= ax.Dot(az) * az;
            if (!(ax.Normalize() > 0)) {
                ax = Math.Abs(az.x) < 0.7 ? new Vector3d(0, az.z, -az.y) : new Vector3d(-az.z, 0, az.x);
                ax.Normalize();
            }
            frame = new Matrix3d(ax, az.Cross(ax), az, true);
            for (int i = 0; i < sample.Length; ++i)
                if (Box(ref frame, corners[3 * i], corners[3 * i + 1], corners[3 * i + 2], out sample[i]) == false)
                    return false;
            return true;
        }

        // the k-th of n samples from count: one of each of n equal ranges, at a place in it that changes from range to range, so that a
        // mesh whose triangles repeat in a pattern (cap, wall, cap, wall) is not sampled at one kind of them
        internal static int sample_index(int k, int n, int count)
        {
            long from = (long)k * count / n, to = (long)(k + 1) * count / n;
            return (int)(from + (k * 40503L & 0xFFFF) % (to - from));
        }

        // the pairs of overlapping boxes whose triangles have no corner in common (neighbours overlap in every frame, and the pairs of
        // a vertex star are not left to the boxes)
        [MethodImpl(JitHints.Optimize)]
        static long overlapping(AxisAlignedBox3d[] b, Vector3d[] corners)
        {
            long pairs = 0;
            for (int i = 0; i < b.Length; ++i)
                for (int j = i + 1; j < b.Length; ++j) {
                    if (b[i].Min.x > b[j].Max.x || b[j].Min.x > b[i].Max.x || b[i].Min.y > b[j].Max.y || b[j].Min.y > b[i].Max.y
                        || b[i].Min.z > b[j].Max.z || b[j].Min.z > b[i].Max.z)
                        continue;
                    bool shared = false;
                    for (int k = 0; k < 9 && shared == false; ++k)
                        shared = corners[3 * i + k / 3] == corners[3 * j + k % 3];
                    if (shared == false)
                        pairs++;
                }
            return pairs;
        }

        // the direction (up to its sign) with the largest sum of the given vectors: the fullest cell of a cube map of their directions
        static Vector3d main_direction(Vector3d[] vectors)
        {
            const int Side = 2 * Cells + 1;
            var cells = new Vector3d[3 * Side * Side];
            foreach (Vector3d v in vectors) {
                double x = Math.Abs(v.x), y = Math.Abs(v.y), z = Math.Abs(v.z);
                if (!(x + y + z > 0 && x + y + z < double.PositiveInfinity))
                    continue;
                int face = x >= y && x >= z ? 0 : (y >= z ? 1 : 2);
                double d = face == 0 ? v.x : (face == 1 ? v.y : v.z), s = face == 0 ? v.y : v.x, t = face == 2 ? v.y : v.z;
                int cs = (int)Math.Round(s / d * Cells) + Cells, ct = (int)Math.Round(t / d * Cells) + Cells;
                cells[(face * Side + cs) * Side + ct] += d < 0 ? -v : v;
            }
            Vector3d best = Vector3d.Zero;
            foreach (Vector3d c in cells)
                if (c.LengthSquared > best.LengthSquared)
                    best = c;
            return best;
        }
    }
}
