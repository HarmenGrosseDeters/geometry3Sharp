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
        // the triangles looked at to decide and to choose the frame
        internal const int SampleSize = 8192;
        // world boxes with less than this many times the area of their triangles are tight enough
        internal const double FatFrom = 8;
        // the boxes in the frame must have at most this share of the area of the world boxes
        internal const double MaxShare = 0.5;
        // cells per half axis of the cube map of the normals
        const int Cells = 32;
        internal const double Gamma = 16 * 1.1102230246251565e-16;
        internal const double Tiny = 2 * TriangleSeparatingAxes.Tiny;

        // tests: off, and always on (also for small or tight meshes); thread-local, so parallel test classes do not interfere
        [ThreadStatic] internal static bool DisableOnThisThread;
        [ThreadStatic] internal static bool ForceOnThisThread;
        // tests: how often TryBuild gave boxes on this thread
        [ThreadStatic] internal static long Activations;

        /// <summary> the boxes of the triangles in a frame aligned to them, or null where the given boxes should be used </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static List<AxisAlignedBox3d> TryBuild(IList<AxisAlignedBox3d> boxes, OutlierBoxPartition.GetTriangleDelegate getTri)
        {
            int count = boxes.Count;
            bool force = ForceOnThisThread;
            if (DisableOnThisThread || count < 2 || (force == false && count < MinTriangles))
                return null;
            Matrix3d frame;
            if (choose_frame(boxes, getTri, force, out frame) == false)
                return null;
            var result = new List<AxisAlignedBox3d>(count);
            for (int i = 0; i < count; ++i) {
                Vector3d v0, v1, v2;
                getTri(i, out v0, out v1, out v2);
                AxisAlignedBox3d b;
                if (Box(ref frame, v0, v1, v2, out b) == false)
                    return null;
                result.Add(b);
            }
            Activations++;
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

        // The direction with the most triangle area (the caps of a cylinder, the largest faces of a machined part) is the third
        // axis, the direction with the most area among those nearly perpendicular to it gives the first. Only speed depends on
        // the choice. From a sample of the triangles at a fixed stride, serial: the same on every run and thread count.
        [MethodImpl(JitHints.Optimize)]
        static bool choose_frame(IList<AxisAlignedBox3d> boxes, OutlierBoxPartition.GetTriangleDelegate getTri, bool force, out Matrix3d frame)
        {
            frame = Matrix3d.Identity;
            int count = boxes.Count, stride = Math.Max(1, count / SampleSize);
            double ext = 0;
            for (int i = 0; i < count; i += stride)
                ext = Math.Max(ext, boxes[i].MaxDim);
            double inv = 1 / ext;
            if (!(ext > 0 && ext < double.PositiveInfinity && inv < double.PositiveInfinity))
                return false;
            const int Side = 2 * Cells + 1;
            var cells = new Vector3d[3 * Side * Side];
            double worldArea = 0, triArea = 0;
            for (int i = 0; i < count; i += stride) {
                Vector3d v0, v1, v2;
                getTri(i, out v0, out v1, out v2);
                // (scaled first: the squares below neither overflow nor underflow)
                Vector3d n = ((v1 - v0) * inv).Cross((v2 - v0) * inv);
                worldArea += half_area(boxes[i], inv);
                double x = Math.Abs(n.x), y = Math.Abs(n.y), z = Math.Abs(n.z), max = Math.Max(x, Math.Max(y, z));
                if (!(max > 0 && max < double.PositiveInfinity))
                    continue;
                triArea += n.Length;
                int face = x == max ? 0 : (y == max ? 1 : 2);
                double d = face == 0 ? n.x : (face == 1 ? n.y : n.z);
                if (d < 0) { n = -n; d = -d; }
                double s = face == 0 ? n.y : n.x, t = face == 2 ? n.y : n.z;
                int cs = (int)Math.Round(s / d * Cells) + Cells, ct = (int)Math.Round(t / d * Cells) + Cells;
                cells[(face * Side + cs) * Side + ct] += n;
            }
            if (force == false && !(worldArea > FatFrom * triArea))
                return false;
            Vector3d az = Vector3d.Zero;
            foreach (Vector3d c in cells)
                if (c.LengthSquared > az.LengthSquared)
                    az = c;
            if (!(az.Normalize() > 0))
                return false;
            Vector3d ax = Vector3d.Zero;
            foreach (Vector3d c in cells)
                if (c.LengthSquared > ax.LengthSquared && Math.Abs(c.Dot(az)) < 0.1 * c.Length)
                    ax = c;
            ax -= ax.Dot(az) * az;
            if (!(ax.Normalize() > 0)) {
                ax = Math.Abs(az.x) < 0.7 ? new Vector3d(0, az.z, -az.y) : new Vector3d(-az.z, 0, az.x);
                ax.Normalize();
            }
            frame = new Matrix3d(ax, az.Cross(ax), az, true);
            if (force)
                return true;
            double frameArea = 0;
            for (int i = 0; i < count; i += stride) {
                Vector3d v0, v1, v2;
                getTri(i, out v0, out v1, out v2);
                AxisAlignedBox3d b;
                if (Box(ref frame, v0, v1, v2, out b) == false)
                    return false;
                frameArea += half_area(b, inv);
            }
            return frameArea < MaxShare * worldArea;
        }

        static double half_area(AxisAlignedBox3d b, double inv)
        {
            double x = (b.Max.x - b.Min.x) * inv, y = (b.Max.y - b.Min.y) * inv, z = (b.Max.z - b.Min.z) * inv;
            return x * y + y * z + z * x;
        }
    }
}
