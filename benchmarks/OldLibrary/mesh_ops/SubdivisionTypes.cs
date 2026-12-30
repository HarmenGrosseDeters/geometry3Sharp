// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#nullable enable
using System;
using System.Threading;
using g3;

namespace gs
{
    /// <summary>
    /// Outcome reported by <see cref="CatmullClarkSubdivision.Compute"/> and <see cref="LoopSubdivision.Compute"/>.
    /// </summary>
    public enum SubdivisionStatus
    {
        /// <summary> <c>Compute()</c> has not been called yet. </summary>
        NotComputed = 0,
        /// <summary> Subdivision completed and <c>Result</c> holds the output mesh. </summary>
        Success = 1,
        /// <summary> Input mesh, level count, face limit, or crease sharpness failed validation. </summary>
        InvalidInput = 2,
        /// <summary> Input mesh contains a non-manifold edge, inconsistently oriented faces, or a bowtie vertex. </summary>
        NonManifoldEdge = 3,
        /// <summary> Output face or triangle count would exceed the configured limit. </summary>
        FaceLimitExceeded = 4,
        /// <summary> Execution stopped early because the cancellation token was signalled. </summary>
        Cancelled = 5
    }

    /// <summary>
    /// Boundary treatment applied during Catmull-Clark and Loop subdivision.
    /// </summary>
    public enum SubdivisionBoundaryMode
    {
        /// <summary> Boundary edges are subdivided linearly and boundary vertices follow the smooth B-spline crease rule. </summary>
        Smooth = 0,
        /// <summary> Boundary vertices of valence 2 (incident to a single face) stay pinned; other boundary vertices smooth along the boundary. </summary>
        PinCorners = 1,
        /// <summary> All boundary vertices stay fixed at their input positions across all levels and limit projection. </summary>
        PinAll = 2
    }

    internal static class SubdivisionHelpers
    {
        // Parallel execution threshold chosen so small meshes avoid thread-pool scheduling overhead.
        internal const int ParallelThreshold = 4096;

        internal static long PackEdgeKey(int a, int b)
        {
            return a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a;
        }

        internal static bool IsValidSharpness(double sharpness)
        {
            return !double.IsNaN(sharpness) && sharpness >= 0.0;
        }

        internal static double DecaySharpness(double sharpness)
        {
            if (double.IsPositiveInfinity(sharpness))
                return double.PositiveInfinity;
            return sharpness > 1.0 ? sharpness - 1.0 : 0.0;
        }

        internal static Vector3d SafeNormalize(Vector3d v)
        {
            double max = Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));
            if (max == 0.0 || !MathUtil.IsFinite(max))
                return Vector3d.Zero;
            double sx = v.x / max;
            double sy = v.y / max;
            double sz = v.z / max;
            double len = Math.Sqrt(sx * sx + sy * sy + sz * sz);
            if (len == 0.0 || !MathUtil.IsFinite(len))
                return Vector3d.Zero;
            return new Vector3d(sx / len, sy / len, sz / len);
        }

        internal static Vector3d SafeCrossNormalize(Vector3d a, Vector3d b)
        {
            double ma = Math.Max(Math.Abs(a.x), Math.Max(Math.Abs(a.y), Math.Abs(a.z)));
            double mb = Math.Max(Math.Abs(b.x), Math.Max(Math.Abs(b.y), Math.Abs(b.z)));
            if (ma == 0.0 || mb == 0.0 || !MathUtil.IsFinite(ma) || !MathUtil.IsFinite(mb))
                return Vector3d.Zero;
            Vector3d sa = new Vector3d(a.x / ma, a.y / ma, a.z / ma);
            Vector3d sb = new Vector3d(b.x / mb, b.y / mb, b.z / mb);
            return SafeNormalize(sa.Cross(sb));
        }

        internal struct CreaseInfo
        {
            public int HardCount;
            public int HardNbr0;
            public int HardNbr1;
            public int FracCount;
            public int FracNbr0;
            public int FracNbr1;
            public double FracSum;
        }

        internal static CreaseInfo ClassifyCreases(int[] ringEdges, int[] ringNbrs, bool[] edgeIsBoundary, double[] edgeSharpness, int rStart, int rEnd)
        {
            CreaseInfo info = new CreaseInfo {
                HardNbr0 = -1,
                HardNbr1 = -1,
                FracNbr0 = -1,
                FracNbr1 = -1
            };
            for (int i = rStart; i < rEnd; ++i) {
                int e = ringEdges[i];
                double s = edgeIsBoundary[e] ? double.PositiveInfinity : edgeSharpness[e];
                if (s >= 1.0) {
                    if (info.HardCount == 0)
                        info.HardNbr0 = ringNbrs[i];
                    else if (info.HardCount == 1)
                        info.HardNbr1 = ringNbrs[i];
                    info.HardCount++;
                } else if (s > 0.0) {
                    if (info.FracCount == 0)
                        info.FracNbr0 = ringNbrs[i];
                    else if (info.FracCount == 1)
                        info.FracNbr1 = ringNbrs[i];
                    info.FracCount++;
                    info.FracSum += s;
                }
            }
            return info;
        }

        /// <summary>
        /// Computes a per-axis Sterbenz-exact local origin and power-of-two scale factor from face-referenced vertices only.
        /// Avoids overflow on extreme finite coordinates (up to ±double.MaxValue) and underflow on very small coordinates.
        /// </summary>
        internal static void ComputeLocalFrame(
            Vector3d[] verts, bool[]? referenced,
            out Vector3d localOrigin, out double scaleToLocal, out double scaleFromLocal)
        {
            localOrigin = Vector3d.Zero;
            scaleToLocal = 1.0;
            scaleFromLocal = 1.0;

            int first = -1;
            for (int i = 0; i < verts.Length; ++i) {
                if (referenced == null || referenced[i]) {
                    first = i;
                    break;
                }
            }
            if (first < 0)
                return;

            Vector3d refV = verts[first];
            Vector3d min = refV;
            Vector3d max = refV;
            for (int i = first + 1; i < verts.Length; ++i) {
                if (referenced != null && !referenced[i])
                    continue;
                Vector3d p = verts[i];
                if (p.x < min.x) min.x = p.x;
                if (p.y < min.y) min.y = p.y;
                if (p.z < min.z) min.z = p.z;
                if (p.x > max.x) max.x = p.x;
                if (p.y > max.y) max.y = p.y;
                if (p.z > max.z) max.z = p.z;
            }

            // Use half-differences so max - min never overflows for finite doubles.
            double halfSpanX = 0.5 * max.x - 0.5 * min.x;
            double halfSpanY = 0.5 * max.y - 0.5 * min.y;
            double halfSpanZ = 0.5 * max.z - 0.5 * min.z;
            double maxHalfSpan = Math.Max(halfSpanX, Math.Max(halfSpanY, halfSpanZ));
            if (maxHalfSpan == 0.0 || !MathUtil.IsFinite(maxHalfSpan))
                return;

            // |refV| * 0.25 > maxHalfSpan is equivalent to |refV| > 2 * span without overflowing 2 * span.
            double ox = Math.Abs(refV.x) * 0.25 > maxHalfSpan ? refV.x : 0.0;
            double oy = Math.Abs(refV.y) * 0.25 > maxHalfSpan ? refV.y : 0.0;
            double oz = Math.Abs(refV.z) * 0.25 > maxHalfSpan ? refV.z : 0.0;
            localOrigin = new Vector3d(ox, oy, oz);

            double maxHalfLocal = 0.0;
            for (int i = first; i < verts.Length; ++i) {
                if (referenced != null && !referenced[i])
                    continue;
                Vector3d p = verts[i];
                double ax = Math.Abs(0.5 * p.x - 0.5 * ox);
                double ay = Math.Abs(0.5 * p.y - 0.5 * oy);
                double az = Math.Abs(0.5 * p.z - 0.5 * oz);
                double m = Math.Max(ax, Math.Max(ay, az));
                if (m > maxHalfLocal)
                    maxHalfLocal = m;
            }

            if (maxHalfLocal > 1e150) {
                while (maxHalfLocal * scaleToLocal > 1e100) {
                    scaleToLocal *= 0.5;
                    scaleFromLocal *= 2.0;
                }
            } else if (maxHalfLocal > 0.0 && maxHalfLocal < 1e-150) {
                while (maxHalfLocal * scaleToLocal < 1e-100) {
                    scaleToLocal *= 2.0;
                    scaleFromLocal *= 0.5;
                }
            }
        }

        internal static void ForEachIndex(int count, bool useParallel, Action<int> body)
        {
            if (count <= 0)
                return;
            if (useParallel && count >= ParallelThreshold)
                gParallel.ForRange(count, body);
            else {
                for (int i = 0; i < count; ++i)
                    body(i);
            }
        }

        internal static bool ForEachIndexCancellable(int count, bool useParallel, CancellationToken cancel, Action<int> body)
        {
            if (cancel.IsCancellationRequested)
                return false;
            if (count <= 0)
                return true;
            if (useParallel && count >= ParallelThreshold) {
                int cancelled = 0;
                gParallel.ForRange(count, i => {
                    if (Volatile.Read(ref cancelled) != 0)
                        return;
                    if ((i & 1023) == 0 && cancel.IsCancellationRequested) {
                        Volatile.Write(ref cancelled, 1);
                        return;
                    }
                    body(i);
                });
                return Volatile.Read(ref cancelled) == 0 && !cancel.IsCancellationRequested;
            }
            for (int i = 0; i < count; ++i) {
                if ((i & 1023) == 0 && cancel.IsCancellationRequested)
                    return false;
                body(i);
            }
            return !cancel.IsCancellationRequested;
        }
    }
}
