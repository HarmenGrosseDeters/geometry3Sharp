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

        internal static Vector3d ComputeLocalOrigin(Vector3d[] verts)
        {
            if (verts.Length == 0)
                return Vector3d.Zero;
            Vector3d min = verts[0];
            Vector3d max = verts[0];
            for (int i = 1; i < verts.Length; ++i) {
                Vector3d p = verts[i];
                if (p.x < min.x) min.x = p.x;
                if (p.y < min.y) min.y = p.y;
                if (p.z < min.z) min.z = p.z;
                if (p.x > max.x) max.x = p.x;
                if (p.y > max.y) max.y = p.y;
                if (p.z > max.z) max.z = p.z;
            }
            double dx = max.x - min.x;
            double dy = max.y - min.y;
            double dz = max.z - min.z;
            if (!MathUtil.IsFinite(dx) || !MathUtil.IsFinite(dy) || !MathUtil.IsFinite(dz))
                return Vector3d.Zero;
            double span = Math.Max(dx, Math.Max(dy, dz));
            if (span == 0.0 || !MathUtil.IsFinite(span))
                return Vector3d.Zero;
            Vector3d v0 = verts[0];
            double ox = Math.Abs(v0.x) > 2.0 * span ? v0.x : 0.0;
            double oy = Math.Abs(v0.y) > 2.0 * span ? v0.y : 0.0;
            double oz = Math.Abs(v0.z) > 2.0 * span ? v0.z : 0.0;
            return new Vector3d(ox, oy, oz);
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
