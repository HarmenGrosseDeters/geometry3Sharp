#nullable enable
using System;
using System.Collections.Generic;
using System.Threading;
using gs;

namespace g3
{
    /// <summary>Summary metrics produced by <see cref="MeshOps.Measure"/> without modifying the input mesh.</summary>
    public sealed class MeshSummary
    {
        /// <summary>Initializes a new <see cref="MeshSummary"/> instance.</summary>
        public MeshSummary(
            int vertexCount,
            int triangleCount,
            int boundaryEdgeCount,
            bool isClosed,
            double volume,
            double surfaceArea,
            AxisAlignedBox3d bounds,
            string notCleanReason)
        {
            VertexCount = vertexCount;
            TriangleCount = triangleCount;
            BoundaryEdgeCount = boundaryEdgeCount;
            IsClosed = isClosed;
            Volume = volume;
            SurfaceArea = surfaceArea;
            Bounds = bounds;
            NotCleanReason = notCleanReason ?? "";
        }

        /// <summary>Number of live vertices in the mesh.</summary>
        public int VertexCount { get; }

        /// <summary>Number of live triangles in the mesh.</summary>
        public int TriangleCount { get; }

        /// <summary>Number of boundary edges (edges with a single incident triangle).</summary>
        public int BoundaryEdgeCount { get; }

        /// <summary>True when the mesh has no boundary edges.</summary>
        public bool IsClosed { get; }

        /// <summary>
        /// Signed enclosed volume computed relative to the triangle-bounds center for closed meshes,
        /// 0 for empty meshes, or <see cref="double.NaN"/> for open meshes.
        /// </summary>
        public double Volume { get; }

        /// <summary>Total surface area of the triangles (scale-safe).</summary>
        public double SurfaceArea { get; }

        /// <summary>Axis-aligned bounds of triangle-used vertices (<see cref="AxisAlignedBox3d.Empty"/> when there are no triangles).</summary>
        public AxisAlignedBox3d Bounds { get; }

        /// <summary>Cleanliness diagnostic from <see cref="MeshRobustRepair.NotCleanReason"/> (empty string when clean).</summary>
        public string NotCleanReason { get; }
    }

    /// <summary>
    /// Safe-by-default, non-mutating facade methods for general and open triangle meshes.
    /// Extends the existing <see cref="MeshOps"/> class in namespace <c>g3</c>.
    /// </summary>
    public static partial class MeshOps
    {
        private const double MinNormalDouble = 2.2250738585072014e-308; // 2^-1022
        private const double TwoTo64 = 18446744073709551616.0;          // 2^64 (exact)

        /// <summary>
        /// Repairs a general or open mesh copy using <see cref="MeshRobustRepair"/> without mutating the input.
        /// Surfaces any non-zero <see cref="MeshRobustRepair.ResultLosses"/> flags and fallback paths as warnings.
        /// </summary>
        public static GeometryResult<DMesh3> Repair(
            DMesh3 mesh,
            SolidRepairFacadeOptions? options = null,
            CancellationToken cancel = default)
        {
            return SolidOps.Repair(mesh, options, cancel);
        }

        /// <summary>
        /// Simplifies a general or open mesh copy using <see cref="Reducer"/> with self-intersection prevention enabled
        /// by default and boundary shape preserved. Never mutates <paramref name="mesh"/>.
        /// </summary>
        public static GeometryResult<DMesh3> Simplify(
            DMesh3 mesh,
            SolidSimplifyFacadeOptions options,
            CancellationToken cancel = default)
        {
            return SolidOps.RunSimplify(mesh, options, requireClosedSolid: false, cancel);
        }

        /// <summary>
        /// Returns a fresh copy of <paramref name="mesh"/> populated with deterministic, scale-safe area-weighted vertex normals.
        /// Never mutates the input mesh.
        /// </summary>
        public static GeometryResult<DMesh3> ComputeNormals(
            DMesh3 mesh,
            CancellationToken cancel = default)
        {
            GeometryResult<DMesh3> validated = SolidOps.CloneAndValidateGeneralMesh(mesh, "input", requireNonEmpty: false, cancel);
            if (!validated.IsSuccess || validated.Value == null)
                return validated;

            DMesh3 result = validated.Value;
            if (!result.HasVertexNormals)
                result.EnableVertexNormals(Vector3f.AxisY);

            var tris = new List<int>();
            int checkedCount = 0;
            foreach (int vid in result.VertexIndices())
            {
                if ((checkedCount++ & 1023) == 0 && cancel.IsCancellationRequested)
                    return GeometryResult<DMesh3>.Fail(GeometryStatus.Cancelled, "Operation was cancelled.");

                Vector3d n = ComputeSafeVertexNormal(result, vid, tris);
                result.SetVertexNormal(vid, (Vector3f)n);
            }

            return GeometryResult<DMesh3>.Ok(result);
        }

        /// <summary>
        /// Computes a read-only <see cref="MeshSummary"/> (counts, closedness, volume, surface area, triangle bounds,
        /// and <see cref="MeshRobustRepair.NotCleanReason"/>) without modifying <paramref name="mesh"/>.
        /// </summary>
        public static GeometryResult<MeshSummary> Measure(DMesh3 mesh)
        {
            if (mesh == null)
                return GeometryResult<MeshSummary>.Fail(GeometryStatus.InvalidInput, "Input mesh is null.");

            int badVid = SolidOps.FindFirstNonFiniteVertex(mesh, default);
            if (badVid >= 0)
            {
                return GeometryResult<MeshSummary>.Fail(
                    GeometryStatus.InvalidInput,
                    "Input mesh has a non-finite coordinate at vertex " + badVid + ".");
            }

            if (mesh.TriangleCount == 0)
            {
                return GeometryResult<MeshSummary>.Ok(
                    new MeshSummary(mesh.VertexCount, 0, 0, false, 0.0, 0.0, AxisAlignedBox3d.Empty, "empty"));
            }

            int boundaryEdges = 0;
            foreach (int eid in mesh.EdgeIndices())
            {
                if (mesh.IsBoundaryEdge(eid))
                    boundaryEdges++;
            }

            bool isClosed = boundaryEdges == 0;
            AxisAlignedBox3d bounds = MeshRepairMetrics.TriangleBounds(mesh);
            ComputeScaleSafeVolumeAndArea(mesh, bounds, isClosed, out double volume, out double area);
            string notClean = MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true);

            return GeometryResult<MeshSummary>.Ok(
                new MeshSummary(mesh.VertexCount, mesh.TriangleCount, boundaryEdges, isClosed, volume, area, bounds, notClean));
        }

        private static Vector3d ComputeSafeVertexNormal(DMesh3 mesh, int vid, List<int> tris)
        {
            tris.Clear();
            foreach (int tid in mesh.VtxTrianglesItr(vid))
                tris.Add(tid);
            if (tris.Count == 0)
                return Vector3d.Zero;

            tris.Sort();

            bool needPreScale = false;
            double maxUnscaled = Pow2(500);
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            for (int i = 0; i < tris.Count; ++i)
            {
                mesh.GetTriVertices(tris[i], ref a, ref b, ref c);
                if (a.MaxAbs > maxUnscaled || b.MaxAbs > maxUnscaled || c.MaxAbs > maxUnscaled)
                {
                    needPreScale = true;
                    break;
                }
            }

            double preScale = needPreScale ? Pow2(-512) : 1.0;
            double maxEdgeAbs = 0;
            for (int i = 0; i < tris.Count; ++i)
            {
                mesh.GetTriVertices(tris[i], ref a, ref b, ref c);
                if (needPreScale)
                {
                    a = new Vector3d(a.x * preScale, a.y * preScale, a.z * preScale);
                    b = new Vector3d(b.x * preScale, b.y * preScale, b.z * preScale);
                    c = new Vector3d(c.x * preScale, c.y * preScale, c.z * preScale);
                }
                Vector3d e1 = b - a;
                Vector3d e2 = c - a;
                double m = Math.Max(e1.MaxAbs, e2.MaxAbs);
                if (m > maxEdgeAbs)
                    maxEdgeAbs = m;
            }

            if (!(maxEdgeAbs > 0) || !MathUtil.IsFinite(maxEdgeAbs))
                return Vector3d.Zero;

            int edgeExp = GetBinaryExponent(maxEdgeAbs);
            int shift = -edgeExp;
            Vector3d sum = Vector3d.Zero;
            for (int i = 0; i < tris.Count; ++i)
            {
                mesh.GetTriVertices(tris[i], ref a, ref b, ref c);
                if (needPreScale)
                {
                    a = new Vector3d(a.x * preScale, a.y * preScale, a.z * preScale);
                    b = new Vector3d(b.x * preScale, b.y * preScale, b.z * preScale);
                    c = new Vector3d(c.x * preScale, c.y * preScale, c.z * preScale);
                }
                Vector3d e1 = ScaleByPow2(b - a, shift);
                Vector3d e2 = ScaleByPow2(c - a, shift);
                sum += 0.5 * e1.Cross(e2);
            }

            return MeshNormals.UnitOrZero(sum);
        }

        private static void ComputeScaleSafeVolumeAndArea(
            DMesh3 mesh,
            AxisAlignedBox3d bounds,
            bool isClosed,
            out double volume,
            out double area)
        {
            // Overflow-safe bounds center: 0.5 * Min + 0.5 * Max avoids Min + Max overflowing near double.MaxValue.
            Vector3d center = new Vector3d(
                0.5 * bounds.Min.x + 0.5 * bounds.Max.x,
                0.5 * bounds.Min.y + 0.5 * bounds.Max.y,
                0.5 * bounds.Min.z + 0.5 * bounds.Max.z);

            bool needPreScale = bounds.Min.MaxAbs > Pow2(500) || bounds.Max.MaxAbs > Pow2(500);
            double preScale = needPreScale ? Pow2(-512) : 1.0;
            Vector3d scaledCenter = needPreScale
                ? new Vector3d(center.x * preScale, center.y * preScale, center.z * preScale)
                : center;

            double maxExtent = 0;
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            foreach (int tid in mesh.TriangleIndices())
            {
                mesh.GetTriVertices(tid, ref a, ref b, ref c);
                if (needPreScale)
                {
                    a = new Vector3d(a.x * preScale, a.y * preScale, a.z * preScale);
                    b = new Vector3d(b.x * preScale, b.y * preScale, b.z * preScale);
                    c = new Vector3d(c.x * preScale, c.y * preScale, c.z * preScale);
                }
                double m = Math.Max((a - scaledCenter).MaxAbs, Math.Max((b - scaledCenter).MaxAbs, (c - scaledCenter).MaxAbs));
                if (m > maxExtent)
                    maxExtent = m;
            }

            if (!(maxExtent > 0) || !MathUtil.IsFinite(maxExtent))
            {
                volume = isClosed ? 0.0 : double.NaN;
                area = 0.0;
                return;
            }

            int totalExp = GetBinaryExponent(maxExtent) + (needPreScale ? 512 : 0);
            int shift = -GetBinaryExponent(maxExtent);

            double vol6 = 0.0;
            double area2 = 0.0;
            foreach (int tid in mesh.TriangleIndices())
            {
                mesh.GetTriVertices(tid, ref a, ref b, ref c);
                if (needPreScale)
                {
                    a = new Vector3d(a.x * preScale, a.y * preScale, a.z * preScale);
                    b = new Vector3d(b.x * preScale, b.y * preScale, b.z * preScale);
                    c = new Vector3d(c.x * preScale, c.y * preScale, c.z * preScale);
                }
                Vector3d ra = ScaleByPow2(a - scaledCenter, shift);
                Vector3d rb = ScaleByPow2(b - scaledCenter, shift);
                Vector3d rc = ScaleByPow2(c - scaledCenter, shift);

                Vector3d e1 = rb - ra;
                Vector3d e2 = rc - ra;
                area2 += e1.Cross(e2).Length;
                if (isClosed)
                    vol6 += ra.Dot(rb.Cross(rc));
            }

            area = ScaleDoubleByPow2(0.5 * area2, 2 * totalExp);
            volume = isClosed ? ScaleDoubleByPow2(vol6 / 6.0, 3 * totalExp) : double.NaN;
        }

        private static int GetBinaryExponent(double absValue)
        {
            if (absValue < MinNormalDouble)
                return ((int)((BitConverter.DoubleToInt64Bits(absValue * TwoTo64) >> 52) & 0x7FFL) - 1023) - 64;
            return (int)((BitConverter.DoubleToInt64Bits(absValue) >> 52) & 0x7FFL) - 1023;
        }

        private static double Pow2(int exp)
        {
            return BitConverter.Int64BitsToDouble((long)(exp + 1023) << 52);
        }

        private static Vector3d ScaleByPow2(Vector3d v, int exp)
        {
            return new Vector3d(
                ScaleDoubleByPow2(v.x, exp),
                ScaleDoubleByPow2(v.y, exp),
                ScaleDoubleByPow2(v.z, exp));
        }

        private static double ScaleDoubleByPow2(double x, int exp)
        {
            if (x == 0.0 || exp == 0 || !MathUtil.IsFinite(x))
                return x;
            while (exp > 1022)
            {
                x *= Pow2(512);
                exp -= 512;
            }
            while (exp < -1022)
            {
                x *= Pow2(-512);
                exp += 512;
            }
            return x * Pow2(exp);
        }
    }
}
