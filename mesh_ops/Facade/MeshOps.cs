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
        /// Intermediate coordinates are power-of-two normalized; results beyond IEEE-754 double range
        /// (roughly scales &gt; 2^340 for volume or &lt; 2^-358 subnormal underflow) may overflow to infinity or underflow to 0.
        /// </summary>
        public double Volume { get; }

        /// <summary>
        /// Total surface area of the triangles (power-of-two normalized during summation).
        /// Results beyond IEEE-754 double range (roughly scales &gt; 2^510 for area or &lt; 2^-537 underflow)
        /// may overflow to infinity or underflow to 0.
        /// </summary>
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
        /// Repairs a general or open mesh copy by delegating to <see cref="SolidOps.Repair"/> (<see cref="MeshRobustRepair"/>),
        /// which closes open meshes into watertight solids without mutating the input. A file that cannot be repaired comes back as a rough shell, with <see cref="GeometryResult{T}.IsRoughShell"/> true.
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
        /// by default and boundary shape preserved, with the warnings of <see cref="SolidOps.Simplify"/>. Never mutates <paramref name="mesh"/>.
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
            var scaledNormals = new List<(Vector3d Dir, int Exp)>();
            int checkedCount = 0;
            foreach (int vid in result.VertexIndices())
            {
                if ((checkedCount++ & 1023) == 0 && cancel.IsCancellationRequested)
                    return GeometryResult<DMesh3>.Fail(GeometryStatus.Cancelled, "Operation was cancelled.");

                Vector3d n = ComputeSafeVertexNormal(result, vid, tris, scaledNormals);
                result.SetVertexNormal(vid, (Vector3f)n);
            }

            return GeometryResult<DMesh3>.Ok(result);
        }

        /// <summary>
        /// Computes a read-only <see cref="MeshSummary"/> (counts, closedness, volume, surface area, triangle bounds,
        /// and <see cref="MeshRobustRepair.NotCleanReason"/>) without modifying <paramref name="mesh"/>.
        /// Returns <see cref="GeometryStatus.SuccessWithWarnings"/> if <see cref="MeshSummary.SurfaceArea"/> or
        /// (for closed meshes) <see cref="MeshSummary.Volume"/> overflows IEEE-754 double precision.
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

            var warnings = new List<string>();
            if (!MathUtil.IsFinite(area))
                warnings.Add("SurfaceArea overflowed or is non-finite in IEEE-754 double precision.");
            if (isClosed && !MathUtil.IsFinite(volume))
                warnings.Add("Volume overflowed or is non-finite in IEEE-754 double precision.");

            var summary = new MeshSummary(mesh.VertexCount, mesh.TriangleCount, boundaryEdges, isClosed, volume, area, bounds, notClean);
            return warnings.Count > 0
                ? GeometryResult<MeshSummary>.OkWithWarnings(summary, warnings)
                : GeometryResult<MeshSummary>.Ok(summary);
        }

        private static Vector3d ComputeSafeVertexNormal(
            DMesh3 mesh,
            int vid,
            List<int> tris,
            List<(Vector3d Dir, int Exp)> scaledNormals)
        {
            tris.Clear();
            scaledNormals.Clear();
            foreach (int tid in mesh.VtxTrianglesItr(vid))
                tris.Add(tid);
            if (tris.Count == 0)
                return Vector3d.Zero;

            tris.Sort();

            int maxAreaExp = int.MinValue;
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            for (int i = 0; i < tris.Count; ++i)
            {
                mesh.GetTriVertices(tris[i], ref a, ref b, ref c);

                // Cyclic permutation anchored at the smallest-magnitude vertex preserves orientation
                // while preventing a huge coordinate on one leg from flushing a tiny perpendicular leg to 0.
                double ma = a.MaxAbs, mb = b.MaxAbs, mc = c.MaxAbs;
                Vector3d p0 = a, p1 = b, p2 = c;
                if (mb < ma && mb <= mc)
                {
                    p0 = b; p1 = c; p2 = a;
                }
                else if (mc < ma && mc < mb)
                {
                    p0 = c; p1 = a; p2 = b;
                }

                if (!ComputeNormalizedEdge(p0, p1, out Vector3d u1, out int exp1))
                    continue;
                if (!ComputeNormalizedEdge(p0, p2, out Vector3d u2, out int exp2))
                    continue;

                Vector3d cross = u1.Cross(u2);
                double crossMax = cross.MaxAbs;
                if (!(crossMax > 0) || !MathUtil.IsFinite(crossMax))
                    continue;

                int cExp = GetBinaryExponent(crossMax);
                Vector3d dir = ScaleByPow2(cross, -cExp);
                int areaExp = exp1 + exp2 + cExp;
                scaledNormals.Add((dir, areaExp));
                if (areaExp > maxAreaExp)
                    maxAreaExp = areaExp;
            }

            if (scaledNormals.Count == 0)
                return Vector3d.Zero;

            Vector3d sum = Vector3d.Zero;
            for (int i = 0; i < scaledNormals.Count; ++i)
            {
                int relExp = scaledNormals[i].Exp - maxAreaExp;
                if (relExp < -1075)
                    continue;
                sum += ScaleByPow2(scaledNormals[i].Dir, relExp);
            }

            return MeshNormals.UnitOrZero(sum);
        }

        private static bool ComputeNormalizedEdge(Vector3d p0, Vector3d p1, out Vector3d unit, out int exp)
        {
            Vector3d d = p1 - p0;
            int preExp = 0;
            if (!d.IsFinite)
            {
                double s = Pow2(-512);
                d = new Vector3d(p1.x * s - p0.x * s, p1.y * s - p0.y * s, p1.z * s - p0.z * s);
                preExp = 512;
            }

            double maxAbs = d.MaxAbs;
            if (!(maxAbs > 0) || !MathUtil.IsFinite(maxAbs))
            {
                unit = Vector3d.Zero;
                exp = 0;
                return false;
            }

            int dExp = GetBinaryExponent(maxAbs);
            unit = ScaleByPow2(d, -dExp);
            exp = dExp + preExp;
            return true;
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
