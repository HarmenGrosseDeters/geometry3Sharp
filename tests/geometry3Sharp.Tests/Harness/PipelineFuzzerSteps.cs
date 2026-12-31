using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using g3;
using gs;

namespace geometry3Sharp.Tests
{
    // the first set of steps of the pipeline fuzzer (see PipelineFuzzer): the parameters are fractions of the extent of the input, drawn from the step's seed

    /// <summary> Remesher with ApplySafePreset, projected onto the input, boundary edges fixed on an open mesh </summary>
    public sealed class RemeshStep : PipelineStep
    {
        public override string Name => "Remesh";
        /// <summary>
        /// Remesher.SeparateSweeps and Remesher.KeepNarrowGaps. False, not the default: a recorded chain (its text, or a seed) has to give the mesh it was recorded with, or a
        /// regression test silently tests something else. PipelineFuzzer.DefaultSettingSteps has the default
        /// </summary>
        public bool SeparateSweeps = false;
        public override FuzzStepResult Run(DMesh3 m, Random rng)
        {
            double edge = Extent(m) * (0.05 + 0.1 * rng.NextDouble());
            bool closed = IsClosedMesh(m);
            var work = new DMesh3(m);
            var r = new Remesher(work) { MinTriangleQuality = 0, SeparateSweeps = SeparateSweeps, KeepNarrowGaps = SeparateSweeps };
            r.ApplySafePreset();
            r.SetTargetEdgeLength(edge);
            r.SetProjectionTarget(MeshProjectionTarget.Auto(m));
            if (!closed) MeshConstraintUtil.FixAllBoundaryEdges(r);
            int passes = 2 + rng.Next(2);
            for (int k = 0; k < passes; ++k) r.BasicRemeshPass();
            return new FuzzStepResult { Mesh = new DMesh3(work, true), Keeps = true };
        }
    }

    /// <summary> Reducer to a fraction of the triangles, without self-intersections, boundary fixed on an open mesh </summary>
    public sealed class ReduceStep : PipelineStep
    {
        public override string Name => "Reduce";
        /// <summary> Reducer.KeepShape. False, not the default, for the reason given at RemeshStep.SeparateSweeps. PipelineFuzzer.DefaultSettingSteps has the default </summary>
        public bool KeepShape = false;
        public override FuzzStepResult Run(DMesh3 m, Random rng)
        {
            int target = Math.Max(8, (int)(m.TriangleCount * (0.3 + 0.5 * rng.NextDouble())));
            if (target >= m.TriangleCount) return FuzzStepResult.Skip();
            return new FuzzStepResult { Mesh = ScenarioInputs.Reduce(m, target, !IsClosedMesh(m), keepShape: KeepShape), Keeps = true };
        }
    }

    /// <summary> MeshOffset by a fraction of the extent, inwards or outwards; applies to a clean solid (closed, no self-intersection) </summary>
    public sealed class OffsetStep : PipelineStep
    {
        /// <summary> false: the plain contour, for a fixed chain whose later step needs the mesh it was recorded with </summary>
        public bool RefineMissingSurface = true;
        public override string Name => "Offset";
        public override FuzzStepResult Run(DMesh3 m, Random rng)
        {
            double sign = rng.Next(2) == 0 ? 1 : -1, d = sign * Extent(m) * (0.02 + 0.06 * rng.NextDouble());
            if (!IsClosedMesh(m) || MeshRobustRepair.NotCleanReason(m) != "") return FuzzStepResult.Skip();
            var o = new MeshOffset(m, d) { RelativeCellSize = 0.5, RefineMissingSurface = RefineMissingSurface, FallbackToFinerCell = RefineMissingSurface };
            o.Compute();
            switch (o.ResultStatus) {
                case MeshOffset.Status.Success:
                case MeshOffset.Status.LargePartMissing:            // (a part too thin for the finest cells within the limits; the mesh keeps the promises of Success)
                    // Success promises a closed, manifold mesh; a clean solid only where it says so (SelfIntersectionFree: false in some frames, eg
                    // a far translation, with the same mesh otherwise), and then NotCleanReason must agree with the flag
                    return new FuzzStepResult { Mesh = o.Result, Keeps = true, Solid = o.SelfIntersectionFree, UnorderedIds = true };
                case MeshOffset.Status.Empty:
                    if (d < 0) return FuzzStepResult.Skip();        // the inset is beyond the thickness: documented
                    return FuzzStepResult.Fail("Empty for an outset");
                case MeshOffset.Status.NotResolved:
                    if (d < 0) return FuzzStepResult.Skip();        // an inset that may have left a part thinner than the grid: documented (try SuggestedCellSize)
                    return FuzzStepResult.Fail("NotResolved for an outset");
                case MeshOffset.Status.GridTooLarge:
                    return FuzzStepResult.Skip();
                default:
                    // (Failed, InvalidInput and the others are documented statuses of inputs the class cannot handle; on a clean closed solid they are findings)
                    return FuzzStepResult.Fail("status " + o.ResultStatus + " on a clean closed solid");
            }
        }
    }

    /// <summary> MeshAutoRepair of a copy; true is expected (false is a cancel), a closed input stays closed </summary>
    public sealed class AutoRepairStep : PipelineStep
    {
        public override string Name => "AutoRepair";
        public override FuzzStepResult Run(DMesh3 m, Random rng)
        {
            var work = new DMesh3(m);
            var repair = new MeshAutoRepair(work);
            if (!repair.Apply()) return FuzzStepResult.Fail("Apply() returned false without a cancel");
            if (work.TriangleCount == 0) return FuzzStepResult.Skip();
            return new FuzzStepResult { Mesh = new DMesh3(work, true), Keeps = true };
        }
    }

    /// <summary> MeshIterativeSmooth of all vertices (the same topology) </summary>
    public sealed class SmoothStep : PipelineStep
    {
        public override string Name => "Smooth";
        public override FuzzStepResult Run(DMesh3 m, Random rng)
        {
            var work = new DMesh3(m);
            var smooth = new MeshIterativeSmooth(work, work.VertexIndices().ToArray(), true) {
                Alpha = 0.1 + 0.3 * rng.NextDouble(), Rounds = 1 + rng.Next(5),
                SmoothType = (MeshIterativeSmooth.SmoothTypes)rng.Next(3) };
            if (!smooth.Smooth()) return FuzzStepResult.Fail("Smooth() returned false");
            if (work.TriangleCount != m.TriangleCount) return FuzzStepResult.Fail("the triangle count changed");
            return new FuzzStepResult { Mesh = work, Keeps = true };
        }
    }

    /// <summary> OBJ, STL or PLY write and read of the mesh (a temp file): read-only, the read mesh has the triangle count and the extent of the input </summary>
    public sealed class IoRoundTripStep : PipelineStep
    {
        public override string Name => "IoRoundTrip";
        public override bool RunsInFrames => false;
        public override FuzzStepResult Run(DMesh3 m, Random rng)
        {
            string ext = new[] { "obj", "stl", "ply" }[rng.Next(3)];
            string dir = Path.Combine(Path.GetTempPath(), "g3-fuzz-" + Guid.NewGuid().ToString("N"));
            Directory.CreateDirectory(dir);
            DMesh3 back;
            try {
                string f = Path.Combine(dir, "m." + ext);
                IOWriteResult w = StandardMeshWriter.WriteMesh(f, m, WriteOptions.Defaults);
                if (w.code != IOCode.Ok) return FuzzStepResult.Fail("write " + ext + ": " + w.code + " " + w.message);
                var builder = new DMesh3Builder();
                // STL: weld identical points only, which is what TriangleLoss describes. The default may take a tolerant weld for a mesh that
                // is unclean before the step (far from the origin, long chain seed 1051528) and drop more, with a warning (#4106)
                var ropt = new ReadOptions();
                ropt.CustomFlags.Integers[STLReader.StrategyFlag] = (int)STLReader.Strategy.IdenticalVertexWeld;
                IOReadResult r = StandardMeshReader.ReadFile(f, ext == "stl" ? ropt : ReadOptions.Defaults, builder);
                if (r.code != IOCode.Ok) return FuzzStepResult.Fail("read " + ext + ": " + r.code + " " + r.message);
                if (builder.Meshes.Count != 1) return FuzzStepResult.Fail(ext + ": " + builder.Meshes.Count + " meshes read");
                back = builder.Meshes[0];
            } finally {
                try { Directory.Delete(dir, true); } catch (IOException) { } catch (UnauthorizedAccessException) { }
            }
            string lost = TriangleLoss(ext, m, back);
            if (lost != null) return FuzzStepResult.Fail(lost);
            // (STL only writes triangle vertices, so compare triangle bounds; STL and PLY store floats by default, so allow relative rounding)
            AxisAlignedBox3d a = MeshRepairMetrics.TriangleBounds(m), b = MeshRepairMetrics.TriangleBounds(back);
            double tol = 1e-5 * Math.Max(a.MaxDim, Math.Max(Math.Abs(a.Center.x) + Math.Abs(a.Center.y) + Math.Abs(a.Center.z), 1e-300));
            if (a.Min.Distance(b.Min) > tol || a.Max.Distance(b.Max) > tol) return FuzzStepResult.Fail(ext + ": the bounds changed by " + Math.Max(a.Min.Distance(b.Min), a.Max.Distance(b.Max)) + " (tolerance " + tol + ")");
            return new FuzzStepResult();
        }

        /// <summary>
        /// null, or why the read mesh does not have the written triangles. STL stores no indices, so vertices at one point become
        /// one: a triangle with two corners at one point is left out by the reader, and only such a triangle may be missing.
        /// </summary>
        internal static string TriangleLoss(string ext, DMesh3 written, DMesh3 read)
        {
            int expected = ext == "stl" ? written.TriangleCount - CollapsedCount(written) : written.TriangleCount;
            if (read.TriangleCount != expected) return ext + ": " + read.TriangleCount + " triangles read, " + expected + " expected of " + written.TriangleCount + " written";
            // the step welds identical points only, and ascii STL keeps every bit: the other triangles are all there, the same way round
            if (ext == "stl" && !CornerSets(written).SequenceEqual(CornerSets(read))) return "stl: a triangle was read with other corners or turned";
            return null;
        }

        /// <summary> the triangles with two corners at exactly one point </summary>
        internal static int CollapsedCount(DMesh3 m) => m.TriangleIndices().Count(t => Collapsed(m, t));

        static bool Collapsed(DMesh3 m, int t)
        {
            Index3i i = m.GetTriangle(t);
            Vector3d a = m.GetVertex(i.a), b = m.GetVertex(i.b), c = m.GetVertex(i.c);
            return a == b || b == c || c == a;
        }

        /// <summary> the corners of every triangle that is not collapsed, each from its first corner in a fixed order (so a turned triangle differs), and the list in one </summary>
        static IEnumerable<string> CornerSets(DMesh3 m)
        {
            return m.TriangleIndices().Where(t => !Collapsed(m, t)).Select(t => {
                Index3i i = m.GetTriangle(t);
                var corners = new[] { i.a, i.b, i.c }.Select(v => m.GetVertex(v)).Select(p => BitConverter.DoubleToInt64Bits(p.x + 0.0) + "," +
                    BitConverter.DoubleToInt64Bits(p.y + 0.0) + "," + BitConverter.DoubleToInt64Bits(p.z + 0.0)).ToArray();
                return Enumerable.Range(0, 3).Select(j => corners[j] + ";" + corners[(j + 1) % 3] + ";" + corners[(j + 2) % 3]).OrderBy(k => k, StringComparer.Ordinal).First();
            }).OrderBy(k => k, StringComparer.Ordinal);
        }
    }

    /// <summary> PolyhedralGeodesicDistance from one vertex, a read-only check: never below the straight distance, zero at the source </summary>
    public sealed class GeodesicStep : PipelineStep
    {
        public override string Name => "Geodesic";
        public override FuzzStepResult Run(DMesh3 m, Random rng)
        {
            int[] ids = m.VertexIndices().ToArray();
            int src = ids[rng.Next(ids.Length)];
            var g = new PolyhedralGeodesicDistance(m);
            PolyhedralGeodesicStatus st = g.Compute(new[] { src });
            // documented refusals (slivers, a budget, a part that stays unreached) make the step a no-op; any other status is a failure
            if (st == PolyhedralGeodesicStatus.DegenerateTriangles || st == PolyhedralGeodesicStatus.WindowLimit || st == PolyhedralGeodesicStatus.PartiallyReached) return FuzzStepResult.Skip();
            if (st != PolyhedralGeodesicStatus.Ok) return FuzzStepResult.Fail("status " + st + " on a closed or open manifold mesh");
            Vector3d ps = m.GetVertex(src);
            double ext = Extent(m);
            if (g.Distance[src] != 0) return FuzzStepResult.Fail("the distance at the source is " + g.Distance[src]);
            // Ok guarantees a distance for every vertex of the source's connected component (over the edges); the others are NaN
            var inComponent = new HashSet<int> { src };
            var queue = new Queue<int>(); queue.Enqueue(src);
            while (queue.Count > 0)
                foreach (int nb in m.VtxVerticesItr(queue.Dequeue()))
                    if (inComponent.Add(nb)) queue.Enqueue(nb);
            foreach (int v in ids) {
                double d = g.Distance[v], straight = m.GetVertex(v).Distance(ps);
                if (!inComponent.Contains(v)) {
                    if (!double.IsNaN(d)) return FuzzStepResult.Fail("vertex " + v + " is in another component, distance " + d);
                    continue;
                }
                if (double.IsNaN(d) || double.IsInfinity(d) || d < 0) return FuzzStepResult.Fail("Ok, but vertex " + v + " of the source's component has distance " + d);
                if (d < straight - 1e-9 * ext) return FuzzStepResult.Fail("vertex " + v + ": distance " + d + " below the straight distance " + straight);
            }
            return new FuzzStepResult();
        }
    }

    /// <summary> MeshPrincipalCurvature, a read-only check: finite, K1 >= K2 where valid </summary>
    public sealed class CurvatureStep : PipelineStep
    {
        public override string Name => "Curvature";
        public override FuzzStepResult Run(DMesh3 m, Random rng)
        {
            MeshPrincipalCurvature pc = MeshPrincipalCurvature.Compute(m, rng.Next(3));
            // (#4215: a boolean can leave a body of 1e-7, which a tiny frame at map coordinates rounds to two triangles back to back: no normal, no curvature.
            // Only a mesh far larger than the spacing of its coordinates must have a valid vertex)
            AxisAlignedBox3d box = m.GetBounds();
            bool body = Extent(m) > 1e4 * MathUtil.Epsilon * Math.Max(box.Min.MaxAbs, box.Max.MaxAbs);
            if (body && IsClosedMesh(m) && !m.VertexIndices().Any(v => pc.Valid[v])) return FuzzStepResult.Fail("no valid vertex on a closed mesh");
            foreach (int v in m.VertexIndices()) {
                if (!pc.Valid[v]) continue;
                if (double.IsNaN(pc.K1[v]) || double.IsNaN(pc.K2[v]) || double.IsInfinity(pc.K1[v]) || double.IsInfinity(pc.K2[v])) return FuzzStepResult.Fail("vertex " + v + ": non-finite curvature");
                if (pc.K1[v] < pc.K2[v]) return FuzzStepResult.Fail("vertex " + v + ": K1 " + pc.K1[v] + " < K2 " + pc.K2[v]);
            }
            return new FuzzStepResult();
        }
    }
}
