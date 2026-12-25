using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using g3;
using gs;

namespace TetEnvelopeMesher
{
    /// <summary>
    /// The common judge of gate 3 (#2964, comment 8071201479), the same for every method, made of the library's own final checks: valid tets, border without crossings,
    /// volume error at most 5 % (exact for closed inputs), topology not different, hollow spaces kept, 1st percentile of the dihedral angles at least 5 degrees, no tet below 1 degree,
    /// no part of the input farther than 2 % of the diagonal from the result.
    /// </summary>
    static class Judge
    {
        public static string Line(TetMesh3 result, DMesh3 given, out bool solved)
        {
            solved = false;
            if (result == null || result.Tets.Count == 0) return "NOT SOLVED no tets";
            string invalid = TetMeshQuality.NotValidReason(result); if (invalid != null) return $"NOT SOLVED tets {result.Tets.Count}, not valid: {invalid}";
            var fails = new List<string>(); DMesh3 border = result.ToSurfaceMesh();
            if (MeshRepairMetrics.HasSelfIntersections(border)) fails.Add("border crosses itself");
            var solid = new DMesh3(given, true); new MergeCoincidentEdges(solid) { MergeDistance = 0 }.Apply(); solid = new DMesh3(solid, true);
            bool closed = !solid.EdgeIndices().Any(e => solid.IsBoundaryEdge(e));
            TetQualityStatistics q = TetMeshQuality.Measure(result); double worst = q.MinDihedral.Worst, p1 = q.MinDihedral.Worst1Percent;
            if (!(p1 >= 5)) fails.Add("1st percentile of the angles below 5"); if (!(worst >= 1)) fails.Add("tet below 1 degree");
            var shared = new TetInputStructures(); TetMeshFidelity fid = TetMeshFidelity.Measure(result, solid, shared); fid.Judge(result, solid, shared);
            if (fid.Topology == TetMeshFidelity.TopologyResult.Different) fails.Add("topology different");
            var cavities = MeshPostRepairCleanup.FindEnclosedCavities(solid);
            if (closed && cavities.Count > 0) {
                int parts(DMesh3 m) { var c = new MeshConnectedComponents(m); c.FindConnectedT(); return c.Count; }
                if (parts(border) < parts(solid)) fails.Add("hollow space lost");
            }
            double error; string how;
            var exact = new TetMeshFidelity(); var sw = Stopwatch.StartNew();       // (a limit of the judge, not of the method; what it cuts off is reported as sampled)
            if (closed && exact.MeasureVolumesExactly(result, solid, () => sw.Elapsed.TotalSeconds > 60) && !double.IsNaN(exact.VolumeError)) { error = exact.VolumeError; how = "exact"; }
            else {
                for (int times = 4; times <= TetMeshFidelity.MostSampleTimes && fid.VolumeInDoubt(0.05); times *= 4) fid.SampleVolume(result, solid, shared, times);
                error = fid.VolumeError; how = "sampled";
            }
            if (!(error <= 0.05)) fails.Add("volume");
            double far = Farthest(border, solid) / solid.GetBounds().DiagonalLength; if (!(far <= 0.02)) fails.Add("part of the input lost");
            // stricter, for the runs after gate 3: the parts and hollow spaces of the solid, also where the input crosses itself (against its exact union)
            string strict = "not compared";
            if (closed) {
                sw.Restart(); double size = solid.GetBounds().DiagonalLength;
                if (TetMeshFidelity.ResolveCancellable(solid, () => sw.Elapsed.TotalSeconds > 60, out DMesh3 union) && union != null && union.TriangleCount > 0) {
                    var (n0, h0) = Shells(union, size); var (n1, h1) = Shells(border, size); var (n2, h2) = Shells(solid, size); strict = $"parts {n1} of {n0}, hollows {h1} of {h0} (input {n2}, {h2})";
                    // (a hollow that touches the outside along a line is one shell in the union and two in the input: both counts are right)
                    if ((n0 != n1 || h0 != h1) && (n2 != n1 || h2 != h1)) strict = "WRONG " + strict;
                }
            }
            solved = fails.Count == 0;
            return $"{(solved ? "SOLVED" : "NOT SOLVED")} strict: {strict}; tets {result.Tets.Count}, volume error {100 * error:F2} % {how}, topology {fid.Topology}, angles: worst {worst:F2}, 1st percentile {p1:F2}, median {q.MinDihedral.Median:F1}, input at most {100 * far:F2} % away{(closed ? "" : ", input open")}{(cavities.Count > 0 ? $", {cavities.Count} hollow spaces" : "")}{(fails.Count > 0 ? "; " + string.Join(", ", fails) : "")}";
        }
        // outer and inner shells, without those smaller than 1 % of the diagonal (they may lie within the envelope)
        static (int Parts, int Hollows) Shells(DMesh3 m, double diagonal)
        {
            var cc = new MeshConnectedComponents(m); cc.FindConnectedT(); int parts = 0, hollows = 0;
            foreach (var c in cc) {
                double v = 0; var b = AxisAlignedBox3d.Empty; Vector3d p = Vector3d.Zero, q = p, r = p; m.GetTriVertices(c.Indices[0], ref p, ref q, ref r); Vector3d o = p;
                foreach (int t in c.Indices) { m.GetTriVertices(t, ref p, ref q, ref r); v += (p - o).Dot((q - o).Cross(r - o)); b.Contain(p); b.Contain(q); b.Contain(r); }
                if (b.DiagonalLength < 0.01 * diagonal) continue;
                if (v > 0) parts++; else if (v < 0) hollows++;
            }
            return (parts, hollows);
        }
        // the farthest point of the input from the solid (0 inside it), over points spaced 0.25 % of the diagonal apart or closer
        static double Farthest(DMesh3 border, DMesh3 input)
        {
            var tree = new DMeshAABBTree3(border, true); tree.FastWindingNumber(Vector3d.Zero); double h = 0.0025 * input.GetBounds().DiagonalLength, most = 0;
            foreach (int t in input.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = a, c = a; input.GetTriVertices(t, ref a, ref b, ref c);
                int n = Math.Clamp((int)Math.Ceiling(Math.Max(a.Distance(b), Math.Max(b.Distance(c), c.Distance(a))) / h), 1, 400);
                for (int i = 0; i <= n; ++i) for (int j = 0; i + j <= n; ++j) {
                    Vector3d p = a + (i / (double)n) * (b - a) + (j / (double)n) * (c - a);
                    if (tree.FindNearestTriangle(p, out double d2, Math.Max(most, 1e-300)) != DMesh3.InvalidID && Math.Sqrt(d2) <= most) continue;
                    if (tree.FastWindingNumber(p) > 0.5) continue;
                    int near = tree.FindNearestTriangle(p, out d2); most = Math.Max(most, Math.Sqrt(d2));
                }
            }
            return most;
        }

        /// <summary> arm: envelope, default, tolerance (SurfaceTolerance 0.001), or a file of doubles and ints written from another program's result </summary>
        public static TetMesh3 Run(string arm, DMesh3 mesh, out string note)
        {
            note = "";
            if (arm == "envelope") {
                var steps = new List<string>(); var m = new EnvelopeMesher { Log = l => { if (l.StartsWith("  ") && !l.StartsWith("   ") || l.Contains(" s  ")) steps.Add(l.Trim()); } }; TetMesh3 r = m.Compute(mesh);
                note = $"rounds {m.Rounds}, never inserted {m.NeverInserted}, bits {Program.Hash(r)} | steps: {string.Join("; ", steps)}"; return r;
            }
            if (arm == "default" || arm == "tolerance") {
                var t = new MeshTetrahedralization(mesh) { FillEnclosedCavities = false, SurfaceTolerance = arm == "tolerance" ? 0.001 : 0 }; bool ok = t.Compute();
                note = ok ? "" : $"refused: {t.Status} {t.Error}"; return ok ? t.Result : null;
            }
            var res = new TetMesh3(); using var f = new BinaryReader(File.OpenRead(arm)); int nv = f.ReadInt32(), nt = f.ReadInt32();
            for (int i = 0; i < nv; ++i) res.Vertices.Add(new Vector3d(f.ReadDouble(), f.ReadDouble(), f.ReadDouble()));
            for (int i = 0; i < nt; ++i) res.Tets.Add(new Index4i(f.ReadInt32(), f.ReadInt32(), f.ReadInt32(), f.ReadInt32()));
            // (positive orientation as the library has it)
            for (int i = 0; i < nt; ++i) { Index4i t = res.Tets[i]; if (ExactPredicates.Orient3d(res.Vertices[t.a], res.Vertices[t.b], res.Vertices[t.c], res.Vertices[t.d]) < 0) res.Tets[i] = new Index4i(t.b, t.a, t.c, t.d); }
            // the faces without a partner, outward
            var faces = new Dictionary<(int, int, int), (int, int, int)>();
            foreach (Index4i t in res.Tets) for (int k = 0; k < 4; ++k) {
                int a = t[TetComplex.F[3 * k]], b = t[TetComplex.F[3 * k + 1]], c = t[TetComplex.F[3 * k + 2]]; int lo = Math.Min(a, Math.Min(b, c)), hi = Math.Max(a, Math.Max(b, c));
                if (!faces.Remove((lo, a + b + c - lo - hi, hi))) faces[(lo, a + b + c - lo - hi, hi)] = (a, b, c);
            }
            foreach (var (a, b, c) in faces.Values) res.BoundaryTriangles.Add(new Index3i(a, b, c));
            return res;
        }
    }
}
