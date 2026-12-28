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
    /// The judge of every method (#2964; second version, after the review of PR 4016 planted faults that the first accepted; JudgeFaults has them). Made of the library's own final checks: valid tets,
    /// border without crossings, volume error at most 5 % (exact for closed inputs), 1st percentile of the dihedral angles at least 5 degrees, no tet below 1 degree. The shape is compared with the solid
    /// of the input, not with its triangles: for a closed input its exact union, where the winding number is not 0 (so parts that cross or are inside out are read right). Neither surface is farther than
    /// 2 % of the diagonal from the other, and parts, hollow spaces and through holes are the same.
    /// </summary>
    static class Judge
    {
        const double FarLimit = 0.02, Thin = 0.002;       // of the diagonal; Thin: twice the tolerance of the methods that have one
        // (the percentile falls when good tets go; this number does not)
        static int flat(TetMesh3 r, double below)
        {
            int n = 0; int[,] e = { { 0, 1, 2, 3 }, { 0, 2, 3, 1 }, { 0, 3, 1, 2 }, { 1, 2, 0, 3 }, { 1, 3, 2, 0 }, { 2, 3, 0, 1 } };
            foreach (Index4i t in r.Tets) {
                for (int k = 0; k < 6; ++k) {
                    Vector3d a = r.Vertices[t[e[k, 0]]], d = r.Vertices[t[e[k, 1]]] - a, u = d.Cross(r.Vertices[t[e[k, 2]]] - a), v = d.Cross(r.Vertices[t[e[k, 3]]] - a);
                    if (Vector3d.AngleD(u.Normalized, v.Normalized) < below) { ++n; break; }
                }
            }
            return n;
        }
        public static string Line(TetMesh3 result, DMesh3 given, out bool solved)
        {
            solved = false;
            // the kind of input is a matter of the input alone, so every method's row names the same one
            DMesh3 solid = Welded(given); bool closed = Closed(solid); double size = solid.GetBounds().DiagonalLength;
            var sw = Stopwatch.StartNew(); DMesh3 union = closed ? Union(solid, () => sw.Elapsed.TotalSeconds > 60) : null; int joinable = union == null ? 0 : TetMeshFidelity.touching_parts(union, 1e-4 * size); bool touches = joinable > 0 || union != null && Touches(union);      // (60 s: a limit of the judge, not of the method)
            string kind = !closed ? "open" : union == null ? "closed, no union" : touches ? "closed, touches itself" : "closed";
            if (result == null || result.Tets.Count == 0) return $"NOT SOLVED no tets, input {kind};";
            string invalid = TetMeshQuality.NotValidReason(result); if (invalid != null) return $"NOT SOLVED tets {result.Tets.Count}, not valid: {invalid}, input {kind};";
            var fails = new List<string>(); DMesh3 border = result.ToSurfaceMesh();
            if (MeshRepairMetrics.HasSelfIntersections(border)) fails.Add("border crosses itself");
            TetQualityStatistics q = TetMeshQuality.Measure(result); double worst = q.MinDihedral.Worst, p1 = q.MinDihedral.Worst1Percent;
            if (!(p1 >= 5)) fails.Add("1st percentile of the angles below 5"); if (!(worst >= 1)) fails.Add("tet below 1 degree");
            var shared = new TetInputStructures(); TetMeshFidelity fid = TetMeshFidelity.Measure(result, solid, shared); fid.Judge(result, solid, shared); var topology = fid.Topology;
            if (topology == TetMeshFidelity.TopologyResult.NotComparable && union != null && !touches) topology = TopologyAgainst(union, result);
            string counts = "parts and hollows not compared";
            if (union != null) {
                Shells got = Count(border, size), want = Count(union, size), raw = Count(solid, size); counts = $"parts {got.Parts} of {want.Parts}, hollows {got.Hollows} of {want.Hollows}, holes {got.Holes} of {want.Holes}";
                if (want.ThinParts + want.ThinHollows > 0) counts += $" (and {want.ThinParts}, {want.ThinHollows} small or thin)";
                // (a hollow that touches the outside along a line or in a point is one shell in the union and two in the input: both counts are right)
                int parts = Math.Max(want.Parts, touches ? raw.Parts : 0) + want.ThinParts, hollows = Math.Max(want.Hollows, touches ? raw.Hollows : 0) + want.ThinHollows;
                
                if (got.Parts < want.Parts - joinable || got.Parts > parts || got.Hollows < want.Hollows || got.Hollows > hollows) fails.Add("parts or hollows different");
                // (the library compares no more than 64 parts)
                if (topology == TetMeshFidelity.TopologyResult.NotComparable) { if (!touches) topology = got.Holes == want.Holes ? TetMeshFidelity.TopologyResult.Same : TetMeshFidelity.TopologyResult.Different; }
            }
            // slits without width between crossing bodies count as holes of the exact union (112530: 43, and 27 to 31 if its surface moves by 0.01 %), so holes are wrong only outside the range of such counts
            if (topology == TetMeshFidelity.TopologyResult.Different && union != null && Count(border, size).Parts == Count(union, size).Parts) {
                int least = Count(union, size).Holes, most = least, got = Count(border, size).Holes;
                foreach (double by in new[] { 1e-5, -1e-5, 1e-4, -1e-4 }) if (Union(Moved(solid, by * size), null) is DMesh3 moved) { int h = Count(moved, size).Holes; least = Math.Min(least, h); most = Math.Max(most, h); }
                if (most > least) counts += $" ({least} to {most} if its surface moves by 0.01 %)"; if (got >= least && got <= most) topology = TetMeshFidelity.TopologyResult.NotComparable;
            }
            if (topology == TetMeshFidelity.TopologyResult.Different) fails.Add("topology different");
            double error; string how; var exact = new TetMeshFidelity(); sw.Restart();
            if (closed && exact.MeasureVolumesExactly(result, solid, () => sw.Elapsed.TotalSeconds > 60) && !double.IsNaN(exact.VolumeError)) { error = exact.VolumeError; how = "exact"; }
            else {
                for (int times = 4; times <= TetMeshFidelity.MostSampleTimes && fid.VolumeInDoubt(0.05); times *= 4) fid.SampleVolume(result, solid, shared, times);
                error = fid.VolumeError; how = "sampled";
            }
            if (!(error <= 0.05)) fails.Add("volume");
            // both ways. An open input: tets that close an opening are far from it by right, see AddedToOpen
            DMesh3 reference = union ?? solid; double lost = Farthest(reference, border, reference, union != null, size) / size, added = Farthest(border, reference, null, true, size) / size;
            if (!(lost <= FarLimit)) fails.Add("part of the input lost or filled"); if (closed ? !(added <= FarLimit) : AddedToOpen(border, solid, size)) fails.Add("something added");
            solved = fails.Count == 0;
            return $"{(solved ? "SOLVED" : "NOT SOLVED")} input {kind}; tets {result.Tets.Count}, volume error {100 * error:F2} % {how}, topology {topology}, {counts}, angles: worst {worst:F2}, 1st percentile {p1:F2}, median {q.MinDihedral.Median:F1}, tets below 10 degrees {flat(result, 10)}, below 15 {flat(result, 15)}, input at most {100 * lost:F2} % from the border, border {100 * added:F2} % from the input{(fails.Count > 0 ? "; " + string.Join(", ", fails) : "")}";
        }
        static DMesh3 Welded(DMesh3 given) { var m = new DMesh3(given, true); new MergeCoincidentEdges(m) { MergeDistance = 0 }.Apply(); return new DMesh3(m, true); }
        static DMesh3 Moved(DMesh3 m, double by)
        {
            var r = new DMesh3(m, true); foreach (int v in m.VertexIndices()) { Vector3d n = Vector3d.Zero; foreach (int t in m.VtxTrianglesItr(v)) n += m.GetTriArea(t) * m.GetTriNormal(t); if (n.Length > 0) r.SetVertex(v, m.GetVertex(v) + by * n.Normalized); }
            return r;
        }
        static bool Closed(DMesh3 m) => !m.EdgeIndices().Any(e => m.IsBoundaryEdge(e));
        internal static bool IsClosed(DMesh3 given) => Closed(Welded(given));
        internal static TetMeshFidelity.TopologyResult TopologyAgainst(DMesh3 union, TetMesh3 result)
        {
            var shared = new TetInputStructures(); var f = TetMeshFidelity.Measure(result, union, shared); f.Judge(result, union, shared); return f.Topology;
        }
        // the solid where the winding number is above 0, and that where it is below (parts inside out), each with its front outside; null: cut off or failed
        internal static DMesh3 Union(DMesh3 solid, Func<bool> cancel)
        {
            var both = new DMesh3();
            for (int side = 0; side < 2; ++side) {
                var turned = new DMesh3(solid, true); if (side == 1) turned.ReverseOrientation();
                if (!TetMeshFidelity.ResolveCancellable(turned, cancel, out DMesh3 part) || part == null) return null;
                MeshEditor.Append(both, part);
            }
            return both.TriangleCount > 0 ? both : null;
        }
        // do parts of a closed surface touch in an edge or a point (vertices at equal positions, or one vertex with several fans)
        static bool Touches(DMesh3 m)
        {
            var at = new HashSet<Vector3d>();
            foreach (int v in m.VertexIndices()) if (m.GetVtxTriangleCount(v) > 0 && (!at.Add(m.GetVertex(v) + Vector3d.Zero) || m.IsBowtieVertex(v))) return true;
            return false;
        }
        struct Shells { public int Parts, Hollows, ThinParts, ThinHollows, Holes; }
        // outer and inner shells, and the through holes of them all. Shells smaller than 1 % of the diagonal, parts thinner than 0.01 % (leftovers of rounding in the union) and hollows thinner than twice
        // the tolerance may be there or not
        static Shells Count(DMesh3 m, double diagonal)
        {
            var cc = new MeshConnectedComponents(m); cc.FindConnectedT(); var n = new Shells();
            foreach (var c in cc) {
                var (v, area, b) = Measure(m, c.Indices); bool thin = b.DiagonalLength < 0.01 * diagonal || 2 * Math.Abs(v) < (v > 0 ? 1e-4 : Thin) * diagonal * area;
                if (v > 0) { if (thin) n.ThinParts++; else n.Parts++; } else if (v < 0) { if (thin) n.ThinHollows++; else n.Hollows++; }
                if (!thin) { var used = new HashSet<int>(); foreach (int t in c.Indices) { Index3i i = m.GetTriangle(t); used.Add(i.a); used.Add(i.b); used.Add(i.c); } n.Holes += 1 - (used.Count - c.Indices.Length / 2) / 2; }
            }
            return n;
        }
        static (double Volume, double Area, AxisAlignedBox3d Box) Measure(DMesh3 m, int[] triangles)
        {
            double v = 0, area = 0; var b = AxisAlignedBox3d.Empty; Vector3d p = Vector3d.Zero, q = p, r = p; m.GetTriVertices(triangles[0], ref p, ref q, ref r); Vector3d o = p;
            foreach (int t in triangles) { m.GetTriVertices(t, ref p, ref q, ref r); v += (p - o).Dot((q - o).Cross(r - o)) / 6; area += (q - p).Cross(r - p).Length / 2; b.Contain(p); b.Contain(q); b.Contain(r); }
            return (v, area, b);
        }
        // a border that closes an opening passes where the winding number of the input is about 1/2 (in a flat opening exactly). Where it is far from the input and the winding number says clearly inside or
        // outside, the result has something that the input has not
        static bool AddedToOpen(DMesh3 border, DMesh3 input, double diagonal)
        {
            var tree = new DMeshAABBTree3(input, true); tree.FastWindingNumber(Vector3d.Zero);
            foreach (int t in border.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = a, c = a; border.GetTriVertices(t, ref a, ref b, ref c);
                foreach (Vector3d p in new[] { (a + b + c) / 3, a, b, c }) {
                    if (tree.FindNearestTriangle(p, out _, FarLimit * diagonal) != DMesh3.InvalidID) continue;
                    double w = Math.Abs(tree.FastWindingNumber(p)); if (w < 0.2 || w > 0.8) return true;
                }
            }
            return false;
        }
        // the farthest point of a surface from another, over points spaced 0.25 % of the diagonal apart or closer. With a solid, the points that are no matter of shape are left out: buried ones (the solid
        // on both sides; a union has none) and those in a gap narrower than Thin, where no ball that wide touches them from outside (so also the thin hollows of parts that nearly touch)
        static double Farthest(DMesh3 from, DMesh3 to, DMesh3 solid, bool isUnion, double diagonal)
        {
            var tree = new DMeshAABBTree3(to, true); double h = 0.0025 * diagonal, most = 0;
            DMeshAABBTree3 own = null; if (solid != null) { own = new DMeshAABBTree3(solid, true); own.FastWindingNumber(Vector3d.Zero); }
            foreach (int t in from.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = a, c = a; from.GetTriVertices(t, ref a, ref b, ref c); Vector3d n = (b - a).Cross(c - a); double l = n.Length; if (l > 0) n /= l;
                int k = Math.Clamp((int)Math.Ceiling(Math.Max(a.Distance(b), Math.Max(b.Distance(c), c.Distance(a))) / h), 1, 400);
                for (int i = 0; i <= k; ++i) for (int j = 0; i + j <= k; ++j) {
                    Vector3d p = a + (i / (double)k) * (b - a) + (j / (double)k) * (c - a);
                    if (most > 0 && tree.FindNearestTriangle(p, out _, most) != DMesh3.InvalidID) continue;
                    if (tree.FindNearestTriangle(p, out double d2) == DMesh3.InvalidID) return double.PositiveInfinity;
                    double d = Math.Sqrt(d2); if (d <= most) continue;
                    if (own != null && l > 0 && d > Thin * diagonal) {
                        bool inside(double s) => Math.Abs(own.FastWindingNumber(p + (s * diagonal) * n)) >= 0.5;
                        if (inside(1e-4) && inside(-1e-4)) continue;
                        double r = Thin / 2 * diagonal; if (isUnion && own.FindNearestTriangle(p + r * n, out _, 0.999 * r) != DMesh3.InvalidID) continue;
                    }
                    most = d;
                }
            }
            return most;
        }

        /// <summary> arm: library (MeshEnvelopeTetrahedralization), envelope, envelope-grow, default, tolerance (SurfaceTolerance 0.001), finished (the same with FinishSurfaceTolerance), or a file of doubles and ints written from another program's result </summary>
        public static TetMesh3 Run(string arm, DMesh3 mesh, out string note)
        {
            note = "";
            if (arm == "envelope" || arm == "envelope-grow" || arm == "envelope-near" || arm == "envelope-both") {       // (grow: sizes grow at once and a lower target energy, 18 % more tets and a ninth of the flat ones, #2964 8084122721)
                var steps = new List<string>(); var m = new EnvelopeMesher { GrowAtOnce = arm == "envelope-grow" || arm == "envelope-both", NearOnly = arm == "envelope-near" || arm == "envelope-both", Log = l => { if (l.StartsWith("  ") && !l.StartsWith("   ") || l.Contains(" s  ")) steps.Add(l.Trim()); } }; TetMesh3 r = m.Compute(mesh);
                note = $"tolerance {m.UsedTolerance}, rounds {m.Rounds}, never inserted {m.NeverInserted}, bits {Program.Hash(r)} | steps: {string.Join("; ", steps)}"; if (m.Refused != null) note = $"refused: {m.Refused} | {note}"; return m.Refused == null ? r : null;
            }
            if (arm == "library" || arm == "library-moved") {       // (the class that came out of this prototype)
                var t = new MeshEnvelopeTetrahedralization(mesh) { RetryFromSolid = arm == "library" }; bool ok = t.Compute(); note = $"tolerance {t.UsedTolerance}, bits {(t.Result == null ? "none" : Program.Hash(t.Result))}, {string.Join(", ", t.Counts.Select(c => c.Key + " " + c.Value))}, whole distance {100 * (t.Fidelity == null ? double.NaN : t.Fidelity.WholeSurfaceDistance / mesh.GetBounds().DiagonalLength):F2} %";
                if (!ok) note = $"refused: {t.Status} {t.Error} | {note}"; return ok ? t.Result : null;
            }
            if (arm == "default" || arm == "tolerance" || arm == "finished") {
                var t = new MeshTetrahedralization(mesh) { FillEnclosedCavities = false, SurfaceTolerance = arm == "default" ? 0 : 0.001, FinishSurfaceTolerance = arm == "finished" }; bool ok = t.Compute();
                note = ok ? "" : $"refused: {t.Status} {t.Error}"; return ok ? t.Result : null;
            }
            var res = new TetMesh3(); using var f = new BinaryReader(File.OpenRead(arm)); int nv = f.ReadInt32(), nt = f.ReadInt32();
            for (int i = 0; i < nv; ++i) res.Vertices.Add(new Vector3d(f.ReadDouble(), f.ReadDouble(), f.ReadDouble()));
            for (int i = 0; i < nt; ++i) res.Tets.Add(new Index4i(f.ReadInt32(), f.ReadInt32(), f.ReadInt32(), f.ReadInt32()));
            // (positive orientation as the library has it)
            for (int i = 0; i < nt; ++i) { Index4i t = res.Tets[i]; if (ExactPredicates.Orient3d(res.Vertices[t.a], res.Vertices[t.b], res.Vertices[t.c], res.Vertices[t.d]) < 0) res.Tets[i] = new Index4i(t.b, t.a, t.c, t.d); }
            AddBorder(res); return res;
        }
        internal static void AddBorder(TetMesh3 res)
        {
            // the faces without a partner, outward
            var faces = new Dictionary<(int, int, int), (int, int, int)>();
            foreach (Index4i t in res.Tets) for (int k = 0; k < 4; ++k) {
                int a = t[TetComplex.F[3 * k]], b = t[TetComplex.F[3 * k + 1]], c = t[TetComplex.F[3 * k + 2]]; int lo = Math.Min(a, Math.Min(b, c)), hi = Math.Max(a, Math.Max(b, c));
                if (!faces.Remove((lo, a + b + c - lo - hi, hi))) faces[(lo, a + b + c - lo - hi, hi)] = (a, b, c);
            }
            foreach (var (a, b, c) in faces.Values) res.BoundaryTriangles.Add(new Index3i(a, b, c));
        }
    }
}
