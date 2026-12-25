using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace gs
{
    // RUN BRANCH ONLY (#2964): why tets below 5 degrees are left in a result of the tolerance route. Not for merge
    public partial class MeshTetrahedralization
    {
        /// <summary> run branch only: receives the census lines </summary>
        public static Action<string> FlatSink;

        static void TetMeshQualityResult(TetMesh3 r, double slide, double envelope, System.Diagnostics.Stopwatch watch, ref string line)
        {
            var q = TetMeshQuality.Measure(r);
            line += $";slide{slide} env{envelope}:{q.MinDihedralBelow5} min {q.MinDihedral.Worst.ToString("F2", System.Globalization.CultureInfo.InvariantCulture)} tets {r.Tets.Count} {watch.Elapsed.TotalSeconds:F0}s{(TetMeshQuality.NotValidReason(r) == null ? "" : " INVALID")}";
        }

        static double Wedge(Vector3d p, Vector3d q, Vector3d r, Vector3d s)     // interior angle at edge pq between the faces (p,q,r) and (q,p,s), outward
        {
            Vector3d n1 = (q - p).Cross(r - p), n2 = (p - q).Cross(s - q);
            double a = Vector3d.AngleD(n1.Normalized, n2.Normalized);
            return n1.Dot(s - p) < 0 ? 180 - a : 180 + a;
        }

        static double SegDist(Vector3d c, Vector3d a, Vector3d b)
        {
            Vector3d u = b - a; double l = u.LengthSquared, t = l > 0 ? Math.Max(0, Math.Min(1, (c - a).Dot(u) / l)) : 0;
            return c.Distance(a + t * u);
        }

        // run branch only: the known gain of a swap. Surface edge ab is long and nearly on cd; swapping to cd leaves better tets
        public static string SwapCanary()
        {
            var m = new TetMesh3();
            // a flat tet with two faces on the surface, on two tets below: swapping ab to cd peels it off
            m.Vertices.AddRange(new[] { new Vector3d(-1, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0.0005), new Vector3d(0, -1, 0.0005), new Vector3d(0, 0, -1) });
            double o(Index4i t) { Vector3d a = m.Vertices[t.a]; return (m.Vertices[t.b] - a).Dot((m.Vertices[t.c] - a).Cross(m.Vertices[t.d] - a)); }
            foreach (Index4i t0 in new[] { new Index4i(0, 1, 2, 3), new Index4i(0, 2, 3, 4), new Index4i(1, 3, 2, 4) }) m.Tets.Add(o(t0) > 0 ? t0 : new Index4i(t0.a, t0.b, t0.d, t0.c));
            var faces = new Dictionary<(int, int, int), (int n, Index3i f)>();
            foreach (Index4i t in m.Tets) for (int i = 0; i < 4; ++i) {
                var f = new Index3i(t[Delaunay3.FacetIndices[i, 0]], t[Delaunay3.FacetIndices[i, 1]], t[Delaunay3.FacetIndices[i, 2]]);
                var x = new[] { f.a, f.b, f.c }; Array.Sort(x); var k = (x[0], x[1], x[2]);
                faces[k] = (faces.TryGetValue(k, out var old) ? old.n + 1 : 1, f);
            }
            foreach (var v in faces.Values) if (v.n == 1) m.BoundaryTriangles.Add(v.f);
            var surface = new DMesh3(); foreach (var p in m.Vertices) surface.AppendVertex(p);
            foreach (var f in m.BoundaryTriangles) surface.AppendTriangle(f.a, f.b, f.c);
            var imp = new TetMeshImprover(m) { EnvelopeTree = new DMeshAABBTree3(surface, true), EnvelopeBounds = new TriangleDeviationBounds(surface) { PatchBound = true }, EnvelopeDistance = 0.001 };
            return imp.SwapDryCount();
        }

        static void FlatCensus(MeshTetrahedralization inner, TetMesh3 tets, DMesh3 input, double d, int exponent)
        {
            string F(double x) { return x.ToString("R", System.Globalization.CultureInfo.InvariantCulture); }
            var imp = inner.KeepSurfaceImprover(tets);
            imp.TargetDegrees = 5; imp.StopAtFirstPercentile = 0;
            imp.Diagnose();
            var boundary = new HashSet<int>(); var bedge = new HashSet<(int, int)>(); var faces = new HashSet<(int, int, int)>();
            (int, int) E(int a, int b) { return a < b ? (a, b) : (b, a); }
            (int, int, int) K(int a, int b, int c) { var x = new[] { a, b, c }; Array.Sort(x); return (x[0], x[1], x[2]); }
            foreach (Index3i f in tets.BoundaryTriangles) { faces.Add(K(f.a, f.b, f.c)); for (int j = 0; j < 3; ++j) { boundary.Add(f[j]); bedge.Add(E(f[j], f[(j + 1) % 3])); } }
            // the input's edges with a small interior angle
            var sharp = new List<(Vector3d, Vector3d, double)>();
            foreach (int e in input.EdgeIndices()) {
                Index2i et = input.GetEdgeT(e); if (et.b == DMesh3.InvalidID) continue;
                Index2i ev = input.GetEdgeV(e);
                Index3i t1 = input.GetTriangle(et.a), t2 = input.GetTriangle(et.b);
                int p = ev.a, q = ev.b; IndexUtil.orient_tri_edge(ref p, ref q, t1);
                int r = IndexUtil.find_tri_other_vtx(p, q, t1), s = IndexUtil.find_tri_other_vtx(p, q, t2);
                double w = Wedge(input.GetVertex(p), input.GetVertex(q), input.GetVertex(r), input.GetVertex(s));
                if (w < 20) sharp.Add((input.GetVertex(p), input.GetVertex(q), w));
            }
            FlatSink($"SHARP;{sharp.Count};{F(sharp.Count == 0 ? 180 : sharp.Min(z => z.Item3))}");
            int line = 0;
            foreach (Index4i t in tets.Tets) {
                Vector3d[] x = { tets.Vertices[t.a], tets.Vertices[t.b], tets.Vertices[t.c], tets.Vertices[t.d] };
                var one = new TetMesh3(); one.Vertices.AddRange(x); one.Tets.Add(new Index4i(0, 1, 2, 3));
                double q = TetMeshQuality.Measure(one).MinDihedral.Worst;
                if (q >= 5) continue;
                Vector3d c = (x[0] + x[1] + x[2] + x[3]) / 4; double R = 0;
                for (int i = 0; i < 4; ++i) for (int j = i + 1; j < 4; ++j) R = Math.Max(R, x[i].Distance(x[j]));
                int nv = 0, nf = 0;
                var comp = new int[4]; for (int i = 0; i < 4; ++i) comp[i] = i;
                for (int i = 0; i < 4; ++i) {
                    if (boundary.Contains(t[i])) nv++;
                    if (faces.Contains(K(t[Delaunay3.FacetIndices[i, 0]], t[Delaunay3.FacetIndices[i, 1]], t[Delaunay3.FacetIndices[i, 2]]))) nf++;
                    for (int j = 0; j < i; ++j) if (bedge.Contains(E(t[i], t[j]))) { int from = comp[i], to = comp[j]; for (int k = 0; k < 4; ++k) if (comp[k] == from) comp[k] = to; }
                }
                int sheets = Enumerable.Range(0, 4).Where(i => boundary.Contains(t[i])).Select(i => comp[i]).Distinct().Count();
                // the surface's own angle at an edge of the tet with two boundary faces: the tet's dihedral there
                double outWedge = 180;
                for (int i = 0; i < 4; ++i) for (int j = i + 1; j < 4; ++j) {
                    var o = Enumerable.Range(0, 4).Where(k => k != i && k != j).ToArray();
                    if (!faces.Contains(K(t[i], t[j], t[o[0]])) || !faces.Contains(K(t[i], t[j], t[o[1]]))) continue;
                    Vector3d u = (x[j] - x[i]).Normalized, a = x[o[0]] - x[i], b = x[o[1]] - x[i];
                    a -= a.Dot(u) * u; b -= b.Dot(u) * u;
                    outWedge = Math.Min(outWedge, Vector3d.AngleD(a.Normalized, b.Normalized));
                }
                double inWedge = 180;
                foreach (var (a, b, w) in sharp) if (w < inWedge && SegDist(c, a, b) <= R) inWedge = w;
                string cls = inWedge < 10 ? "input-sharp" : outWedge < 5 ? "surface-made-sharp" : sheets >= 2 ? "two-sheets" : nv == 4 ? "one-sheet" : "inner-vertex";
                string why = line < imp.DiagnosticLines.Count ? imp.DiagnosticLines[line] : "?";
                line++;
                int count(string s) { return why.Split(' ').Count(w => w == s); }
                Vector3d O(Vector3d v) { return new Vector3d(ExactPoint3.ScaleB(v.x, exponent), ExactPoint3.ScaleB(v.y, exponent), ExactPoint3.ScaleB(v.z, exponent)); }
                Vector3d oc = O(c); double R0 = ExactPoint3.ScaleB(R, exponent);
                FlatSink($"FLAT;{cls};{F(q)};{nv};{nf};{sheets};{F(outWedge)};{F(inWedge)};{F(R / d)};{count("Eb")};{count("B:budget")};{count("B:refused_input")};{count("B:refused_self")};{count("B:not_better") + count("B:no_gradient")};{count("B+") + count("E+") + count("F+") + count("S+")};{F(oc.x)};{F(oc.y)};{F(oc.z)};{F(R0)};{why.Split(' ')[1]}");
            }
            var dry = inner.KeepSurfaceImprover(tets);
            FlatSink(dry.SwapDryCount());
            FlatSink($"FLATCHECK;{line};{imp.DiagnosticLines.Count}");
            // what more of the same, or more room, would leave. The envelope check bounds the surface in every case but "tolerance x4"
            TetMeshImprover run(TetMesh3 from, double slide, double envelope)
            {
                double keep = inner.EnvelopeDistance; inner.EnvelopeDistance = envelope * keep;
                var r = inner.KeepSurfaceImprover(from); r.StopAtFirstPercentile = 0; r.StallStopAtTarget = 0; r.StallStopPasses = 3;
                r.BoundarySlideLimit = slide * keep;
                r.Run(); inner.EnvelopeDistance = keep; return r;
            }
            var line2 = $"FLATMORE;{TetMeshQuality.Measure(tets).MinDihedralBelow5}";
            foreach (var (slide, envelope) in new[] { (1.0, 1.0), (16.0, 1.0), (128.0, 1.0), (1.0, 4.0), (4.0, 4.0) }) {
                var watch = System.Diagnostics.Stopwatch.StartNew();
                TetMeshQualityResult(run(tets, slide, envelope).Result(), slide, envelope, watch, ref line2);
            }
            FlatSink(line2);
        }
    }
}
