using System;
using System.Linq;
using System.Numerics;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    // #2979 lane P2 probe (probe branch only, never merged): what the "membrane" is and which measure detects it.
    // Env G3_2979M = cases separated by ';': "terrain:<L>" (Terrain2979ProbeTests.TerrainBlock, set G3_2979_GEN=real for PitSolids)
    // or "stl:<file>:<fraction of diagonal>". Per case: run A = the exact union without the rounding repair (SafeRounding off,
    // exact vertices), run B = the default run (the result handed to the distance check, VerifyHook). G3_2979M_PROV=1 adds run C
    // (exact face provenance of the pairs found in A's measure, via TrackFaceProvenance; a separate run, its result may differ).
    // Measures on each result: K8 (opposite pairs with equal corners printed with F8, the old Membranes() key), KR (equal corners
    // bit for bit, split by same / different vertex ids), ONO (opposite near-coplanar overlap: opposite normals, exact gap of the
    // corners to the other plane <= tau, projected overlap area > 0), and the vertices below 0.9 d.
    public class Membrane2979ProbeTests
    {
        readonly ITestOutputHelper o;
        public Membrane2979ProbeTests(ITestOutputHelper o) { this.o = o; }

        public const double LineX = 0.87890625;

        // ---------- measures ----------

        // the old criterion (Terrain2979ProbeTests.Membranes, copied verbatim in effect): corners keyed by Vector3d.ToString() (F8)
        internal static int K8(DMesh3 r)
        {
            var seen = new Dictionary<string, int>(); int n = 0;
            foreach (int t in r.TriangleIndices()) {
                var tr = r.GetTriangle(t);
                string[] ps = { r.GetVertex(tr.a).ToString(), r.GetVertex(tr.b).ToString(), r.GetVertex(tr.c).ToString() };
                string[] sorted = (string[])ps.Clone(); Array.Sort(sorted, StringComparer.Ordinal);
                string key = string.Join("|", sorted);
                int orient = (Array.IndexOf(sorted, ps[1]) - Array.IndexOf(sorted, ps[0]) + 3) % 3 == 1 ? 1 : -1;
                if (seen.TryGetValue(key, out int o0) && o0 != orient) ++n;
                seen[key] = orient;
            }
            return n;
        }

        // ExactFinGap's criterion: corners equal bit for bit ("R"), groups of exactly two, opposite double normals; split by vertex ids
        internal static (int sameIds, int diffIds) KR(DMesh3 r)
        {
            var byKey = new Dictionary<string, List<int>>();
            foreach (int t in r.TriangleIndices()) {
                var tr = r.GetTriangle(t);
                string[] ps = { r.GetVertex(tr.a).ToString("R"), r.GetVertex(tr.b).ToString("R"), r.GetVertex(tr.c).ToString("R") };
                Array.Sort(ps, StringComparer.Ordinal);
                string key = string.Join("|", ps);
                if (!byKey.TryGetValue(key, out var l)) byKey[key] = l = new List<int>(); l.Add(t);
            }
            int same = 0, diff = 0;
            foreach (var kv in byKey) {
                if (kv.Value.Count != 2) continue;
                var a = r.GetTriangle(kv.Value[0]); var b = r.GetTriangle(kv.Value[1]);
                if (Normal(r, a).Dot(Normal(r, b)) >= 0) continue;
                var i1 = new[] { a.a, a.b, a.c }.OrderBy(i => i).ToArray(); var i2 = new[] { b.a, b.b, b.c }.OrderBy(i => i).ToArray();
                if (i1.SequenceEqual(i2)) ++same; else ++diff;
            }
            return (same, diff);
        }

        static Vector3d Normal(DMesh3 r, Index3i t) => (r.GetVertex(t.b) - r.GetVertex(t.a)).Cross(r.GetVertex(t.c) - r.GetVertex(t.a));

        internal sealed class Pair { public int S, T; public double Gap, Overlap, AreaS, AreaT; public bool SameIds, SharesEdge, OnLine; }

        internal static BigInteger Big(double x)
        {
            long bits = BitConverter.DoubleToInt64Bits(x);
            bool neg = bits < 0; int exp = (int)((bits >> 52) & 0x7FF); long mant = bits & ((1L << 52) - 1);
            int e; if (exp == 0) e = -1074; else { mant |= 1L << 52; e = exp - 1075; }
            BigInteger v = new BigInteger(mant) << (e + 1100);
            return neg ? -v : v;
        }
        internal static ExactPoint3 FromDouble(Vector3d p) => ExactPoint3.CreateUnreduced(Big(p.x), Big(p.y), Big(p.z), BigInteger.One << 1100);

        static BigInteger Det4(ExactPoint3 a, ExactPoint3 b, ExactPoint3 c, ExactPoint3 p)
        {
            ExactPoint3[] q = { a, b, c, p };
            var m = new BigInteger[4, 4];
            for (int i = 0; i < 4; ++i) { m[i, 0] = q[i].X; m[i, 1] = q[i].Y; m[i, 2] = q[i].Z; m[i, 3] = q[i].W; }
            BigInteger det = 0;
            for (int c0 = 0; c0 < 4; ++c0) {
                var s = new BigInteger[3, 3];
                for (int r = 1; r < 4; ++r) { int cc = 0; for (int k = 0; k < 4; ++k) { if (k == c0) continue; s[r - 1, cc++] = m[r, k]; } }
                var d3 = s[0, 0] * (s[1, 1] * s[2, 2] - s[1, 2] * s[2, 1]) - s[0, 1] * (s[1, 0] * s[2, 2] - s[1, 2] * s[2, 0]) + s[0, 2] * (s[1, 0] * s[2, 1] - s[1, 1] * s[2, 0]);
                det += ((c0 & 1) == 0 ? 1 : -1) * m[0, c0] * d3;
            }
            return det;
        }
        // exact distance of p to the plane of (a,b,c), the volume exact, divided by the double length of the double normal
        static double Dist(ExactPoint3 a, ExactPoint3 b, ExactPoint3 c, ExactPoint3 p, double nlen)
        {
            var num = Det4(a, b, c, p);
            if (num.IsZero) return 0;
            return Math.Abs(ExactPoint3.ToDouble(num, a.W * b.W * c.W * p.W, 0)) / nlen;
        }

        static double Area2(List<Vector2d> poly)
        {
            double s = 0; for (int i = 0; i < poly.Count; ++i) { var p = poly[i]; var q = poly[(i + 1) % poly.Count]; s += p.x * q.y - q.x * p.y; }
            return 0.5 * s;
        }
        // area of (convex triangle t) clipped by (convex triangle s), both projected
        static double Overlap2(Vector2d[] s, Vector2d[] t)
        {
            var S = s.ToList(); if (Area2(S) < 0) S.Reverse();
            var poly = t.ToList();
            for (int i = 0; i < 3 && poly.Count > 0; ++i) {
                Vector2d a = S[i], b = S[(i + 1) % 3];
                var outp = new List<Vector2d>();
                for (int k = 0; k < poly.Count; ++k) {
                    Vector2d p = poly[k], q = poly[(k + 1) % poly.Count];
                    double sp = (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
                    double sq = (b.x - a.x) * (q.y - a.y) - (b.y - a.y) * (q.x - a.x);
                    if (sp >= 0) outp.Add(p);
                    if ((sp >= 0) != (sq >= 0)) { double u = sp / (sp - sq); outp.Add(p + u * (q - p)); }
                }
                poly = outp;
            }
            return poly.Count < 3 ? 0 : Math.Abs(Area2(poly));
        }

        // ONO: pairs of triangles with opposite normals, exact gap (max distance of the six corners to the other triangle's plane) <= tau,
        // and projected overlap area > 1e-9 of the smaller area. ev: exact vertices (null: the doubles are the exact values).
        internal static List<Pair> Ono(DMesh3 r, ExactPoint3[] ev, double tau, out long candidates, out int degenerateSkipped)
        {
            var tree = new DMeshAABBTree3(r, true); tree.Build();
            var res = new List<Pair>(); long cand = 0; int degSkip = 0;
            var ex = new Dictionary<int, ExactPoint3>();
            ExactPoint3 E(int v) { if (ev != null) return ev[v]; if (!ex.TryGetValue(v, out var p)) ex[v] = p = FromDouble(r.GetVertex(v)); return p; }
            foreach (int s in r.TriangleIndices()) {
                var ts = r.GetTriangle(s);
                Vector3d a = r.GetVertex(ts.a), b = r.GetVertex(ts.b), c = r.GetVertex(ts.c);
                var box = new AxisAlignedBox3d(a); box.Contain(b); box.Contain(c); box.Expand(tau + 1e-15);
                Vector3d ns = (b - a).Cross(c - a); double areaS = 0.5 * ns.Length;
                var hits = new List<int>();
                var trav = new DMeshAABBTree3.TreeTraversal { NextBoxDF = (bx, depth) => bx.Intersects(box), NextTriangleF = t => { if (t > s) hits.Add(t); } };
                tree.DoTraversal(trav);
                foreach (int t in hits) {
                    var tt = r.GetTriangle(t);
                    Vector3d a2 = r.GetVertex(tt.a), b2 = r.GetVertex(tt.b), c2 = r.GetVertex(tt.c);
                    var bt = new AxisAlignedBox3d(a2); bt.Contain(b2); bt.Contain(c2);
                    if (!bt.Intersects(box)) continue;
                    Vector3d nt = (b2 - a2).Cross(c2 - a2); double areaT = 0.5 * nt.Length;
                    if (ns.Dot(nt) >= 0) continue;
                    ++cand;
                    double ls = ns.Length, lt = nt.Length;
                    if (!(ls > 0) || !(lt > 0)) { ++degSkip; continue; }
                    double gap = 0;
                    foreach (int v in new[] { tt.a, tt.b, tt.c }) { gap = Math.Max(gap, Dist(E(ts.a), E(ts.b), E(ts.c), E(v), ls)); if (gap > tau) break; }
                    if (gap > tau) continue;
                    foreach (int v in new[] { ts.a, ts.b, ts.c }) { gap = Math.Max(gap, Dist(E(tt.a), E(tt.b), E(tt.c), E(v), lt)); if (gap > tau) break; }
                    if (gap > tau) continue;
                    // projection: drop the dominant axis of ns
                    int ax = Math.Abs(ns.x) >= Math.Abs(ns.y) && Math.Abs(ns.x) >= Math.Abs(ns.z) ? 0 : Math.Abs(ns.y) >= Math.Abs(ns.z) ? 1 : 2;
                    Vector2d P(Vector3d q) => ax == 0 ? new Vector2d(q.y, q.z) : ax == 1 ? new Vector2d(q.z, q.x) : new Vector2d(q.x, q.y);
                    double ov = Overlap2(new[] { P(a), P(b), P(c) }, new[] { P(a2), P(b2), P(c2) });
                    // the projected area relates to the true area by |n_ax| / |n|
                    double scale = ls / Math.Abs(ns[ax]);
                    ov *= scale;
                    if (!(ov > 1e-9 * Math.Min(areaS, areaT))) continue;
                    var i1 = new[] { ts.a, ts.b, ts.c }; var i2 = new[] { tt.a, tt.b, tt.c };
                    int shared = i1.Count(i => i2.Contains(i));
                    bool onLine = new[] { a, b, c, a2, b2, c2 }.All(q => Math.Abs(q.x - LineX) <= 1e-9);
                    res.Add(new Pair { S = s, T = t, Gap = gap, Overlap = ov, AreaS = areaS, AreaT = areaT, SameIds = shared == 3, SharesEdge = shared == 2, OnLine = onLine });
                }
            }
            candidates = cand; degenerateSkipped = degSkip;
            return res;
        }

        internal static List<int> BelowBound(DMesh3 r, DMesh3 input, double d, double frac = 0.9)
        {
            var tree = new DMeshAABBTree3(input, true); tree.Build();
            var bad = new List<int>();
            foreach (int v in r.VertexIndices()) {
                var p = r.GetVertex(v);
                int nt = tree.FindNearestTriangle(p, out double dsq);
                if (nt >= 0 && Math.Sqrt(dsq) < frac * d) bad.Add(v);
            }
            return bad;
        }

        string Summary(string tag, DMesh3 r, ExactPoint3[] ev, DMesh3 input, double d, double tauRel, out List<Pair> pairs)
        {
            var ci = System.Globalization.CultureInfo.InvariantCulture;
            int k8 = K8(r); var kr = KR(r);
            double tau = tauRel * d;
            pairs = Ono(r, ev, tau, out long cand, out int degSkip);
            var hist = new SortedDictionary<int, int>();
            foreach (var p in pairs) { int bk = p.Gap == 0 ? -999 : (int)Math.Floor(Math.Log10(p.Gap)); hist[bk] = hist.TryGetValue(bk, out int q) ? q + 1 : 1; }
            var bad = input == null ? new List<int>() : BelowBound(r, input, d);
            var onoVerts = new HashSet<int>();
            foreach (var p in pairs) { var a = r.GetTriangle(p.S); var b = r.GetTriangle(p.T); onoVerts.Add(a.a); onoVerts.Add(a.b); onoVerts.Add(a.c); onoVerts.Add(b.a); onoVerts.Add(b.b); onoVerts.Add(b.c); }
            int badInOno = bad.Count(v => onoVerts.Contains(v));
            int onoTris = pairs.SelectMany(p => new[] { p.S, p.T }).Distinct().Count();
            double ovSum = pairs.Sum(p => p.Overlap);
            var sb = new System.Text.StringBuilder();
            sb.Append($"{tag}: tris={r.TriangleCount} K8={k8} KR_same={kr.sameIds} KR_diff={kr.diffIds} ONO_pairs={pairs.Count} ONO_tris={onoTris} ONO_same_ids={pairs.Count(p => p.SameIds)} ONO_shares_edge={pairs.Count(p => p.SharesEdge)} ONO_on_line={pairs.Count(p => p.OnLine)} ONO_overlap_sum={ovSum.ToString("E3", ci)} ONO_overlap_on_line={pairs.Where(p => p.OnLine).Sum(p => p.Overlap).ToString("E3", ci)} cand_opposite={cand} deg_skipped={degSkip} below09={bad.Count} below09_in_ONO={badInOno}");
            sb.Append(" gap_hist=[" + string.Join(" ", hist.Select(kv => (kv.Key == -999 ? "0" : "1e" + kv.Key) + ":" + kv.Value)) + "]");
            // planes of the pairs (unit normal of S to 3 decimals, sign-normalised, and offset to 6 decimals)
            var planes = new Dictionary<string, int>();
            foreach (var p in pairs) {
                var ts = r.GetTriangle(p.S); var n = Normal(r, ts); n.Normalize();
                if (n.x < 0 || (n.x == 0 && (n.y < 0 || (n.y == 0 && n.z < 0)))) n = -n;
                double off = n.Dot(r.GetVertex(ts.a));
                string key = $"n=({n.x.ToString("F3", ci)},{n.y.ToString("F3", ci)},{n.z.ToString("F3", ci)}) c={off.ToString("F6", ci)}";
                planes[key] = planes.TryGetValue(key, out int q) ? q + 1 : 1;
            }
            sb.Append(" planes=[" + string.Join("; ", planes.OrderByDescending(kv => kv.Value).Take(4).Select(kv => kv.Key + ":" + kv.Value)) + "]");
            return sb.ToString();
        }

        // ---------- cases ----------

        static DMesh3 LoadStl(string file)
        {
            var builder = new DMesh3Builder();
            IOReadResult rr = StandardMeshReader.ReadFile(file, ReadOptions.Defaults, builder);
            if (rr.code != IOCode.Ok || builder.Meshes.Count == 0) return null;
            DMesh3 a = builder.Meshes[0];
            for (int i = 1; i < builder.Meshes.Count; ++i) MeshEditor.Append(a, builder.Meshes[i]);
            return a;
        }

        static (DMesh3 mesh, double d, string name) Case(string spec)
        {
            var ci = System.Globalization.CultureInfo.InvariantCulture;
            var p = spec.Split(':');
            if (p[0] == "terrain") return (Terrain2979ProbeTests.TerrainBlock(double.Parse(p[1], ci)), 2.0, spec);
            var m = LoadStl(p[1]);
            double frac = double.Parse(p[2], ci);
            return (m, frac * m.CachedBounds.DiagonalLength, "stl " + System.IO.Path.GetFileNameWithoutExtension(p[1]) + " " + p[2]);
        }

        static ExactMeshBoolean MainBoolean(List<ExactMeshBoolean> all) => all.LastOrDefault(b => !b.SkipMeshOutput);

        [Fact]
        public void Measure()
        {
            string s = Environment.GetEnvironmentVariable("G3_2979M");
            if (string.IsNullOrEmpty(s)) return;
            double tauRel = double.Parse(Environment.GetEnvironmentVariable("G3_2979M_TAU") ?? "1e-6", System.Globalization.CultureInfo.InvariantCulture);
            foreach (string spec in s.Split(';')) {
                var (mesh, d, name) = Case(spec);
                // run A: exact union, no repair
                var all = new List<ExactMeshBoolean>(); (DMesh3 r, DMesh3 inp, double dw)? va = null;
                var opA = new MeshMiteredOffset { Mesh = new DMesh3(mesh), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = d, MaxPieces = 40_000_000,
                    BooleanCreatedHook = b => { b.ComputeExactVertices = true; b.SafeRounding = false; b.StrictRounding = false; all.Add(b); } };
                MiteredOffsetHooks.SetVerifyHook(opA, (r, inp, dw) => { va = (r, inp, dw); });
                var sw = System.Diagnostics.Stopwatch.StartNew();
                bool okA = opA.Compute();
                var bA = MainBoolean(all);
                o.WriteLine($"== {name}: run A (exact, no repair) ok={okA} {opA.Status} ms={sw.ElapsedMilliseconds} err={opA.Error}");
                if (bA?.Result != null && bA.ResultExactVertices != null && va != null)
                    o.WriteLine(Summary("A exact union", bA.Result, bA.ResultExactVertices, va.Value.inp, va.Value.dw, tauRel, out _));
                else o.WriteLine($"A: no exact result (boolean status {bA?.Status}) or no verify call");
                // run B: default
                (DMesh3 r, DMesh3 inp, double dw)? vb = null;
                var opB = new MeshMiteredOffset { Mesh = new DMesh3(mesh), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = d, MaxPieces = 40_000_000 };
                MiteredOffsetHooks.SetVerifyHook(opB, (r, inp, dw) => { vb = (r, inp, dw); });
                sw.Restart();
                bool okB = opB.Compute();
                o.WriteLine($"== {name}: run B (default) ok={okB} {opB.Status} ms={sw.ElapsedMilliseconds} err={opB.Error}");
                if (vb != null) o.WriteLine(Summary("B repaired (verify input)", vb.Value.r, null, vb.Value.inp, vb.Value.dw, tauRel, out _));
                if (okB && opB.Result != null) o.WriteLine(Summary("B final result (world)", opB.Result, null, null, d, tauRel, out _));
                if (Environment.GetEnvironmentVariable("G3_2979M_PROV") == "1") Provenance(mesh, d, tauRel);
            }
        }

        void Provenance(DMesh3 mesh, double d, double tauRel)
        {
            var all = new List<ExactMeshBoolean>(); MeshMiteredOffset.ArrangementProvenanceSnapshot snap = null; (DMesh3 r, DMesh3 inp, double dw)? vc = null;
            var op = new MeshMiteredOffset { Mesh = new DMesh3(mesh), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = d, MaxPieces = 40_000_000,
                ArrangementProvenanceHook = sn => snap = sn,
                BooleanCreatedHook = b => { b.ComputeExactVertices = true; b.SafeRounding = false; b.StrictRounding = false; b.TrackFaceProvenance = true; all.Add(b); } };
            MiteredOffsetHooks.SetVerifyHook(op, (r, inp, dw) => { vc = (r, inp, dw); });
            bool ok = op.Compute();
            var b0 = MainBoolean(all);
            o.WriteLine($"== run C (exact, provenance) ok={ok} {op.Status}");
            if (b0?.Result == null || snap == null || vc == null || b0.ResultProvenance == null) { o.WriteLine("C: no data"); return; }
            var R = b0.Result; var A = b0.MeshA;
            o.WriteLine(Summary("C exact union (provenance run)", R, b0.ResultExactVertices, vc.Value.inp, vc.Value.dw, tauRel, out var pairs));
            var names = MiteredOffsetProvenance.KindNames;
            string K(int rt)
            {
                var pv = b0.ResultProvenance[rt];
                if (!pv.IsValid) return "?";
                byte k = pv.MeshIndex == 0 ? snap.Mesh0Kinds[pv.SourceTriangle] : (snap.Mesh1Kinds != null ? snap.Mesh1Kinds[pv.SourceTriangle] : (byte)255);
                return (k < names.Length ? names[k] : "k" + k) + (pv.Reversed ? "-" : "+");
            }
            var tally = new Dictionary<string, int>(); var srcPairs = new HashSet<(int, int)>();
            foreach (var p in pairs) {
                var k = new[] { K(p.S), K(p.T) }; Array.Sort(k, StringComparer.Ordinal);
                string key = string.Join(" vs ", k) + (p.OnLine ? " (on line)" : " (off line)");
                tally[key] = tally.TryGetValue(key, out int q) ? q + 1 : 1;
                int sa = b0.ResultProvenance[p.S].SourceTriangle, sb2 = b0.ResultProvenance[p.T].SourceTriangle;
                srcPairs.Add((Math.Min(sa, sb2), Math.Max(sa, sb2)));
            }
            foreach (var kv in tally.OrderByDescending(k => k.Value)) o.WriteLine($"   {kv.Key}: {kv.Value}");
            // the operand faces under the pairs: their own exact gap (double operand vertices are exact) and normals
            int shown = 0; var opGaps = new SortedDictionary<int, int>();
            foreach (var (u, w) in srcPairs) {
                if (u < 0 || w < 0) continue;
                var tu = A.GetTriangle(u); var tw = A.GetTriangle(w);
                Vector3d nu = Normal(A, tu), nw = Normal(A, tw);
                double g = 0;
                foreach (int v in new[] { tw.a, tw.b, tw.c }) g = Math.Max(g, Dist(FromDouble(A.GetVertex(tu.a)), FromDouble(A.GetVertex(tu.b)), FromDouble(A.GetVertex(tu.c)), FromDouble(A.GetVertex(v)), nu.Length));
                int bk = g == 0 ? -999 : (int)Math.Floor(Math.Log10(g)); opGaps[bk] = opGaps.TryGetValue(bk, out int q) ? q + 1 : 1;
                if (shown++ < 6) {
                    nu.Normalize(); nw.Normalize();
                    o.WriteLine($"   operand pair {u}/{w}: kinds {names[snap.Mesh0Kinds[u]]}/{names[snap.Mesh0Kinds[w]]} n_u=({nu.x:F6},{nu.y:F6},{nu.z:F6}) n_w=({nw.x:F6},{nw.y:F6},{nw.z:F6}) max dist of w's corners to u's plane {g:E2}; shared vertex ids {new[] { tu.a, tu.b, tu.c }.Count(i => i == tw.a || i == tw.b || i == tw.c)}");
                }
            }
            o.WriteLine($"   operand source pairs {srcPairs.Count}; corner-to-plane distance of the operand faces: " + string.Join(" ", opGaps.Select(kv => (kv.Key == -999 ? "0" : "1e" + kv.Key) + ":" + kv.Value)));
        }
    }
}
