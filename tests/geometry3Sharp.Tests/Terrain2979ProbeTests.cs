using System;
using System.Linq;
using System.Diagnostics;
using System.Collections.Generic;
using g3;
using gs;
using LigniteDesktop;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    // #2979 probe (env G3_2979=L): smooth terrain block (25 m cells), Outward 2 m; prints status, time, repair log. Skipped without the variable.
    public class Terrain2979ProbeTests
    {
        readonly ITestOutputHelper o;
        public Terrain2979ProbeTests(ITestOutputHelper o) { this.o = o; }

        static void Tri(DMesh3 m, int a, int b, int c) { if (m.AppendTriangle(a, b, c) < 0) throw new Exception("append failed"); }

        internal static DMesh3 TerrainBlock(double L, double cell = 25.0, double zBottom = -50.0)
        {
            if (Environment.GetEnvironmentVariable("G3_2979_GEN") == "real") return PitSolids.TerrainBlock((x, y) => 120 + 8 * Math.Sin(x / 300.0) * Math.Cos(y / 410.0), 0, 0, L, L, cell, zBottom);
            int n = (int)Math.Round(L / cell);
            var m = new DMesh3();
            int[,] vid = new int[n + 1, n + 1];
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i <= n; ++i) {
                    double x = i * cell, y = j * cell;
                    vid[i, j] = m.AppendVertex(new Vector3d(x, y, 120 + 8 * Math.Sin(x / 300) * Math.Cos(y / 410)));
                }
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    int a = vid[i, j], b = vid[i + 1, j], c = vid[i + 1, j + 1], d = vid[i, j + 1];
                    if (((i + j) & 1) == 0) { Tri(m, a, b, c); Tri(m, a, c, d); }
                    else { Tri(m, a, b, d); Tri(m, b, c, d); }
                }
            // bottom ring + sides + fan
            var bot = new List<int>();
            var ring = new List<int>();
            for (int i = 0; i < n; ++i) ring.Add(vid[i, 0]);
            for (int j = 0; j < n; ++j) ring.Add(vid[n, j]);
            for (int i = n; i > 0; --i) ring.Add(vid[i, n]);
            for (int j = n; j > 0; --j) ring.Add(vid[0, j]);
            foreach (int v in ring) { var p = m.GetVertex(v); bot.Add(m.AppendVertex(new Vector3d(p.x, p.y, zBottom))); }
            // (the boundary ring of the grid runs along the grid's boundary edges; if the ring order is opposite to the triangles' boundary direction the side orientation is flipped)
            int centre = m.AppendVertex(new Vector3d(0.5 * L, 0.5 * L, zBottom));
            int K = ring.Count;
            for (int k = 0; k < K; ++k) {
                int k2 = (k + 1) % K;
                // side quad: top ring edge (ring[k], ring[k2]) is oriented with the terrain triangles (boundary of the grid, CCW seen from above)
                Tri(m, ring[k2], ring[k], bot[k]);
                Tri(m, ring[k2], bot[k], bot[k2]);
                Tri(m, bot[k2], bot[k], centre);
            }
            if (!m.CheckValidity(false, FailMode.ReturnOnly)) throw new Exception("invalid block");
            return m;
        }

        // G3_2979_PROFILE=L: the stage census at one size (default / SafeRounding off / SimplifyFlatRegions off / both off), and for the unrounded result the degenerate triangles by their longest edge and the dihedral angle across it
        [Fact]
        public void Profile()
        {
            string s = Environment.GetEnvironmentVariable("G3_2979_PROFILE");
            if (string.IsNullOrEmpty(s)) return;
            double L = double.Parse(s, System.Globalization.CultureInfo.InvariantCulture);
            var mesh = TerrainBlock(L);
            double diag = mesh.CachedBounds.DiagonalLength;
            foreach (var (safe, simp) in new[] { (true, true), (false, true), (true, false), (false, false) }) {
                var op = new MeshMiteredOffset { Mesh = new DMesh3(mesh), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 2.0, MaxPieces = 40_000_000, SafeRounding = safe, SimplifyFlatRegions = simp };
                (DMesh3 r, DMesh3 inp, double dw)? lv = null;
                MiteredOffsetHooks.SetVerifyHook(op, (rr, ii, dd) => { lv = (rr, ii, dd); });
                var sw = Stopwatch.StartNew();
                bool ok = op.Compute();
                long ms = sw.ElapsedMilliseconds;
                var r = op.Result;
                if (lv != null) {
                    var tree = new DMeshAABBTree3(lv.Value.inp, true);
                    int shown = 0;
                    foreach (int vid in lv.Value.r.VertexIndices()) {
                        var v = lv.Value.r.GetVertex(vid);
                        int nt = tree.FindNearestTriangleByClosestPoint(v, out double dist);
                        if (dist < 0.9 * lv.Value.dw && shown++ < 6) o.WriteLine($"  vertex {vid} at {dist / lv.Value.dw:F4} d, pos {v.x:F3} {v.y:F3} {v.z:F3}, nearest input triangle {nt}, result tris at vertex {lv.Value.r.GetVtxTriangleCount(vid)}");
                    }
                    o.WriteLine($"  result tris {lv.Value.r.TriangleCount}, input diag {lv.Value.inp.CachedBounds.DiagonalLength:F1}, d {lv.Value.dw}");
                }
                int deg = 0, nearFlat = 0, tiny = 0; double minAng = 180;
                if (r != null) {
                    foreach (int t in r.TriangleIndices()) {
                        r.GetTriVertices(t, ref a_, ref b_, ref c_);
                        double area = 0.5 * Vector3d.Cross(b_ - a_, c_ - a_).Length;
                        if (area >= 1e-12 * diag * diag) continue;
                        ++deg;
                        var te = r.GetTriNeighbourTris(t);
                        double ang = 0;
                        var n0 = r.GetTriNormal(t);
                        for (int k = 0; k < 3; ++k) if (te[k] >= 0) { var n1 = r.GetTriNormal(te[k]); ang = Math.Max(ang, Math.Acos(Math.Max(-1, Math.Min(1, n0.Dot(n1)))) * 180 / Math.PI); }
                        if (ang < 1.0) ++nearFlat;
                        if (area < 1e-20 * diag * diag) ++tiny;
                        minAng = Math.Min(minAng, ang);
                    }
                }
                o.WriteLine($"err={(op.Error ?? "").Substring(0, Math.Min(200, (op.Error ?? "").Length))}"); o.WriteLine($"L={L} safe={safe} simplify={simp}: ok={ok} {op.Status} ms={ms} tris={(r == null ? -1 : r.TriangleCount)} degenerate={deg} (area<1e-20 d^2: {tiny}, dihedral to a neighbour <1 deg: {nearFlat})");
            }
        }

        Vector3d a_, b_, c_;

        // G3_2979_TRIS=L,id,id,..: the input triangles named (vertices, area, neighbour dihedral angles in degrees)
        [Fact]
        public void InputTriangles()
        {
            string s = Environment.GetEnvironmentVariable("G3_2979_TRIS");
            if (string.IsNullOrEmpty(s)) return;
            var parts = s.Split(',');
            var mesh = TerrainBlock(double.Parse(parts[0], System.Globalization.CultureInfo.InvariantCulture));
            for (int i = 1; i < parts.Length; ++i) {
                int t = int.Parse(parts[i]);
                var tri = mesh.GetTriangle(t);
                Vector3d a = mesh.GetVertex(tri.a), b = mesh.GetVertex(tri.b), c = mesh.GetVertex(tri.c);
                Vector3d n = (b - a).Cross(c - a); double area = 0.5 * n.Length; n.Normalize();
                o.WriteLine($"TRI {t}: ({a.x:F2},{a.y:F2},{a.z:F2}) ({b.x:F2},{b.y:F2},{b.z:F2}) ({c.x:F2},{c.y:F2},{c.z:F2}) area={area:F1} n=({n.x:F3},{n.y:F3},{n.z:F3})");
                var nb = mesh.GetTriNeighbourTris(t);
                for (int e = 0; e < 3; ++e) {
                    int u = nb[e]; if (u < 0) continue;
                    var tu = mesh.GetTriangle(u);
                    Vector3d na = mesh.GetVertex(tu.a), nbv = mesh.GetVertex(tu.b), nc = mesh.GetVertex(tu.c);
                    Vector3d m = (nbv - na).Cross(nc - na); m.Normalize();
                    o.WriteLine($"   neighbour {u}: dihedral {Math.Acos(Math.Max(-1, Math.Min(1, n.Dot(m)))) * 180 / Math.PI:F4} deg, vertices ({na.x:F2},{na.y:F2},{na.z:F2}) ({nbv.x:F2},{nbv.y:F2},{nbv.z:F2}) ({nc.x:F2},{nc.y:F2},{nc.z:F2})");
                }
            }
        }

        static void WriteOff(string path, DMesh3 m)
        {
            var ci = System.Globalization.CultureInfo.InvariantCulture;
            var map = new Dictionary<int, int>(); int n = 0;
            var sb = new System.Text.StringBuilder();
            foreach (int v in m.VertexIndices()) map[v] = n++;
            sb.Append("OFF\n").Append(n).Append(' ').Append(m.TriangleCount).Append(" 0\n");
            foreach (int v in m.VertexIndices()) { var p = m.GetVertex(v); sb.Append(p.x.ToString("R", ci)).Append(' ').Append(p.y.ToString("R", ci)).Append(' ').Append(p.z.ToString("R", ci)).Append('\n'); }
            foreach (int t in m.TriangleIndices()) { var tr = m.GetTriangle(t); sb.Append("3 ").Append(map[tr.a]).Append(' ').Append(map[tr.b]).Append(' ').Append(map[tr.c]).Append('\n'); }
            System.IO.File.WriteAllText(path, sb.ToString());
        }

        static DMesh3 ReadOff(string path)
        {
            var ci = System.Globalization.CultureInfo.InvariantCulture;
            var lines = System.IO.File.ReadAllLines(path);
            var h = lines[1].Split(' '); int nv = int.Parse(h[0]), nt = int.Parse(h[1]);
            var m = new DMesh3();
            for (int i = 0; i < nv; ++i) { var q = lines[2 + i].Split(' '); m.AppendVertex(new Vector3d(double.Parse(q[0], ci), double.Parse(q[1], ci), double.Parse(q[2], ci))); }
            for (int i = 0; i < nt; ++i) { var q = lines[2 + nv + i].Split(' '); m.AppendTriangle(int.Parse(q[1]), int.Parse(q[2]), int.Parse(q[3])); }
            return m;
        }

        // coincident triangle pairs with opposite orientation (zero-thickness fins) in a result
        static List<string> Membranes(DMesh3 r)
        {
            var seen = new Dictionary<string, int>(); var res = new List<string>();
            foreach (int t in r.TriangleIndices()) {
                var tr = r.GetTriangle(t);
                string[] ps = { r.GetVertex(tr.a).ToString(), r.GetVertex(tr.b).ToString(), r.GetVertex(tr.c).ToString() };
                string[] sorted = (string[])ps.Clone(); Array.Sort(sorted, StringComparer.Ordinal);
                string key = string.Join("|", sorted);
                bool fwd = string.CompareOrdinal(ps[0], ps[1]) < 0 == (string.CompareOrdinal(ps[1], ps[2]) < 0) == (string.CompareOrdinal(ps[0], ps[2]) < 0) ? true : true;
                int orient = (Array.IndexOf(sorted, ps[1]) - Array.IndexOf(sorted, ps[0]) + 3) % 3 == 1 ? 1 : -1;
                if (seen.TryGetValue(key, out int o0) && o0 != orient) res.Add(key);
                seen[key] = orient;
            }
            return res;
        }

        // G3_2979_OUT=dir: writes the operands and options of the exact call of the L=900 offset (G3_2979=L) as OFF files, and replays the call without MeshMiteredOffset
        [Fact]
        public void DumpExactCall()
        {
            string dir = Environment.GetEnvironmentVariable("G3_2979_OUT");
            if (string.IsNullOrEmpty(dir)) return;
            double L = double.Parse(Environment.GetEnvironmentVariable("G3_2979") ?? "900", System.Globalization.CultureInfo.InvariantCulture);
            System.IO.Directory.CreateDirectory(dir);
            var mesh = TerrainBlock(L); mesh = Environment.GetEnvironmentVariable("G3_2979_GEN") == "real" ? mesh : mesh;
            var calls = new List<ExactMeshBoolean>();
            var op = new MeshMiteredOffset { Mesh = mesh, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 2.0, MaxPieces = 40_000_000, BooleanCreatedHook = b => { if (b.SafeRounding) { calls.Add(b); WriteOff(System.IO.Path.Combine(dir, "call" + calls.Count + "_A.off"), b.MeshA); WriteOff(System.IO.Path.Combine(dir, "call" + calls.Count + "_B.off"), b.MeshB ?? new DMesh3()); } } };
            WriteOff(System.IO.Path.Combine(dir, "input_terrain_block.off"), mesh);
            op.Compute();
            o.WriteLine($"offset: {op.Status}, {op.Error}");
            for (int i = 0; i < calls.Count; ++i) {
                var b = calls[i];
                o.WriteLine($"call{i + 1}: op={b.Operation} A={b.MeshA.TriangleCount} B={(b.MeshB == null ? 0 : b.MeshB.TriangleCount)} SafeRounding={b.SafeRounding} StrictRounding={b.StrictRounding} AcceptThinRemovedThickness={b.AcceptThinRemovedThickness:R} RoundingMaxDisplacement={b.RoundingMaxDisplacement:R} RoundingDegenerateArea={b.RoundingDegenerateArea:R} AllowOpenMeshes={b.AllowOpenMeshes} CountInsideOutCells={b.CountInsideOutCells} MaxPieces={b.MaxPieces} CellGraphMinMeshes={b.CellGraphMinMeshes} CellGraphMinPatches={b.CellGraphMinPatches} status={b.Status}");
                // replay from the files, without MeshMiteredOffset
                var a2 = ReadOff(System.IO.Path.Combine(dir, "call" + (i + 1) + "_A.off")); var b2 = ReadOff(System.IO.Path.Combine(dir, "call" + (i + 1) + "_B.off"));
                var rep = new ExactMeshBoolean(a2, b2, b.Operation) { SafeRounding = b.SafeRounding, StrictRounding = b.StrictRounding, AcceptThinRemovedThickness = b.AcceptThinRemovedThickness, RoundingMaxDisplacement = b.RoundingMaxDisplacement, RoundingDegenerateArea = b.RoundingDegenerateArea, AllowOpenMeshes = b.AllowOpenMeshes, CountInsideOutCells = b.CountInsideOutCells, MaxPieces = b.MaxPieces, CellGraphMinMeshes = b.CellGraphMinMeshes, CellGraphMinPatches = b.CellGraphMinPatches };
                bool ok = rep.Compute();
                var mem = ok ? Membranes(rep.Result) : new List<string>();
                o.WriteLine($"replay{i + 1}: ok={ok} {rep.Status} tris={(rep.Result == null ? -1 : rep.Result.TriangleCount)} coincident opposite triangle pairs in the result: {mem.Count}");
                var rep2 = new ExactMeshBoolean(a2, b2, b.Operation) { SafeRounding = false, AllowOpenMeshes = b.AllowOpenMeshes, CountInsideOutCells = b.CountInsideOutCells, MaxPieces = b.MaxPieces, CellGraphMinMeshes = b.CellGraphMinMeshes, CellGraphMinPatches = b.CellGraphMinPatches };
                bool ok2 = rep2.Compute();
                o.WriteLine($"replay{i + 1} SafeRounding=false: ok={ok2} tris={(rep2.Result == null ? -1 : rep2.Result.TriangleCount)} coincident opposite pairs: {(ok2 ? Membranes(rep2.Result).Count : -1)}");
                if (ok && mem.Count > 0) System.IO.File.WriteAllLines(System.IO.Path.Combine(dir, "membrane_triangles_call" + (i + 1) + ".txt"), mem);
            }
        }

        // G3_2979_PROV=1 (with G3_2979=L): which operand triangles (by construction kind) carry the two sides of each coincident opposite pair of the result.
        // Note the provenance hook switches the canonical input order off, so this run is not the default run: its own pairs are judged.
        [Fact]
        public void FinProvenance()
        {
            if (Environment.GetEnvironmentVariable("G3_2979_PROV") != "1") return;
            double L = double.Parse(Environment.GetEnvironmentVariable("G3_2979") ?? "900", System.Globalization.CultureInfo.InvariantCulture);
            var mesh = TerrainBlock(L);
            MeshMiteredOffset.ArrangementProvenanceSnapshot snap = null;
            var op = new MeshMiteredOffset { Mesh = mesh, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 2.0, MaxPieces = 40_000_000, ArrangementProvenanceHook = sn => snap = sn };
            bool ok = op.Compute();
            o.WriteLine($"offset ok={ok} {op.Status} {op.Error}");
            if (snap == null) { o.WriteLine("no snapshot"); return; }
            var A = snap.Boolean.MeshA; var R = snap.Boolean.Result;
            o.WriteLine($"A tris={A.TriangleCount} kinds={(snap.Mesh0Kinds == null ? -1 : snap.Mesh0Kinds.Length)} result={(R == null ? -1 : R.TriangleCount)} single={snap.UsedSingleMeshOutward}");
            if (R == null) return;
            var tree = new DMeshAABBTree3(A, true); tree.Build();
            var names = MiteredOffsetProvenance.KindNames;
            var rm = new Dictionary<string, List<int>>();
            foreach (int t in R.TriangleIndices()) {
                var tr = R.GetTriangle(t);
                string[] ps = { R.GetVertex(tr.a).ToString("R"), R.GetVertex(tr.b).ToString("R"), R.GetVertex(tr.c).ToString("R") };
                string[] so = (string[])ps.Clone(); Array.Sort(so, StringComparer.Ordinal);
                string key = string.Join("|", so);
                if (!rm.TryGetValue(key, out var l)) rm[key] = l = new List<int>(); l.Add(t);
            }
            var tally = new Dictionary<string, int>(); int pairs = 0, shown = 0;
            foreach (var kv in rm) {
                if (kv.Value.Count != 2) continue;
                var t1 = R.GetTriangle(kv.Value[0]); var t2 = R.GetTriangle(kv.Value[1]);
                Vector3d n1 = (R.GetVertex(t1.b) - R.GetVertex(t1.a)).Cross(R.GetVertex(t1.c) - R.GetVertex(t1.a)), n2 = (R.GetVertex(t2.b) - R.GetVertex(t2.a)).Cross(R.GetVertex(t2.c) - R.GetVertex(t2.a));
                if (n1.Dot(n2) >= 0) continue;
                ++pairs;
                var desc = new List<string>();
                foreach (int rt in kv.Value) {
                    var tr = R.GetTriangle(rt);
                    var c = (R.GetVertex(tr.a) + R.GetVertex(tr.b) + R.GetVertex(tr.c)) / 3.0;
                    int at = tree.FindNearestTriangle(c, out double dsq);
                    byte kind = snap.Mesh0Kinds != null && at >= 0 && at < snap.Mesh0Kinds.Length ? snap.Mesh0Kinds[at] : (byte)255;
                    var atr = A.GetTriangle(at); var an = (A.GetVertex(atr.b) - A.GetVertex(atr.a)).Cross(A.GetVertex(atr.c) - A.GetVertex(atr.a)); an.Normalize();
                    var rn = (R.GetVertex(tr.b) - R.GetVertex(tr.a)).Cross(R.GetVertex(tr.c) - R.GetVertex(tr.a)); rn.Normalize();
                    desc.Add($"{(kind < names.Length ? names[kind] : "?")}{(an.Dot(rn) > 0 ? "+" : "-")}");
                }
                desc.Sort(StringComparer.Ordinal);
                string key = string.Join(" vs ", desc);
                tally[key] = tally.TryGetValue(key, out int cnt) ? cnt + 1 : 1;
                if (shown++ < 3) o.WriteLine($"pair {shown}: {key} at {R.GetVertex(R.GetTriangle(kv.Value[0]).a)}");
                if (shown <= 12) {
                    // per side: signed distance of the three vertices of the operand triangle under the result triangle to the plane of the pair's first result triangle, in units of 1e-16 * |coordinate| scale
                    var rt0 = R.GetTriangle(kv.Value[0]); Vector3d p0 = R.GetVertex(rt0.a); var nn = n1; nn.Normalize();
                    var sb = new System.Text.StringBuilder("   plane deviations (1e-16 units) of operand triangles: ");
                    foreach (int rt in kv.Value) {
                        var tr = R.GetTriangle(rt); var cc = (R.GetVertex(tr.a) + R.GetVertex(tr.b) + R.GetVertex(tr.c)) / 3.0;
                        int at = tree.FindNearestTriangle(cc, out double dsq2); var atr = A.GetTriangle(at);
                        sb.Append("[");
                        foreach (int vi in new[] { atr.a, atr.b, atr.c }) sb.Append(((A.GetVertex(vi) - p0).Dot(nn) / 1e-16).ToString("G3")).Append(' ');
                        sb.Append("] ");
                    }
                    o.WriteLine(sb.ToString());
                }
            }
            // result triangles that lie on an operand triangle (centroid within 1e-9 of it), by the kind of that operand triangle and by orientation (+ same, - opposite)
            var onA = new Dictionary<string, int>(); var smallOnA = new Dictionary<string, int>();
            double tot = 0;
            foreach (int rt in R.TriangleIndices()) {
                var tr = R.GetTriangle(rt);
                Vector3d a = R.GetVertex(tr.a), b = R.GetVertex(tr.b), c = R.GetVertex(tr.c);
                var rn = (b - a).Cross(c - a); double area = 0.5 * rn.Length; if (area == 0) continue; rn.Normalize();
                int at = tree.FindNearestTriangle((a + b + c) / 3.0, out double dsq);
                if (dsq > 1e-18) continue;
                byte kind = snap.Mesh0Kinds[at];
                var atr = A.GetTriangle(at); var an = (A.GetVertex(atr.b) - A.GetVertex(atr.a)).Cross(A.GetVertex(atr.c) - A.GetVertex(atr.a)); an.Normalize();
                string key = names[kind] + (an.Dot(rn) > 0 ? "+" : "-");
                onA[key] = onA.TryGetValue(key, out int c0) ? c0 + 1 : 1;
                if (area < 1e-9) smallOnA[key] = smallOnA.TryGetValue(key, out int c1) ? c1 + 1 : 1;
            }
            o.WriteLine("result triangles on an operand triangle (kind+orientation): " + string.Join(", ", onA.Select(kv => kv.Key + "=" + kv.Value)));
            o.WriteLine("   of those with area < 1e-9: " + string.Join(", ", smallOnA.Select(kv => kv.Key + "=" + kv.Value)));
            // H (#2979 comment 7820721429): operand triangles that lie in the wall plane (all vertices within 1e-9 of the most populated x value), by kind: deviation from that x in ulps
            {
                var xs = new Dictionary<double, int>();
                foreach (int vi in A.VertexIndices()) { double x = A.GetVertex(vi).x; xs[x] = xs.TryGetValue(x, out int q) ? q + 1 : 1; }
                foreach (var cand in xs.Where(kv => kv.Value >= 50).Select(kv => kv.Key).ToList()) {
                double wx = cand; double ulp = Math.Abs(wx) * 1.1102230246251565e-16; if (ulp == 0) ulp = 1e-300;
                o.WriteLine($"wall x = {wx:R} (vertices on it: {xs[wx]}), ulp = {ulp:E3}");
                var hist = new Dictionary<string, int>();
                foreach (int at in A.TriangleIndices()) {
                    var atr = A.GetTriangle(at); double[] xv = { A.GetVertex(atr.a).x, A.GetVertex(atr.b).x, A.GetVertex(atr.c).x };
                    if (xv.Any(x => Math.Abs(x - wx) > 1e-9)) continue;
                    double maxu = xv.Max(x => Math.Abs(x - wx)) / ulp;
                    byte kind = snap.Mesh0Kinds[at];
                    string key = names[kind] + " maxdev=" + (maxu == 0 ? "0" : maxu <= 1 ? "<=1ulp" : maxu <= 16 ? "<=16ulp" : ">16ulp");
                    hist[key] = hist.TryGetValue(key, out int q) ? q + 1 : 1;
                }
                foreach (var kv in hist.OrderBy(k => k.Key)) o.WriteLine("   " + kv.Key + ": " + kv.Value);
                }
            }
            o.WriteLine($"opposite coincident pairs in the result: {pairs}");
            foreach (var kv in tally) o.WriteLine($"   {kv.Key}: {kv.Value}");
        }

        // G3_2979_SNAP=dir (the files of DumpExactCall): snap the operand's vertices that lie within 1e-12 of a wall plane (the most populated x or y value) onto that plane's exact value,
        // then run the same union: does the sub-ulp disagreement of the faces on the shared plane cause the fins and the refusal?
        [Fact]
        public void SnapWallPlane()
        {
            string dir = Environment.GetEnvironmentVariable("G3_2979_SNAP");
            if (string.IsNullOrEmpty(dir)) return;
            foreach (bool snap in new[] { false, true }) {
                var A = ReadOff(System.IO.Path.Combine(dir, "call1_A.off"));
                int snapped = 0;
                if (snap) {
                    foreach (int axis in new[] { 0, 1 }) {
                        var groups = new Dictionary<long, List<int>>();
                        foreach (int v in A.VertexIndices()) { double x = A.GetVertex(v)[axis]; long key = (long)Math.Round(x * 1e9); if (!groups.TryGetValue(key, out var l)) groups[key] = l = new List<int>(); l.Add(v); }
                        // planes: groups with at least 100 vertices (the 72-triangle wall and the like); the plane value is the group's median coordinate
                        foreach (var g in groups.Values) {
                            if (g.Count < 100) continue;
                            var xs = g.Select(v => A.GetVertex(v)[axis]).OrderBy(x => x).ToArray(); double plane = xs[xs.Length / 2];
                            foreach (int v in g) { var q = A.GetVertex(v); if (Math.Abs(q[axis] - plane) < 1e-12 && q[axis] != plane) { q[axis] = plane; A.SetVertex(v, q); ++snapped; } }
                        }
                    }
                }
                var op = new ExactMeshBoolean(A, new DMesh3(), ExactMeshBoolean.Operations.Union) { SafeRounding = true, StrictRounding = true, AcceptThinRemovedThickness = 0, RoundingMaxDisplacement = 1e-5, RoundingDegenerateArea = 1e-12, AllowOpenMeshes = false, CountInsideOutCells = false, MaxPieces = 40_000_000, CellGraphMinMeshes = 2, CellGraphMinPatches = 64 };
                bool ok = op.Compute();
                var op2 = new ExactMeshBoolean(ReadOff(System.IO.Path.Combine(dir, "call1_A.off")), new DMesh3(), ExactMeshBoolean.Operations.Union) { SafeRounding = false, AllowOpenMeshes = false, MaxPieces = 40_000_000, CellGraphMinMeshes = 2, CellGraphMinPatches = 64 };
                o.WriteLine($"snap={snap} snappedVertices={snapped}: ok={ok} {op.Status} tris={(op.Result == null ? -1 : op.Result.TriangleCount)} fins={(ok ? Membranes(op.Result).Count : -1)} initialDegenerate={(op.Rounding == null ? -1 : op.Rounding.InitialDegenerate)} initialIntersections={(op.Rounding == null ? -1 : op.Rounding.InitialIntersections)}");
            }
        }

        [Fact]
        public void Run()
        {
            string s = Environment.GetEnvironmentVariable("G3_2979");
            if (string.IsNullOrEmpty(s)) return;
            double L = double.Parse(s, System.Globalization.CultureInfo.InvariantCulture);
            var mesh = TerrainBlock(L);
            string rot = Environment.GetEnvironmentVariable("G3_2979_ROT");   // angle in radians about z (and a small tilt): the exactly flat wall becomes flat to rounding only
            if (!string.IsNullOrEmpty(rot)) { var q = Quaterniond.AxisAngleR(new Vector3d(0.1, 0.05, 1).Normalized, double.Parse(rot, System.Globalization.CultureInfo.InvariantCulture)); foreach (int v in mesh.VertexIndices()) mesh.SetVertex(v, q * mesh.GetVertex(v)); }
            string sh = Environment.GetEnvironmentVariable("G3_2979_SHIFT");
            if (!string.IsNullOrEmpty(sh)) { double sx = double.Parse(sh.Split(',')[0], System.Globalization.CultureInfo.InvariantCulture), sy = double.Parse(sh.Split(',')[1], System.Globalization.CultureInfo.InvariantCulture); foreach (int v in mesh.VertexIndices()) { var p = mesh.GetVertex(v); mesh.SetVertex(v, new Vector3d(p.x + sx, p.y + sy, p.z)); } }
            o.WriteLine($"L={L} tris={mesh.TriangleCount} closed={mesh.IsClosed()} vol={MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex).x:F1}");
            string bf = Environment.GetEnvironmentVariable("G3_2979_BF"), vr = Environment.GetEnvironmentVariable("G3_2979_VAR");
            if (!string.IsNullOrEmpty(bf)) MiteredOffsetHooks.SetProbeBoundFactor(double.Parse(bf, System.Globalization.CultureInfo.InvariantCulture));
            if (!string.IsNullOrEmpty(vr)) MiteredOffsetHooks.SetProbeVariant(int.Parse(vr));
            var log = new List<string>();
            MiteredOffsetHooks.SetRepairLog(l => log.Add(l));
            var op = new MeshMiteredOffset { Mesh = mesh, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 2.0, MaxPieces = 40_000_000, RepairRetryOrders = int.Parse(Environment.GetEnvironmentVariable("G3_2979_RETRY") ?? "0") };
            if (Environment.GetEnvironmentVariable("G3_2979_DUMP") == "1")
                MiteredOffsetHooks.SetVerifyHook(op, (res, inp, dw) => {
                    var tree = new DMeshAABBTree3(inp, true); tree.Build(); Func<Vector3d, double> dsq = p_ => { tree.FindNearestTriangle(p_, out double dd); return dd; };
                    int shown = 0;
                    foreach (int vid in res.VertexIndices()) {
                        var v = res.GetVertex(vid);
                        double dist = Math.Sqrt(dsq(v) );
                        if (dist >= 0.9 * dw || shown++ >= 3) continue;
                        o.WriteLine($"BAD vertex {vid} at {dist / dw:F4} d pos ({v.x:F5},{v.y:F5},{v.z:F5}) (work frame, d={dw:E3})");
                        foreach (int t in res.VtxTrianglesItr(vid)) {
                            var tr = res.GetTriangle(t);
                            Vector3d a = res.GetVertex(tr.a), b = res.GetVertex(tr.b), c = res.GetVertex(tr.c);
                            Vector3d n = (b - a).Cross(c - a); double ar = 0.5 * n.Length; n.Normalize();
                            o.WriteLine($"   tri {t}: ({a.x:F5},{a.y:F5},{a.z:F5}) ({b.x:F5},{b.y:F5},{b.z:F5}) ({c.x:F5},{c.y:F5},{c.z:F5}) area={ar:E3} n=({n.x:F3},{n.y:F3},{n.z:F3}) distToInput a/b/c={Math.Sqrt(dsq(a)) / dw:F3}/{Math.Sqrt(dsq(b)) / dw:F3}/{Math.Sqrt(dsq(c)) / dw:F3} d");
                        }
                    }
                });
            var sw = Stopwatch.StartNew();
            bool ok = op.Compute();
            MiteredOffsetHooks.SetRepairLog(null); MiteredOffsetHooks.SetProbeBoundFactor(1); MiteredOffsetHooks.SetProbeVariant(0);
            o.WriteLine($"ok={ok} status={op.Status} ms={sw.ElapsedMilliseconds} err={op.Error}");
            foreach (var l in log) o.WriteLine(l);
            if (ok) o.WriteLine($"result tris={op.Result.TriangleCount}");
        }

        // G3_2979_EXACT=1 (with G3_2979=L, G3_2979_GEN=real): H2 of #2979 comment 7823204101. The union without the rounding repair (SafeRounding off, probe only), with the exact vertices:
        // pairs of result triangles with the same rounded corners and opposite orientation; their exact distance (the corners of one to the plane of the other).
        static System.Numerics.BigInteger Det4(System.Numerics.BigInteger[,] m)
        {
            System.Numerics.BigInteger det = 0;
            for (int c = 0; c < 4; ++c) {
                var sub = new System.Numerics.BigInteger[3, 3];
                for (int r = 1; r < 4; ++r) { int cc = 0; for (int k = 0; k < 4; ++k) { if (k == c) continue; sub[r - 1, cc++] = m[r, k]; } }
                var d3 = sub[0, 0] * (sub[1, 1] * sub[2, 2] - sub[1, 2] * sub[2, 1]) - sub[0, 1] * (sub[1, 0] * sub[2, 2] - sub[1, 2] * sub[2, 0]) + sub[0, 2] * (sub[1, 0] * sub[2, 1] - sub[1, 1] * sub[2, 0]);
                det += ((c & 1) == 0 ? 1 : -1) * m[0, c] * d3;
            }
            return det;
        }
        static double ExactDistToPlane(ExactPoint3 a, ExactPoint3 b, ExactPoint3 c, ExactPoint3 p, double nlen)
        {
            var m = new System.Numerics.BigInteger[4, 4];
            ExactPoint3[] q = { a, b, c, p };
            for (int i = 0; i < 4; ++i) { m[i, 0] = q[i].X; m[i, 1] = q[i].Y; m[i, 2] = q[i].Z; m[i, 3] = q[i].W; }
            var num = Det4(m); var den = a.W * b.W * c.W * p.W;
            double vol6 = ExactPoint3.ToDouble(num, den, 0);
            return vol6 / nlen;
        }
        [Fact]
        public void ExactFinGap()
        {
            if (Environment.GetEnvironmentVariable("G3_2979_EXACT") != "1") return;
            double L = double.Parse(Environment.GetEnvironmentVariable("G3_2979") ?? "900", System.Globalization.CultureInfo.InvariantCulture);
            var mesh = TerrainBlock(L);
            MeshMiteredOffset.ArrangementProvenanceSnapshot snap = null;
            ExactMeshBoolean last = null;
            var op = new MeshMiteredOffset { Mesh = mesh, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 2.0, MaxPieces = 40_000_000, ArrangementProvenanceHook = sn => snap = sn,
                BooleanCreatedHook = b => { b.ComputeExactVertices = true; b.SafeRounding = false; b.StrictRounding = false; last = b; } };
            bool ok = op.Compute();
            o.WriteLine($"offset ok={ok} {op.Status}");
            var R = last?.Result; var ev = last?.ResultExactVertices;
            if (R == null || ev == null) { o.WriteLine("no result/exact vertices"); return; }
            o.WriteLine($"result tris={R.TriangleCount} exact vertices={ev.Length}");
            var byKey = new Dictionary<string, List<int>>();
            foreach (int t in R.TriangleIndices()) {
                var tr = R.GetTriangle(t);
                string[] ps = { R.GetVertex(tr.a).ToString("R"), R.GetVertex(tr.b).ToString("R"), R.GetVertex(tr.c).ToString("R") };
                Array.Sort(ps, StringComparer.Ordinal);
                string key = string.Join("|", ps);
                if (!byKey.TryGetValue(key, out var l)) byKey[key] = l = new List<int>(); l.Add(t);
            }
            int sameIdPairs = 0, diffIdPairs = 0; var hist = new SortedDictionary<int, int>();
            double maxGap = 0; int shown = 0; var xs = new Dictionary<double, int>();
            foreach (var kv in byKey) {
                if (kv.Value.Count != 2) continue;
                int t1 = kv.Value[0], t2 = kv.Value[1];
                var a = R.GetTriangle(t1); var b = R.GetTriangle(t2);
                Vector3d n1 = (R.GetVertex(a.b) - R.GetVertex(a.a)).Cross(R.GetVertex(a.c) - R.GetVertex(a.a));
                Vector3d n2 = (R.GetVertex(b.b) - R.GetVertex(b.a)).Cross(R.GetVertex(b.c) - R.GetVertex(b.a));
                if (n1.Dot(n2) >= 0) continue;
                var ids1 = new[] { a.a, a.b, a.c }.OrderBy(i => i).ToArray(); var ids2 = new[] { b.a, b.b, b.c }.OrderBy(i => i).ToArray();
                if (ids1.SequenceEqual(ids2)) { ++sameIdPairs; continue; }
                ++diffIdPairs;
                double nlen = n1.Length; if (!(nlen > 0)) nlen = 1e-300;
                double gap = 0;
                foreach (int vi in new[] { b.a, b.b, b.c }) gap = Math.Max(gap, Math.Abs(ExactDistToPlane(ev[a.a], ev[a.b], ev[a.c], ev[vi], nlen)));
                foreach (int vi in new[] { a.a, a.b, a.c }) gap = Math.Max(gap, Math.Abs(ExactDistToPlane(ev[b.a], ev[b.b], ev[b.c], ev[vi], nlen)));
                int bucket = gap == 0 ? -999 : (int)Math.Floor(Math.Log10(gap));
                hist[bucket] = hist.TryGetValue(bucket, out int q) ? q + 1 : 1;
                maxGap = Math.Max(maxGap, gap);
                double x = Math.Round(R.GetVertex(a.a).x, 8); xs[x] = xs.TryGetValue(x, out int qx) ? qx + 1 : 1;
                if (shown++ < 3) o.WriteLine($"pair {shown}: gap={gap:E2} at {R.GetVertex(a.a)}");
            }
            o.WriteLine($"opposite pairs with the same rounded corners: identical exact vertices {sameIdPairs}, different exact vertices {diffIdPairs}; max gap {maxGap:E2}");
            foreach (var kv in hist) o.WriteLine($"   gap 1e{kv.Key}: {kv.Value}");
            foreach (var kv in xs.OrderByDescending(k => k.Value).Take(5)) o.WriteLine($"   x={kv.Key}: {kv.Value} pairs (first vertex)");
        }
    }
}
