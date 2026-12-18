using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using LigniteDesktop;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Independent closedness check of the glued world (#3003), separate from the seam comparison of the dig: take the chunk meshes of a region, cancel the coincident seam walls of every
    /// neighbouring pair (strictly equal faces: all wall triangles of both sides; one-sided: the smaller side's walls and the larger side's wall triangles inside them), weld the rest by exact
    /// coordinates and require a closed, consistently oriented 2-manifold (every directed edge once, its reverse once).
    /// </summary>
    public static class LigniteSurfaceClosure
    {
        struct Tri { public Vector3d A, B, C; }

        static List<Tri> Wall(DMesh3 m, bool xAxis, double v)
        {
            var l = new List<Tri>();
            foreach (int t in m.TriangleIndices()) {
                var tri = m.GetTriangle(t); var a = m.GetVertex(tri.a); var b = m.GetVertex(tri.b); var c = m.GetVertex(tri.c);
                double ca = xAxis ? a.x : a.y, cb = xAxis ? b.x : b.y, cc = xAxis ? c.x : c.y;
                if (Math.Abs(ca - v) < 1e-6 && Math.Abs(cb - v) < 1e-6 && Math.Abs(cc - v) < 1e-6) l.Add(new Tri { A = a, B = b, C = c });
            }
            return l;
        }

        static (double, double) P(Vector3d p, bool xAxis) => (xAxis ? p.y : p.x, p.z);

        static bool Inside(Tri t, bool xAxis, double u, double z)
        {
            var (a0, a1) = P(t.A, xAxis); var (b0, b1) = P(t.B, xAxis); var (c0, c1) = P(t.C, xAxis);
            double d1 = (u - b0) * (a1 - b1) - (a0 - b0) * (z - b1), d2 = (u - c0) * (b1 - c1) - (b0 - c0) * (z - c1), d3 = (u - a0) * (c1 - a1) - (c0 - a0) * (z - a1);
            bool neg = d1 < 0 || d2 < 0 || d3 < 0, pos = d1 > 0 || d2 > 0 || d3 > 0;
            return !(neg && pos);
        }

        /// <returns>null when closed, else a description</returns>
        public static string Check(DgmTileStore store, (int cx0, int cy0, int cx1, int cy1) reg)
        {
            var w = store.EnsureExactWorld();
            var drop = new Dictionary<(int, int), HashSet<(Vector3d, Vector3d, Vector3d)>>();
            HashSet<(Vector3d, Vector3d, Vector3d)> D(int cx, int cy) { if (!drop.TryGetValue((cx, cy), out var s)) drop[(cx, cy)] = s = new HashSet<(Vector3d, Vector3d, Vector3d)>(); return s; }
            for (int cy = reg.cy0; cy <= reg.cy1; ++cy)
                for (int cx = reg.cx0; cx <= reg.cx1; ++cx)
                    foreach (var (bx, by, xAxis) in new[] { (cx + 1, cy, true), (cx, cy + 1, false) }) {
                        if (bx > reg.cx1 || by > reg.cy1) continue;
                        double v = (xAxis ? bx : by) * ExactDigWorld.ChunkCells + 0.5;
                        DMesh3 ma = w.ChunkMesh(cx, cy), mb = w.ChunkMesh(bx, by);
                        var wa = Wall(ma, xAxis, v); var wb = Wall(mb, xAxis, v);
                        string d;
                        if (ExactDigWorld.SeamsAgreeStrict(ma, mb, xAxis, v, out d)) {
                            foreach (var t in wa) D(cx, cy).Add((t.A, t.B, t.C)); foreach (var t in wb) D(bx, by).Add((t.A, t.B, t.C));
                            continue;
                        }
                        // one-sided: the side with the smaller wall area is cancelled completely, the larger side loses the triangles that lie inside the smaller's wall
                        double Area(List<Tri> l) { double s = 0; foreach (var t in l) s += 0.5 * Vector3d.Cross(t.B - t.A, t.C - t.A).Length; return s; }
                        bool aLarger = Area(wa) > Area(wb);
                        var (large, small, lc, sc) = aLarger ? (wa, wb, (cx, cy), (bx, by)) : (wb, wa, (bx, by), (cx, cy));
                        foreach (var t in small) D(sc.Item1, sc.Item2).Add((t.A, t.B, t.C));
                        foreach (var t in large) {
                            var g = (t.A + t.B + t.C) / 3.0; var (u, z) = P(g, xAxis);
                            if (small.Any(s => Inside(s, xAxis, u, z))) D(lc.Item1, lc.Item2).Add((t.A, t.B, t.C));
                        }
                    }
            var dir = new Dictionary<(int, int), int>();
            // weld: vertices within ExactDigWorld.SeamTwinDistance (1e-6 m) are one vertex (the dig snaps seam twins that close; points of one exact seam line differ by ~1e-9 in the plane normal)
            var cells = new Dictionary<(long, long, long), List<(Vector3d p, int id)>>(); int nextId = 0;
            int K(Vector3d p) {
                var c = ((long)Math.Floor(p.x / 1e-5), (long)Math.Floor(p.y / 1e-5), (long)Math.Floor(p.z / 1e-5));
                for (int dx = -1; dx <= 1; ++dx) for (int dy = -1; dy <= 1; ++dy) for (int dz = -1; dz <= 1; ++dz)
                    if (cells.TryGetValue((c.Item1 + dx, c.Item2 + dy, c.Item3 + dz), out var l)) foreach (var e in l) if ((e.p - p).Length < ExactDigWorld.SeamTwinDistance) return e.id;
                if (!cells.TryGetValue(c, out var own)) cells[c] = own = new List<(Vector3d, int)>();
                own.Add((p, nextId)); return nextId++;
            }
            int tris = 0;
            for (int cy = reg.cy0; cy <= reg.cy1; ++cy)
                for (int cx = reg.cx0; cx <= reg.cx1; ++cx) {
                    DMesh3 m = w.ChunkMesh(cx, cy); drop.TryGetValue((cx, cy), out var dr);
                    foreach (int t in m.TriangleIndices()) {
                        var tri = m.GetTriangle(t); var a = m.GetVertex(tri.a); var b = m.GetVertex(tri.b); var c = m.GetVertex(tri.c);
                        if (dr != null && dr.Contains((a, b, c))) continue;
                        ++tris;
                        foreach (var (p, q) in new[] { (a, b), (b, c), (c, a) }) { var k = (K(p), K(q)); dir[k] = dir.TryGetValue(k, out int n) ? n + 1 : 1; }
                    }
                }
            int open = 0, nonManifold = 0; var samples = new List<string>();
            foreach (var kv in dir) {
                if (kv.Value > 1) ++nonManifold;
                if (!dir.ContainsKey((kv.Key.Item2, kv.Key.Item1))) { ++open; if (samples.Count < 3) samples.Add($"{kv.Key.Item1}->{kv.Key.Item2}"); }
            }
            return open == 0 && nonManifold == 0 ? null : $"{open} directed edges without a reverse [{string.Join(" ; ", samples)}], {nonManifold} edges used more than once, {tris} triangles";
        }
    }
}

namespace geometry3Sharp.Tests
{
    using Xunit;
    using Xunit.Abstractions;
    public class LigniteSurfaceClosureTests
    {
        readonly ITestOutputHelper _out; public LigniteSurfaceClosureTests(ITestOutputHelper o) { _out = o; }

        [Fact]
        public void PristineWorld_SurfaceIsClosed() => Assert.Null(LigniteSurfaceClosure.Check(LigniteCutFuzzTests.World().Store, (20, 20, 22, 22)));

        // Finding (#3003 follow-up): after one plain exact cut whose cutter crosses chunk seams (no one-sided pair, no fall-back) the glued surface of the cut region has directed edges without a reverse:
        // the seams agree on their vertex sets (what SeamsAgree demands) but not edge for edge. Characterisation; when the seams are made edge-consistent this test fails and flips.
        [Theory]
        [InlineData(CutClass.Seam, 20261001UL, 0, true)]
        [InlineData(CutClass.Random, 20261217UL, 0, false)]   // controls: cuts away from the seams leave a closed surface
        [InlineData(CutClass.Random, 20261217UL, 1, false)]
        public void Finding_PlainExactCut_LeavesUnpairedSeamEdges(CutClass cls, ulong seed, int index, bool open)
        {
            var w = LigniteCutFuzzTests.World();
            var c = LigniteCutFuzz.Sequence(cls, seed, index + 1, w).ElementAt(index);
            var cs = w.FA.Apply(c);
            var verdict = LigniteCutOracle.Run(w.Store, cs);
            Assert.NotNull(verdict.Record);
            if (verdict.Record.Refused || verdict.Record.FellBack) { _out.WriteLine("cut refused or fell back: not a plain exact cut, skipped"); return; }
            string r = LigniteSurfaceClosure.Check(w.Store, LigniteCutOracle.RegionOf(w.Store, cs));
            _out.WriteLine($"{cls} {seed} #{index}: {r ?? "closed"}");
            if (open) Assert.NotNull(r); else Assert.Null(r);
        }
    }
}
