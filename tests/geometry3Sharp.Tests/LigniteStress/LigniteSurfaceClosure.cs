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
                // Exact seam-plane match (matching ExactDigWorld.SeamFace / SeamsAgreeStrict): a 1e-6 band falsely
                // deletes exposed cut-wall triangles sitting ~2^-30 m (9.31e-10 m) inside the neighbour chunk (#3041).
                double ca = xAxis ? a.x : a.y, cb = xAxis ? b.x : b.y, cc = xAxis ? c.x : c.y;
                if (ca == v && cb == v && cc == v) l.Add(new Tri { A = a, B = b, C = c });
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
            // Exact-coordinate vertex weld (matching the contract above): welding within 1e-6 m falsely merges distinct
            // seam-plane and ~2^-30 m-offset cut-wall vertices, producing spurious non-manifold edges (#3041).
            var ids = new Dictionary<Vector3d, int>(); int nextId = 0;
            int K(Vector3d p) {
                if (!ids.TryGetValue(p, out int id)) ids[p] = id = nextId++;
                return id;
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

        // Canary: removing one non-seam triangle must be detected loudly as open directed edges.
        [Fact]
        public void Canary_MissingTriangle_IsDetectedAsOpen()
        {
            var store = LigniteCutFuzzTests.World().Store;
            var w = store.EnsureExactWorld();
            var m = w.ChunkMesh(20, 20);
            bool removed = false;
            foreach (int tid in m.TriangleIndices()) {
                var tri = m.GetTriangle(tid);
                var a = m.GetVertex(tri.a); var b = m.GetVertex(tri.b); var c = m.GetVertex(tri.c);
                if (a.x != b.x && a.y != b.y) { m.RemoveTriangle(tid); removed = true; break; }
            }
            Assert.True(removed, "canary failed to find a non-seam triangle to remove");
            string r = LigniteSurfaceClosure.Check(store, (20, 20, 21, 21));
            Assert.NotNull(r);
            Assert.Contains("directed edges without a reverse", r);
        }

        // Fixed (#3041): the 56 open edges and 5-10 non-manifold edges previously reported on Seam 20261001 cuts were false
        // positives caused by LigniteSurfaceClosure.Wall using a 1e-6 band and Check welding within 1e-6 m (conflating
        // exposed cut walls 9.31e-10 m inside the neighbour chunk with the exact seam plane). With exact plane matching
        // and exact-coordinate welding, all plain exact cuts close cleanly as a 2-manifold.
        [Theory]
        [InlineData(CutClass.Seam, 20261001UL, 0)]
        [InlineData(CutClass.Seam, 20261001UL, 1)]
        [InlineData(CutClass.Seam, 20261001UL, 5)]
        [InlineData(CutClass.Seam, 20261001UL, 8)]
        [InlineData(CutClass.Seam, 20261001UL, 10)]
        [InlineData(CutClass.Seam, 20261001UL, 12)]
        [InlineData(CutClass.Seam, 20261001UL, 13)]
        [InlineData(CutClass.Seam, 20261001UL, 18)]
        [InlineData(CutClass.Random, 20261217UL, 0)]
        [InlineData(CutClass.Random, 20261217UL, 1)]
        public void PlainExactCut_GluedSurfaceIsClosed(CutClass cls, ulong seed, int index)
        {
            var w = LigniteCutFuzzTests.World();
            var c = LigniteCutFuzz.Sequence(cls, seed, index + 1, w).ElementAt(index);
            var cs = w.FA.Apply(c);
            var verdict = LigniteCutOracle.Run(w.Store, cs);
            Assert.NotNull(verdict.Record);
            Assert.False(verdict.Record.Refused || verdict.Record.FellBack, $"{cls} {seed} #{index} was unexpectedly refused or fell back");
            string r = LigniteSurfaceClosure.Check(w.Store, LigniteCutOracle.RegionOf(w.Store, cs));
            _out.WriteLine($"{cls} {seed} #{index}: {r ?? "closed"}");
            Assert.Null(r);
        }
    }
}
