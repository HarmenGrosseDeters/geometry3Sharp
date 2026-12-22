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
        internal struct Tri { public Vector3d A, B, C; }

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

        static List<Vector2d> Polygon(Tri t, bool xAxis, double u0)
        {
            var l = new List<Vector2d>();
            foreach (var p in new[] { t.A, t.B, t.C }) { var (u, z) = P(p, xAxis); l.Add(new Vector2d(u - u0, z)); }
            if (Area(l) < 0) l.Reverse();
            return l;
        }

        static double Area(List<Vector2d> p)
        {
            double s = 0;
            for (int i = 0; i < p.Count; ++i) { var a = p[i]; var b = p[(i + 1) % p.Count]; s += a.x * b.y - b.x * a.y; }
            return 0.5 * s;
        }

        static List<Vector2d> ClipLeftOf(List<Vector2d> p, Vector2d a, Vector2d b)
        {
            double Side(Vector2d q) => (b.x - a.x) * (q.y - a.y) - (b.y - a.y) * (q.x - a.x);
            var r = new List<Vector2d>();
            for (int i = 0; i < p.Count; ++i) {
                var c = p[i]; var d = p[(i + 1) % p.Count]; double sc = Side(c), sd = Side(d);
                if (sc >= 0) r.Add(c);
                if (sc > 0 && sd < 0 || sc < 0 && sd > 0) r.Add(c + (d - c) * (sc / (sc - sd)));
            }
            return r;
        }

        /// <summary>
        /// Area of every triangle of <paramref name="large"/> that <paramref name="small"/> covers (both walls lie in one plane; the triangles of one wall do not overlap).
        /// </summary>
        internal static double[] CoveredArea(List<Tri> large, List<Tri> small, bool xAxis)
        {
            double u0 = large.Count > 0 ? P(large[0].A, xAxis).Item1 : 0;
            var sp = small.Select(t => Polygon(t, xAxis, u0)).ToList();
            return large.Select(t => {
                double sum = 0;
                foreach (var q in sp) {
                    var p = Polygon(t, xAxis, u0);
                    for (int i = 0; i < 3 && p.Count > 0; ++i) p = ClipLeftOf(p, q[i], q[(i + 1) % 3]);
                    if (p.Count > 2) sum += Area(p);
                }
                return sum;
            }).ToArray();
        }

        /// <returns>null when closed, else a description</returns>
        public static string Check(DgmTileStore store, (int cx0, int cy0, int cx1, int cy1) reg)
        {
            var w = store.EnsureExactWorld();
            var drop = new Dictionary<(int, int), HashSet<(Vector3d, Vector3d, Vector3d)>>();
            // Seam planes where a triangle of the larger wall lies only partly inside the smaller one. Cancelling whole triangles leaves open edges in that plane although the
            // surface is closed. There the surface is closed when both chunks are closed (checked below for every chunk) and the smaller wall lies completely inside the larger
            // one (checked by area), so open edges with both ends in such a plane are no finding.
            var partial = new HashSet<(bool, double)>();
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
                        double[] covered = CoveredArea(large, small, xAxis);
                        if (Math.Abs(covered.Sum() - Area(small)) > 1e-8) return $"the smaller wall of a one-sided seam is not inside the larger one: {Area(small) - covered.Sum():E1} m2 outside";
                        for (int i = 0; i < large.Count; ++i)
                            if (covered[i] > 1e-8 && covered[i] < Area(new List<Tri> { large[i] }) - 1e-8) partial.Add((xAxis, v));
                        foreach (var t in large) {
                            var g = (t.A + t.B + t.C) / 3.0; var (u, z) = P(g, xAxis);
                            if (small.Any(s => Inside(s, xAxis, u, z))) D(lc.Item1, lc.Item2).Add((t.A, t.B, t.C));
                        }
                    }
            var dir = new Dictionary<(int, int), int>();
            // Exact-coordinate vertex weld (matching the contract above): welding within 1e-6 m falsely merges distinct
            // seam-plane and ~2^-30 m-offset cut-wall vertices, producing spurious non-manifold edges (#3041).
            var ids = new Dictionary<Vector3d, int>(); int nextId = 0;
            var points = new List<Vector3d>();
            int K(Vector3d p) {
                if (!ids.TryGetValue(p, out int id)) { ids[p] = id = nextId++; points.Add(p); }
                return id;
            }
            bool InPartialPlane((int, int) e) => partial.Any(s => { var (a, b) = (points[e.Item1], points[e.Item2]); return s.Item1 ? a.x == s.Item2 && b.x == s.Item2 : a.y == s.Item2 && b.y == s.Item2; });
            int tris = 0;
            for (int cy = reg.cy0; cy <= reg.cy1; ++cy)
                for (int cx = reg.cx0; cx <= reg.cx1; ++cx) {
                    DMesh3 m = w.ChunkMesh(cx, cy);
                    if (partial.Count > 0 && !m.IsClosed()) return $"chunk {cx},{cy} is not closed";
                    drop.TryGetValue((cx, cy), out var dr);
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
                if (!dir.ContainsKey((kv.Key.Item2, kv.Key.Item1)) && !InPartialPlane(kv.Key)) { ++open; if (samples.Count < 3) samples.Add($"{kv.Key.Item1}->{kv.Key.Item2}"); }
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

        // The check of a one-sided seam: a smaller wall inside the larger one is covered completely, also where the triangles of the two walls do not match; a wall that sticks out is not.
        [Fact]
        public void CoveredArea_FindsAWallThatSticksOut()
        {
            List<LigniteSurfaceClosure.Tri> Rect(double y0, double z0, double y1, double z1) => new List<LigniteSurfaceClosure.Tri> {
                new LigniteSurfaceClosure.Tri { A = new Vector3d(0.5, y0, z0), B = new Vector3d(0.5, y1, z0), C = new Vector3d(0.5, y1, z1) },
                new LigniteSurfaceClosure.Tri { A = new Vector3d(0.5, y0, z0), B = new Vector3d(0.5, y1, z1), C = new Vector3d(0.5, y0, z1) } };
            var large = Rect(0, 0, 16, 40);
            Assert.Equal(16 * 30.0, LigniteSurfaceClosure.CoveredArea(large, Rect(0, 0, 16, 30), true).Sum(), 9);
            Assert.All(LigniteSurfaceClosure.CoveredArea(large, Rect(0, 0, 16, 30), true), a => Assert.InRange(a, 1.0, 319.0));
            Assert.Equal(15 * 30.0, LigniteSurfaceClosure.CoveredArea(large, Rect(1, 0, 17, 30), true).Sum(), 9);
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
            // canary on the same world: a hole in the middle chunk is found, also where the walls of a seam overlap only partly
            var (cx0, cy0, cx1, cy1) = LigniteCutOracle.RegionOf(w.Store, cs);
            var m = w.Store.EnsureExactWorld().ChunkMesh((cx0 + cx1) / 2, (cy0 + cy1) / 2);
            m.RemoveTriangle(m.TriangleIndices().First());
            Assert.NotNull(LigniteSurfaceClosure.Check(w.Store, (cx0, cy0, cx1, cy1)));
        }
    }
}
