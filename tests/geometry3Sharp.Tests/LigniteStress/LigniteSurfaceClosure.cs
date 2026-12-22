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
    ///
    /// Given the cutter of the cut that was just made, one more kind of seam is judged: a one-sided one whose larger wall has a triangle that the smaller wall covers only in part, so that no
    /// whole triangles can be cancelled. Both walls of that pair are taken away, and what is left open must be the outline of the wall that the cut laid open: every open edge lies on that pair's
    /// part of the plane and inside or on the cutter. Outside the cutter the two outlines must still cancel edge for edge, so a displaced ground line or a T-junction there is found as before. The
    /// smaller wall must lie in the larger one (by area), no wall may be folded, and both chunks must be closed. Without a cutter nothing is exempt.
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

        static double SignedArea(List<Tri> l, bool xAxis)
        {
            double u0 = l.Count > 0 ? P(l[0].A, xAxis).Item1 : 0;
            return l.Sum(t => Area(new[] { t.A, t.B, t.C }.Select(p => { var (u, z) = P(p, xAxis); return new Vector2d(u - u0, z); }).ToList()));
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

        /// <summary> the cutter of a cut that was made, from its record </summary>
        internal static DMesh3 CutterOf(DgmTileStore store, DigCutRecord r)
        {
            DMesh3 m = ExactDigWorld.BuildCutter(r.Px, r.Py, r.Axis, r.Lo, r.Hi, r.RIn, r.ROut, r.FloorZ, r.Window, r.TanBatter, store.ZMin);
            if (MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x < 0) m.ReverseOrientation();
            return m;
        }

        /// <returns>null when closed, else a description</returns>
        public static string Check(DgmTileStore store, (int cx0, int cy0, int cx1, int cy1) reg, DMesh3 cutter = null, List<(int cx, int cy, bool xAxis)> partialPairs = null)
        {
            var w = store.EnsureExactWorld();
            var drop = new Dictionary<(int, int), HashSet<(Vector3d, Vector3d, Vector3d)>>();
            // the pairs whose walls overlap only partly: axis, plane, and the range of the pair along it
            var partial = new List<(bool xAxis, double v, double u0, double u1)>();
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
                        double[] covered = cutter == null ? null : CoveredArea(large, small, xAxis);
                        if (cutter != null && Enumerable.Range(0, large.Count).Any(i => covered[i] > 1e-8 && covered[i] < Area(new List<Tri> { large[i] }) - 1e-8)) {
                            foreach (var l in new[] { large, small })
                                if (Math.Abs(Area(l) - Math.Abs(SignedArea(l, xAxis))) > 1e-8) return $"a wall of a one-sided seam is folded ({(xAxis ? "x" : "y")} = {v})";
                            if (Math.Abs(covered.Sum() - Area(small)) > 1e-8) return $"the smaller wall of a one-sided seam is not inside the larger one: {Area(small) - covered.Sum():E1} m2 outside";
                            foreach (var (cx1, cy1) in new[] { lc, sc })
                                if (!w.ChunkMesh(cx1, cy1).IsClosed()) return $"chunk {cx1},{cy1} is not closed";
                            foreach (var t in large) D(lc.Item1, lc.Item2).Add((t.A, t.B, t.C));
                            double u0 = (xAxis ? cy : cx) * ExactDigWorld.ChunkCells + 0.5;
                            partial.Add((xAxis, v, u0, u0 + ExactDigWorld.ChunkCells));
                            partialPairs?.Add((cx, cy, xAxis));
                            continue;
                        }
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
            DMeshAABBTree3 cut = partial.Count > 0 ? new DMeshAABBTree3(cutter, true) : null;
            bool InCutter(Vector3d p) => cut.WindingNumber(p) > 0.5 || MeshQueries.TriDistanceSqr(cutter, cut.FindNearestTriangle(p), p) <= 1e-12;     // (the seam snap: a vertex on the cutter's face can lie this far beside it)
            // an edge of the outline of a wall that the cut laid open
            bool LaidOpen((int, int) e)
            {
                Vector3d a = points[e.Item1], b = points[e.Item2];
                foreach (var (x, v, u0, u1) in partial)
                    if ((x ? a.x == v && b.x == v : a.y == v && b.y == v) && Math.Min(P(a, x).Item1, P(b, x).Item1) >= u0 && Math.Max(P(a, x).Item1, P(b, x).Item1) <= u1)
                        return InCutter(a) && InCutter(b) && InCutter(0.5 * (a + b));
                return false;
            }
            int tris = 0;
            for (int cy = reg.cy0; cy <= reg.cy1; ++cy)
                for (int cx = reg.cx0; cx <= reg.cx1; ++cx) {
                    DMesh3 m = w.ChunkMesh(cx, cy);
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
                if (!dir.ContainsKey((kv.Key.Item2, kv.Key.Item1)) && !LaidOpen(kv.Key)) { ++open; if (samples.Count < 3) samples.Add($"{kv.Key.Item1}->{kv.Key.Item2}"); }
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

        // Known-wrong worlds that the exemption for a partly overlapping pair must not hide (#3003): it needs a cutter, and it ends at the cutter
        [Theory]
        [InlineData(-0.5)]
        [InlineData(-1e-3)]
        [InlineData(-1e-7)]
        [InlineData(1e-7)]
        [InlineData(1e-3)]
        [InlineData(0.5)]
        public void ADisplacedGroundLine_IsFound_AlsoWithACutterElsewhere(double dz)
        {
            var w = LigniteCutFuzzTests.World();
            DMesh3 cutter = LigniteSurfaceClosure.CutterOf(w.Store, new DigCutRecord { Px = 340, Py = 340, Axis = 0, Lo = 1, Hi = 1, RIn = 3, ROut = 8, FloorZ = LigniteCutFuzz.GroundAt(w, 340, 340) - 4, Window = 10, TanBatter = 1 });
            DMesh3 m = w.Store.EnsureExactWorld().ChunkMesh(20, 20);
            double plane = 21 * ExactDigWorld.ChunkCells + 0.5, along = 20 * ExactDigWorld.ChunkCells + 0.5;
            Assert.Null(LigniteSurfaceClosure.Check(w.Store, (20, 20, 21, 21), cutter));
            int v = Outline(m, true, plane).First(x => m.GetVertex(x).y > along + 1 && m.GetVertex(x).y < along + 15 && Top(m, x));
            m.SetVertex(v, m.GetVertex(v) + dz * Vector3d.AxisZ);
            Assert.True(m.IsClosed());
            foreach (DMesh3 c in new[] { null, cutter }) {
                string r = LigniteSurfaceClosure.Check(w.Store, (20, 20, 21, 21), c);
                Assert.NotNull(r);
                Assert.Contains("directed edges without a reverse", r);
            }
        }

        // a T-junction in one pair, and in the next pair on the same plane a one-sided sliver, which made the first form of the exemption forget the whole plane
        [Fact]
        public void ATJunction_IsFound_AlsoWithAPartlyOverlappingPairOnTheSamePlane()
        {
            var w = LigniteCutFuzzTests.World();
            ExactDigWorld world = w.Store.EnsureExactWorld();
            double plane = 21 * ExactDigWorld.ChunkCells + 0.5;
            DMesh3 m = world.ChunkMesh(20, 20), next = world.ChunkMesh(20, 21);
            var line = new HashSet<int>(Outline(m, true, plane).Where(x => Top(m, x)));
            int e = m.EdgeIndices().First(x => { Index2i ev = m.GetEdgeV(x); return line.Contains(ev.a) && line.Contains(ev.b); });
            Assert.Equal(MeshResult.Ok, m.SplitEdge(e, out _));
            double along = 21 * ExactDigWorld.ChunkCells + 0.5;
            int v = Outline(next, true, plane).First(x => next.GetVertex(x).y > along + 1 && next.GetVertex(x).y < along + 15 && Top(next, x));
            Vector3d at = next.GetVertex(v);
            next.SetVertex(v, at - 1e-6 * Vector3d.AxisZ);
            // a cutter over the sliver only, and one over the T-junction too: that pair is not the partly overlapping one
            var small = new DigCutRecord { Px = at.x - 4, Py = at.y, Axis = 0, Lo = 0.5, Hi = 0.5, RIn = 1, ROut = 7, FloorZ = at.z - 2, Window = 6, TanBatter = 1 };
            var wide = new DigCutRecord { Px = at.x - 4, Py = along, Axis = 0, Lo = 1.5, Hi = 1.5, RIn = 1, ROut = 30, FloorZ = at.z - 20, Window = 60, TanBatter = 1 };
            foreach (DigCutRecord cut in new[] { small, wide }) {
                var partial = new List<(int, int, bool)>();
                string r = LigniteSurfaceClosure.Check(w.Store, (20, 20, 21, 22), LigniteSurfaceClosure.CutterOf(w.Store, cut), partial);
                Assert.Equal((20, 21, true), Assert.Single(partial));
                Assert.NotNull(r);
                Assert.Contains("3 directed edges without a reverse", r);
            }
        }

        // the cut of Seam 20261001 #0 leaves partly overlapping walls: closed with its cutter, and every defect made beside the cut or in the pair itself is still found
        [Fact]
        public void APartlyOverlappingPair_IsClosed_AndADefectInItIsFound()
        {
            var w = LigniteCutFuzzTests.World();
            LigniteCut cs = w.FA.Apply(LigniteCutFuzz.Sequence(CutClass.Seam, 20261001UL, 1, w)[0]);
            DigCutRecord rec = LigniteCutOracle.Run(w.Store, cs).Record;
            var reg = LigniteCutOracle.RegionOf(w.Store, cs);
            DMesh3 cutter = LigniteSurfaceClosure.CutterOf(w.Store, rec);
            var partial = new List<(int cx, int cy, bool xAxis)>();
            Assert.Null(LigniteSurfaceClosure.Check(w.Store, reg, cutter, partial));
            Assert.NotEmpty(partial);
            Assert.NotNull(LigniteSurfaceClosure.Check(w.Store, reg));       // (without the cutter nothing is exempt)

            ExactDigWorld world = w.Store.EnsureExactWorld();
            var tree = new DMeshAABBTree3(cutter, true);
            int outside = 0;
            var messages = new HashSet<string>();
            foreach (var (cx, cy, xAxis) in partial.Take(2)) {
                double plane = ((xAxis ? cx : cy) + 1) * ExactDigWorld.ChunkCells + 0.5;
                foreach (DMesh3 m in new[] { world.ChunkMesh(cx, cy), xAxis ? world.ChunkMesh(cx + 1, cy) : world.ChunkMesh(cx, cy + 1) }) {
                    foreach (int v in Outline(m, xAxis, plane)) {
                        Vector3d p = m.GetVertex(v);
                        double lo = (xAxis ? cy : cx) * ExactDigWorld.ChunkCells + 0.5, u = xAxis ? p.y : p.x;
                        if (!Top(m, v) || u <= lo || u >= lo + ExactDigWorld.ChunkCells || tree.WindingNumber(p) > 0.5 || MeshQueries.TriDistanceSqr(cutter, tree.FindNearestTriangle(p), p) < 0.01)
                            continue;
                        ++outside;
                        foreach (double dz in outside % 2 == 0 ? new[] { 1e-3, -1e-7 } : new[] { -1e-3, 1e-7 }) {     // (alternating, for the time of the test)
                            m.SetVertex(v, p + dz * Vector3d.AxisZ);
                            Assert.NotNull(LigniteSurfaceClosure.Check(w.Store, reg, cutter));
                        }
                        m.SetVertex(v, p);
                    }
                    // a hole in one of the two chunks, away from the seam
                    int t = m.TriangleIndices().First(x => { Index3i f = m.GetTriangle(x); return !new[] { f.a, f.b, f.c }.Any(y => (xAxis ? m.GetVertex(y).x : m.GetVertex(y).y) == plane); });
                    Index3i tri = m.GetTriangle(t);
                    m.RemoveTriangle(t, false);
                    Assert.Contains("is not closed", LigniteSurfaceClosure.Check(w.Store, reg, cutter));
                    Assert.True(m.AppendTriangle(tri) >= 0);
                }
            }
            Assert.True(outside > 0);
            Assert.Null(LigniteSurfaceClosure.Check(w.Store, reg, cutter));

            // the smaller wall sticks out of the larger one, or is folded: a vertex of its ground line far above it
            var (px, py, ax) = partial[0];
            double pl = ((ax ? px : py) + 1) * ExactDigWorld.ChunkCells + 0.5;
            DMesh3 a = world.ChunkMesh(px, py), b = ax ? world.ChunkMesh(px + 1, py) : world.ChunkMesh(px, py + 1);
            DMesh3 small = WallArea(a, ax, pl) < WallArea(b, ax, pl) ? a : b;
            double lo0 = (ax ? py : px) * ExactDigWorld.ChunkCells + 0.5;
            foreach (int up in Outline(small, ax, pl)) {
                Vector3d p = small.GetVertex(up);
                double u = ax ? p.y : p.x;
                if (!Top(small, up) || u <= lo0 || u >= lo0 + ExactDigWorld.ChunkCells) continue;
                small.SetVertex(up, p + 30 * Vector3d.AxisZ);
                string r = LigniteSurfaceClosure.Check(w.Store, reg, cutter);
                Assert.NotNull(r);
                messages.Add(r.Split('(')[0].Split(':')[0].Trim());
                small.SetVertex(up, p);
            }
            Assert.Contains("the smaller wall of a one-sided seam is not inside the larger one", messages);
            Assert.Contains("a wall of a one-sided seam is folded", messages);
        }

        static bool OnPlane(DMesh3 m, int t, bool xAxis, double plane)
        {
            Index3i f = m.GetTriangle(t);
            foreach (int v in new[] { f.a, f.b, f.c }) if ((xAxis ? m.GetVertex(v).x : m.GetVertex(v).y) != plane) return false;
            return true;
        }

        static double WallArea(DMesh3 m, bool xAxis, double plane) => m.TriangleIndices().Where(t => OnPlane(m, t, xAxis, plane)).Sum(t => m.GetTriArea(t));

        // the vertices on the outline of a chunk's wall in the plane
        static List<int> Outline(DMesh3 m, bool xAxis, double plane) => m.VertexIndices().Where(v => {
            var on = m.VtxTrianglesItr(v).Select(t => OnPlane(m, t, xAxis, plane)).ToList();
            return on.Contains(true) && on.Contains(false);
        }).ToList();

        // a vertex of the ground, not of the chunk's bottom
        static bool Top(DMesh3 m, int v) => m.GetVertex(v).z > m.CachedBounds.Min.z + 1;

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
            DMesh3 cutter = LigniteSurfaceClosure.CutterOf(w.Store, verdict.Record);
            string r = LigniteSurfaceClosure.Check(w.Store, LigniteCutOracle.RegionOf(w.Store, cs), cutter);
            _out.WriteLine($"{cls} {seed} #{index}: {r ?? "closed"}");
            Assert.Null(r);
            // canary on the same world: a hole in the middle chunk is found, also where the walls of a seam overlap only partly
            var (cx0, cy0, cx1, cy1) = LigniteCutOracle.RegionOf(w.Store, cs);
            var m = w.Store.EnsureExactWorld().ChunkMesh((cx0 + cx1) / 2, (cy0 + cy1) / 2);
            m.RemoveTriangle(m.TriangleIndices().First());
            Assert.NotNull(LigniteSurfaceClosure.Check(w.Store, (cx0, cy0, cx1, cy1), cutter));
        }
    }
}
