using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// <see cref="ConvexPartition2d"/> (Hertel-Mehlhorn). Oracles: every piece is strictly convex by an exact test, the pieces tile the
    /// polygon (exact integer area sum; with KeepCollinearVertices every non-boundary directed edge has its reverse in another piece and
    /// no directed edge is used twice), and the piece count is at most 2r - h + 1 for r reflex vertices and h holes.
    /// Inputs have integer coordinates, so areas are exact in long arithmetic.
    /// </summary>
    public class ConvexPartition2dTests
    {
        static Polygon2d Ring(params (double x, double y)[] pts) => new Polygon2d(pts.Select(p => new Vector2d(p.x, p.y)));

        static long TwiceArea(IList<Vector2d> ring)
        {
            long s = 0;
            for (int i = 0; i < ring.Count; ++i)
            {
                Vector2d a = ring[i], b = ring[(i + 1) % ring.Count];
                s += (long)a.x * (long)b.y - (long)b.x * (long)a.y;
            }
            return s;
        }

        static GeneralPolygon2d Make(Polygon2d outer, params Polygon2d[] holes)
        {
            if (outer.IsClockwise) outer.Reverse();
            var g = new GeneralPolygon2d(outer);
            foreach (var h in holes) { if (!h.IsClockwise) h.Reverse(); g.AddHole(h, false, false); }
            return g;
        }

        static long TwiceDomainArea(GeneralPolygon2d g)
        {
            long a = TwiceArea(g.Outer.Vertices.ToList());
            foreach (var h in g.Holes) a += TwiceArea(h.Vertices.ToList()); // holes are clockwise: negative
            return a;
        }

        static int Reflex(GeneralPolygon2d g)
        {
            int r = 0;
            foreach (var ring in new[] { g.Outer }.Concat(g.Holes))
                for (int i = 0; i < ring.VertexCount; ++i)
                    if (ExactPredicates.Orient2d(ring[(i + ring.VertexCount - 1) % ring.VertexCount], ring[i], ring[(i + 1) % ring.VertexCount]) < 0) ++r;
            return r;
        }

        static void CheckStrictlyConvexAndArea(GeneralPolygon2d g, ConvexPartition2dResult res)
        {
            Assert.True(res.Ok, res.Detail);
            long twice = 0;
            foreach (Polygon2d p in res.Pieces)
            {
                Assert.True(p.VertexCount >= 3);
                for (int i = 0; i < p.VertexCount; ++i)
                    Assert.True(ExactPredicates.Orient2d(p[i], p[(i + 1) % p.VertexCount], p[(i + 2) % p.VertexCount]) > 0, "piece is not strictly convex");
                AssertOneTurn(p);
                twice += TwiceArea(p.Vertices.ToList());
            }
            Assert.Equal(TwiceDomainArea(g), twice);
        }

        /// <summary> Left turns only and one full turn in all: the ring is simple. </summary>
        static void AssertOneTurn(Polygon2d p)
        {
            double turn = 0;
            for (int i = 0; i < p.VertexCount; ++i)
            {
                Vector2d d0 = p[(i + 1) % p.VertexCount] - p[i], d1 = p[(i + 2) % p.VertexCount] - p[(i + 1) % p.VertexCount];
                turn += Math.Atan2(d0.x * d1.y - d0.y * d1.x, d0.Dot(d1));
            }
            Assert.Equal(2 * Math.PI, turn, 6);
        }

        static void CheckConformingTiling(ConvexPartition2dResult res)
        {
            var used = new HashSet<(int, int)>();
            foreach (int[] ids in res.PieceVertices)
                for (int i = 0; i < ids.Length; ++i)
                    Assert.True(used.Add((ids[i], ids[(i + 1) % ids.Length])), "a directed edge is used twice");
            var boundary = new HashSet<(int, int)>();
            foreach (var s in res.Mesh.Subsegments) { boundary.Add((s.A, s.B)); boundary.Add((s.B, s.A)); }
            foreach (var e in used)
                Assert.True(used.Contains((e.Item2, e.Item1)) || boundary.Contains(e), "an interior edge has no partner");
        }

        static void Check(GeneralPolygon2d g, ConvexPartition2dOptions opt = null)
        {
            var res = ConvexPartition2d.HertelMehlhorn(g, opt);
            CheckStrictlyConvexAndArea(g, res);
            int bound = 2 * Reflex(g) - g.Holes.Count + 1;
            Assert.True(res.Pieces.Count <= Math.Max(bound, 1), $"{res.Pieces.Count} pieces, bound {bound}");
            var keep = ConvexPartition2d.HertelMehlhorn(g, new ConvexPartition2dOptions { KeepCollinearVertices = true });
            Assert.Equal(res.Pieces.Count, keep.Pieces.Count);
            CheckConformingTiling(keep);
        }

        static GeneralPolygon2d Star(int seed, int n, bool hole)
        {
            var rnd = new Random(seed);
            var angles = Enumerable.Range(0, n).Select(i => (i + 0.1 + 0.8 * rnd.NextDouble()) * 2 * Math.PI / n).ToList();
            var pts = angles.Select(a => { double r = 1000 + rnd.Next(1000); return ((double)Math.Round(r * Math.Cos(a)), (double)Math.Round(r * Math.Sin(a))); }).ToArray();
            var outer = Ring(pts);
            if (!hole) return Make(outer);
            var h = Ring((-300, -200), (300, -250), (250, 300), (-200, 250));
            return Make(outer, h);
        }

        [Fact]
        public void Canary_ConvexSquare_OnePiece()
        {
            var g = Make(Ring((0, 0), (8, 0), (8, 8), (0, 8)));
            var res = ConvexPartition2d.HertelMehlhorn(g);
            Assert.Single(res.Pieces);
            Assert.Equal(4, res.Pieces[0].VertexCount);
            Assert.Equal(0, res.RemainingDiagonals);
        }

        [Fact]
        public void Canary_CollinearVertices_DroppedUnlessKept()
        {
            var g = Make(Ring((0, 0), (4, 0), (8, 0), (8, 4), (8, 8), (4, 8), (0, 8), (0, 4)));
            var res = ConvexPartition2d.HertelMehlhorn(g);
            Assert.Single(res.Pieces);
            Assert.Equal(4, res.Pieces[0].VertexCount);
            var keep = ConvexPartition2d.HertelMehlhorn(g, new ConvexPartition2dOptions { KeepCollinearVertices = true });
            Assert.Single(keep.Pieces);
            Assert.Equal(8, keep.Pieces[0].VertexCount);
        }

        [Fact]
        public void Canary_LShape_AtMostThreePieces()
        {
            var g = Make(Ring((0, 0), (8, 0), (8, 4), (4, 4), (4, 8), (0, 8)));
            Check(g);
            var res = ConvexPartition2d.HertelMehlhorn(g);
            Assert.InRange(res.Pieces.Count, 2, 3);
        }

        [Fact]
        public void Annulus_PiecesTileAndAreConvex()
        {
            var g = Make(Ring((0, 0), (40, 0), (40, 40), (0, 40)), Ring((10, 10), (30, 10), (30, 30), (10, 30)));
            Check(g);
            var res = ConvexPartition2d.HertelMehlhorn(g);
            Assert.True(res.Pieces.Count >= 4); // a convex piece cannot enclose the hole
        }

        [Fact]
        public void Comb_RespectsBound()
        {
            var pts = new List<(double, double)> { (0, 0), (40, 0) };
            for (int k = 0; k < 5; ++k) { pts.Add((40 - 8 * k, 10)); pts.Add((40 - 8 * k - 4, 10)); pts.Add((40 - 8 * k - 4, 4)); pts.Add((40 - 8 * k - 8, 4)); }
            // teeth: simple orthogonal comb; closes back to (0, 0)
            var g = Make(Ring(pts.ToArray()));
            Check(g);
        }

        [Theory]
        [InlineData(1)] [InlineData(2)] [InlineData(3)] [InlineData(4)] [InlineData(5)] [InlineData(6)] [InlineData(7)] [InlineData(8)]
        public void RandomStars_Oracles(int seed)
        {
            Check(Star(seed, 12 + 3 * seed, false));
            Check(Star(seed + 100, 12 + 3 * seed, true));
        }

        [Fact]
        public void Deterministic_RepeatedRunsEqual()
        {
            var g = Star(11, 40, true);
            var a = ConvexPartition2d.HertelMehlhorn(g);
            var b = ConvexPartition2d.HertelMehlhorn(g);
            Assert.Equal(a.PieceVertices.Count, b.PieceVertices.Count);
            for (int i = 0; i < a.PieceVertices.Count; ++i) Assert.Equal(a.PieceVertices[i], b.PieceVertices[i]);
        }

        [Fact]
        public void Reuse_MeshOverloadMatchesPolygonOverload()
        {
            var g = Star(12, 30, true);
            var a = ConvexPartition2d.HertelMehlhorn(g);
            var b = ConvexPartition2d.HertelMehlhorn(a.Mesh);
            Assert.Equal(a.PieceVertices.Count, b.PieceVertices.Count);
            for (int i = 0; i < a.PieceVertices.Count; ++i) Assert.Equal(a.PieceVertices[i], b.PieceVertices[i]);
        }

        [Fact]
        public void InteriorConstraint_IsNeverRemoved()
        {
            var input = new ConstrainedMesh2Input();
            input.Points.AddRange(new[] { new Vector2d(0, 0), new Vector2d(8, 0), new Vector2d(8, 8), new Vector2d(0, 8), new Vector2d(2, 4), new Vector2d(6, 4) });
            input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }));
            input.Segments.Add(new Mesh2Segment(4, 5));
            var tri = new ConstrainedDelaunayMesh2().Compute(input);
            var res = ConvexPartition2d.HertelMehlhorn(tri.Mesh, new ConvexPartition2dOptions { KeepCollinearVertices = true });
            Assert.True(res.Ok);
            var used = new HashSet<(int, int)>();
            foreach (int[] ids in res.PieceVertices)
                for (int i = 0; i < ids.Length; ++i) used.Add((ids[i], ids[(i + 1) % ids.Length]));
            int a = tri.Mesh.InputToVertex[4], b = tri.Mesh.InputToVertex[5];
            Assert.Contains((a, b), used);
            Assert.Contains((b, a), used);
        }

        [Fact]
        public void CuttingConstraint_SplitsAConvexPolygonInTwo()
        {
            // without the constraint the square is one convex piece; the constraint from side to side must keep two
            var input = new ConstrainedMesh2Input();
            input.Points.AddRange(new[] { new Vector2d(0, 0), new Vector2d(8, 0), new Vector2d(8, 4), new Vector2d(8, 8), new Vector2d(0, 8), new Vector2d(0, 4) });
            input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3, 4, 5 }));
            input.Segments.Add(new Mesh2Segment(5, 2));
            var tri = new ConstrainedDelaunayMesh2().Compute(input);
            var res = ConvexPartition2d.HertelMehlhorn(tri.Mesh);
            Assert.True(res.Ok);
            Assert.Equal(2, res.Pieces.Count);
            Assert.Equal(2 * 64, res.Pieces.Sum(p => TwiceArea(p.Vertices.ToList())));
        }

        static void CheckMeshWithInteriorPoints(Vector2d[] interior)
        {
            var input = new ConstrainedMesh2Input();
            input.Points.AddRange(new[] { new Vector2d(0, 0), new Vector2d(8, 0), new Vector2d(8, 8), new Vector2d(0, 8) });
            input.Points.AddRange(interior);
            input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }));
            var mesh = new ConstrainedDelaunayMesh2().Compute(input).Mesh;
            foreach (bool keepCollinear in new[] { false, true })
            {
                var res = ConvexPartition2d.HertelMehlhorn(mesh, new ConvexPartition2dOptions { KeepCollinearVertices = keepCollinear });
                Assert.True(res.Ok, res.Detail);
                double twice = 0;
                foreach (int[] ids in res.PieceVertices) Assert.Equal(ids.Length, ids.Distinct().Count());
                foreach (Polygon2d p in res.Pieces)
                {
                    for (int i = 0; i < p.VertexCount; ++i)
                    {
                        int o = ExactPredicates.Orient2d(p[i], p[(i + 1) % p.VertexCount], p[(i + 2) % p.VertexCount]);
                        Assert.True(keepCollinear ? o >= 0 : o > 0, "piece is not convex");
                    }
                    AssertOneTurn(p);
                    twice += TwiceArea(p.Vertices.ToList());
                }
                Assert.Equal(128.0, twice);
                if (keepCollinear) CheckConformingTiling(res);
            }
        }

        [Fact]
        public void MeshWithInteriorPoints_NoDanglingDiagonal()
        {
            CheckMeshWithInteriorPoints(new[] { new Vector2d(2, 5), new Vector2d(4, 2) });
            CheckMeshWithInteriorPoints(new[] { new Vector2d(4, 4) });
            var rnd = new Random(11);
            for (int run = 0; run < 200; ++run)
                CheckMeshWithInteriorPoints(Enumerable.Range(0, 1 + rnd.Next(6))
                    .Select(_ => new Vector2d(1 + rnd.Next(7), 1 + rnd.Next(7))).Distinct().ToArray());
        }

        [Fact]
        public void DegenerateInput_IsEmpty()
        {
            var g = new GeneralPolygon2d(Ring((0, 0), (4, 0), (8, 0)));
            var res = ConvexPartition2d.HertelMehlhorn(g);
            Assert.Equal(ConvexPartition2dStatus.Empty, res.Status);
            Assert.Empty(res.Pieces);
        }

        [Fact]
        public void Invariance_Similarities()
        {
            var g = Star(21, 36, true);
            var baseRes = ConvexPartition2d.HertelMehlhorn(g);
            foreach (var s in Similarity.All2D())
            {
                var outer = new Polygon2d(g.Outer.Vertices.Select(s.Apply2d));
                var holes = g.Holes.Select(h => new Polygon2d(h.Vertices.Select(s.Apply2d))).ToArray();
                var tg = new GeneralPolygon2d(outer);
                foreach (var h in holes) tg.AddHole(h, false, false);
                var res = ConvexPartition2d.HertelMehlhorn(tg);
                Assert.True(res.Ok, s.Name);
                if (s.IsExact)
                {
                    Assert.Equal(baseRes.PieceVertices.Count, res.PieceVertices.Count);
                    for (int i = 0; i < res.PieceVertices.Count; ++i)
                    {
                        Assert.Equal(baseRes.PieceVertices[i], res.PieceVertices[i]);
                        for (int k = 0; k < res.Pieces[i].VertexCount; ++k)
                            Assert.Equal(s.Apply2d(baseRes.Pieces[i][k]), res.Pieces[i][k]);
                    }
                }
                else
                {
                    foreach (Polygon2d p in res.Pieces)
                        for (int i = 0; i < p.VertexCount; ++i)
                            Assert.True(ExactPredicates.Orient2d(p[i], p[(i + 1) % p.VertexCount], p[(i + 2) % p.VertexCount]) > 0, s.Name);
                    double area = res.Pieces.Sum(p => p.Area);
                    Assert.Equal(g.Area * s.Scale * s.Scale, area, 6);
                }
            }
        }
    }
}
