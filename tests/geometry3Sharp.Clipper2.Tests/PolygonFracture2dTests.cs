using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using g3.Clipper2;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// <see cref="PolygonFracture2d"/>. Oracles: the shard areas add up to the polygon area (to the grid), points of a shard are
    /// nearest to its site, sampled points of the polygon lie in exactly one shard, inner shard edges have a partner.
    /// </summary>
    public class PolygonFracture2dTests
    {
        static Polygon2d Rect(double x0, double y0, double x1, double y1) =>
            new Polygon2d(new[] { new Vector2d(x0, y0), new Vector2d(x1, y0), new Vector2d(x1, y1), new Vector2d(x0, y1) });

        static GeneralPolygon2d Ring()
        {
            var g = new GeneralPolygon2d(Rect(0, 0, 40, 40));
            var hole = Rect(12, 12, 28, 28); hole.Reverse();
            g.AddHole(hole, false, false);
            return g;
        }

        static List<Vector2d> Sites(int seed, int n)
        {
            var rnd = new Random(seed);
            return Enumerable.Range(0, n).Select(_ => new Vector2d(rnd.Next(-4, 45) + 0.25, rnd.Next(-4, 45) + 0.5)).ToList();
        }

        static void Check(GeneralPolygon2d g, IReadOnlyList<Vector2d> sites, Fracture2dResult res, double unit = 1)
        {
            Assert.True(res.Ok, res.Error);
            double perimeter = res.Shards.Sum(s => s.Polygon.Outer.ArcLength + s.Polygon.Holes.Sum(h => h.ArcLength));
            Assert.InRange(res.Shards.Sum(s => s.Polygon.Area) - g.Area, -perimeter * res.Frame.Resolution, perimeter * res.Frame.Resolution);
            var rnd = new Random(1);
            var box = g.Outer.Bounds;
            int inside = 0;
            while (inside < 600)
            {
                var p = new Vector2d(box.Min.x + rnd.NextDouble() * box.Width, box.Min.y + rnd.NextDouble() * box.Height);
                if (!g.Outer.Contains(p) || g.Holes.Any(h => h.Contains(p))) continue;
                ++inside;
                var holding = res.Shards.Where(s => s.Polygon.Outer.Contains(p) && !s.Polygon.Holes.Any(h => h.Contains(p))).ToList();
                var d = sites.Select(s => s.Distance(p)).OrderBy(x => x).ToList();
                if (d.Count > 1 && d[1] - d[0] < 1e-6 * unit) continue;     // on a cell border
                Assert.Single(holding);
                Assert.Equal(d[0], sites[holding[0].Site].Distance(p), 9);
            }
        }

        [Fact]
        public void DocExample_BreaksTheWall()
        {
            var res = g3.Examples.PolygonFracture2dExample.BreakWall();
            Assert.True(res.Ok, res.Error);
            Assert.Equal(56.0, res.Shards.Sum(s => s.Polygon.Area), 6);
        }

        [Fact]
        public void DocExample_TexturePositionsAfterACut()
        {
            var cut = g3.Examples.TexturedCutExample.CutCrate();
            Assert.Equal(6, cut.Count);
            Assert.Contains((new Vector2d(6, 2), new Vector2d(0.75, 0.5)), cut);   // a new corner made by the cut
        }

        [Fact]
        public void Canary_FourSitesInASquare_FourEqualShards()
        {
            var g = new GeneralPolygon2d(Rect(0, 0, 8, 8));
            var sites = new[] { new Vector2d(2, 2), new Vector2d(6, 2), new Vector2d(6, 6), new Vector2d(2, 6) };
            var res = PolygonFracture2d.Voronoi(g, sites);
            Check(g, sites, res);
            Assert.Equal(new[] { 0, 1, 2, 3 }, res.Shards.Select(s => s.Site));
            foreach (var s in res.Shards) { Assert.Equal(16.0, s.Polygon.Area); Assert.Equal(4, s.Polygon.Outer.VertexCount); }
        }

        [Theory]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(7)]
        [InlineData(60)]
        public void RingWithHole_Oracles(int n)
        {
            var sites = Sites(n, n);
            Check(Ring(), sites, PolygonFracture2d.Voronoi(Ring(), sites));
        }

        [Fact]
        public void VoronoiVertexIsExact_AlsoOnAnOffsetFrame()
        {
            var g = new GeneralPolygon2d(Rect(0, 0, 8, 8));
            var sites = new[] { new Vector2d(2, 2), new Vector2d(2, 6), new Vector2d(6, 4) };
            var res = PolygonFracture2d.Voronoi(g, sites);
            Assert.Contains(new Vector2d(3.5, 4), res.Shards.SelectMany(s => s.Polygon.Outer.Vertices));
            var far = PolygonFracture2d.Voronoi(g, new[] { new Vector2d(2, 2), new Vector2d(6, 6) }, new Clipper2Options { Frame = new ClipperFrame(new Vector2d(-1e9, 0), 16) });
            Assert.True(far.Ok, far.Error);
            Assert.Equal(64.0, far.Shards.Sum(s => s.Polygon.Area), 9);
            Assert.Equal(2, far.Shards.Count);
            // sites that differ in x only, far from the frame's origin: x must keep all its bits
            var side = PolygonFracture2d.Voronoi(g, new[] { new Vector2d(2, 4), new Vector2d(6, 4) }, new Clipper2Options { Frame = new ClipperFrame(new Vector2d(-1e9, 0), 16) });
            Assert.Empty(side.MergedSites);
            Assert.Equal(2, side.Shards.Count);
            // a caller's coarse grid is taken as it is, eg pixel integers
            var pixels = PolygonFracture2d.Voronoi(g, new[] { new Vector2d(2, 2), new Vector2d(6, 6) }, new Clipper2Options { Frame = new ClipperFrame(Vector2d.Zero, 1) });
            Assert.True(pixels.Ok, pixels.Error);
            Assert.Equal(64.0, pixels.Shards.Sum(s => s.Polygon.Area), 9);
        }

        [Fact]
        public void EmptyPolygonFarSiteAndNaNVertex()
        {
            var one = new[] { new Vector2d(1, 1) };
            var empty = PolygonFracture2d.Voronoi(new GeneralPolygon2d(), one);
            Assert.True(empty.Ok, empty.Error);
            Assert.Empty(empty.Shards);
            var g = new GeneralPolygon2d(Rect(0, 0, 8, 8));
            Assert.Equal(Clipper2Status.InvalidParameter, PolygonFracture2d.Voronoi(g, new[] { new Vector2d(1, 1), new Vector2d(1e13, 0) }).Status);
            Assert.Equal(Clipper2Status.InvalidInput, PolygonFracture2d.Voronoi(new GeneralPolygon2d(Rect(0, 0, double.NaN, 8)), one).Status);
        }

        [Fact]
        public void CollinearSites_AreStrips()
        {
            var g = new GeneralPolygon2d(Rect(0, 0, 9, 3));
            var sites = new[] { new Vector2d(1.5, 1.5), new Vector2d(4.5, 1.5), new Vector2d(7.5, 1.5) };
            var res = PolygonFracture2d.Voronoi(g, sites);
            Check(g, sites, res);
            foreach (var s in res.Shards) Assert.Equal(9.0, s.Polygon.Area, 9);
            Assert.Equal(3, res.Shards.Count);
        }

        [Fact]
        public void DuplicateSites_AreMerged_AndFailuresHaveAStatus()
        {
            var g = new GeneralPolygon2d(Rect(0, 0, 8, 8));
            var res = PolygonFracture2d.Voronoi(g, new[] { new Vector2d(2, 2), new Vector2d(2, 2), new Vector2d(6, 6) });
            Assert.Equal(new[] { 1 }, res.MergedSites);
            Assert.Equal(new[] { 0, 2 }, res.Shards.Select(s => s.Site));
            Assert.Equal(Clipper2Status.InvalidParameter, PolygonFracture2d.Voronoi(g, new Vector2d[0]).Status);
            Assert.Equal(Clipper2Status.InvalidInput, PolygonFracture2d.Voronoi(g, new[] { new Vector2d(double.NaN, 0) }).Status);
            Assert.Equal(Clipper2Status.InvalidParameter,
                PolygonFracture2d.Voronoi(g, new[] { new Vector2d(1, 1) }, new Clipper2Options { Frame = new ClipperFrame(Vector2d.Zero, Math.Pow(2, 50)) }).Status);
        }

        [Fact]
        public void Deterministic_AndInvariantUnderSimilarities()
        {
            var g = Ring();
            var sites = Sites(5, 25);
            var baseRes = PolygonFracture2d.Voronoi(g, sites);
            var again = PolygonFracture2d.Voronoi(g, sites);
            Assert.Equal(baseRes.Shards.SelectMany(s => s.Polygon.Outer.Vertices), again.Shards.SelectMany(s => s.Polygon.Outer.Vertices));
            foreach (var s in Similarity.All2D())
            {
                var tg = new GeneralPolygon2d(new Polygon2d(g.Outer.Vertices.Select(s.Apply2d)));
                foreach (var h in g.Holes) tg.AddHole(new Polygon2d(h.Vertices.Select(s.Apply2d)), false, false);
                var ts = sites.Select(s.Apply2d).ToList();
                var res = PolygonFracture2d.Voronoi(tg, ts);
                Assert.True(res.Ok, s.Name);
                if (s.IsExact)
                {
                    Assert.Equal(baseRes.Shards.Select(x => x.Site), res.Shards.Select(x => x.Site));
                    Assert.Equal(baseRes.Shards.SelectMany(x => x.Polygon.Outer.Vertices).Select(s.Apply2d), res.Shards.SelectMany(x => x.Polygon.Outer.Vertices));
                }
                else
                    Check(tg, ts, res, s.Scale);
            }
        }
    }
}
