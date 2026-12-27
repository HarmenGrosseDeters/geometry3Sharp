// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// A design is often realized two or three times (docs/internal/design/TERRAIN.md 5.4). The later ones take over what cannot change (the terrain
    /// under the slope), and only the one that counts is measured (#4308); the results are those of a design that shares nothing.
    /// </summary>
    public class TerrainSlopeRepeatedOverlayTests
    {
        static DMesh3 Hills(int n = 60)
        {
            return TerrainSlopeCatchLineTests.Grid(new AxisAlignedBox2d(-0.5 * n, -0.5 * n, 0.5 * n, 0.5 * n), n, n, (x, y) => 0.3 * x + 0.8 * Math.Sin(0.9 * x) * Math.Cos(0.7 * y));
        }

        static TerrainSlopeDesign Pit(DMesh3 terrain, bool fill = false)
        {
            double c = Math.Cos(0.3), s = Math.Sin(0.3);
            var pts = new[] { new Vector2d(-3, -3), new Vector2d(3, -3), new Vector2d(3, 3), new Vector2d(-3, 3) }
                .Select(p => new Vector3d(c * p.x - s * p.y, s * p.x + c * p.y, fill ? 5 : -5)).ToList();
            return new TerrainSlopeDesign() {
                Terrain = terrain, Toes = { SlopeToe.Constant(pts, true, SlopeToe.Sides.Outside, SlopeSpec.Ratio(1.5)) }, Tolerance = 0.05, BuildComposite = true,
                Direction = fill ? TerrainSlopeDesign.Directions.Fill : TerrainSlopeDesign.Directions.Cut
            };
        }

        static void Same(TerrainSlopeDesign a, TerrainSlopeDesign b)
        {
            Assert.Equal(a.Status, b.Status);
            Assert.Equal(a.Message, b.Message);
            Assert.Equal(a.UsedToeLowering, b.UsedToeLowering);
            Assert.Equal(a.Volume, b.Volume);
            Assert.Equal("", Invariance.Difference(a.SlopeSurface, b.SlopeSurface));
            Assert.Equal("", Invariance.Difference(a.SlopeRegion, b.SlopeRegion));
            Assert.Equal("", Invariance.Difference(a.Composite, b.Composite));
            Assert.Equal(a.CatchLines.Count, b.CatchLines.Count);
            for (int i = 0; i < a.CatchLines.Count; ++i) {
                Assert.Equal(a.CatchLines[i].Points, b.CatchLines[i].Points);
                Assert.Equal(a.CatchLines[i].Gradient, b.CatchLines[i].Gradient);
                Assert.Equal(a.CatchLines[i].ProvenUncertainty, b.CatchLines[i].ProvenUncertainty);
            }
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void RealizedAgain_TakesOverTheTerrain_AndMeasuresOnce(bool fill)
        {
            var d = Pit(Hills(), fill);
            Assert.True(d.Compute(), d.Message);
            Assert.True(d.Realizations >= 2, $"{d.Realizations} realizations");
            Assert.Equal(d.Realizations - 1, d.TerrainReuses);
            Assert.Equal(1, d.Measured);
            Assert.True(d.Volume > 0);
            Assert.All(d.CatchLines, l => Assert.Equal(l.Closed ? l.Points.Count : l.Points.Count - 1, l.ProvenUncertainty.Count));
            TerrainSlopeCatchLineTests.AssertComposite(d);
        }

        static AxisAlignedBox2d Box(TerrainSlopeDesign d)
        {
            var b = d.SlopeSurface.CachedBounds;
            return new AxisAlignedBox2d(b.Min.xy, b.Max.xy);
        }

        [Fact]
        public void SecondCompute_OnAChangedTerrain_IsAFreshOne()
        {
            // the terrain moved by a quarter of a cell between the runs, and a given height limit: the slope surface covers the same box
            Action<DMesh3> move = t => { foreach (int v in t.VertexIndices()) t.SetVertex(v, t.GetVertex(v) + new Vector3d(0.25, 0.125, 0)); };
            var d = Pit(Hills());
            d.HeightLimit = 12;
            Assert.True(d.Compute(), d.Message);
            double before = d.Volume;
            AxisAlignedBox2d box = Box(d);
            move(d.Terrain);
            Assert.True(d.Compute(), d.Message);
            Assert.True(box.Min == Box(d).Min && box.Max == Box(d).Max, "the same box");
            var moved = Hills();
            move(moved);
            var fresh = Pit(moved);
            fresh.HeightLimit = 12;
            Assert.True(fresh.Compute(), fresh.Message);
            Assert.NotEqual(before, d.Volume);
            Same(fresh, d);
            Assert.Equal(fresh.TerrainReuses, d.TerrainReuses);
        }

        [Fact]
        public void AFailedComposite_KeepsItsMeasuredCatchLines()
        {
            var good = Pit(Hills());
            Assert.True(good.Compute(), good.Message);
            var d = Pit(Hills());
            SlopeComposite.ThrowOnBuildForTests = () => true;
            try { Assert.False(d.Compute()); } finally { SlopeComposite.ThrowOnBuildForTests = null; }
            Assert.Equal(TerrainSlopeDesign.Statuses.CompositeFailed, d.Status);
            Assert.Equal(good.Volume, d.Volume, 0.01 * good.Volume);
            Assert.NotEmpty(d.CatchLines);
            Assert.All(d.CatchLines, l => {
                Assert.Equal(l.Closed ? l.Points.Count : l.Points.Count - 1, l.ProvenUncertainty.Count);
                Assert.All(l.ProvenUncertainty, u => Assert.InRange(u, 0, double.MaxValue));
                Assert.Contains(l.ProvenUncertainty, u => u > 0);
            });
        }

        static SlopeTerrainOverlay Overlay(DMesh3 slope, DMesh3 terrain, SlopeTerrainOverlay.TerrainUnder earlier)
        {
            return new SlopeTerrainOverlay(slope, terrain, false, slope.BoundaryEdgeIndices().ToDictionary(e => e, e => SlopeTerrainOverlay.KindToe), null) { EarlierUnder = earlier };
        }

        [Fact]
        public void TheTerrainPart_IsTakenOver_OnlyForTheSameTerrainAndBox()
        {
            var terrain = Hills(20);
            var slope = TerrainSlopeCatchLineTests.Grid(new AxisAlignedBox2d(-5.3, -4.1, 5.2, 4.4), 3, 3, (x, y) => 0.1 * y);
            var first = Overlay(slope, terrain, null);
            Assert.True(first.Compute(), first.Problem);
            Assert.True(first.Faces.Count > 100);

            // (lower, as a realization with a larger toe lowering)
            var lower = new DMesh3(slope);
            foreach (int v in lower.VertexIndices()) lower.SetVertex(v, lower.GetVertex(v) - new Vector3d(0, 0, 0.5));
            var again = Overlay(lower, terrain, first.Under);
            var alone = Overlay(lower, terrain, null);
            Assert.True(again.Compute() && alone.Compute());
            Assert.Same(first.Under, again.Under);
            Assert.NotSame(first.Under, alone.Under);
            AssertSameOverlay(alone, again);
            Assert.NotEqual(first.Sign.OrderBy(k => k.Key), again.Sign.OrderBy(k => k.Key));

            // one side of the box further out by an ulp or by a cell, and another terrain
            foreach (Vector2d corner in new[] { new Vector2d(-5.3, -4.1), new Vector2d(5.2, 4.4) })
                foreach (var d in new[] { new Vector2d(1, 0), new Vector2d(0, 1) }) {
                    var larger = new DMesh3(slope);
                    int v = larger.VertexIndices().Single(i => larger.GetVertex(i).xy == corner);
                    larger.SetVertex(v, larger.GetVertex(v) + 2 * Math.Sign(corner.x) * new Vector3d(d.x, d.y, 0));
                    var a = Overlay(larger, terrain, first.Under);
                    var b = Overlay(larger, terrain, null);
                    Assert.True(a.Compute() && b.Compute());
                    Assert.NotSame(first.Under, a.Under);
                    AssertSameOverlay(b, a);
                }
            var other = Overlay(slope, Hills(20), first.Under);
            Assert.True(other.Compute());
            Assert.NotSame(first.Under, other.Under);
            // (what was taken over is as it was)
            AssertSameOverlay(first, Computed(Overlay(slope, terrain, first.Under)));
        }

        static SlopeTerrainOverlay Computed(SlopeTerrainOverlay o) { Assert.True(o.Compute(), o.Problem); return o; }

        static void AssertSameOverlay(SlopeTerrainOverlay a, SlopeTerrainOverlay b)
        {
            Assert.Equal(a.Faces.Select(f => (f.TA, f.TB, f.Negative, f.Region)), b.Faces.Select(f => (f.TA, f.TB, f.Negative, f.Region)));
            Assert.Equal(a.Sign.OrderBy(k => k.Key), b.Sign.OrderBy(k => k.Key));
            Assert.Equal(a.NearTerrain, b.NearTerrain);
            Assert.Equal(a.NearBox.Min, b.NearBox.Min); Assert.Equal(a.NearBox.Max, b.NearBox.Max);
        }

        [Fact]
        public void OverlapCheck_LooksAtTheTerrainNextToEachMadeTriangle()
        {
            // made triangles around a square, terrain cells inside it, on it and at its edge: those that no made triangle's box meets are left out, and
            // every overlap of a made triangle is found (against all pairs)
            Vector3d V(double x, double y) { return new Vector3d(x, y, 0); }
            var made = new List<Vector3d[]>();
            for (int i = 0; i < 20; ++i)
                foreach (var p in new[] { new Vector2d(i, 0), new Vector2d(i, 19), new Vector2d(0, i), new Vector2d(19, i) })
                    made.Add(new[] { V(p.x, p.y), V(p.x + 0.75, p.y), V(p.x, p.y + 0.75) });
            var others = new List<Vector3d[]>();
            for (int i = 0; i < 20; ++i)
                for (int j = 0; j < 20; ++j) {
                    others.Add(new[] { V(i + 0.5, j + 0.5), V(i + 0.95, j + 0.5), V(i + 0.95, j + 0.95) });
                    others.Add(new[] { V(i + 0.75, j), V(i + 1, j), V(i + 1, j + 0.25) });          // (touches the made one at a corner)
                }
            DMesh3 near;
            var pairs = SlopeComposite.OverlapsOfMade(made, box => SlopeComposite.Within(others, box), out near);
            Assert.InRange(near.TriangleCount, made.Count + 2 * 76, made.Count + 4 * 76);
            Assert.True(others.Count > 700);
            string At(DMesh3 m, int t) { Vector3d a = default, b = default, c = default; m.GetTriVertices(t, ref a, ref b, ref c); return $"{a} {b} {c}"; }
            var all = new DMesh3(false, false, false, false);
            foreach (var t in made.Concat(others)) all.AppendTriangle(all.AppendVertex(t[0]), all.AppendVertex(t[1]), all.AppendVertex(t[2]));
            var expected = TerrainVolumeDifference.XYOverlapPairs(all).Where(p => p.a < made.Count).Select(p => (At(all, p.a), At(all, p.b))).ToList();
            Assert.True(expected.Count > 0);
            DMesh3 n = near;
            Assert.Equal(expected, pairs.Select(p => (At(n, p.a), At(n, p.b))));
        }
    }
}
