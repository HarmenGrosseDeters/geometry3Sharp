using System;
using System.Linq;
using G3Demos.Demos;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The road corridor demo (demos/G3Demos/Demos/CorridorDemo.cs, docs/design/CIVIL_CORRIDOR_DEMO.md): the earthwork accounting is exact and
    /// consistent (slopes against the composite terrain, platform legs against the whole platform), the balance search finds cut = fill, and a
    /// design the library cannot certify is reported, never thrown.
    /// </summary>
    public class CorridorDemoTests
    {
        static readonly DMesh3 Terrain = CorridorDemo.BuildTerrain();

        [Fact]
        public void DefaultDesignIsCertifiedAndMixed()
        {
            CorridorOutcome o = CorridorDemo.Evaluate(new CorridorParams(), 20, Terrain);
            Assert.True(o.Ok, o.Message);
            Assert.Equal(TerrainSlopeDesign.Statuses.Success, o.Design.Status);
            Assert.True(o.Cut > 100 && o.Fill > 100, $"cut {o.Cut} fill {o.Fill}: the default level must need both cut and fill");
        }

        [Fact]
        public void SlopeVolumesMatchTheCompositeTerrain()
        {
            foreach (double level in new[] { 17.0, 20.0, 23.5 }) {
                CorridorOutcome o = CorridorDemo.Evaluate(new CorridorParams(), level, Terrain);
                Assert.True(o.Ok, o.Message);
                double scale = o.Cut + o.Fill;
                Assert.True(Math.Abs(o.SideCut - o.CompositeCut) <= 1e-6 * scale, $"level {level}: cut {o.SideCut} vs {o.CompositeCut}");
                Assert.True(Math.Abs(o.SideFill - o.CompositeFill) <= 1e-6 * scale, $"level {level}: fill {o.SideFill} vs {o.CompositeFill}");
            }
        }

        [Fact]
        public void SlopeRatiosAreUsedPerDirection()
        {
            CorridorOutcome a = CorridorDemo.Evaluate(new CorridorParams { FillRatio = 2 }, 20, Terrain);
            CorridorOutcome b = CorridorDemo.Evaluate(new CorridorParams { FillRatio = 3 }, 20, Terrain);
            CorridorOutcome c = CorridorDemo.Evaluate(new CorridorParams { FillRatio = 2, CutRatio = 2 }, 20, Terrain);
            Assert.True(a.Ok && b.Ok && c.Ok);
            Assert.True(b.SideFill > a.SideFill * 1.1, $"flatter fill slopes need more fill: {b.SideFill} vs {a.SideFill}");
            Assert.True(c.SideCut > a.SideCut * 1.1, $"flatter cut slopes remove more: {c.SideCut} vs {a.SideCut}");
            Assert.Equal(a.PlatformCut, b.PlatformCut, 9);   // the platform does not depend on the slopes
        }

        [Fact]
        public void LegsAddUpToThePlatform()
        {
            CorridorOutcome o = CorridorDemo.Evaluate(new CorridorParams(), 20, Terrain);
            Assert.True(o.Ok, o.Message);
            Assert.Equal(o.PlatformCut, o.LegCut.Sum(), 6);
            Assert.Equal(o.PlatformFill, o.LegFill.Sum(), 6);
        }

        [Fact]
        public void NetGrowsWithTheLevel()
        {
            double prev = double.NegativeInfinity;
            foreach (double level in new[] { 16.0, 18.0, 20.0, 22.0, 24.0 }) {
                CorridorOutcome o = CorridorDemo.Evaluate(new CorridorParams(), level, Terrain);
                Assert.True(o.Ok, o.Message);
                Assert.True(o.Net > prev, $"level {level}: net {o.Net} after {prev}");
                prev = o.Net;
            }
        }

        [Fact]
        public void BalanceFindsCutEqualsFill()
        {
            CorridorOutcome o = CorridorDemo.Balance(new CorridorParams(), Terrain, out int evals);
            Assert.True(o.Ok, o.Message);
            Assert.True(evals <= 14, $"{evals} evaluations");
            Assert.True(Math.Abs(o.Net) <= 0.01 * (o.Cut + o.Fill), $"net {o.Net} of {o.Cut + o.Fill}");
            Assert.InRange(o.Level, 14, 28);
        }

        [Fact]
        public void ComputeIsDeterministicAndReusable()
        {
            var p = new CorridorParams { Balance = true };
            DemoResult a = CorridorDemo.Compute(p), b = CorridorDemo.Compute(p);
            Assert.Equal(a.OutputHash, b.OutputHash);
            Assert.Equal(RowState.Good, a.HeadlineState);
            Assert.True(a.Meshes.Count >= 4);
        }

        [Fact]
        public void AnUncertifiableDesignIsReportedNotThrown()
        {
            // a road level far above the terrain: whatever the library answers (a certified design or a refusal), Compute must report it and not throw
            DemoResult r = CorridorDemo.Compute(new CorridorParams { Level = 60, Grade = 6 });
            Assert.False(string.IsNullOrEmpty(r.Headline));
        }
    }
}
