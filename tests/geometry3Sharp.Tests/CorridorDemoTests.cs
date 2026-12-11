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
            CorridorOutcome o = CorridorDemo.Balance(new CorridorParams(), Terrain, out int evals, out bool converged);
            Assert.True(converged);
            Assert.True(o.Ok, o.Message);
            Assert.True(evals <= 14, $"{evals} evaluations");
            Assert.True(Math.Abs(o.Net) <= 0.01 * (o.Cut + o.Fill), $"net {o.Net} of {o.Cut + o.Fill}");
            Assert.InRange(o.Level, 14, 28);
        }

        [Fact]
        public void TotalsAddSlopesAndPlatformAndMatchAnIndependentDifference()
        {
            CorridorOutcome o = CorridorDemo.Evaluate(new CorridorParams(), 20, Terrain);
            Assert.True(o.Ok, o.Message);
            var vp = new TerrainVolumeDifference(Terrain, o.Strip);
            Assert.True(vp.Compute());
            Assert.True(vp.CutVolume > 100 && vp.FillVolume > 1, $"platform cut {vp.CutVolume} fill {vp.FillVolume}");
            Assert.Equal(o.CompositeCut + vp.CutVolume, o.Cut, 6);
            Assert.Equal(o.CompositeFill + vp.FillVolume, o.Fill, 6);
            Assert.Equal(o.Fill - o.Cut, o.Net, 9);
        }

        [Fact]
        public void AlignmentHasTheGradeAndTheWidth()
        {
            var p = new CorridorParams { Grade = 3, HalfWidth = 5 };
            CorridorOutcome o = CorridorDemo.Evaluate(p, 20, Terrain);
            Assert.True(o.Ok, o.Message);
            int m = o.Left.Count;
            for (int k = 0; k < m; ++k) {
                Vector3d l = o.Left[k], r = o.Right[k];
                Assert.Equal(2 * p.HalfWidth, l.Distance(r), 9);
                Assert.Equal(CorridorDemo.Centre[k, 0], (l.x + r.x) / 2, 9);
                Assert.Equal(CorridorDemo.Centre[k, 1], (l.y + r.y) / 2, 9);
                Assert.Equal(l.z, r.z, 12);
                Assert.Equal(20 + p.Grade / 100 * o.Station[k], l.z, 9);
            }
            Assert.True(o.Station[m - 1] > 100);
        }

        [Fact]
        public void ComputeFollowsTheBalanceSwitch()
        {
            DemoResult fixedLevel = CorridorDemo.Compute(new CorridorParams { Level = 20 });
            DemoResult balanced = CorridorDemo.Compute(new CorridorParams { Level = 20, Balance = true });
            Assert.NotEqual(fixedLevel.OutputHash, balanced.OutputHash);
            Assert.Equal(RowState.Good, balanced.HeadlineState);
            StatusRow net(DemoResult r) => r.Groups.SelectMany(g => g.Rows).First(w => w.Name.StartsWith("net:"));
            Assert.Equal(RowState.Good, net(balanced).State);       // within 1 % of cut + fill
            Assert.NotEqual(RowState.Good, net(fixedLevel).State);
        }

        [Fact]
        public void ABalanceThatIsNotFoundIsNotReportedGood()
        {
            // no level in [14, 28] balances this design (net about -5200 m^3 at the end of the search)
            DemoResult r = CorridorDemo.Compute(new CorridorParams { Balance = true, Grade = -6, CutRatio = 0.5, FillRatio = 4 });
            Assert.NotEqual(RowState.Good, r.HeadlineState);
            Assert.Contains("NOT found", r.Headline);
            Assert.Contains(r.Groups.SelectMany(g => g.Rows), w => w.State == RowState.Bad && w.Name.StartsWith("balance found"));
        }

        [Fact]
        public void AnUncertifiableOrFarOffDesignIsReportedConsistently()
        {
            CorridorParams p = new CorridorParams { Level = 60, Grade = 6 };
            CorridorOutcome o = CorridorDemo.Evaluate(p, p.Level, Terrain);
            DemoResult r = CorridorDemo.Compute(p);
            if (o.Ok) Assert.Equal(RowState.Good, r.HeadlineState);
            else {
                Assert.False(string.IsNullOrEmpty(o.Message));
                Assert.Equal(RowState.Bad, r.HeadlineState);
                Assert.Contains(o.Message, r.Headline);
            }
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
