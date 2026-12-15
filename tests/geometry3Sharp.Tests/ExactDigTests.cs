using System;
using System.Collections.Generic;
using System.Diagnostics;
using g3;
using gs;
using LigniteDesktop;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    public class ExactDigTests
    {
        readonly ITestOutputHelper _out;
        public ExactDigTests(ITestOutputHelper o) { _out = o; }

        [Fact]
        public void Cutter_IsClosedOutwardAndMatchesSectorVolume()
        {
            DMesh3 c = ExactDigWorld.BuildCutter(500, 500, 0.3, 0.8, 0.8, 5, 40, 10, 20, 1.0, -300);
            Assert.NotNull(c);
            double v = ExactDigWorld.SignedVolume(c);
            if (v < 0) { c.ReverseOrientation(); v = -v; }
            Assert.Equal("", MeshRobustRepair.NotCleanReason(c));
            // analytic: floor slab r in [5,40] + batter wedge to r = 60 (height 20 at slope 1)
            double ang = 1.6;
            double slab = 0.5 * ang * (40 * 40 - 5 * 5) * 20.0;
            double wedge = ang * (0.5 * (60 * 60 - 40 * 40) * 20.0 - (Math.Pow(60, 3) - Math.Pow(40, 3)) / 3.0 + 40.0 * 0.5 * (60 * 60 - 40 * 40) * 0.0) ;
            // wedge height at r is (20 - (r-40)) for r in 40..60: integral of r*(60-r) dr
            wedge = ang * (60.0 * (60 * 60 - 40 * 40) / 2.0 - (Math.Pow(60, 3) - Math.Pow(40, 3)) / 3.0);
            double expected = slab + wedge;
            Assert.InRange(v / expected, 0.998, 1.0);   // chord polygon is inscribed
        }

        [Fact]
        public void FlatCut_ExactVolumeMatchesAnalyticSweep_AndGridFollows()
        {
            var store = DgmTileStore.CreateFlatForTest(-300, 150, 50, tiles: 1);
            var touched = store.Carve(500, 500, 0.0, 1.0, 1.0, 0.0, 60.0, 30.0, 40.0, 1.0, out double removed);
            var rec = store.DigLog[^1];
            _out.WriteLine(rec.ToString());
            Assert.Equal(DigMode.ExactBoolean, rec.UsedMode);
            Assert.True(rec.Clean, rec.Reason);
            Assert.Equal(0, rec.SeamMismatches);
            Assert.InRange(rec.ExactRemovedM3 / rec.AnalyticSweepM3, 0.995, 1.005);
            Assert.InRange(rec.GridRemovedM3 / rec.AnalyticSweepM3, 0.97, 1.03);   // column sampling of a sloped face
            Assert.True(removed > 0 && touched.Count > 0);
            Assert.True(store.SampleHeight(500 + 30, 500) < 31.0);
            Assert.Equal(50.0, store.SampleHeight(500 + 150, 500), 1);
            // mass balance: ExcavatedM3 equals the booked classes
            double sum = 0; foreach (double d in store.RemovedByClass) sum += d;
            Assert.Equal(store.ExcavatedM3, sum, 6);
        }

        [Fact]
        public void CutAcrossChunkSeams_SeamsAreIdentical_AndSecondCutUsesTheSolid()
        {
            var store = DgmTileStore.CreateFlatForTest(-300, 150, 50, tiles: 1);
            // 64 m chunks: a cut centred at the corner of four chunks (x = y = 512)
            store.Carve(512.0, 512.0, 0.0, Math.PI, Math.PI, 0.0, 45.0, 35.0, 30.0, 1.2, out _);   // r_in 0.5: cutter vertices exactly on the seam planes x, y = 512.5
            var r1 = store.DigLog[^1];
            _out.WriteLine(r1.ToString());
            Assert.True(r1.Clean, r1.Reason);
            Assert.True(r1.ChunksCut >= 4);
            Assert.True(r1.CutterShifts > 0, "the aligned cutter must have been moved off the seam planes");
            Assert.Equal(0, r1.SeamMismatches);
            Assert.True(r1.SeamMaxHeightDelta < 0.02, "seam height delta " + r1.SeamMaxHeightDelta);
            store.Carve(540.0, 512.5, Math.PI, 0.7, 0.7, 0.0, 30.0, 28.0, 30.0, 1.2, out _);
            var r2 = store.DigLog[^1];
            _out.WriteLine(r2.ToString());
            Assert.True(r2.Clean, r2.Reason);
            Assert.Equal(0, r2.SeamMismatches);
        }

        [Fact]
        public void ReachBelowTerrain_LeavesAnOverhang_ThatTheGridCannotShow()
        {
            var store = DgmTileStore.CreateFlatForTest(-300, 150, 50, tiles: 1);
            // reach band 10..30 under ground at 50: a cave under a 20 m slab
            store.Carve(500, 500, 0.0, Math.PI, Math.PI, 0.0, 30.0, 10.0, 20.0, 0.0, out double removed);
            var rec = store.DigLog[^1];
            _out.WriteLine(rec.ToString());
            Assert.True(rec.Clean, rec.Reason);
            Assert.True(rec.OverhangCells > 1000);
            Assert.True(rec.ExactRemovedM3 > 40000);
            Assert.Equal(0.0, removed, 6);                       // top surface unchanged: the grid view shows nothing
            // a second cut through the slab must start from the cave, not from the grid
            store.Carve(500, 500, 0.0, Math.PI, Math.PI, 0.0, 10.0, 40.0, 20.0, 0.0, out double removed2);
            var r2 = store.DigLog[^1];
            _out.WriteLine(r2.ToString());
            Assert.True(r2.Clean, r2.Reason);
            Assert.InRange(r2.ExactRemovedM3 / (Math.PI * 100 * 10.0), 0.99, 1.0);   // only the rock between 40 and 50 m is left under the cutter band 40..60 (the cave top is at 30)
            Assert.True(removed2 > 0);
        }

        [Fact]
        public void HeightGridMode_StillWorks_AndLogs()
        {
            var store = DgmTileStore.CreateFlatForTest(-300, 150, 50, tiles: 1);
            store.DigMode = DigMode.HeightGrid;
            store.Carve(500, 500, 0.0, 1.0, 1.0, 0.0, 60.0, 30.0, 40.0, 1.0, out double removed);
            Assert.True(removed > 1000);
            Assert.Equal(DigMode.HeightGrid, store.DigLog[^1].UsedMode);
            Assert.False(store.DigLog[^1].FellBack);
        }

        [Theory]
        [InlineData(16)] [InlineData(32)] [InlineData(64)] [InlineData(128)]
        public void Probe_ChunkSize(int cells)
        {
            ExactDigWorld.ChunkCells = cells;
            try {
                var store = DgmTileStore.CreateFlatForTest(-300, 150, 50, tiles: 1);
                store.Carve(300.3, 300.7, 0.0, 0.6, 0.6, 0.0, 30.0, 20.0, 40.0, 1.0, out _);   // warm-up
                for (int k = 0; k < 4; ++k) store.Carve(500.3 + 20 * k, 500.7, 0.3, 0.6, 0.6, 0.0, 40.0, 20.0, 40.0, 1.0, out _);
                foreach (var r in store.DigLog) _out.WriteLine(cells + ": " + r);
            } finally { ExactDigWorld.ChunkCells = 64; }
        }
    }
}
