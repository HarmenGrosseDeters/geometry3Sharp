using System;
using System.Linq;
using g3;
using gs;
using LigniteDesktop;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class BooleanHealthLogTests
    {
        static DMesh3 Box(double x0, double y0, double x1, double y1, double z0, double z1) =>
            SeamBlockModelBuilder.BuildPrismMesh(x0, y0, x1, y1, (_, _) => z0, (_, _) => z1, 1, 1);

        [Fact]
        public void Run_RecordsACleanCut_WithTheExactRemovedVolume()
        {
            var log = new BooleanHealthLog();
            var a = Box(0, 0, 10, 10, 0, 10);                    // 1000 m3
            var b = Box(8, -1, 20, 11, -1, 11);                  // takes the slab x in [8,10]: 200 m3
            var r = BooleanHealthLog.Run(log, "test", "sector", a, b, ExactMeshBoolean.Operations.Difference, 200.0, out _, out var e);
            Assert.NotNull(r);
            Assert.True(e.Clean, e.NotCleanReason);
            Assert.Equal(200.0, e.RemovedVolumeM3, 6);
            Assert.True(Math.Abs(e.ExpectedErrorRelative) < 1e-9);
            Assert.Equal(a.TriangleCount, e.TrianglesA);
            Assert.True(e.TrianglesResult > 0 && e.Ms >= 0);
            var s = log.Summarize();
            Assert.Equal(1, s.Calls); Assert.Equal(1, s.Clean); Assert.Equal(0, s.Refused); Assert.Equal(1, s.ExpectedChecked);
            Assert.Equal("sector", s.CutTypes.Single().cutType);
        }

        [Fact]
        public void Run_RecordsARefusal_ForAnOpenInput_WithoutAResult()
        {
            var log = new BooleanHealthLog();
            var open = Box(0, 0, 10, 10, 0, 10);
            open.RemoveTriangle(0, true);                        // a hole: not closed
            var r = BooleanHealthLog.Run(log, "test", "batter", open, Box(5, 5, 15, 15, 5, 15), ExactMeshBoolean.Operations.Difference, double.NaN, out _, out var e);
            Assert.Null(r);
            Assert.False(e.Succeeded);
            Assert.False(e.Clean);
            var s = log.Summarize();
            Assert.Equal(1, s.Refused); Assert.Equal(0, s.Clean); Assert.Equal(0, s.ExpectedChecked);
        }

        [Fact]
        public void Run_WithoutALog_StillComputes_AndRecordsNothing()
        {
            var r = BooleanHealthLog.Run(null, "test", "ramp", Box(0, 0, 10, 10, 0, 10), Box(8, -1, 20, 11, -1, 11), ExactMeshBoolean.Operations.Difference, double.NaN, out _, out var e);
            Assert.NotNull(r);
            Assert.Null(e);
        }

        [Fact]
        public void Summary_UsesNearestRankPercentiles_AndCountsCutTypesAndReasons()
        {
            var log = new BooleanHealthLog();
            for (int i = 1; i <= 100; ++i)
                log.Record(new BooleanHealthEntry { CutType = i % 4 == 0 ? "ramp" : "sector", Succeeded = true, RoundingClean = true, Ms = i, TrianglesResult = i,
                    NotCleanReason = i == 7 ? "self-intersection" : "" });
            log.Record(new BooleanHealthEntry { CutType = "batter", Succeeded = false });
            var s = log.Summarize();
            Assert.Equal(101, s.Calls); Assert.Equal(1, s.Refused); Assert.Equal(1, s.NotClean); Assert.Equal(99, s.Clean);
            Assert.Equal(50, s.MedianMs); Assert.Equal(95, s.P95Ms); Assert.Equal(100, s.MaxMs);   // 101 values: 0 (refused) and 1..100, nearest rank
            Assert.Equal(new[] { "batter", "ramp", "sector" }, s.CutTypes.Select(c => c.cutType).ToArray());
            Assert.Equal(("self-intersection", 1), s.NotCleanReasons.Single());
            Assert.Contains("1 refused", s.ToString());
        }

        [Fact]
        public void SeamBlockModel_FeedsTheCurrentLog_AndOnlyThen()
        {
            var pitCut = SeamBlockModelBuilder.BuildPrismMesh(100.0, 0.0, 200.0, 100.0, (_, _) => -10.0, (_, _) => 60.0, 1, 1);
            var bh = new[] { new BoreholeSample { Name = "BH", X = 40, Y = 50, Z = 25, CalorificMJPerKg = 10, AshPercent = 8, SulphurPercent = 0.5 } };
            SeamBlockModelBuilder.BuildForBoxSeam(0, 0, 200, 100, 0, 50, pitCut, bh, seed: 1, targetTets: 200);
            var log = new BooleanHealthLog();
            BooleanHealthLog.Current = log;
            try { SeamBlockModelBuilder.BuildForBoxSeam(0, 0, 200, 100, 0, 50, pitCut, bh, seed: 1, targetTets: 200); }
            finally { BooleanHealthLog.Current = null; }
            var e = Assert.Single(log.Entries);
            Assert.Equal("seam-block", e.Source); Assert.Equal("pit-void", e.CutType);
            Assert.True(e.Clean, e.NotCleanReason);
            Assert.Equal(500000.0, e.RemovedVolumeM3, 3);        // the eastern half of 200 x 100 x 50 m
        }
    }
}
