using System;
using System.Collections.Generic;
using System.Numerics;
using LigniteDesktop;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Mass balance of the mine demo: what was requested for the dump versus what the terrain actually received. </summary>
    public class MineMassBalanceTests
    {
        /// <summary> Independent measurement: integrates the height change of every 1 m cell (1 cell = 1 m2) without using any counter of the store </summary>
        static double SummedHeightGain(DgmTileStore store, float[,] before)
        {
            double sum = 0;
            int w = (int)store.WidthMetres, h = (int)store.HeightMetres;
            for (int y = 0; y < h; ++y)
                for (int x = 0; x < w; ++x)
                    sum += store.SampleHeight(x + 0.5, y + 0.5) - before[x, y];
            return sum;
        }

        static float[,] Snapshot(DgmTileStore store)
        {
            int w = (int)store.WidthMetres, h = (int)store.HeightMetres;
            var a = new float[w, h];
            for (int y = 0; y < h; ++y)
                for (int x = 0; x < w; ++x) a[x, y] = store.SampleHeight(x + 0.5, y + 0.5);
            return a;
        }

        static (DgmTileStore store, ConveyorNetwork net, SpreaderAgent spreader) Rig(bool pit)
        {
            var store = DgmTileStore.CreateFlatForTest();
            var net = new ConveyorNetwork();
            var spreader = new SpreaderAgent();
            net.BuildTopology(store, new Vector2(700f, 750f), new List<Vector2> { new Vector2(200f, 300f), new Vector2(800f, 300f) }, new Vector2(850f, 120f));
            spreader.ResetToConveyor(store, net.DumpBenchSegment);
            if (pit) {
                Vector2 tip = spreader.DischargeTip;
                store.CarveSector(tip.X, tip.Y, 0.0, Math.PI, Math.PI, 0.0, 90.0, 10.0, 40.0, 2.0, out _);
            }
            return (store, net, spreader);
        }

        /// <summary> The gap that motivated the balance: without room at the tip nothing reaches the terrain, yet the old counters booked the full request as dumped and as spoil. </summary>
        [Fact]
        public void NoRoomAtTheTip_NothingIsBookedAsPlaced_TheRequestIsAReportedDeviation()
        {
            var (store, net, spreader) = Rig(pit: false);
            var before = Snapshot(store);

            spreader.ReceiveOverburden(1, 5000.0);
            spreader.Step(2.0, store, net.DumpBenchSegment, out _, flushAll: true);

            double measured = SummedHeightGain(store, before);
            Assert.Equal(measured, spreader.PlacedLooseM3, 0);
            Assert.Equal(measured, store.SpoilLooseM3, 0);
            Assert.Equal(5000.0 * SpreaderAgent.SwellFactor, store.SpoilRequestedLooseM3, 6);
            Assert.Equal(spreader.DumpedLooseM3 - measured, spreader.DumpDeviationLooseM3, 0);
            Assert.True(spreader.DumpDeviationLooseM3 > 1000.0, "the unplaced request must show up as a deviation");
        }

        [Fact]
        public void IntoAPit_PlacedLooseVolumeIsTheMeasuredTerrainGain()
        {
            var (store, net, spreader) = Rig(pit: true);
            var before = Snapshot(store);

            spreader.ReceiveOverburden(1, 5000.0);
            spreader.Step(2.0, store, net.DumpBenchSegment, out var touched, flushAll: true);

            Assert.NotEmpty(touched);
            double measured = SummedHeightGain(store, before);
            Assert.True(measured > 0.0);
            Assert.Equal(measured, spreader.PlacedLooseM3, 0);
            Assert.Equal(spreader.PlacedLooseM3, store.SpoilLooseM3, 6);
            Assert.Equal(spreader.DumpedLooseM3 - spreader.PlacedLooseM3, spreader.DumpDeviationLooseM3, 9);
        }

        [Fact]
        public void HeapDump_BooksThePlacedVolume_NotTheRequest()
        {
            var store = DgmTileStore.CreateFlatForTest();
            var before = Snapshot(store);
            store.DumpHeap(512.0, 512.0, 100000.0, Math.Tan(35.0 * Math.PI / 180.0), out _, out double placed);
            double measured = SummedHeightGain(store, before);
            Assert.Equal(measured, placed, 0);
            Assert.Equal(placed, store.SpoilLooseM3, 6);
            Assert.Equal(100000.0, store.SpoilRequestedLooseM3, 6);
        }

        [Fact]
        public void MassBalance_ClosesAcrossBeltsSpreaderAndBunker_AndReportsDeviations()
        {
            var (store, net, spreader) = Rig(pit: true);
            double[] cut = { 1000.0, 2000.0, 0.0, 500.0, 0.0 };
            net.EnqueueCut(cut);
            // a short run: part of the material is still on the belts, so the "on belts" line is not trivially zero
            for (int i = 0; i < 60; ++i) {
                net.Step(1.0, spreader);
                spreader.Step(1.0, store, net.DumpBenchSegment, out _);
            }
            var mid = MassBalanceReport.Build(store, net, new[] { spreader });
            Assert.True(mid.OnBeltsBankM3 > 0.0, "scenario must leave material on the belts");
            Assert.True(mid.Closes(), "mid-run books must close");

            for (int i = 0; i < 6000; ++i) {
                net.Step(1.0, spreader);
                spreader.Step(1.0, store, net.DumpBenchSegment, out _, flushAll: true);
            }
            var end = MassBalanceReport.Build(store, net, new[] { spreader });
            Assert.True(end.Closes());
            Assert.Equal(3500.0, end.EnqueuedBankM3, 6);
            Assert.Equal(500.0, end.CoalDeliveredBankM3, 6);
            Assert.Equal(3000.0, end.SpreaderReceivedBankM3, 6);
            Assert.Equal(0.0, end.SpreaderPendingBankM3, 6);
            Assert.Equal(0.0, end.SpreaderRoutingLossBankM3, 6);
            Assert.Equal(500.0 * 1.3, end.CoalDeliveredTonnes, 6);
            // nothing was carved in the store, so the whole enqueued amount is "mined without the belt" deviation
            Assert.Equal(store.ExcavatedM3 - 3500.0, end.MinedWithoutBeltBankM3, 6);
            // bank, loose and tonnes stay separate quantities
            Assert.Equal(3000.0 * SpreaderAgent.SwellFactor, end.DumpRequestedLooseM3, 6);
            Assert.Equal(end.DumpRequestedLooseM3 - end.DumpPlacedLooseM3, end.DumpDeviationLooseM3, 9);
        }

        [Fact]
        public void FullBunker_RejectedTonnesAreBooked()
        {
            var b = new CoalBunkerState();
            b.PowerPlantDrawTPerH = 0.0;
            b.FeedCoal(b.CapacityTonnes / 1.3 * 1.5, 10.0, 5.0, 0.3);
            Assert.True(b.RejectedTonnes > 0.0);
            Assert.Equal(b.TotalDeliveredTonnes, b.StoredTonnes + b.TotalPowerPlantDrawTonnes + b.RejectedTonnes, 6);
        }

        [Fact]
        public void LabelsStateWhatIsAndIsNotClaimed()
        {
            Assert.DoesNotContain("Reality", UiStrings.Get("ShaderStrata"));
            Assert.Contains("ynthetic", UiStrings.Get("ShaderStrata"));
            Assert.Contains("not a geotechnical stability proof", DemoLabels.CertifiedSlopeScopeEn);
            Assert.Contains("not a calibrated uncertainty", DemoLabels.SensitivityStudyEn);
            Assert.Contains("6", DemoLabels.SensitivityStudyEn);
        }

        static DgmTileStore Flat(double z) => DgmTileStore.CreateFlatForTest(flatZ: z);

        [Fact]
        public void TerrainRef_CoversEveryHeight_NotOnlySizeOriginAndRange()
        {
            var a = Flat(50.0);
            var b = Flat(50.0);
            Assert.Equal(MinePlan.TerrainRefOf(a).Id, MinePlan.TerrainRefOf(b).Id);
            Assert.Equal(64, MinePlan.TerrainRefOf(a).Id.Length);

            // same size, origin and height range, one cell differs
            b.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 3.0, 40.0, 20.0, 2.0, out double removed);
            Assert.True(removed > 0.0);
            Assert.Equal(a.TilesX, b.TilesX);
            Assert.Equal(a.ZMin, b.ZMin);
            Assert.Equal(a.ZMax, b.ZMax);
            Assert.NotEqual(MinePlan.TerrainRefOf(a).Id, MinePlan.TerrainRefOf(b).Id);

            // a clone shares tiles it has not written; the id still sees them
            var c = a.Clone();
            Assert.Equal(MinePlan.TerrainRefOf(a).Id, MinePlan.TerrainRefOf(c).Id);
        }
    }
}
