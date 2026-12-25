using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using G3Demos.Demos;
using LigniteDesktop;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class LigniteStartLookTests
    {
        static bool Changed(DgmTileStore s, bool fromOriginal)
        {
            s.DeltaFromOriginal = fromOriginal;
            var buf = new short[DgmTileStore.TileSize * DgmTileStore.TileSize];
            bool any = false;
            for (int i = 0; i < s.Tiles.Length; ++i) any |= s.ComputeDeltaTile(i, buf);
            return any;
        }

        /// <summary> the planums and belt trenches made by Auto-Plan are drawn as ground, the difference view still shows them, and later digging shows </summary>
        [Fact]
        public void TheStartsSitePreparationIsNotDrawnAsDug()
        {
            var store = MineTestTerrain.TerracedPit(9);
            store.CaptureOriginal();
            var net = new ConveyorNetwork();
            var coord = new AutoMineCoordinator();
            coord.BuildAndStart(store, net, 4, 3, LigniteInvariantTests.Opts());
            Assert.True(store.EarthworkCutM3 > 1000, "the start reshapes the ground");
            Assert.False(Changed(store, fromOriginal: false));
            Assert.True(Changed(store, fromOriginal: true));

            store.DeltaFromOriginal = false;
            store.Carve(1000, 1000, 0, 1, 1, 0, 40, store.SampleHeight(1000, 1000) - 5, 10, 1.0, out double removed);
            Assert.True(removed > 100);
            Assert.True(Changed(store, fromOriginal: false));
        }

        /// <summary> a second start keeps showing what was dug before it, and loading terrain anew forgets the adopted ground </summary>
        [Fact]
        public void ALaterStartKeepsEarlierDiggingVisible()
        {
            var store = MineTestTerrain.TerracedPit(9);
            store.CaptureOriginal();
            store.Carve(1000, 1000, 0, 1, 1, 0, 40, store.SampleHeight(1000, 1000) - 5, 10, 1.0, out double removed);
            Assert.True(removed > 100);
            var buf = new short[DgmTileStore.TileSize * DgmTileStore.TileSize];
            var other = new short[buf.Length];
            var dug = new List<short[]>();
            for (int i = 0; i < store.Tiles.Length; ++i) { store.ComputeDeltaTile(i, buf); dug.Add((short[])buf.Clone()); }

            // a start that regrades the dug area: the picture's change stays exactly the digging
            var before = store.Clone();
            store.GradeCorridor(new List<Vector2> { new Vector2(1010, 1000) }, new List<double> { store.SampleHeight(1000, 1000) + 2 }, 40, 0.5, 0.5, out _, out _);
            store.AdoptAsExisting(before);
            Assert.NotNull(store.ShownBase);
            for (int i = 0; i < store.Tiles.Length; ++i) {
                store.ComputeDeltaTile(i, other);
                Assert.Equal(dug[i], other);
            }

            store.CaptureOriginal();
            Assert.Null(store.ShownBase);
        }

        /// <summary> the optimized start adopts its site preparation too </summary>
        [Fact]
        public void TheOptimizedStartIsNotDrawnAsDugEither()
        {
            var store = MineTestTerrain.TerracedPit(9);
            store.CaptureOriginal();
            var opts = LigniteInvariantTests.Opts();
            var plan = SliceOptimizer.Optimize(store, 2, opts, rollouts: 8);
            var coord = new AutoMineCoordinator();
            coord.StartOptimized(store, new ConveyorNetwork(), plan, 2);
            Assert.True(store.EarthworkCutM3 + store.EarthworkFillM3 > 100, "the start reshapes the ground");
            Assert.False(Changed(store, fromOriginal: false));
        }

        /// <summary> the planum under a machine on a slope has the working face's batter in the cut (38 degrees) and 1:1.5 in the fill, not the 1:3 of a pit side </summary>
        [Fact]
        public void TheStandPlanumsBattersAreSteep()
        {
            const double ground = 0.2;   // rise per metre to the east
            var store = MineTestTerrain.FromFunction(1, (x, y) => 100.0 + ground * (x - 500.0));
            var spec = ExcavatorSpec.Bagger288;
            var line = new List<Vector2> { new Vector2(500, 400), new Vector2(500, 600) };
            var opts = LigniteInvariantTests.Opts();
            var stations = MiningPlan.Build(line, opts).SelectMany(p => p.Stations).ToList();
            var unit = new AutoExcavatorUnit("Bagger_1", "Bagger 288", "Absetzer_1", spec, line, stations, opts);
            var p = unit.Pos;
            unit.SyncGround(store);
            double r = spec.StandRadiusM;
            double Slope(double from) => (store.SampleHeight(p.X + from + 4, p.Y) - store.SampleHeight(p.X + from, p.Y)) / 4.0;
            Assert.Equal(TerrainPlanner.StandCutTanBatter, Slope(r + 1), 1);
            Assert.Equal(TerrainPlanner.StandFillTanBatter, Slope(-r - 5), 1);
        }
    }
}
