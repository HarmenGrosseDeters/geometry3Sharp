using System;
using System.Collections.Generic;
using System.Numerics;
using LigniteDesktop;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The fill room of a dump bench (AutoMineCoordinator.DumpRoomM3), by which Auto Mode chooses its dump benches: a low-dump bench with no ground below
    /// its planum within the boom's reach has no room (Hambach 10 km block: such a bench on the pit floor took 1,670 m3 in all, then the full spreader
    /// stopped every excavator through the belt interlock).
    /// </summary>
    public class DumpRoomTests
    {
        static DgmTileStore StepStore(double lowZ)
        {
            // flat ground at 50 m; east of x = 600 m it lies at lowZ
            var store = DgmTileStore.CreateFlatForTest(-300, 150, 50, tiles: 1);
            double span = store.ZMax - store.ZMin;
            var touched = new HashSet<int>();
            for (int y = 0; y < (int)store.HeightMetres; ++y)
                for (int x = 600; x < (int)store.WidthMetres; ++x)
                    store.ApplyCutHeight(x, y, lowZ, span, touched, out _, book: false);
            return store;
        }

        [Fact]
        public void LowDump_HasRoomOnlyTowardsLowerGround()
        {
            var store = StepStore(30.0);
            var line = new List<Vector2> { new Vector2(500, 300), new Vector2(500, 700) };   // along +y: the right side is +x, towards the step
            double toStep = AutoMineCoordinator.DumpRoomM3(store, line, dumpRight: true, highDump: false);
            double away = AutoMineCoordinator.DumpRoomM3(store, line, dumpRight: false, highDump: false);
            Assert.Equal(0.0, away);
            // the tips reach x = 545 + 100 cos(50 deg) .. 645 m, plus 25 m: about 400 m x 70 m of the low ground at 20 m below the planum
            Assert.InRange(toStep, 0.3e6, 1.0e6);
        }

        [Fact]
        public void LowDump_OnALevelFloor_HasNoRoom_HighDumpHasItsLift()
        {
            var store = DgmTileStore.CreateFlatForTest(-300, 150, 50, tiles: 1);
            var line = new List<Vector2> { new Vector2(500, 300), new Vector2(500, 700) };
            Assert.Equal(0.0, AutoMineCoordinator.DumpRoomM3(store, line, dumpRight: true, highDump: false));
            double high = AutoMineCoordinator.DumpRoomM3(store, line, dumpRight: true, highDump: true);
            Assert.True(high > 0, $"{high}");
        }

        [Fact]
        public void Room_GrowsWithTheDepthBelowThePlanum()
        {
            var line = new List<Vector2> { new Vector2(500, 300), new Vector2(500, 700) };
            double shallow = AutoMineCoordinator.DumpRoomM3(StepStore(40.0), line, true, false);
            double deep = AutoMineCoordinator.DumpRoomM3(StepStore(20.0), line, true, false);
            Assert.InRange(deep / shallow, 2.9, 3.1);   // 30 m against 10 m below the planum, same cells
        }
    }
}
