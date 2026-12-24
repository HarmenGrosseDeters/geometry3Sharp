using System;
using System.Collections.Generic;
using System.Numerics;
using System.Threading;
using LigniteDesktop;
using Xunit;

namespace g3.Tests
{
    /// <summary> <see cref="TerrainRouteGrid"/>: the excavator's click-to-drive route search of the lignite desktop demo. Generated terrain, 1 km. </summary>
    public class LigniteDriveRouteTests
    {
        const float Limit = 6f;

        /// <summary> Ground at 0 m, a 20 m plateau for x &gt;= 600 behind a wall, and a straight ramp up to it along y = 704 (a row of search nodes). </summary>
        static DgmTileStore PlateauStore(double rampDeg = 5.0, double rampWidth = 40.0, bool ramp = true)
        {
            const int n = DgmTileStore.TileSize;
            double tan = Math.Tan(rampDeg * Math.PI / 180.0), x0 = 600.0 - 20.0 / tan;
            var raw = new float[n * n];
            for (int row = 0; row < n; ++row)
                for (int col = 0; col < n; ++col) {
                    double x = col + 0.5, y = n - 1 - row + 0.5;
                    double z = x >= 600 ? 20.0 : 0.0;
                    if (ramp && Math.Abs(y - 704.0) <= rampWidth * 0.5) z = Math.Clamp((x - x0) * tan, 0.0, 20.0);
                    raw[row * n + col] = (float)z;
                }
            return DgmTileStore.FromRasterTiles(1, 1, new[] { raw }, 0, 0, "plateau");
        }

        static readonly Vector2 Start = new Vector2(150, 200), Above = new Vector2(850, 200);

        static void AssertDrivable(DgmTileStore s, List<Vector2> route, Vector2 from, Vector2 to)
        {
            Assert.NotNull(route);
            Assert.True(Vector2.Distance(route[0], from) < 1f, "starts at the machine");
            Assert.True(Vector2.Distance(route[route.Count - 1], to) < 1f, $"ends at the target, not at {route[route.Count - 1]}");
            Assert.True(TerrainPlanner.MaxGradeDeg(s, route) <= Limit + TerrainPlanner.GradeToleranceDeg);
        }

        [Fact]
        public void RouteGoesOverTheRamp_AsLongAsThePlanners()
        {
            var store = PlateauStore();
            var r = new TerrainRouteGrid().Plan(store, Start, Above, Limit);
            AssertDrivable(store, r.Route, Start, Above);
            var old = TerrainPlanner.Plan(store, Start, Above, Limit, out _);
            AssertDrivable(store, old, Start, Above);
            Assert.True(r.LengthM <= TerrainPlanner.PathLength(old) * 1.02, $"{r.LengthM} m against {TerrainPlanner.PathLength(old)} m");
        }

        [Fact]
        public void RampNearTheLimit_IsTaken_WhereTheReserveRefusedIt()
        {
            // 5.7 degrees is inside the 6 degree limit but above the 5.4 degrees the search used to stop at; 16 m leaves no room to zigzag
            var store = PlateauStore(rampDeg: 5.7, rampWidth: 16.0);
            Assert.Null(TerrainPlanner.Plan(store, Start, Above, Limit, out _));
            var r = new TerrainRouteGrid().Plan(store, Start, Above, Limit);
            AssertDrivable(store, r.Route, Start, Above);
        }

        [Fact]
        public void NoRamp_SaysWhatIsInTheWay_AndOffersTheClosestPoint()
        {
            var store = PlateauStore(ramp: false);
            var r = new TerrainRouteGrid().Plan(store, Start, Above, Limit);
            Assert.Null(r.Route);
            Assert.InRange(r.MissingM, 250.0, 280.0);          // the wall is 250 m short of the target
            Assert.InRange(r.MissingRiseM, 19.5, 20.5);
            Assert.True(r.BlockingGradeDeg > 45.0);
            var end = r.NearestRoute[r.NearestRoute.Count - 1];
            Assert.InRange(end.X, 570f, 600f);
            Assert.InRange(end.Y, 190f, 210f);
            AssertDrivable(store, r.NearestRoute, Start, end);
        }

        [Theory]
        [InlineData(150, 850)]
        [InlineData(850, 150)]
        public void NarrowDitchBetweenSearchNodes_IsCrossedOnlyAtTheGap(int fromX, int toX)
        {
            // 3 m wide, between the node columns at x = 480 and 488: only the fine test of a move sees it, in both directions of travel
            const int n = DgmTileStore.TileSize;
            var raw = new float[n * n];
            for (int row = 0; row < n; ++row)
                for (int col = 482; col <= 485; ++col)
                    if (Math.Abs(n - 1 - row + 0.5 - 850.0) > 30.0) raw[row * n + col] = -3f;
            var store = DgmTileStore.FromRasterTiles(1, 1, new[] { raw }, 0, 0, "ditch");
            Vector2 from = new Vector2(fromX, 200), to = new Vector2(toX, 200);
            var r = new TerrainRouteGrid().Plan(store, from, to, Limit);
            AssertDrivable(store, r.Route, from, to);
            Assert.Contains(r.Route, p => p.Y > 800f);
        }

        [Fact]
        public void TargetInAHoleBesideASearchNode_OffersTheNode()
        {
            const int n = DgmTileStore.TileSize;
            var raw = new float[n * n];
            for (int row = 0; row < n; ++row)
                for (int col = 482; col <= 485; ++col) raw[row * n + col] = -3f;
            var store = DgmTileStore.FromRasterTiles(1, 1, new[] { raw }, 0, 0, "hole");
            Vector2 from = new Vector2(150, 200), to = new Vector2(483.5f, 200);
            var r = new TerrainRouteGrid().Plan(store, from, to, Limit);
            Assert.Null(r.Route);
            AssertDrivable(store, r.NearestRoute, from, new Vector2(480, 200));
            Assert.InRange(r.MissingM, 3.0, 4.0);
        }

        [Fact]
        public void KeptGrid_RecomputesOnlyAfterAChange_AndThenAgreesWithAFreshOne()
        {
            var store = PlateauStore();
            var grid = new TerrainRouteGrid();
            var first = grid.Plan(store.Clone(), Start, Above, Limit);
            Assert.True(grid.LastUpdatedNodes > 0);
            var again = grid.Plan(store.Clone(), Start, Above, Limit);
            Assert.Equal(0, grid.LastUpdatedNodes);
            Assert.Equal(first.Route, again.Route);
            Assert.Equal(first.Route, new TerrainRouteGrid().Plan(store, Start, Above, Limit).Route);   // parallel build, same result

            // a trench across the ramp: the kept grid must see it
            var copy = store.Clone();
            var trench = new List<Vector2> { new Vector2(480, 654), new Vector2(480, 754) };
            copy.GradeCorridor(trench, new List<double> { -15.0, -15.0 }, 12.0, 1.0, 1.0, out _, out _);
            var after = grid.Plan(copy, Start, Above, Limit);
            Assert.True(grid.LastUpdatedNodes > 0);
            var fresh = new TerrainRouteGrid().Plan(copy, Start, Above, Limit);
            Assert.Null(after.Route);
            Assert.Null(fresh.Route);
            Assert.Equal(fresh.NearestRoute, after.NearestRoute);
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void LaddersSideBySide_GiveTheSameAnswerEveryTime(bool ramp)
        {
            // neither case is settled by the first search, so the searches of all factors run in parallel
            var store = PlateauStore(rampDeg: 5.7, rampWidth: 16.0, ramp: ramp);
            var first = new TerrainRouteGrid().Plan(store, Start, Above, Limit);
            Assert.Equal(ramp, first.Route != null);
            for (int k = 0; k < 10; ++k) {
                var again = new TerrainRouteGrid().Plan(store, Start, Above, Limit);
                Assert.Equal(first.Route, again.Route);
                Assert.Equal(first.NearestRoute, again.NearestRoute);
                Assert.Equal(first.MissingM, again.MissingM);
            }
        }

        [Fact]
        public void CancelledMidSearch_ThrowsAPlainCancellation()
        {
            // no ramp: the call runs the ladders of all factors side by side, and the cancellation lands at many places in them
            var store = PlateauStore(ramp: false);
            var grid = new TerrainRouteGrid();
            grid.Plan(store, Start, Above, Limit);             // builds the grid, so the timed call is only the searches
            var watch = System.Diagnostics.Stopwatch.StartNew();
            grid.Plan(store, Start, Above, Limit);
            double full = watch.Elapsed.TotalMilliseconds;
            for (int k = 0; k < 200; ++k) {
                using var cts = new CancellationTokenSource();
                cts.CancelAfter(TimeSpan.FromTicks((long)(full * TimeSpan.TicksPerMillisecond * (k % 50) / 50.0)));
                try { grid.Plan(store, Start, Above, Limit, cts.Token); }
                catch (OperationCanceledException) { }          // anything else, an AggregateException above all, fails the test
            }
        }

        [Fact]
        public void CancelledSearch_Throws_AndLeavesTheGridUsable()
        {
            var store = PlateauStore();
            var grid = new TerrainRouteGrid();
            using var cts = new CancellationTokenSource();
            cts.Cancel();
            Assert.ThrowsAny<OperationCanceledException>(() => grid.Plan(store, Start, Above, Limit, cts.Token));
            AssertDrivable(store, grid.Plan(store, Start, Above, Limit).Route, Start, Above);
        }
    }
}
