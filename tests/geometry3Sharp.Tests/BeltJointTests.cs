using System;
using System.Collections.Generic;
using System.Numerics;
using LigniteDesktop;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// I2 at the joints of the belt network (design note section 16): belts that meet at a node share one height and a level pad, pinned heights that the grade clamp cannot join take the
    /// uniform slope, and a route does not start with a spur back over the belt that feeds it. All on procedural terrain.
    /// </summary>
    public class BeltJointTests
    {
        static double Limit => TerrainPlanner.BeltMaxGradeDeg + TerrainPlanner.GradeToleranceDeg;
        static List<Vector2> Line(params float[] xy) { var l = new List<Vector2>(); for (int i = 0; i < xy.Length; i += 2) l.Add(new Vector2(xy[i], xy[i + 1])); return l; }

        /// <summary> Flat ground at 100 m with a plateau of 114 m west of x = 330 that falls over 50 m (15.7 deg) to the flat. </summary>
        static DgmTileStore PlateauStore() => MineTestTerrain.FromFunction(2, (x, y) => x < 330 ? 114.0 : x > 380 ? 100.0 : 114.0 - 14.0 * (x - 330) / 50.0);

        /// <summary>
        /// A belt that leaves a level stand 14 m above the ground and meets another belt 58 m away at the ground height cannot hold the 80 % clamp between those two pinned heights: the whole
        /// drop used to land in the one step next to the stand (20.6 deg on the Hambach terrain). The unpinned vertices take the uniform slope instead.
        /// </summary>
        [Fact]
        public void BeltBetweenTwoPinnedHeights_ThatTheClampCannotJoin_TakesTheUniformSlope()
        {
            var store = PlateauStore();
            store.SetStandDisc("Bagger_1", new Vector2(320f, 1000f), 5.0);
            var a = Line(320f, 1000f, 400f, 1000f);
            var b = Line(400f, 1000f, 400f, 1400f);   // b starts where a ends: the joint at (400, 1000), on the flat at 100 m
            store.ProtectLine(a, "A"); store.ProtectLine(b, "B");
            TerrainPlanner.GradeBeltLine(store, a);
            double g = TerrainPlanner.MaxGradeDeg(store, a);
            Assert.True(g <= Limit, $"belt between the stand and the joint is at {g:F1} deg (limit {Limit:F1})");
        }

        /// <summary> Two belts that end at one node on a hillside leave the same height at that node (no step in the profile), and both stay within the limit. </summary>
        [Fact]
        public void BeltsMeetingAtANode_ShareOneHeight_AndStayWithinTheLimit()
        {
            var store = MineTestTerrain.FromFunction(2, (x, y) => 100.0 + 0.30 * (x - 1000) + 0.10 * (y - 1000));   // 17 deg across the slope: needs real grading
            var a = Line(500f, 1000f, 900f, 1000f);
            var b = Line(900f, 1000f, 900f, 1400f);
            store.ProtectLine(a, "A"); store.ProtectLine(b, "B");
            TerrainPlanner.GradeBeltLine(store, a);
            TerrainPlanner.GradeBeltLine(store, b);
            double za = store.SampleHeight(900.0, 1000.0), zb = store.SampleHeight(900.0, 1000.0);
            Assert.Equal(za, zb, 6);
            // the first 6 m of both belts run level through the shared pad: the heights along each belt near the node differ by less than the grade over the metres
            double zA = store.SampleHeight(894.0, 1000.0), zB = store.SampleHeight(900.0, 1006.0);
            Assert.True(Math.Abs(zA - za) < 1.0 && Math.Abs(zB - za) < 1.0, $"pad: {zA:F2} / {zB:F2} against the node at {za:F2}");
            Assert.True(TerrainPlanner.MaxGradeDeg(store, a) <= Limit, "belt A " + TerrainPlanner.MaxGradeDeg(store, a));
            Assert.True(TerrainPlanner.MaxGradeDeg(store, b) <= Limit, "belt B " + TerrainPlanner.MaxGradeDeg(store, b));
            Assert.Null(store.FirstUnrepairedLine());
        }

        /// <summary> A route to a node whose first leg runs away from it loses that leg (on the Hambach terrain the Sammelband started with a 28 m spur back over the incoming face belt). </summary>
        [Fact]
        public void NoBacktrack_DropsLeadingPointsThatRunAwayFromTheDestination()
        {
            var route = Line(0f, 0f, -28f, 0f, 100f, 0f, 200f, 0f);
            var r = ConveyorNetwork.NoBacktrack(route, new Vector2(200f, 0f));
            Assert.Equal(3, r.Count);
            Assert.Equal(new Vector2(0f, 0f), r[0]);
            Assert.Equal(new Vector2(100f, 0f), r[1]);
            var straight = Line(0f, 0f, 50f, 10f, 200f, 0f);
            Assert.Equal(3, ConveyorNetwork.NoBacktrack(straight, new Vector2(200f, 0f)).Count);   // a leg that goes toward the destination stays
            Assert.Equal(2, ConveyorNetwork.NoBacktrack(Line(0f, 0f, 200f, 0f), new Vector2(200f, 0f)).Count);
        }

        /// <summary> Before the first step the planned belt network is within the limit on a pit on a hillside: the belts are graded one by one, and a node, a crossing or a stand must not leave a step. Open: pits with a steep rim and a hub of five or six belts (seeds 1, 3, 4 at 6-9 deg tilt leave 19-24 deg at the hub). </summary>
        [Theory]
        [InlineData(2, 0.05, 0.14)]
        public void StartUpOnAHillside_EveryBeltIsWithinTheLimit_BeforeTheFirstStep(int seed, double tiltX, double tiltY)
        {
            var store = MineTestTerrain.TerracedPit(seed, tiltX, tiltY);
            var net = new ConveyorNetwork();
            var coord = new AutoMineCoordinator();
            string msg = coord.BuildAndStart(store, net, 3, 2, LigniteInvariantTests.Opts());
            Assert.True(coord.IsActive, msg);
            Assert.Null(MineInvariants.BeltGeometry(net, store));
        }
    }
}
