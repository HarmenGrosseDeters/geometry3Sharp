using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #4050: a bar whose cut face has many corners on straight sides and is filled with one fan. A triangle of the fan runs diagonally over the
    // face, so its box meets the walls up to its far end, in every frame: every search for crossing pairs was quadratic. (Only members that
    // exist without the fix: this file also compiles against the base branch's library.)
    public class StraightRimFanTests
    {
        // a bar 0.05 wide, 10 long and 2 high with k parts per long side, turned about z; the top one fan around a point near one end, the bottom strips
        internal static DMesh3 Bar(int k, double degrees)
        {
            var m = new DMesh3();
            var q = new Quaterniond(Vector3d.AxisZ, degrees);
            int n = 2 * k + 2;
            for (int level = 1; level >= -1; level -= 2)
                for (int i = 0; i < n; ++i) {
                    Vector3d p = q * (i <= k ? new Vector3d(0, 10.0 * i / k, 0) : new Vector3d(0.05, 10.0 * (n - 1 - i) / k, 0));
                    m.AppendVertex(new Vector3d(p.x, p.y, level));
                }
            Vector3d c = q * new Vector3d(0.025, 0.005, 0);
            int hub = m.AppendVertex(new Vector3d(c.x, c.y, 1));
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(i, j, n + j);
                m.AppendTriangle(i, n + j, n + i);
                m.AppendTriangle(hub, j, i);
            }
            for (int i = 0; i < k; ++i) {
                m.AppendTriangle(n + i, n + i + 1, 2 * n - 2 - i);
                m.AppendTriangle(n + i, 2 * n - 2 - i, 2 * n - 1 - i);
            }
            return m;
        }

        static void GrowsWithTheSize(Func<int, long> work, double perTriangle)
        {
            long w1 = work(500), w2 = work(1000), w4 = work(2000);
            Assert.True(w4 < 2.8 * w2 && w2 < 2.8 * w1 && w4 < perTriangle * 16000, $"{w1} -> {w2} -> {w4}");
        }

        [Theory]
        [InlineData(0)]
        [InlineData(30)]
        [InlineData(45)]
        public void TheCheckOfAMesh_GrowsWithTheSizeNotItsSquare(double degrees)
        {
            Assert.Equal("", MeshRobustRepair.NotCleanReason(Bar(500, degrees)));
            GrowsWithTheSize(k => {
                DMesh3 m = Bar(k, degrees);
                Assert.True(m.IsClosed());
                Assert.False(MeshRepairMetrics.HasSelfIntersections(m));
                return MeshRepairMetrics.LastJoinWork;
            }, 60);
        }

        static ExactMeshArrangement Arrange(DMesh3 m, bool linear)
        {
            // (the box: it cuts the edge of the face, away from the hub)
            var box = new TrivialBox3Generator { Box = new Box3d(m.GetVertex(3), new Vector3d(0.02, 0.02, 0.5)), NoSharedVertices = false };
            box.Generate();
            var arr = new ExactMeshArrangement(new List<DMesh3> { m, box.MakeDMesh() }) {
                SelfIntersections = true, SelfJoin = true, RegionClipping = true, LinearCoplanarPairs = linear };
            arr.Compute();
            Assert.Equal(linear, arr.UsedLinearCoplanarPairs);
            return arr;
        }

        [Theory]
        [InlineData(0)]
        [InlineData(30)]
        public void TheSelfJoinOfABoolean_GrowsWithTheSizeNotItsSquare(double degrees)
        {
            GrowsWithTheSize(k => Arrange(Bar(k, degrees), false).SelfJoinBoxPairs, 60);
        }

        [Theory]
        [InlineData(0)]
        [InlineData(30)]
        public void TheFaceAsAWholeInABoolean_GrowsWithTheSizeNotItsSquare(double degrees)
        {
            GrowsWithTheSize(k => Arrange(Bar(k, degrees), true).ProxyNeededHits, 60);
        }

        [Theory]
        [InlineData(0, false)]
        [InlineData(30, false)]
        [InlineData(0, true)]
        [InlineData(30, true)]
        public void TheSearchOfTheRoundingRepair_GrowsWithTheSizeNotItsSquare(double degrees, bool exactGiven)
        {
            GrowsWithTheSize(k => {
                // (with ExactVertexF the search in which only triangles that are not exact ask, here all; without it the one of MeshRepairMetrics)
                var r = new MeshRoundingRepair(Bar(k, degrees)) { MaxPasses = 0, RemoveTinyComponents = false, SharedPositionsTouch = exactGiven };
                if (exactGiven) r.ExactVertexF = v => false;
                MeshRoundingRepair.NoLocalFirstSearchOnThisThread = true;
                try {
                    Assert.True(r.Apply());
                } finally {
                    MeshRoundingRepair.NoLocalFirstSearchOnThisThread = false;
                }
                Assert.Equal(0, r.InitialIntersections);
                Assert.Equal(1, r.LastFullSearchHubs);
                return exactGiven ? r.AxisApartPairs : gs.MeshRepairMetrics.LastJoinWork;
            }, 60);
        }
    }
}
