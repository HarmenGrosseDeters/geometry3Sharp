using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> a thin-walled hollow body that crosses a larger body: MeshRobustRepair filled the rest of its hollow space and said nothing (#4576) </summary>
    public class MeshRobustRepairCoveredHollowTests
    {
        static DMesh3 Box(Vector3d min, Vector3d max, bool inward = false)
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(min, max)), NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0 != inward)
                m.ReverseOrientation();
            return m;
        }

        static readonly Vector3d Half = new Vector3d(0.5, 0.3, 0.2);
        const double Side = 3.3;

        // a box with walls of thickness t, and a cube over all of it below y = top. open: one triangle of the cube is missing
        static DMesh3 Scene(double t, double top, bool open = false)
        {
            var wall = new Vector3d(t, t, t);
            var centre = new Vector3d(0.37, top - Side / 2, 0.21);
            DMesh3 m = Box(-Half, Half), cube = Box(centre - Side / 2 * Vector3d.One, centre + Side / 2 * Vector3d.One);
            MeshEditor.Append(m, Box(-Half + wall, Half - wall, true));
            if (open)
                cube.RemoveTriangle(0);
            MeshEditor.Append(m, cube);
            return m;
        }

        static double Volume(double t, double top)
        {
            double walls = 4 * Half.x * Half.z * (Half.y - top) - 4 * (Half.x - t) * (Half.z - t) * (Half.y - t - top);
            return Side * Side * Side + walls;
        }

        // the volume of the result is within 1 % of the walls of the expected one
        static void AssertHollow(MeshRobustRepair r, double t, double top, Similarity s)
        {
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(MeshRobustRepair.ResultPaths.ExactResolve, r.ResultPath);
            Assert.False(r.HollowSpacesPutBack);    // (never filled: the wall is turned right at once)
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            DMesh3 back = Invariance.MappedBack(r.Mesh, s);
            double expected = Volume(t, top);
            Assert.True(Math.Abs(Invariance.Volume(back) - expected) < 0.01 * (expected - Side * Side * Side), $"volume {Invariance.Volume(back)}, expected {expected}");
            var free = new Vector3d(-0.3, (top + Half.y) / 2, 0);
            Assert.Equal(0, new DMeshAABBTree3(back, true).WindingNumber(free), 6);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ItsFreePart_StaysHollow_InEveryFrame(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            // (half of the wall of the hollow space lies in the cube, and most of it)
            foreach (double top in new[] { 0, 0.15 })
                AssertHollow(new MeshRobustRepair(Invariance.Transformed(Scene(0.001, top), s)), 0.001, top, s);
        }

        [Theory]
        [InlineData(0.003, 0)]
        [InlineData(0.0001, 0)]
        [InlineData(0.0001, 0.15)]
        [InlineData(0.001, 0.25)]
        public void ItsFreePart_StaysHollow_WhateverTheWall_AlsoBesideAHole(double t, double top)
        {
            foreach (bool open in new[] { false, true })
                AssertHollow(new MeshRobustRepair(Scene(t, top, open)), t, top, Similarity.Identity);
        }

        [Fact]
        public void ScalesOfPowersOfTwo_AndASecondRun_GiveTheSameResult()
        {
            var r = new MeshRobustRepair(Scene(0.001, 0.15));
            Assert.True(r.Apply());
            var first = new DMesh3(r.Mesh);
            r.Mesh = Scene(0.001, 0.15);
            Assert.True(r.Apply());
            Assert.Equal("", Invariance.Difference(first, r.Mesh));
            foreach (Similarity s in new[] { Similarity.Pow2Small, Similarity.Pow2Large }) {
                var scaled = new MeshRobustRepair(Invariance.Transformed(Scene(0.001, 0.15), s));
                Assert.True(scaled.Apply());
                Assert.Equal("", Invariance.Difference(first, Invariance.MappedBack(scaled.Mesh, s)));
            }
        }

        [Theory]
        [InlineData(0.001, 0)]
        [InlineData(0.0001, 0.15)]
        [InlineData(0.003, 0.15)]
        public void TheCheckOfTheResult_SeesTheFilledSpace(double t, double top)
        {
            // (the outer side of a wall this thin is no second side of the wall of the hollow space)
            DMesh3 scene = Scene(t, top);
            var union = new ExactMeshBoolean(Box(-Half, Half), Scene(t, top), ExactMeshBoolean.Operations.Union);
            Assert.True(union.Compute(), union.Error);
            Assert.Equal(1, MeshRobustRepairHollows.Count(scene, scene, union.Result).Filled);
            DMesh3 right = ExactMeshBoolean.Resolve(scene);
            Assert.Equal(0, MeshRobustRepairHollows.Count(scene, scene, right).Filled);
        }

        static double[] Volumes(DMesh3 m)
        {
            var parts = new MeshConnectedComponents(m);
            parts.FindConnectedT();
            var volumes = new double[parts.Count];
            for (int i = 0; i < parts.Count; ++i)
                volumes[i] = MeshMeasurements.VolumeArea(m, parts[i].Indices, m.GetVertex).x;
            Array.Sort(volumes);
            return volumes;
        }

        static double Length(DMesh3 m, int edge) => m.GetVertex(m.GetEdgeV(edge).a).Distance(m.GetVertex(m.GetEdgeV(edge).b));

        [Fact]
        public void ABodyThatIsMostlyCovered_AndHasAThinRim_IsNotTurned()
        {
            // a block in a cube, with a thin plate on top of it that lies on the cube, under a cover that is as thin. The samples inside the large triangles below the plate are above the cover: they say
            // hollow. The small triangles on top of the plate are solid on both sides
            var union = new ExactMeshBoolean(Box(new Vector3d(-0.3, -0.3, -2.5), new Vector3d(0.3, 0.3, 0)), Box(new Vector3d(-1.4, -1.4, -0.002), new Vector3d(1.4, 1.4, 0.002)), ExactMeshBoolean.Operations.Union);
            Assert.True(union.Compute(), union.Error);
            DMesh3 body = union.Result;
            for (int t = 0; t < body.MaxTriangleID; ++t)
                while (body.GetTriArea(t) > 0.1 && body.GetTriCentroid(t).z > 0.0019) {
                    Index3i edges = body.GetTriEdges(t);
                    int longest = edges.a;
                    foreach (int e in edges.array)
                        if (Length(body, e) > Length(body, longest))
                            longest = e;
                    Assert.Equal(MeshResult.Ok, body.SplitEdge(longest, out _));
                }
            DMesh3 m = Box(new Vector3d(-1.5, -1.5, -3), new Vector3d(1.5, 1.5, 0));
            MeshEditor.Append(m, Box(new Vector3d(-1.45, -1.45, 0.001), new Vector3d(1.45, 1.45, 0.006)));
            MeshEditor.Append(m, body);
            Assert.All(Volumes(MeshRobustRepair.OrientedByReference(m, m)), v => Assert.True(v > 0));
        }
    }
}
