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

        // the box with thin walls, and a turned cube over all of it but one long edge. One triangle less: 1 of the wall of the hollow space, 2 of the cube, 3 of the outside of the box
        static DMesh3 EdgeScene(double t, int open, out double expected, out double free, double turn = 45, double reach = 0.65, bool toTheFace = false)
        {
            Vector3d wall = new Vector3d(t, t, t), side = Side / 2 * Vector3d.One;
            // (toTheFace: without a wall on the left)
            DMesh3 space = Box(-Half + (toTheFace ? new Vector3d(0, t, t) : wall), Half - wall), cube = Box(-side, side);
            MeshTransforms.Rotate(cube, Vector3d.Zero, new Quaterniond(Vector3d.AxisZ, turn));
            Vector3d outwards = new Quaterniond(Vector3d.AxisZ, turn) * Vector3d.AxisX;
            MeshTransforms.Translate(cube, (reach / Math.Sqrt(2) - Side / 2) * outwards + 0.013 * Vector3d.AxisZ);
            var solid = new ExactMeshBoolean(Box(-Half, Half), cube, ExactMeshBoolean.Operations.Union);
            var rest = new ExactMeshBoolean(space, cube, ExactMeshBoolean.Operations.Difference);
            Assert.True(solid.Compute() && rest.Compute());
            free = Invariance.Volume(rest.Result);
            expected = Invariance.Volume(solid.Result) - free;

            space.ReverseOrientation();
            if (open == 1)
                space.RemoveTriangle(3);
            if (open == 2)
                cube.RemoveTriangle(5);
            DMesh3 m = Box(-Half, Half);
            if (open == 3)
                m.RemoveTriangle(3);
            MeshEditor.Append(m, space);
            MeshEditor.Append(m, cube);
            return m;
        }

        static void AssertOnlyTheEdgeIsHollow(DMesh3 scene, double expected, double free, Similarity s)
        {
            var r = new MeshRobustRepair(Invariance.Transformed(scene, s));
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            DMesh3 back = Invariance.MappedBack(r.Mesh, s);
            Assert.True(Math.Abs(Invariance.Volume(back) - expected) < 0.01 * free, $"volume {Invariance.Volume(back)}, expected {expected}, free {free}");
            var tree = new DMeshAABBTree3(back, true);
            // (the middle of the hollow space, in the cube, and its free edge)
            Assert.Equal(1, tree.WindingNumber(new Vector3d(0.01, 0.02, 0.03)), 6);
            Assert.Equal(0, tree.WindingNumber(new Vector3d(0.465, 0.265, 0.03)), 6);
        }

        [Theory]
        [InlineData(0.0001)]
        [InlineData(0.001)]
        [InlineData(0.01)]
        [InlineData(0.03)]
        public void WhereAllButAnEdgeIsCovered_TheCoveredPart_StaysSolid(double t)
        {
            // (the centres of all triangles of the wall lie in the cube: the wall was put back whole, and cut its space out of the cube)
            for (int open = 0; open < 4; ++open) {
                DMesh3 scene = EdgeScene(t, open, out double expected, out double free);
                AssertOnlyTheEdgeIsHollow(scene, expected, free, Similarity.Identity);
            }
        }

        [Theory]
        [InlineData(0.001, 0)]
        [InlineData(0.001, 1)]
        [InlineData(0.01, 0)]
        public void ASpaceThatReachesTheFaceOfItsBox_IsNotFilledByTheBox(double t, int open)
        {
            // (the wall of the space meets the surface of the box around it as well as that of the cube: only the cube covers a part of the space)
            DMesh3 scene = EdgeScene(t, open, out double expected, out double free, toTheFace: true);
            AssertOnlyTheEdgeIsHollow(scene, expected, free, Similarity.Identity);
        }

        [Fact]
        public void WhereOnlyAFewThousandthsAreFree_TheyStayHollow()
        {
            // (few of the random points lie in the free edge: neither the check of the result nor the search for the bodies around the space may miss it)
            foreach (double t in new[] { 0.0001, 0.01 }) {
                DMesh3 scene = EdgeScene(t, 0, out double expected, out double free, 37, 0.74);
                Assert.InRange(free / (8 * (Half.x - t) * (Half.y - t) * (Half.z - t)), 0.002, 0.006);
                AssertOnlyTheEdgeIsHollow(scene, expected, free, Similarity.Identity);
            }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void WhereAllButAnEdgeIsCovered_TheCoveredPart_StaysSolid_InEveryFrame(string frame)
        {
            DMesh3 scene = EdgeScene(0.001, 0, out double expected, out double free);
            AssertOnlyTheEdgeIsHollow(scene, expected, free, Similarity.ByName(frame));
        }

        // a small body in a larger one, and a third over most of it. Which of them are stored inside out: 1 the larger, 2 the small one, 4 the third
        [Theory]
        [InlineData(1)]
        [InlineData(3)]
        [InlineData(6)]
        public void ABodyInOneStoredTheOtherWayRound_IsNoHollowSpace_WhereTheThirdRunsAsItDoes(int insideOut)
        {
            // (the free part of the small body reads like the wall of a hollow space in the larger one. But the third body runs the same way as the small one, that of a hollow space would not)
            Vector3d a = new Vector3d(1, 1, 1), b = 0.4 * a;
            DMesh3 m = Box(-a, a, (insideOut & 1) != 0);
            MeshEditor.Append(m, Box(-b, b, (insideOut & 2) != 0));
            MeshEditor.Append(m, Box(new Vector3d(-2, -0.9, -0.9), new Vector3d(0.28, 0.9, 0.9), (insideOut & 4) != 0));
            var r = new MeshRobustRepair(m);
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(8 + 1.8 * 1.8, Invariance.Volume(r.Mesh), 6);
        }

        // a small box inside out in a larger one, and a third over all of it below x = to
        [Theory]
        [InlineData(0.28, false, 1)]
        [InlineData(0.28, true, 1)]
        [InlineData(0.05, false, 1)]
        [InlineData(-0.05, false, 0)]       // (less than half: a hollow space with a body in it, as before)
        [InlineData(0.5, false, 0)]         // (all of it: the third body does not cross the wall)
        public void AWallThatAnotherBodyCrossesAndMostlyCovers_IsMarked_ForItReadsBothWays(double to, bool thirdInsideOut, int walls)
        {
            Vector3d a = new Vector3d(1, 1, 1), b = 0.4 * a;
            DMesh3 m = Box(-a, a);
            MeshEditor.Append(m, Box(-b, b, true));
            MeshEditor.Append(m, Box(new Vector3d(-2, -0.9, -0.9), new Vector3d(to, 0.9, 0.9), thirdInsideOut));
            foreach (Similarity s in Similarity.All()) {
                var r = new MeshRobustRepair(Invariance.Transformed(m, s));
                Assert.True(r.Apply(), r.ResultReason);
                Assert.Equal(walls, r.WallsAcrossBodies);
                Assert.Equal(walls > 0, (r.ResultLosses & MeshRobustRepair.Losses.UnclearHollowSpace) != 0);
            }
        }

        [Fact]
        public void ABodyInsideOutThatLiesInTwoTogether_IsNotTurned()
        {
            // (its free part lies in the one, the rest in both or in the other: no body has it whole, as one has a hollow space)
            DMesh3 boxes = Box(new Vector3d(-2, -1, -1), new Vector3d(0.3, 1, 1));
            MeshEditor.Append(boxes, Box(new Vector3d(-0.25, -0.9, -0.9), new Vector3d(2, 0.9, 0.9)));
            DMesh3 file = new DMesh3(boxes), repaired = new DMesh3(boxes);
            MeshEditor.Append(file, Box(new Vector3d(-0.4, -0.4, -0.4), new Vector3d(0.4, 0.4, 0.4), true));
            MeshEditor.Append(repaired, Box(new Vector3d(-0.4, -0.4, -0.4), new Vector3d(0.4, 0.4, 0.4)));
            Assert.All(Volumes(MeshRobustRepair.OrientedByReference(repaired, file)), v => Assert.True(v > 0));
        }

        [Fact]
        public void ABodyInTwoThatAreInsideOut_WithACornerInAnother_IsNoFilledHollowSpace()
        {
            // (in the corner the file reads empty, by the fourth body alone. So few points hit it that only the further ones do)
            Vector3d one = new Vector3d(1, 1, 1);
            DMesh3 m = Box(-one, one, true);
            MeshEditor.Append(m, Box(-0.9 * one, 1.1 * one, true));
            MeshEditor.Append(m, Box(-0.3 * one, 0.3 * one));
            MeshEditor.Append(m, Box(0.22 * one, 2 * one));
            var r = new MeshRobustRepair(m);
            Assert.True(r.Apply(), r.ResultReason);
            var union = new ExactMeshBoolean(Box(-one, one), Box(-0.9 * one, 1.1 * one), ExactMeshBoolean.Operations.Union);
            Assert.True(union.Compute());
            var all = new ExactMeshBoolean(union.Result, Box(0.22 * one, 2 * one), ExactMeshBoolean.Operations.Union);
            Assert.True(all.Compute());
            Assert.Equal(Invariance.Volume(all.Result), Invariance.Volume(r.Mesh), 6);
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

        [Fact]
        public void ABodyInsideOut_InTwoOthers_IsNotTurned_ForTheLittleThatLooksOutOfOneOfThem()
        {
            // a ball that is inside out in the file, in a box in a box. A fortieth of it looks out of the inner box: there, its outside runs like the wall of a hollow space
            DMesh3 boxes = Box(new Vector3d(-1, -1, -1), new Vector3d(1, 1, 1));
            MeshEditor.Append(boxes, Box(new Vector3d(-0.5, -0.5, -0.5), new Vector3d(0.5, 0.5, 0.5)));
            DMesh3 ball = new Sphere3Generator_NormalizedCube { Radius = 0.2, EdgeVertices = 8 }.Generate().MakeDMesh();
            MeshTransforms.Translate(ball, 0.01, 0.02, 0.31);
            if (Invariance.Volume(ball) < 0)
                ball.ReverseOrientation();
            DMesh3 repaired = new DMesh3(boxes), file = new DMesh3(boxes);
            MeshEditor.Append(repaired, ball);
            ball.ReverseOrientation();
            MeshEditor.Append(file, ball);
            Assert.All(Volumes(MeshRobustRepair.OrientedByReference(repaired, file)), v => Assert.True(v > 0));
        }
    }
}
