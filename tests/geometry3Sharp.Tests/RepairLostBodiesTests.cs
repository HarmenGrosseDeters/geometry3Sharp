using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Closed bodies with walls thinner than a cell of the grid, in the hollow of another part or between other parts (#3513): Solidify loses them or leaves them with holes. They are back
    /// in the result of MeshRobustRepair as the input has them, or the result says that they are missing.
    /// </summary>
    public class RepairLostBodiesTests
    {
        static DMesh3 Box(Vector3d c, Vector3d half, int cells, bool inward = false)
        {
            DMesh3 m = new GridBox3Generator() { Box = new Box3d(c, half), EdgeVertices = cells + 1, NoSharedVertices = false }.Generate().MakeDMesh();
            if ((Invariance.Volume(m) < 0) != inward)
                m.ReverseOrientation();
            return m;
        }
        /// <summary> a box of half size 5 with a hollow of half size 4.2 and a round hole of radius 1.5 in the outer shell only </summary>
        static DMesh3 OpenShell()
        {
            DMesh3 m = Box(Vector3d.Zero, 5 * Vector3d.One, 20);
            foreach (int t in m.TriangleIndices().ToArray()) {
                Vector3d c = m.GetTriCentroid(t);
                if (c.z > 4.99 && c.x * c.x + c.y * c.y < 2.25)
                    m.RemoveTriangle(t);
            }
            MeshEditor.Append(m, Box(Vector3d.Zero, 4.2 * Vector3d.One, 10, true));
            return m;
        }
        static DMesh3 Hollow(Vector3d c, double half, double wall)
        {
            DMesh3 m = Box(c, half * Vector3d.One, 3);
            MeshEditor.Append(m, Box(c, (half - wall) * Vector3d.One, 2, true));
            return m;
        }
        // the grid stage alone, as for an input that the other stages refuse (a cell is about 0.2: a wall well below that is lost or left with holes)
        static MeshRobustRepair Repair(DMesh3 m)
        {
            return new MeshRobustRepair(new DMesh3(m)) { RepairF = (x) => new DMesh3(), ExactResolve = false, SolidifyResolution = 48 };
        }
        static double Winding(DMesh3 m, Vector3d p) { return new DMeshAABBTree3(m, true).WindingNumber(p); }
        // a point in each of the six walls and the hollow
        static void AssertHollow(DMesh3 m, Vector3d c, double half, double wall)
        {
            var tree = new DMeshAABBTree3(m, true);
            for (int k = 0; k < 6; ++k) {
                Vector3d p = c + new Vector3d(0.013, 0.017, 0.011) * half;
                p[k / 2] = c[k / 2] + (k % 2 == 0 ? 1 : -1) * (half - 0.5 * wall);
                Assert.InRange(tree.WindingNumber(p), 0.99, 1.01);
            }
            Assert.InRange(tree.WindingNumber(c + 0.01 * Vector3d.One), -0.01, 0.01);
        }

        [Theory]
        [InlineData(0.01)]
        [InlineData(0.02)]
        [InlineData(0.05)]
        public void ABodyWithThinWallsInAHollow_IsBack(double wall)
        {
            DMesh3 m = OpenShell();
            var c = new Vector3d(1.1, 0.7, 0.4);
            MeshEditor.Append(m, Hollow(c, 0.8, wall));
            var r = Repair(m);
            Assert.True(r.Apply());
            Assert.True(r.UsedSolidify);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh, true));
            AssertHollow(r.Mesh, c, 0.8, wall);
            Assert.InRange(Winding(r.Mesh, new Vector3d(3, 3, -3)), -0.01, 0.01);
            Assert.InRange(Winding(r.Mesh, new Vector3d(4.6, 0.1, 0.2)), 0.99, 1.01);
            Assert.Equal(1, r.BodiesPutBack);
            Assert.Equal(0, r.BodiesLost);
            Assert.Equal(MeshRobustRepair.Losses.None, r.ResultLosses & MeshRobustRepair.Losses.Body);
            // what the grid had left of the body is gone: nothing else is near it
            var comps = new MeshConnectedComponents(r.Mesh);
            comps.FindConnectedT();
            Assert.Equal(4, comps.Count);
        }

        /// <summary> without the step the same scenes are clean, and wrong: the test above is about it </summary>
        [Fact]
        public void WithoutTheStep_TheBodyIsNotWhole()
        {
            DMesh3 m = OpenShell();
            MeshEditor.Append(m, Hollow(new Vector3d(1.1, 0.7, 0.4), 0.8, 0.05));
            var r = Repair(m);
            r.NoBodiesPutBack = true;
            Assert.True(r.Apply());
            Assert.InRange(Winding(r.Mesh, new Vector3d(1.1 + 0.775, 0.71, 0.41)), -0.01, 0.01);
            Assert.Equal(0, r.BodiesPutBack + r.BodiesLost);
        }

        /// <summary> a clean thin plate that runs into the wall of the shell crosses the result: it is counted as missing, and the other bodies do not wait for it </summary>
        [Fact]
        public void ABodyThatCrossesTheResult_IsCountedAsLost_TheOthersAreBack()
        {
            DMesh3 m = OpenShell();
            MeshEditor.Append(m, Hollow(new Vector3d(-2, -2, -2), 0.7, 0.05));
            MeshEditor.Append(m, Box(new Vector3d(3.8, 1.03, 1.07), new Vector3d(0.5, 0.4, 0.002), 2));
            MeshEditor.Append(m, Hollow(new Vector3d(-2, 2, 1.5), 0.6, 0.05));
            var r = Repair(m);
            Assert.True(r.Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh, true));
            AssertHollow(r.Mesh, new Vector3d(-2, -2, -2), 0.7, 0.05);
            AssertHollow(r.Mesh, new Vector3d(-2, 2, 1.5), 0.6, 0.05);
            Assert.Equal(2, r.BodiesPutBack);
            Assert.Equal(1, r.BodiesLost);
            Assert.Equal(MeshRobustRepair.Losses.Body, r.ResultLosses & MeshRobustRepair.Losses.Body);
        }

        /// <summary> a thin body that crosses itself is counted as missing, the other one is back </summary>
        [Fact]
        public void ABodyThatCrossesItself_IsCountedAsLost_TheOtherIsBack()
        {
            DMesh3 m = OpenShell();
            MeshEditor.Append(m, Hollow(new Vector3d(-2, -2, -2), 0.7, 0.05));
            MeshEditor.Append(m, SelfCrossing(new Vector3d(2, 2, 2)));
            var r = Repair(m);
            Assert.True(r.Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh, true));
            AssertHollow(r.Mesh, new Vector3d(-2, -2, -2), 0.7, 0.05);
            Assert.Equal(1, r.BodiesPutBack);
            Assert.Equal(1, r.BodiesLost);
            Assert.Equal(MeshRobustRepair.Losses.Body, r.ResultLosses & MeshRobustRepair.Losses.Body);
        }
        /// <summary> one closed shell: a thin plate with a spike of its top pushed out through its bottom </summary>
        static DMesh3 SelfCrossing(Vector3d c)
        {
            DMesh3 m = Box(c, new Vector3d(0.8, 0.8, 0.03), 4);
            int v = m.VertexIndices().Where(i => m.GetVertex(i).z > c.z).OrderBy(i => m.GetVertex(i).DistanceSquared(c)).First();
            m.SetVertex(v, m.GetVertex(v) - new Vector3d(0, 0, 0.12));
            return m;
        }

        /// <summary> a body in the hollow of a thin body, thin too: both back, each with its own hollow </summary>
        [Fact]
        public void ABodyInTheHollowOfAThinBody_IsBackToo()
        {
            DMesh3 m = OpenShell();
            var c = new Vector3d(-1.3, 0.9, -0.6);
            MeshEditor.Append(m, Hollow(c, 1.6, 0.03));
            MeshEditor.Append(m, Hollow(c, 0.7, 0.08));
            var r = Repair(m);
            Assert.True(r.Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh, true));
            AssertHollow(r.Mesh, c, 0.7, 0.08);
            Assert.InRange(Winding(r.Mesh, c + new Vector3d(1.585, 0.02, 0.03)), 0.99, 1.01);
            Assert.InRange(Winding(r.Mesh, c + new Vector3d(1.1, 0.02, 0.03)), -0.01, 0.01);
            Assert.Equal(2, r.BodiesPutBack);
        }

        /// <summary>
        /// the review of PR 3677: a box with thin walls on five sides and a sound cube in it, closer than a cell to its thick wall. The grid joins the two, and the cube must not go with
        /// what is left of the box
        /// </summary>
        [Theory]
        [InlineData(0.3, 0.02)]
        [InlineData(0.3, 0.05)]
        [InlineData(0.3, 0.1)]
        [InlineData(0.3, 0.2)]
        [InlineData(0.3, 0.4)]
        [InlineData(0.5, 0.02)]
        [InlineData(0.5, 0.05)]
        [InlineData(0.5, 0.1)]
        public void ASoundCubeBesideADamagedBody_Stays(double half, double gap)
        {
            DMesh3 m = Box(Vector3d.Zero, 5 * Vector3d.One, 10);
            MeshEditor.Append(m, Box(new Vector3d(-0.175, 0, 0), new Vector3d(4.775, 4.95, 4.95), 10, true));
            var c = new Vector3d(4.6 - gap - half, 0.3, 0.2);
            MeshEditor.Append(m, Box(c, half * Vector3d.One, 3));
            var r = Repair(m);
            Assert.True(r.Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh, true));
            var tree = new DMeshAABBTree3(r.Mesh, true);
            Assert.InRange(tree.WindingNumber(c + 0.01 * Vector3d.One), 0.99, 1.01);
            Assert.InRange(tree.WindingNumber(new Vector3d(4.8, 0.3, 0.2)), 0.99, 1.01);
            Assert.InRange(tree.WindingNumber(new Vector3d(-4.975, 0.3, 0.2)), 0.99, 1.01);
            Assert.InRange(tree.WindingNumber(new Vector3d(-2, 0.3, 0.2)), -0.01, 0.01);
            Assert.Equal(1, r.BodiesPutBack);
            Assert.Equal(0, r.BodiesLost);
        }

        /// <summary> the same with an open part in the place of the cube: a cube without one triangle. The box cannot go back without it, so the cube stays, and the result says what it lacks </summary>
        [Theory]
        [InlineData(0.05)]
        [InlineData(0.1)]
        public void AnOpenPartBesideADamagedBody_IsNotLostWithIt(double gap)
        {
            DMesh3 m = Box(Vector3d.Zero, 5 * Vector3d.One, 10);
            MeshEditor.Append(m, Box(new Vector3d(-0.175, 0, 0), new Vector3d(4.775, 4.95, 4.95), 10, true));
            var c = new Vector3d(4.3 - gap, 0.3, 0.2);
            DMesh3 open = Box(c, 0.3 * Vector3d.One, 4);
            open.RemoveTriangle(open.TriangleIndices().First(t => open.GetTriCentroid(t).x < c.x - 0.29));
            MeshEditor.Append(m, open);
            var r = Repair(m);
            r.MaxLostSurfaceShare = 1;      // (the box is lost)
            Assert.True(r.Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh, true));
            Assert.InRange(Winding(r.Mesh, c + 0.01 * Vector3d.One), 0.99, 1.01);
        }

        /// <summary> a hollow body that the input stores twice is there once, with its hollow </summary>
        [Fact]
        public void ABodyStoredTwice_IsBackOnce_WithItsHollow()
        {
            DMesh3 m = OpenShell();
            var c = new Vector3d(1.1, 0.7, 0.4);
            MeshEditor.Append(m, Hollow(c, 0.8, 0.03));
            MeshEditor.Append(m, Hollow(c, 0.8, 0.03));
            var r = Repair(m);
            Assert.True(r.Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh, true));
            AssertHollow(r.Mesh, c, 0.8, 0.03);
            Assert.Equal(1, r.BodiesPutBack);
            Assert.Equal(0, r.BodiesLost);
        }

        /// <summary> many thin hollow boxes at once: all go back </summary>
        [Fact]
        public void ManyThinBodies_AreBack()
        {
            DMesh3 m = OpenShell(), lost = OpenShellSolid();
            for (int i = 0; i < 125; ++i)
                MeshEditor.Append(m, Hollow(new Vector3d(-3 + 1.5 * (i % 5), -3 + 1.5 * (i / 5 % 5), -3 + 1.5 * (i / 25)), 0.6, 0.02));
            DMesh3 with = MeshRobustRepairLostBodies.PutBack(m, lost, () => false, out int back, out int missing);
            Assert.Equal((125, 0), (back, missing));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(with, true));
            AssertHollow(with, new Vector3d(-3, 0, 3), 0.6, 0.02);
        }

        /// <summary> the result has joined the remains of a body to a piece of a much larger open surface: the piece is little of that surface, but much of what would go. It stays, and the body is marked </summary>
        [Fact]
        public void APieceOfALargeOpenPart_IsNotLostWithABody()
        {
            DMesh3 m = Hollow(Vector3d.Zero, 0.6, 0.02);
            DMesh3 sheet = Box(new Vector3d(0, 0, -12), 10 * Vector3d.One, 10);
            foreach (int t in sheet.TriangleIndices().ToArray())
                if (sheet.GetTriCentroid(t).z < -2.01)
                    sheet.RemoveTriangle(t);
            // (its solid side towards the body: seen from the other side, the winding number does not say that the body is solid)
            sheet.ReverseOrientation();
            MeshEditor.Append(m, sheet);
            DMesh3 column = Box(new Vector3d(0, 0, -1.3), new Vector3d(0.6, 0.6, 0.72), 6);
            DMesh3 with = MeshRobustRepairLostBodies.PutBack(m, column, () => false, out int back, out int missing);
            Assert.Equal((0, 1), (back, missing));
            Assert.Null(with);
        }

        /// <summary> a small box inside the solid of a lost block: the block goes back, and the box is there with it, not a second time and not as missing </summary>
        [Fact]
        public void ABodyInTheSolidOfAnother_IsNotSolidTwice()
        {
            DMesh3 sound = Box(new Vector3d(9, 0, 0), Vector3d.One, 2), m = new DMesh3(sound);
            MeshEditor.Append(m, Box(Vector3d.Zero, 2 * Vector3d.One, 4));
            var c = new Vector3d(0.7, 0.1, 0.2);
            MeshEditor.Append(m, Box(c, 0.5 * Vector3d.One, 2));
            DMesh3 with = MeshRobustRepairLostBodies.PutBack(m, sound, () => false, out int back, out int missing);
            Assert.Equal((1, 0), (back, missing));
            Assert.InRange(Winding(with, c + 0.01 * Vector3d.One), 0.99, 1.01);
            Assert.Equal(sound.TriangleCount + 4 * 4 * 12, with.TriangleCount);
        }

        /// <summary> a body in the space of an inward shell with nothing around it: the input has no solid there (winding number 0), so nothing is lost </summary>
        [Fact]
        public void WhatIsNotSolidInTheInput_IsNoLostBody()
        {
            DMesh3 sound = Box(new Vector3d(9, 0, 0), Vector3d.One, 2), m = new DMesh3(sound);
            MeshEditor.Append(m, Box(Vector3d.Zero, 2 * Vector3d.One, 4, true));
            MeshEditor.Append(m, Box(new Vector3d(0.3, 0.1, 0.2), 0.5 * Vector3d.One, 2));
            DMesh3 with = MeshRobustRepairLostBodies.PutBack(m, sound, () => false, out int back, out int missing);
            Assert.Equal((0, 0), (back, missing));
            Assert.Null(with);
        }

        /// <summary>
        /// 16 lost bodies, six of them crossed by a sound cube of the result (cubes) or by another lost body: those that fit are all back, whatever the others do. (Without a look at each crossing
        /// first, the few tries with the whole mesh would leave out many that fit)
        /// </summary>
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void BodiesThatCross_DoNotKeepTheOthersOut(bool cubes)
        {
            DMesh3 sound = Box(new Vector3d(30, 0, 0), Vector3d.One, 2), m = new DMesh3();
            for (int i = 0; i < 16; ++i) {
                var c = new Vector3d(3 * (i % 4), 3 * (i / 4), 0);
                MeshEditor.Append(m, Hollow(c, 0.6, 0.02));
                if (i % 3 == 1 || i == 15)
                    MeshEditor.Append(cubes ? sound : m, cubes ? Box(c + new Vector3d(0.61, 0.07, 0.03), 0.1 * Vector3d.One, 1) : Hollow(c + new Vector3d(0.77, 0.73, 0.71), 0.6, 0.02));
            }
            MeshEditor.Append(m, sound);
            DMesh3 with = MeshRobustRepairLostBodies.PutBack(m, sound, () => false, out int back, out int missing);
            Assert.Equal(cubes ? (10, 6) : (16, 6), (back, missing));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(with, true));
        }

        /// <summary> four lost bodies, one with a face in the plane of a face of a sound cube: whether the mesh stays clean with it is seen only in the whole mesh, and the other three are back </summary>
        [Fact]
        public void ABodyThatTouchesAnother_DoesNotKeepTheOthersOut()
        {
            DMesh3 sound = Box(new Vector3d(30, 0, 0), Vector3d.One, 2), m = new DMesh3();
            for (int i = 0; i < 4; ++i)
                MeshEditor.Append(m, Hollow(new Vector3d(3 * i, 0, 0), 0.5, 0.0625));
            MeshEditor.Append(sound, Box(new Vector3d(3.75, 0.0625, 0.03125), 0.25 * Vector3d.One, 1));
            MeshEditor.Append(m, sound);
            DMesh3 with = MeshRobustRepairLostBodies.PutBack(m, sound, () => false, out int back, out int missing);
            Assert.Equal((3, 1), (back, missing));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(with, true));
        }

        /// <summary> two groups of parts far apart, repaired one by one: what went back in each is counted </summary>
        [Fact]
        public void BodiesThatAreBackInAClusterOfItsOwn_AreCounted()
        {
            DMesh3 m = OpenShell();
            var c = new Vector3d(1.1, 0.7, 0.4);
            MeshEditor.Append(m, Hollow(c, 0.8, 0.02));
            var far = new DMesh3(m);
            MeshTransforms.Scale(far, 0.05);
            MeshTransforms.Translate(far, new Vector3d(400, 0, 0));
            MeshEditor.Append(m, far);
            var r = Repair(m);
            for (int run = 0; run < 2; ++run) {
                r.Mesh = new DMesh3(m);
                Assert.True(r.Apply(), r.ResultReason);
                Assert.Equal(2, r.ClusterCount);
                Assert.Equal((2, 0), (r.BodiesPutBack, r.BodiesLost));
                AssertHollow(r.Mesh, c, 0.8, 0.02);
                AssertHollow(r.Mesh, 0.05 * c + new Vector3d(400, 0, 0), 0.04, 0.001);
            }
        }

        /// <summary> a lost body around a sound solid one, which fills most of its hollow: the points in that one are none of its own, and do not say that it is there </summary>
        [Fact]
        public void AThinBodyAroundASolidOne_IsBack()
        {
            DMesh3 m = Hollow(Vector3d.Zero, 5, 1);
            MeshEditor.Append(m, Hollow(Vector3d.Zero, 2, 0.02));
            MeshEditor.Append(m, Box(Vector3d.Zero, 1.7 * Vector3d.One, 6));
            var r = Repair(m);
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal((1, 0), (r.BodiesPutBack, r.BodiesLost));
            Assert.InRange(Winding(r.Mesh, new Vector3d(1.99, 0.1, 0.2)), 0.99, 1.01);
            Assert.InRange(Winding(r.Mesh, new Vector3d(1.85, 0.1, 0.2)), -0.01, 0.01);
            Assert.InRange(Winding(r.Mesh, new Vector3d(0.1, 0.1, 0.2)), 0.99, 1.01);
        }

        /// <summary> more parts than are judged, all larger than the hollow of the lost body: it still goes back with its hollow </summary>
        [Fact]
        public void ABodyAmongManyParts_KeepsItsHollow()
        {
            var sound = new DMesh3();
            DMesh3 box = Box(Vector3d.Zero, 0.3 * Vector3d.One, 1);
            for (int i = 0; i <= MeshRobustRepairLostBodies.MaxBodies; ++i) {
                var part = new DMesh3(box);
                MeshTransforms.Translate(part, new Vector3d(i % 10, i / 10 % 10, i / 100));
                MeshEditor.Append(sound, part);
            }
            var c = new Vector3d(-3, 0, 0);
            var m = new DMesh3(sound);
            MeshEditor.Append(m, Hollow(c, 0.6, 0.4));
            DMesh3 with = MeshRobustRepairLostBodies.PutBack(m, sound, () => false, out int back, out int missing);
            Assert.Equal((1, 0), (back, missing));
            AssertHollow(with, c, 0.6, 0.4);
        }

        /// <summary> nothing is lost: the result is that of the grid, bit for bit </summary>
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ABodyThatTheGridKeeps_IsLeftAsItIs(bool hollow)
        {
            DMesh3 m = OpenShell();
            MeshEditor.Append(m, hollow ? Hollow(new Vector3d(1, 1, 1), 2, 0.7) : Box(new Vector3d(1, 1, 1), Vector3d.One, 3));
            var r = Repair(m);
            var off = Repair(m);
            off.NoBodiesPutBack = true;
            Assert.True(r.Apply() && off.Apply());
            Assert.Equal(0, r.BodiesPutBack + r.BodiesLost);
            AssertSame(off.Mesh, r.Mesh, 1);
        }

        [Fact]
        public void TheSameInstanceAgain_IsTheSame()
        {
            DMesh3 m = OpenShell();
            var c = new Vector3d(1.1, 0.7, 0.4);
            MeshEditor.Append(m, Hollow(c, 0.8, 0.05));
            var r = Repair(m);
            Assert.True(r.Apply());
            var first = new DMesh3(r.Mesh);
            r.Mesh = new DMesh3(OpenShell());
            Assert.True(r.Apply());
            Assert.Equal(0, r.BodiesPutBack);
            r.Mesh = new DMesh3(m);
            Assert.True(r.Apply());
            Assert.Equal(1, r.BodiesPutBack);
            AssertSame(first, r.Mesh, 1);
            // (a clean mesh does not reach the grid: nothing of the last run is left)
            r.RepairF = null;
            r.Mesh = Box(Vector3d.Zero, Vector3d.One, 2);
            Assert.True(r.Apply());
            Assert.False(r.UsedSolidify);
            Assert.Equal(0, r.BodiesPutBack);
        }

        /// <summary> in every frame the body is back; the step itself gives the same mesh at every scale 2^k, bit for bit, for the same result of the grid </summary>
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void InEveryFrame_TheBodyIsBack(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3 m = OpenShell(), lost = OpenShellSolid();
            var c = new Vector3d(1.1, 0.7, 0.4);
            MeshEditor.Append(m, Hollow(c, 0.8, 0.05));
            var moved = Repair(Invariance.Transformed(m, s));
            Assert.True(moved.Apply());
            Assert.Equal(1, moved.BodiesPutBack);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(moved.Mesh, true));
            Assert.InRange(Winding(moved.Mesh, s.Apply(c + new Vector3d(0.775, 0.01, 0.02))), 0.99, 1.01);
            Assert.InRange(Winding(moved.Mesh, s.Apply(c + new Vector3d(0.01, 0.01, 0.02))), -0.01, 0.01);
            DMesh3 put = MeshRobustRepairLostBodies.PutBack(Invariance.Transformed(m, s), Invariance.Transformed(lost, s), () => false, out int back, out int missing);
            Assert.Equal((1, 0), (back, missing));
            if (s == Similarity.Pow2Small || s == Similarity.Pow2Large)
                AssertSame(MeshRobustRepairLostBodies.PutBack(m, lost, () => false, out _, out _), put, s.Scale);
        }
        static DMesh3 OpenShellSolid()
        {
            DMesh3 m = Box(Vector3d.Zero, 5 * Vector3d.One, 2);
            MeshEditor.Append(m, Box(Vector3d.Zero, 4.2 * Vector3d.One, 2, true));
            return m;
        }
        static void AssertSame(DMesh3 a, DMesh3 b, double scale)
        {
            Assert.Equal(a.TriangleCount, b.TriangleCount);
            Assert.True(a.VertexIndices().Select(v => scale * a.GetVertex(v)).SequenceEqual(b.VertexIndices().Select(v => b.GetVertex(v))));
            Assert.True(a.Triangles().SequenceEqual(b.Triangles()));
        }

        [Fact]
        public void PlatesBesideCrossingTubes_AreBack()
        {
            var m = new DMesh3();
            for (int i = 0; i < 8; ++i)
                MeshEditor.Append(m, Box(new Vector3d(25, 5 * i + 0.05, 15), new Vector3d(25, 0.05, 15), 1));
            foreach (double x in new[] { 68.0, 71.0 })
                MeshEditor.Append(m, Tube(24, x, x > 70));
            var r = new MeshRobustRepair(new DMesh3(m)) { CheckSelfIntersections = true };
            Assert.True(r.Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh, true));
            for (int i = 0; i < 8; ++i)
                Assert.InRange(Winding(r.Mesh, new Vector3d(25.3, 5 * i + 0.05, 15.4)), 0.99, 1.01);
        }
        static DMesh3 Tube(int n, double x0, bool cone)
        {
            var m = new DMesh3();
            for (int k = 0; k < 2; ++k)
                for (int i = 0; i < n; ++i) {
                    double t = 2 * Math.PI * i / n, r = k == 0 || !cone ? 4 : 7;
                    m.AppendVertex(new Vector3d(x0 + r * Math.Cos(t), 6 + r * Math.Sin(t), k * 20));
                }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(i, j, n + j);
                m.AppendTriangle(i, n + j, n + i);
            }
            return m;
        }

        [Fact]
        public void ACancelDuringPutBack_ReturnsNull()
        {
            DMesh3 m = OpenShell();
            MeshEditor.Append(m, Hollow(new Vector3d(1.1, 0.7, 0.4), 0.8, 0.05));
            DMesh3 lost = OpenShellSolid();
            int polls = 0;
            DMesh3 whole = MeshRobustRepairLostBodies.PutBack(m, lost, () => { ++polls; return false; }, out int backWhole, out int missingWhole);
            Assert.NotNull(whole);
            Assert.Equal((1, 0), (backWhole, missingWhole));
            Assert.True(polls > 100, "expected fine-grained cancel polling inside PutBack, got " + polls);

            int seen = 0;
            for (int at = 1; at <= polls; at += Math.Max(1, polls / 15)) {
                int n = 0;
                DMesh3 res = MeshRobustRepairLostBodies.PutBack(m, lost, () => ++n >= at, out int back, out int missing);
                if (n >= at) {
                    Assert.Null(res);
                    Assert.Equal((0, 0), (back, missing));
                    ++seen;
                }
            }
            // Also verify cancel late in PutBack (inside put_back/NotCleanReasonCancellable).
            for (int backFromEnd = 0; backFromEnd <= 20; ++backFromEnd) {
                int n = 0, at = Math.Max(1, polls - backFromEnd);
                DMesh3 res = MeshRobustRepairLostBodies.PutBack(m, lost, () => ++n >= at, out int back, out int missing);
                if (n >= at) {
                    Assert.Null(res);
                    Assert.Equal((0, 0), (back, missing));
                    ++seen;
                }
            }
            Assert.True(seen > 10, "expected multiple cancelled PutBack runs, got " + seen);
            using (var cts = new System.Threading.CancellationTokenSource()) {
                cts.Cancel();
                Assert.Null(MeshRobustRepairLostBodies.PutBack(m, lost, () => false, cts.Token, out int back, out int missing));
                Assert.Equal((0, 0), (back, missing));
            }
        }

        [Fact]
        public void SingleYesDuringPutBack_ReturnsNullAndCancelled()
        {
            DMesh3 m = OpenShell();
            MeshEditor.Append(m, Hollow(new Vector3d(1.1, 0.7, 0.4), 0.8, 0.05));
            DMesh3 lost = OpenShellSolid();
            int polls = 0;
            DMesh3 whole = MeshRobustRepairLostBodies.PutBack(m, lost, () => { ++polls; return false; }, default, out int backWhole, out int missingWhole, out bool wholeCancelled);
            Assert.NotNull(whole);
            Assert.False(wholeCancelled);
            Assert.Equal((1, 0), (backWhole, missingWhole));
            Assert.True(polls > 100);

            int seen = 0;
            for (int at = 1; at <= polls; at += Math.Max(1, polls / 15)) {
                int n = 0;
                DMesh3 res = MeshRobustRepairLostBodies.PutBack(m, lost, () => ++n == at, default, out int back, out int missing, out bool cancelled);
                if (n >= at) {
                    Assert.Null(res);
                    Assert.Equal((0, 0), (back, missing));
                    Assert.True(cancelled, $"single-yes at poll {at} of {polls}: cancelled=false");
                    ++seen;
                }
            }
            for (int backFromEnd = 0; backFromEnd <= 20; ++backFromEnd) {
                int n = 0, at = Math.Max(1, polls - backFromEnd);
                DMesh3 res = MeshRobustRepairLostBodies.PutBack(m, lost, () => ++n == at, default, out int back, out int missing, out bool cancelled);
                if (n >= at) {
                    Assert.Null(res);
                    Assert.Equal((0, 0), (back, missing));
                    Assert.True(cancelled, $"single-yes at late poll {at} of {polls}: cancelled=false");
                    ++seen;
                }
            }
            Assert.True(seen > 10, "expected multiple cancelled single-yes PutBack runs, got " + seen);
        }
    }
}

