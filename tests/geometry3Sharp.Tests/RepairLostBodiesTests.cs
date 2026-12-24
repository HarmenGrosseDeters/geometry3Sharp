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
            MeshEditor.Append(m, Hollow(c, 1.6, 0.1));
            MeshEditor.Append(m, Hollow(c, 0.7, 0.08));
            var r = Repair(m);
            Assert.True(r.Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh, true));
            AssertHollow(r.Mesh, c, 0.7, 0.08);
            Assert.InRange(Winding(r.Mesh, c + new Vector3d(1.55, 0.02, 0.03)), 0.99, 1.01);
            Assert.InRange(Winding(r.Mesh, c + new Vector3d(1.1, 0.02, 0.03)), -0.01, 0.01);
            Assert.Equal(2, r.BodiesPutBack);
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
    }
}
