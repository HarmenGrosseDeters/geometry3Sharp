using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// A closed body in the hollow of a shell that has a hole in it (#3513). The outer shell is open, so the wall of the hollow is the only closed shell around the body: it must not be
    /// taken for an inside-out body whose hollow the body is.
    /// </summary>
    public class BodyInOpenHollowTests
    {
        static DMesh3 Box(Vector3d c, double half, int cells, bool inward = false)
        {
            DMesh3 m = new GridBox3Generator() { Box = new Box3d(c, half * Vector3d.One), EdgeVertices = cells + 1, NoSharedVertices = false }.Generate().MakeDMesh();
            if ((Invariance.Volume(m) < 0) != inward)
                m.ReverseOrientation();
            return m;
        }
        /// <summary> a box of half size 5 with a round hole of this radius in its top, and the wall of its hollow </summary>
        static DMesh3 OpenShell(double radius)
        {
            DMesh3 m = Box(Vector3d.Zero, 5, 20);
            foreach (int t in m.TriangleIndices().ToArray()) {
                Vector3d c = m.GetTriCentroid(t);
                if (c.z > 4.99 && Math.Sqrt(c.x * c.x + c.y * c.y) < radius)
                    m.RemoveTriangle(t);
            }
            MeshEditor.Append(m, Box(Vector3d.Zero, 4.2, 10, true));
            return m;
        }
        static double Winding(DMesh3 m, Vector3d p) { return new DMeshAABBTree3(m, true).WindingNumber(p); }

        [Theory]
        [InlineData(1.5, 2)]
        [InlineData(1.5, 3)]
        [InlineData(2.5, 2)]
        [InlineData(2.5, 3)]
        [InlineData(3.5, 2)]
        [InlineData(3.5, 3)]
        [InlineData(4.6, 2)]
        [InlineData(4.6, 3)]
        public void TheRepair_KeepsTheBody(double radius, double height)
        {
            DMesh3 m = OpenShell(radius);
            MeshEditor.Append(m, Box(new Vector3d(0, 0, height), 1, 4));
            var r = new MeshRobustRepair(new DMesh3(m)) { ExactResolve = false, SolidifyResolution = 48 };
            Assert.True(r.Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh, true));
            Assert.InRange(Winding(r.Mesh, new Vector3d(0.1, 0.05, height)), 0.99, 1.01);
            Assert.InRange(Winding(r.Mesh, new Vector3d(4.6, 0.1, 0.2)), 0.99, 1.01);       // (the wall)
            Assert.InRange(Winding(r.Mesh, new Vector3d(3, 3, -3)), -0.01, 0.01);           // (the hollow)
        }

        [Fact]
        public void TheSolidify_KeepsTheBody()
        {
            DMesh3 m = OpenShell(2.5);
            MeshEditor.Append(m, Box(new Vector3d(0, 0, 2), 1, 4));
            var solidify = new MeshWindingNumberSolidify(m) { GridResolution = 48 };
            Assert.True(solidify.Compute());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(solidify.Result, true));
            Assert.InRange(Winding(solidify.Result, new Vector3d(0.1, 0.05, 2)), 0.99, 1.01);
            Assert.InRange(Winding(solidify.Result, new Vector3d(3, 3, -3)), -0.01, 0.01);
        }

        [Fact]
        public void TheOrientedCopy_IsTheInput_InEveryFrame()
        {
            DMesh3 m = OpenShell(2.5);
            MeshEditor.Append(m, Box(new Vector3d(0, 0, 2), 1, 4));
            foreach (Similarity s in Similarity.All())
                Assert.Empty(MeshPostRepairCleanup.OrientationFlips(Invariance.Transformed(m, s), null));
        }

        [Fact]
        public void ABodyInTheHollowOfABodyInTheHollow_KeepsItsDirection()
        {
            DMesh3 m = OpenShell(2);
            MeshEditor.Append(m, Box(Vector3d.Zero, 3, 4));
            MeshEditor.Append(m, Box(Vector3d.Zero, 2.2, 4, true));
            MeshEditor.Append(m, Box(Vector3d.Zero, 1, 4));
            Assert.Empty(MeshPostRepairCleanup.OrientationFlips(m, null));
        }

        /// <summary> the hollow of a small body close to a wide opening: the winding number of the open shell is small there, the wall around the body is what is asked </summary>
        [Fact]
        public void TheHollowOfABodyNearTheOpening_KeepsItsDirection()
        {
            DMesh3 m = OpenShell(4.6);
            var c = new Vector3d(-1.6, 1.1, 3);
            MeshEditor.Append(m, Box(c, 0.6, 3));
            MeshEditor.Append(m, Box(c, 0.5, 2, true));
            foreach (Similarity s in Similarity.All())
                Assert.Empty(MeshPostRepairCleanup.OrientationFlips(Invariance.Transformed(m, s), null));
        }

        /// <summary> an open shell in the hollow of an open shell (the review of PR 3677): each of the two counts as an outward shell around what is in the inner one </summary>
        [Theory]
        [InlineData(0.5, false)]
        [InlineData(1.5, false)]
        [InlineData(4.5, false)]
        [InlineData(0.5, true)]
        [InlineData(1.5, true)]
        [InlineData(4.5, true)]
        public void ABodyInAnOpenShellInAnOpenShell_KeepsItsDirection(double radius, bool hollow)
        {
            DMesh3 m = OpenShell(radius), inner = OpenShell(1.5);
            MeshTransforms.Scale(inner, 0.7);
            MeshEditor.Append(m, inner);
            int first = m.MaxTriangleID;
            MeshEditor.Append(m, Box(Vector3d.Zero, 1.5, 4));
            if (hollow)
                MeshEditor.Append(m, Box(Vector3d.Zero, 1, 3, true));
            Assert.Empty(MeshPostRepairCleanup.OrientationFlips(m, null));
            foreach (int t in m.TriangleIndices().Where(t => t >= first).ToArray())
                m.ReverseTriOrientation(t);
            var flips = MeshPostRepairCleanup.OrientationFlips(m, null);
            Assert.Equal(hollow ? 2 : 1, flips.Count);
            Assert.True(flips.All(f => f.Min() >= first));
        }

        /// <summary> a body in the hollow that is stored inside out, with its own hollow: these two are turned, not the wall around them </summary>
        [Theory]
        [InlineData(1.5)]
        [InlineData(3.5)]
        public void AnInsideOutBodyInTheHollow_IsTurned(double radius)
        {
            DMesh3 m = OpenShell(radius);
            int first = m.MaxTriangleID;
            MeshEditor.Append(m, Box(new Vector3d(0, 0, 1), 1.5, 4, true));
            MeshEditor.Append(m, Box(new Vector3d(0, 0, 1), 1, 3));
            var flips = MeshPostRepairCleanup.OrientationFlips(m, null);
            Assert.Equal(2, flips.Count);
            Assert.True(flips.All(f => f.Min() >= first));
            var r = new MeshRobustRepair(new DMesh3(m)) { SolidifyResolution = 48 };
            Assert.True(r.Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh, true));
            Assert.InRange(Winding(r.Mesh, new Vector3d(1.25, 0.05, 1.1)), 0.99, 1.01);
            Assert.InRange(Winding(r.Mesh, new Vector3d(0.1, 0.05, 1.1)), -0.01, 0.01);
            Assert.InRange(Winding(r.Mesh, new Vector3d(3, 3, -3)), -0.01, 0.01);
        }

        /// <summary> the inward shell around the body is an inside-out body where no open body is around it: nothing, a body beside it, a bowl. Then both are turned, as before </summary>
        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        public void AnInsideOutBodyWithAHollow_IsTurned(int beside)
        {
            DMesh3 m = Box(Vector3d.Zero, 4.2, 10, true);
            MeshEditor.Append(m, Box(new Vector3d(0, 0, 2), 1, 4));
            if (beside > 0) {
                DMesh3 other = Box(beside == 1 ? new Vector3d(20, 0, 0) : Vector3d.Zero, 5, 20);
                foreach (int t in other.TriangleIndices().ToArray()) {
                    Vector3d c = other.GetTriCentroid(t);
                    // (without its top; or only the lower part and a strip up to the top, so that the box of the bowl holds the inside-out body)
                    if (beside == 1 ? c.z > 4.99 : c.z > -1 && (c.x > -4.99 || Math.Abs(c.y) > 0.5))
                        other.RemoveTriangle(t);
                }
                MeshEditor.Append(m, other);
            }
            Assert.Equal(2, MeshPostRepairCleanup.OrientationFlips(m, null).Count);
        }
    }
}
