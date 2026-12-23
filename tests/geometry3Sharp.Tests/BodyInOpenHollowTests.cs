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
