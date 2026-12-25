using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshLoopClosure through the upstream API only, so that CI can also run this on the base library. The cases that
    /// need new members are in MeshLoopClosureFallbackTests.
    /// </summary>
    public class MeshLoopClosureWrongResultsTests
    {
        // the remesh of the boundary neighbourhood replaced every edge of the loop, and Close threw
        [Fact]
        public void CoarseTube_CloseSucceeds()
        {
            const int around = 4, rows = 6;
            var m = new DMesh3();
            for (int y = 0; y <= rows; ++y)
                for (int i = 0; i < around; ++i) {
                    double a = 2 * Math.PI * i / around;
                    m.AppendVertex(new Vector3d(Math.Cos(a), y * 0.2 + 1, Math.Sin(a)));
                }
            for (int y = 0; y < rows; ++y)
                for (int i = 0; i < around; ++i) {
                    int a = y * around + i, b = y * around + (i + 1) % around;
                    m.AppendTriangle(a, a + around, b);
                    m.AppendTriangle(b, a + around, b + around);
                }
            var loops = new MeshBoundaryLoops(m);
            EdgeLoop bottom = m.GetVertex(loops[0].Vertices[0]).y < 1.5 ? loops[0] : loops[1];
            var close = new MeshLoopClosure(m, bottom) { FlatClosePlane = new Frame3f(new Vector3f(0, -1, 0), Vector3f.AxisY, 1) };

            Assert.True(close.Close());
            ResultChecks.AssertValid(m, "closed");
            Assert.Equal(1, new MeshBoundaryLoops(m).Count);
        }

        // the remesh moved another boundary and the straight closure is not possible (something lies beyond the plane):
        // Close reported success. Now the remesh leaves the mesh alone; it is refused where the triangle is in the way
        [Theory]
        [InlineData(10, -5, true)]
        [InlineData(0.5, -0.5, false)]
        public void PartBeyondThePlaneOrInTheWay_ClosesOrRefuses(double tx, double ty, bool closes)
        {
            const int around = 16, rows = 6;
            var m = new DMesh3();
            for (int y = 0; y <= rows; ++y)
                for (int i = 0; i < around; ++i) {
                    double a = 2 * Math.PI * i / around;
                    m.AppendVertex(new Vector3d(Math.Cos(a), y * 0.3 + 1, Math.Sin(a)));
                }
            for (int y = 0; y < rows; ++y)
                for (int i = 0; i < around; ++i) {
                    int a = y * around + i, b = y * around + (i + 1) % around;
                    m.AppendTriangle(a, a + around, b);
                    m.AppendTriangle(b, a + around, b + around);
                }
            var loops = new MeshBoundaryLoops(m);
            EdgeLoop bottom = m.GetVertex(loops[0].Vertices[0]).y < 1.5 ? loops[0] : loops[1];
            var close = new MeshLoopClosure(m, bottom) { FlatClosePlane = new Frame3f(new Vector3f(0, -1, 0), Vector3f.AxisY, 1) };
            m.AppendTriangle(m.AppendVertex(new Vector3d(tx, ty, 0)), m.AppendVertex(new Vector3d(tx + 1, ty, 0)), m.AppendVertex(new Vector3d(tx + 1, ty, 1)));
            var before = new DMesh3(m);

            Assert.Equal(closes, close.Close());
            Assert.Equal(closes, before.TriangleCount != m.TriangleCount);
            Assert.Equal(closes ? 2 : 3, new MeshBoundaryLoops(m).Count);
            foreach (int vid in before.VertexIndices())
                Assert.Equal(before.GetVertex(vid), m.GetVertex(vid));
        }
    }
}
