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
    }
}
