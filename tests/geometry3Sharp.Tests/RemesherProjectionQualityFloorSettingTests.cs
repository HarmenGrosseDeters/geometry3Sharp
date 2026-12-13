using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2303: the setting Remesher.ProjectionQualityFloor (new API; the tests of RemesherProjectionQualityTests.cs use none, so that they
    /// compile on the base)
    /// </summary>
    public partial class RemesherProjectionQualityTests
    {
        [Fact]
        public void Floor_IsTheLibraryDefault()
        {
            Assert.Equal(Remesher.DefaultProjectionQualityFloor, Floor);
            Assert.Equal(Remesher.DefaultProjectionQualityFloor, new Remesher(new DMesh3()) { MinTriangleQuality = 0, PreventSelfIntersections = false }.ProjectionQualityFloor);
            Assert.Equal(1e-9, new Remesher(new DMesh3()) { MinTriangleQuality = 0, PreventSelfIntersections = false }.ProjectionQualityFloor);
        }

        [Fact]
        public void ProjectionQualityFloor_Zero_SwitchesTheCheckOff_AndALargerOneIsCappedByMinTriangleQuality()
        {
            // 0, negative, NaN: a projection move is checked for flips only (the sliver is made, as before #2303)
            foreach (double floor in new[] { 0.0, -1.0, double.NaN }) {
                DMesh3 mesh = Fan(out int v);
                Remesher r = Make(mesh, Plane(1e-12), 0.2);
                r.ProjectionQualityFloor = floor;
                r.BasicRemeshPass();
                Assert.True(mesh.GetVertex(v).y < 1e-11, "floor " + floor + ": y = " + mesh.GetVertex(v).y);
            }
            // a floor above MinTriangleQuality is capped by it: 10 acts as 0.2. A move that leaves quality 0.12 is refused (a smaller step), a move that
            // lowers the quality from 0.68 to 0.5 is taken in full (uncapped, a floor of 10 would refuse every move that lowers a quality)
            DMesh3 m = Fan(out int v2);
            Remesher rr = Make(m, Plane(0.05), 0.2);
            rr.ProjectionQualityFloor = 10;
            rr.BasicRemeshPass();
            Assert.True(m.GetVertex(v2).y > 0.05 + 1e-9, "y = " + m.GetVertex(v2).y);
            DMesh3 m3 = Fan(out int v3);
            Remesher r3 = Make(m3, Plane(0.4), 0.2);
            r3.ProjectionQualityFloor = 10;
            r3.BasicRemeshPass();
            Assert.Equal(0.4, m3.GetVertex(v3).y, 12);
        }
    }
}
