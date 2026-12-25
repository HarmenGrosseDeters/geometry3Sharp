using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR5.Confirmed.LoftB
{
    [Trait("BugHunt", "Confirmed")]
    public class LoftBTests
    {
        static List<Vector3d> Ellipse(int n, double rx, double ry, double z, double cx = 0, double cy = 0)
        {
            var c = new List<Vector3d>();
            for (int i = 0; i < n; ++i) {
                double a = 2 * Math.PI * i / n;
                c.Add(new Vector3d(Q(cx + rx * Math.Cos(a)), Q(cy + ry * Math.Sin(a)), z));
            }
            return c;
        }
        static double Q(double v) { return Math.Round(v * 1048576.0) / 1048576.0; }
        static List<Vector3d> Disc(int n, double r, double z, double cx = 0, double cy = 0) { return Ellipse(n, r, r, z, cx, cy); }

        // rectangle with k points per side, counter-clockwise
        static List<Vector3d> Rect(double x0, double x1, double y0, double y1, double z, int k = 1)
        {
            var c = new List<Vector3d>();
            for (int i = 0; i < k; ++i) c.Add(new Vector3d(x0 + (x1 - x0) * i / k, y0, z));
            for (int i = 0; i < k; ++i) c.Add(new Vector3d(x1, y0 + (y1 - y0) * i / k, z));
            for (int i = 0; i < k; ++i) c.Add(new Vector3d(x1 - (x1 - x0) * i / k, y1, z));
            for (int i = 0; i < k; ++i) c.Add(new Vector3d(x0, y1 - (y1 - y0) * i / k, z));
            return c;
        }

        static IList<IList<Vector3d>> Slice(params List<Vector3d>[] contours)
        {
            var l = new List<IList<Vector3d>>();
            foreach (var c in contours) l.Add(c);
            return l;
        }
        static IList<IList<IList<Vector3d>>> Stack(params IList<IList<Vector3d>>[] slices)
        {
            return new List<IList<IList<Vector3d>>>(slices);
        }

        static void AssertClosed(ContourLoftStackResult r, int euler)
        {
            Assert.True(r.Status == ContourLoftStackStatus.Success, r.Status + ": " + r.Reason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            Assert.Equal(euler, r.Mesh.VertexCount - r.Mesh.EdgeCount + r.Mesh.TriangleCount);
        }

        // A bar with a hole splits into two legs that stick out of it (intermediate plane). The hole of the left leg lies INSIDE the
        // lower hole, which reaches into the gap between the legs. A direct hole band is at mid height the mean of the two holes: its right
        // end is x = (0.2 - 1.55) / 2 = -0.675, outside the leg piece (x <= -1.5): it cuts the leg's wall.
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void AContainedHoleOfACutBranch_PassesTheIntermediatePlane(bool merge)
        {
            Func<double, IList<IList<Vector3d>>> bar = z => Slice(Rect(-3, 3, -1.2, 1.2, z, 6), Ellipse(24, 1.2, 0.6, z, -1));
            Func<double, IList<IList<Vector3d>>> legs = z => Slice(Disc(24, 1.5, z, -3), Disc(24, 1.5, z, 3), Disc(12, 0.2, z, -1.75));
            var s = merge ? Stack(legs(0), legs(1), bar(2), bar(3)) : Stack(bar(0), bar(1), legs(2), legs(3));
            var r = new ContourLoftStack { CapEnds = true }.Compute(s);
            AssertClosed(r, 0);     // one tunnel
        }
    }
}
