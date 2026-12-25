using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR5.LoftB
{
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

        // BranchFraction = 0.25 of a slab from z = 10 to z = 11 is z = 10.25; the code measures from the upper slice (10.75)
        [Fact]
        public void BranchFraction_IsMeasuredFromTheLowerSlice()
        {
            var s = Stack(Slice(Rect(-3, 3, -1, 1, 10, 6)), Slice(Disc(24, 1.5, 11, -3), Disc(24, 1.5, 11, 3)));
            int inputs = s.Sum(sl => sl.Sum(c => c.Count));
            var r = new ContourLoftStack { BranchFraction = 0.25 }.Compute(s);
            Assert.True(r.Status == ContourLoftStackStatus.Success, r.Status + ": " + r.Reason);
            Assert.True(r.Mesh.VertexCount > inputs);
            // without caps the vertices after the input's are exactly the intermediate plane's
            for (int v = inputs; v < r.Mesh.VertexCount; ++v)
                Assert.True(Math.Abs(r.Mesh.GetVertex(v).z - 10.25) < 1e-9, "z = " + r.Mesh.GetVertex(v).z);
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

        // A ring with a rod in its hole (slices 0, 1); above, only the left part of the ring goes on. The annular groove ends at slice 1 under
        // solid material, the rod is joined to it: a closed solid of genus 0. The code caps the groove AND the rod in the same plane: three
        // faces at each edge of the rod.
        [Fact]
        public void AHoleWithAnIsland_ThatEndsUnderAContinuingContour_IsBuilt()
        {
            Func<double, IList<IList<Vector3d>>> three = z => Slice(Rect(0, 10, 0, 10, z), Rect(2, 8, 2, 8, z), Rect(4, 6, 4, 6, z));
            var s = Stack(three(0), three(1), Slice(Rect(0.2, 1.8, 1, 9, 2)));
            var r = new ContourLoftStack { CapEnds = true }.Compute(s);
            AssertClosed(r, 2);
        }

        // A plus-shaped contour splits into a triangle in the middle and one disc in each of the four arms. The discs see only the triangle;
        // its three vertices take one bridge each, so the fourth disc is refused although it sees the triangle.
        [Fact]
        [Trait("Kind", "OpenContract")]
        public void ATriangleWithFourNeighbours_IsNotABridgeThatIsNotVisible()
        {
            var plus = new List<Vector3d> {
                new Vector3d(1, -1, 0), new Vector3d(6, -1, 0), new Vector3d(6, 1, 0), new Vector3d(1, 1, 0), new Vector3d(1, 6, 0), new Vector3d(-1, 6, 0),
                new Vector3d(-1, 1, 0), new Vector3d(-6, 1, 0), new Vector3d(-6, -1, 0), new Vector3d(-1, -1, 0), new Vector3d(-1, -6, 0), new Vector3d(1, -6, 0) };
            var s = Stack(Slice(plus), Slice(Disc(3, 0.9, 1), Disc(8, 0.3, 1, 5, 0), Disc(8, 0.3, 1, 0, 5), Disc(8, 0.3, 1, -5, 0), Disc(8, 0.3, 1, 0, -5)));
            var r = new ContourLoftStack().Compute(s);
            Assert.NotEqual(ContourLoftStackStatus.BridgeNotFound, r.Status);
        }

        // the cost delegate's I and J for contours given clockwise: they index the reversed copy, not the contour as given
        [Fact]
        [Trait("Kind", "OpenContract")]
        public void CustomCost_IndicesReferToTheContoursAsGiven()
        {
            var lo = Rect(0, 4, 0, 3, 0, 2); var hi = Rect(0, 4, 0, 3, 1, 2);
            lo.Reverse(); hi.Reverse();
            int wrong = 0;
            var loft = new ContourLoftStack { Cost = ContourLoftCost.Custom };
            loft.CustomCost = t => {
                Vector3d onLower = t.EdgeOnFirst ? t.A : t.C, onUpper = t.EdgeOnFirst ? t.C : t.A;
                if (lo[t.I] != onLower || hi[t.J] != onUpper) wrong++;
                return 0.5 * (t.B - t.A).Cross(t.C - t.A).Length;
            };
            loft.Compute(Stack(Slice(lo), Slice(hi)));
            Assert.Equal(0, wrong);
        }

        // a roof of LoweredSaddle is not tested with IsAdmissible: a loft that rejects every triangle succeeds
        [Fact]
        [Trait("Kind", "OpenContract")]
        public void LoweredSaddle_RespectsIsAdmissible()
        {
            var s = Stack(Slice(Disc(24, 4, 0)), Slice(Disc(16, 1.2, 1, -2), Disc(16, 1.2, 1, 2)));
            Assert.Equal(ContourLoftStackStatus.NoAdmissibleBand, new ContourLoftStack { IsAdmissible = t => false }.Compute(s).Status);
            Assert.NotEqual(ContourLoftStackStatus.Success, new ContourLoftStack { IsAdmissible = t => false, LoweredSaddle = true }.Compute(s).Status);
        }
    }
}
