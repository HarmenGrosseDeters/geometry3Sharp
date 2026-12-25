using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// ContourLoftStack (#3930): the cap and roof meshers take lengths in input units, and holes that lie inside each other
    /// under a branching group are sent through its intermediate plane when their direct band crosses the surface.
    /// </summary>
    public class ContourLoftStackMesherTests
    {
        static List<Vector3d> Rect(double x0, double x1, double y0, double y1, double z, int k = 1)
        {
            var c = new List<Vector3d>();
            for (int i = 0; i < k; ++i) c.Add(new Vector3d(x0 + (x1 - x0) * i / k, y0, z));
            for (int i = 0; i < k; ++i) c.Add(new Vector3d(x1, y0 + (y1 - y0) * i / k, z));
            for (int i = 0; i < k; ++i) c.Add(new Vector3d(x1 - (x1 - x0) * i / k, y1, z));
            for (int i = 0; i < k; ++i) c.Add(new Vector3d(x0, y1 - (y1 - y0) * i / k, z));
            return c;
        }

        static List<Vector3d> Ellipse(int n, double rx, double ry, double z, double cx = 0, double cy = 0)
        {
            var c = new List<Vector3d>();
            for (int i = 0; i < n; ++i) {
                double a = 2 * Math.PI * i / n;
                c.Add(new Vector3d(cx + rx * Math.Cos(a), cy + ry * Math.Sin(a), z));
            }
            return c;
        }

        static List<Vector3d> Disc(int n, double r, double z, double cx = 0, double cy = 0) => Ellipse(n, r, r, z, cx, cy);

        static IList<IList<Vector3d>> Slice(params List<Vector3d>[] contours) => contours.Cast<IList<Vector3d>>().ToList();

        static IList<IList<IList<Vector3d>>> Stack(params IList<IList<Vector3d>>[] slices) => slices.ToList();

        static ContourLoftStackResult Loft(IList<IList<IList<Vector3d>>> s, ContourLoftStack loft)
        {
            var r = loft.Compute(s);
            Assert.True(r.Status == ContourLoftStackStatus.Success, r.Status + ": " + r.Reason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            return r;
        }

        static IList<IList<IList<Vector3d>>> Block(double side) =>
            Stack(Slice(Rect(0, side, 0, side, 0)), Slice(Rect(0, side, 0, side, side / 2)));

        // triangles of the cap in the plane of the first slice
        static List<int> BottomCap(DMesh3 m, Func<Vector3d, double> height)
        {
            return m.TriangleIndices().Where(t => {
                Index3i tr = m.GetTriangle(t);
                return Math.Abs(height(m.GetVertex(tr.a))) < 1e-6 && Math.Abs(height(m.GetVertex(tr.b))) < 1e-6 && Math.Abs(height(m.GetVertex(tr.c))) < 1e-6;
            }).ToList();
        }

        [Fact]
        public void CapMesher_MaxArea_IsInInputUnits()
        {
            var r = Loft(Block(100), new ContourLoftStack { CapEnds = true, CapMesher = new QualityMesh2 { MinAngle = 0, MaxArea = 100 } });
            var cap = BottomCap(r.Mesh, p => p.z);
            Assert.True(cap.Count >= 100);
            Assert.InRange(cap.Max(t => r.Mesh.GetTriArea(t)), 20, 100 * (1 + 1e-9));
        }

        [Theory]
        [InlineData(double.MaxValue)]
        [InlineData(1e308)]
        public void CapMesher_HugeMaxArea_OnASmallModel_IsNoBound(double bound)
        {
            var free = Loft(Block(0.3), new ContourLoftStack { CapEnds = true, CapMesher = new QualityMesh2 { MinAngle = 0 } });
            var r = Loft(Block(0.3), new ContourLoftStack { CapEnds = true, CapMesher = new QualityMesh2 { MinAngle = 0, MaxArea = bound } });
            Assert.Equal(free.Mesh.TriangleCount, r.Mesh.TriangleCount);
        }

        [Fact]
        public void CapMesher_InfiniteMaxArea_IsStillRefused()
        {
            var loft = new ContourLoftStack { CapEnds = true, CapMesher = new QualityMesh2 { MinAngle = 0, MaxArea = double.PositiveInfinity } };
            var r = loft.Compute(Block(0.3));
            Assert.Equal(ContourLoftStackStatus.CapFailed, r.Status);
        }

        [Fact]
        public void CapMesher_MaxArea_Invariance()
        {
            // a polygon with short sides: at long locked ones the mesher can leave a sliver that the clean check refuses
            var block = Stack(Slice(Disc(40, 50, 0)), Slice(Disc(40, 50, 50)));
            var mesher = new QualityMesh2 { MinAngle = 0, MaxArea = 100 };
            DMesh3 reference = Loft(block, new ContourLoftStack { CapEnds = true, CapMesher = mesher }).Mesh;
            foreach (Similarity sim in Similarity.All()) {
                var moved = Stack(block.Select(sl => Slice(sl.Select(c => c.Select(sim.Apply).ToList()).ToArray())).ToArray());
                var scaled = new QualityMesh2 { MinAngle = 0, MaxArea = 100 * sim.Scale * sim.Scale };
                var rr = new ContourLoftStack { CapEnds = true, CapMesher = scaled }.Compute(moved);
                Assert.True(rr.Status == ContourLoftStackStatus.Success, sim + " " + rr.Reason);
                DMesh3 m = rr.Mesh;
                Vector3d up = sim.ApplyDirection(Vector3d.AxisZ), origin = sim.Apply(Vector3d.Zero);
                var cap = BottomCap(m, p => (p - origin).Dot(up) / sim.Scale);
                Assert.InRange(cap.Max(t => m.GetTriArea(t)) / (sim.Scale * sim.Scale), 20, 100 * (1 + 1e-6));
                if (sim.IsExact) {
                    Assert.Equal(reference.TriangleCount, m.TriangleCount);
                    foreach (int v in reference.VertexIndices())
                        Assert.Equal(reference.GetVertex(v), sim.Inverse(m.GetVertex(v)));
                }
            }
        }

        [Fact]
        public void CapMesher_SizeFunction_GetsInputCoordinates()
        {
            var seen = new AxisAlignedBox2d(double.MaxValue);
            bool any = false;
            var mesher = new QualityMesh2 {
                MinAngle = 0,
                SizeFunction = (x, y) => {
                    lock (mesher_lock) {
                        if (!any) { seen = new AxisAlignedBox2d(new Vector2d(x, y)); any = true; } else seen.Contain(new Vector2d(x, y));
                    }
                    return x < 50 ? 5 : 1000;
                }
            };
            // sides of 25 points: the mesher does not split them
            var fine = Stack(Slice(Rect(0, 100, 0, 100, 0, 25)), Slice(Rect(0, 100, 0, 100, 50, 25)));
            var r = Loft(fine, new ContourLoftStack { CapEnds = true, CapMesher = mesher });
            Assert.InRange(seen.Min.x, 0, 50);
            Assert.InRange(seen.Max.x, 50, 100);
            Assert.InRange(seen.Min.y, 0, 100);
            var cap = BottomCap(r.Mesh, p => p.z);
            int left = cap.Count(t => r.Mesh.GetTriCentroid(t).x < 50);
            Assert.True(left > 4 * (cap.Count - left), left + " of " + cap.Count);
            foreach (int t in cap) {
                if (r.Mesh.GetTriCentroid(t).x >= 45)
                    continue;
                Index3i tr = r.Mesh.GetTriangle(t);
                for (int j = 0; j < 3; ++j)
                    Assert.InRange(r.Mesh.GetVertex(tr[j]).Distance(r.Mesh.GetVertex(tr[(j + 1) % 3])), 0, 5 * (1 + 1e-9));
            }
        }
        static readonly object mesher_lock = new object();

        // a grid of 1 unit is far finer than the block of 128, and far coarser than its internal frame
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void CapMesher_SnapGrid_IsInInputUnits(bool decimalPlaces)
        {
            var mesher = decimalPlaces ? new QualityMesh2 { MinAngle = 0, OutputDecimalPlaces = 0 } : new QualityMesh2 { MinAngle = 0, SnapTolerance = 1 };
            Loft(Block(128), new ContourLoftStack { CapEnds = true, CapMesher = mesher });
        }

        // a needle 0.05 wide: a wedge tolerance of 0.001 leaves it as it is
        [Fact]
        public void CapMesher_WedgeTolerance_IsInInputUnits()
        {
            Func<double, List<Vector3d>> needle = z => new List<Vector3d> { new Vector3d(0, 0, z), new Vector3d(128, 0, z), new Vector3d(128, 0.05, z) };
            Loft(Stack(Slice(needle(0)), Slice(needle(10))), new ContourLoftStack { CapEnds = true, CapMesher = new QualityMesh2 { MinAngle = 0, WedgeTolerance = 0.001 } });
        }

        [Fact]
        public void SaddleMesher_MaxArea_IsInInputUnits()
        {
            var s = Stack(Slice(Rect(0, 100, 0, 40, 0)), Slice(Rect(10, 40, 10, 30, 10), Rect(60, 90, 10, 30, 10)));
            var r = Loft(s, new ContourLoftStack { CapEnds = true, LoweredSaddle = true, SaddleMesher = new QualityMesh2 { MinAngle = 0, MaxArea = 20 } });
            int roof = 0;
            foreach (int t in r.Mesh.TriangleIndices()) {
                Index3i tr = r.Mesh.GetTriangle(t);
                Vector3d a = r.Mesh.GetVertex(tr.a), b = r.Mesh.GetVertex(tr.b), c = r.Mesh.GetVertex(tr.c);
                // roof triangles: not flat in a slice plane, not steep like a wall
                Vector3d n = (b - a).Cross(c - a);
                if (Math.Max(a.z, Math.Max(b.z, c.z)) - Math.Min(a.z, Math.Min(b.z, c.z)) < 1e-9 || n.z <= 0.05 * n.Length)
                    continue;
                roof++;
                Assert.InRange(n.z / 2, 0, 20 * (1 + 1e-9));      // the area seen from above
            }
            Assert.True(roof > 100, "" + roof);
        }

        static IList<IList<Vector3d>> Bar(double z) => Slice(Rect(-3, 3, -1.2, 1.2, z, 6), Ellipse(24, 1.2, 0.6, z, -1));

        // the hole of the left leg lies inside the bar's hole; a direct band runs through the leg's wall
        [Theory]
        [InlineData(false, false)]
        [InlineData(true, false)]
        [InlineData(false, true)]
        [InlineData(true, true)]
        public void ContainedHoleUnderABranchingGroup_PassesTheIntermediatePlane(bool merge, bool twoHoles)
        {
            Func<double, IList<IList<Vector3d>>> legs = z => twoHoles
                ? Slice(Disc(24, 1.5, z, -3), Disc(24, 1.5, z, 3), Disc(12, 0.12, z, -1.75, 0.18), Disc(12, 0.12, z, -1.75, -0.18))
                : Slice(Disc(24, 1.5, z, -3), Disc(24, 1.5, z, 3), Disc(12, 0.2, z, -1.75));
            var s = merge ? Stack(legs(0), legs(1), Bar(2), Bar(3)) : Stack(Bar(0), Bar(1), legs(2), legs(3));
            var r = Loft(s, new ContourLoftStack { CapEnds = true });
            if (!twoHoles)
                Assert.Equal(0, r.Mesh.VertexCount - r.Mesh.EdgeCount + r.Mesh.TriangleCount);     // one tunnel
        }

        // where the direct band does not cross anything it stays, with no intermediate vertices of the hole
        [Fact]
        public void ContainedHoleWhoseBandIsClean_KeepsTheBand()
        {
            Func<double, IList<IList<Vector3d>>> legs = z => Slice(Disc(24, 1.5, z, -3), Disc(24, 1.5, z, 3), Disc(12, 0.2, z, -3));
            var s = Stack(Slice(Rect(-4, 4, -1.2, 1.2, 0, 6), Disc(24, 0.5, 0, -3)), legs(1));
            var r = Loft(s, new ContourLoftStack { CapEnds = true });
            int input = s.Sum(slice => slice.Sum(c => c.Count));
            var withoutHole = Loft(Stack(Slice(Rect(-4, 4, -1.2, 1.2, 0, 6)), Slice(Disc(24, 1.5, 1, -3), Disc(24, 1.5, 1, 3))), new ContourLoftStack { CapEnds = true });
            int interOfHole = (r.Mesh.VertexCount - input) - (withoutHole.Mesh.VertexCount - (input - 24 - 12));
            Assert.Equal(0, interOfHole);
        }

        // LoweredSaddle is for groups that branch or merge: a hole that goes on one to one keeps its band
        [Fact]
        public void LoweredSaddle_LeavesAOneToOneHoleOfACutGroupABand()
        {
            var s = Stack(
                Slice(Rect(-3, 3, -1, 1, 0, 6), Rect(-2.8, -2.0, -0.4, 0.4, 0)),
                Slice(Disc(24, 1.5, 1, -3), Disc(24, 1.5, 1, 3), Rect(-2.6, -2.2, -0.2, 0.2, 1)));
            var off = Loft(s, new ContourLoftStack { CapEnds = true });
            var on = Loft(s, new ContourLoftStack { CapEnds = true, LoweredSaddle = true, SaddleMesher = new QualityMesh2 { MinAngle = 0, MaxArea = 0.001 } });
            Assert.Equal(off.Mesh.VertexCount, on.Mesh.VertexCount);
            Assert.Equal(off.Mesh.TriangleCount, on.Mesh.TriangleCount);
        }
    }
}
