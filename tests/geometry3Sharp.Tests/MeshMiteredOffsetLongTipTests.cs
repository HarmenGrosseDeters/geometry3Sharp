using System;
using System.Linq;
using g3;
using gs;
using Xunit;
namespace geometry3Sharp.Tests
{
    // (#2363) A vertex with two nearly opposite edges on a nearly flat top (real models 442388, 1312953, 472049): the overlap margin of the edge planes opens a flat tip between them. Where it ended
    // between the envelope sqrt(3) * MiterLimit and the box check of the corner, nothing cut it: the offset was refused, or reported as a success with a vertex outside of the envelope. Public API only.
    public class MeshMiteredOffsetLongTipTests
    {
        // the neighbours of the vertex 0 at the origin, in order around it; d = 1
        static readonly (double x, double y, double z)[][] Tops = {
            new[] { (8.339, -0.5371, -0.03533), (0.0036, 0.1391, -0.00065), (-0.3234, 12.3899, -0.0542), (0.0056, -0.5948, 0.00044), (0.1552, -5.3377, 0.02274) },
            new[] { (7.7363, -3.7548, -0.265), (-0.0198, 12.6464, 0.01279), (-0.1697, 7.0721, 0.05861), (0.013, -9.6806, -0.0114) },
            new[] { (13.7911, 0.3188, -0.13852), (0.0933, 5.9269, -0.00688), (-0.457, -19.9138, -0.00553), (-0.0139, -1.0184, 0.00068) },
            new[] { (10.8539, -4.5762, -0.01693), (-0.0158, 0.6056, 0.00013), (0.0048, -1.3368, 0.00541), (0.0029, -0.1772, -0.00005) },
            new[] { (7.5835, 3.9528, -0.15265), (0.0204, 0.5041, -0.00028), (-0.0147, 1.1855, -0.00216), (0.0184, -18.7101, 0.13078), (1.6305, -24.6391, -0.10257) },
            new[] { (-0.1992, 0.2962, 0.05545), (-8.5859, 4.0345, 0.52609), (-1.1152, -1.521, 0.25179), (1.8538, 0, -1.28822) },
            new[] { (0.0007, -0.2975, 0.00123), (0.0512, 15.6385, 0.06591), (-0.0037, 4.3173, -0.02963), (-0.0093, -15.4533, -0.17802) },
        };

        // a solid with this top, vertical walls and a flat bottom
        static DMesh3 Solid((double x, double y, double z)[] top)
        {
            var m = new DMesh3();
            int n = top.Length;
            m.AppendVertex(Vector3d.Zero);
            foreach (var p in top) m.AppendVertex(new Vector3d(p.x, p.y, p.z));
            foreach (var p in top) m.AppendVertex(new Vector3d(p.x, p.y, -10));
            int c = m.AppendVertex(new Vector3d(0, 0, -10));
            for (int i = 0; i < n; i++)
            {
                int a = 1 + i, b = 1 + (i + 1) % n;
                m.AppendTriangle(0, a, b);
                m.AppendTriangle(a, n + a, n + b);
                m.AppendTriangle(a, n + b, b);
                m.AppendTriangle(c, n + b, n + a);
            }
            return m;
        }

        static DMesh3 Offset(DMesh3 m, MeshMiteredOffset.OffsetModes mode, double d, double miterLimit, string label)
        {
            var op = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = mode, Distance = d, MiterLimit = miterLimit };
            op.Compute();
            Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, label + ": " + op.Status + " " + op.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
            var tree = new DMeshAABBTree3(m, true);
            double far = op.Result.Vertices().Max(p => Math.Sqrt(MeshQueries.TriangleDistance(m, tree.FindNearestTriangle(p), p).GetSquared())) / d;
            Assert.True(far < Math.Sqrt(3) * miterLimit * 1.006, label + ": a vertex " + far + " d away");
            var oracle = MiteredOffsetOracle.CheckSampledContainment(m, op.Result, mode, d, miterLimit);
            Assert.True(oracle.Passed, label + ": " + oracle.FailureSummary);
            return op.Result;
        }

        [Theory]
        [InlineData(0, 4)]      // (a success with a vertex at 7.24 d before; the envelope is 6.93 d)
        [InlineData(1, 4)]      // (7.27 d)
        [InlineData(2, 4)]      // (refused, 7.88 d)
        [InlineData(3, 4)]      // (refused, 7.99 d)
        [InlineData(2, 2)]      // (refused: with a small limit the envelope, 3.46 d, is far below the box)
        [InlineData(3, 3)]
        public void FlatTip_EndsWithinTheEnvelope(int which, double miterLimit)
        {
            DMesh3 m = Solid(Tops[which]);
            foreach (var mode in new[] { MeshMiteredOffset.OffsetModes.Outward, MeshMiteredOffset.OffsetModes.DoubleSided })
                Offset(m, mode, 1, miterLimit, which + " " + mode);
        }

        // two tips on opposite sides: both have to be cut
        [Fact]
        public void TwoFlatTips_BothEndWithinTheEnvelope() => Offset(Solid(Tops[6]), MeshMiteredOffset.OffsetModes.Outward, 1, 1.2, "two tips");

        // the volume, so that a cut that takes more than it has to is seen. 4: the cut starts from the nearest point of the faces, not from the vertex (0.02 less there). 5: a corner of 4.83 d, longer than the
        // limit but within the envelope, stays as it is (0.09 less if it is cut at the limit)
        [Theory]
        [InlineData(4, 2, 2220.8953)]
        [InlineData(5, 4, 545.1823)]
        public void TheCutTakesNoMoreThanTheTip(int which, double miterLimit, double volume) =>
            Assert.Equal(volume, Invariance.Volume(Offset(Solid(Tops[which]), MeshMiteredOffset.OffsetModes.Outward, 1, miterLimit, "volume " + which)), 0.002);

        // the same vertex as a dent in the wall of a hollow space: Inward builds the corner on the other side
        [Theory]
        [InlineData(0)]
        [InlineData(2)]
        public void FlatTip_InwardInAHollowSpace(int which)
        {
            DMesh3 m = Solid(Tops[which]);
            m.ReverseOrientation();
            var box = new TrivialBox3Generator { Box = new Box3d(new Vector3d(0, 0, -5), new Vector3d(60, 60, 60)), NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(box) < 0) box.ReverseOrientation();
            MeshEditor.Append(m, box);
            Offset(m, MeshMiteredOffset.OffsetModes.Inward, 1, 4, "inward " + which);
        }

        [Fact]
        public void FlatTip_InvarianceAndReuse()
        {
            DMesh3 m = Solid(Tops[0]);
            const MeshMiteredOffset.OffsetModes mode = MeshMiteredOffset.OffsetModes.Outward;
            DMesh3 first = Offset(m, mode, 1, 4, "first");
            double v = Invariance.Volume(first);
            foreach (Similarity sim in Similarity.All())
            {
                DMesh3 back = Invariance.MappedBack(Offset(Invariance.Transformed(m, sim), mode, sim.ApplyLength(1), 4, sim.Name), sim);
                Assert.True(Math.Abs(Invariance.Volume(back) - v) < 1e-5 * v, sim.Name);
                if (sim.IsExact) Assert.Equal("", Invariance.Difference(first, back));
            }
            var op = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = mode, Distance = 1 };
            Assert.True(op.Compute() && op.Compute());
            Assert.Equal("", Invariance.Difference(first, op.Result));
        }
    }
}
