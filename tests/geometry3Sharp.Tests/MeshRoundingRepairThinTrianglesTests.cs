using System;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    // (#2764) The work limit of the rounding repair and long thin triangles. The box of such a triangle is thin where the triangle runs along an axis, and as large as the
    // triangle is long where it does not, so a solid that repairs in one frame ran out of the limit in another. Members of master only.
    public class MeshRoundingRepairThinTrianglesTests
    {
        // pipes of 24 sides next to each other along x, and a copy turned by 1e-10: the union leaves slivers as long as the pipes.
        // turned: all of it in a frame askew to the axes
        internal static DMesh3[] TurnedPipes(bool turned = true, int count = 3)
        {
            const int Sides = 24;
            var a = new DMesh3();
            for (int k = 0; k < count; ++k) {
                var lo = new int[Sides];
                var hi = new int[Sides];
                for (int i = 0; i < Sides; ++i) {
                    double ang = 2 * Math.PI * (i + 0.5) / Sides;
                    double y = (float)(0.1 * PortableMath.Cos(ang)) + 0.25 * k, z = (float)(0.1 * PortableMath.Sin(ang));
                    lo[i] = a.AppendVertex(new Vector3d(-2, y, z));
                    hi[i] = a.AppendVertex(new Vector3d(2, y, z));
                }
                int bc = a.AppendVertex(new Vector3d(-2, 0.25 * k, 0)), tc = a.AppendVertex(new Vector3d(2, 0.25 * k, 0));
                for (int i = 0; i < Sides; ++i) {
                    int j = (i + 1) % Sides;
                    a.AppendTriangle(bc, lo[j], lo[i]);
                    a.AppendTriangle(tc, hi[i], hi[j]);
                    a.AppendTriangle(lo[i], lo[j], hi[j]);
                    a.AppendTriangle(lo[i], hi[j], hi[i]);
                }
            }
            if (turned)
                MeshTransforms.Rotate(a, Vector3d.Zero, new Quaterniond(new Vector3d(0.3, 0.8, 0.5).Normalized, 47));
            var b = new DMesh3(a);
            MeshTransforms.Rotate(b, Vector3d.Zero, new Quaterniond(new Vector3d(0.6, 0.3, 0.1).Normalized, 1e-10 * MathUtil.Rad2Deg));
            return new[] { a, b };
        }

        // a sixth of the work it took in the askew frame; there the repair stopped at the limit, with hundreds of degenerate triangles left
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void TheSameWorkLimit_IsEnoughInEveryFrame(bool turned)
        {
            DMesh3[] m = TurnedPipes(turned, 12);
            var op = new ExactMeshBoolean(m[0], m[1], Ops.Union) { RoundingMaxPairTests = 300000, RoundingPairTestsDefectScale = 0 };
            Assert.True(op.Compute(), op.Error);
            Assert.False(op.Rounding.EvaluationLimitReached);
            Assert.True(op.RoundingClean);
            Assert.True(op.Result.IsClosed() && Invariance.AllFinite(op.Result));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
            Assert.Equal(Invariance.Volume(m[0]), Invariance.Volume(op.Result), 8);
        }
    }
}
