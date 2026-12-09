using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2478 lever 2: a cylinder along z with fan caps of n slices (float32 coordinates) and its copy shifted by one ulp along z, the
    /// stand-in of the ABC ulp-shift unions (FanCylZ in #2478). Every rim needle collapses at a cap's hub, and the rounding used to
    /// count the hub's whole star per collapse, twice: about n^2 / 2 for the union, so from n = 3500 the default budget (5M) stopped
    /// it with degenerate triangles left (12,198 at n = 5000, 76,820 at 20000). (Only API of the base, so that the test runs
    /// against it: there it fails.)
    /// </summary>
    public class MeshRoundingRepairFanCylinderTests
    {
        internal static DMesh3[] FanCylZ(int n)
        {
            var a = new DMesh3();
            double h = 0.8f;
            int bc = a.AppendVertex(new Vector3d(0, 0, 0)), tc = a.AppendVertex(new Vector3d(0, 0, h));
            var lo = new int[n];
            var hi = new int[n];
            for (int i = 0; i < n; ++i) {
                double ang = 2 * Math.PI * i / n;
                double x = (float)(0.3 * PortableMath.Cos(ang)), y = (float)(0.3 * PortableMath.Sin(ang));
                lo[i] = a.AppendVertex(new Vector3d(x, y, 0));
                hi[i] = a.AppendVertex(new Vector3d(x, y, h));
            }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                a.AppendTriangle(bc, lo[j], lo[i]);
                a.AppendTriangle(tc, hi[i], hi[j]);
                a.AppendTriangle(lo[i], lo[j], hi[j]);
                a.AppendTriangle(lo[i], hi[j], hi[i]);
            }
            double ulp = BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(h) + 1) - h;
            var b = new DMesh3(a);
            foreach (int v in b.VertexIndices()) {
                Vector3d p = b.GetVertex(v);
                p.z += ulp;
                b.SetVertex(v, p);
            }
            return new[] { a, b };
        }

        // the union at a budget of 2M: clean, every rim needle collapsed (before lever 2 the effort counted reached 2.1M and the
        // budget stopped it with degenerate triangles left; now it counts about 0.1M). (n = 2000 at 2M instead of 3500 at the
        // default 5M: the same stop, in a third of the time)
        [Fact]
        public void TheUnion_IsClean_WhereTheBudgetStoppedIt()
        {
            DMesh3[] m = FanCylZ(2000);
            var op = new ExactMeshBoolean(m[0], m[1], ExactMeshBoolean.Operations.Union) { RoundingMaxPairTests = 2000000 };
            Assert.True(op.Compute(), op.Error);
            Assert.False(op.Rounding.EvaluationLimitReached);
            Assert.True(op.RoundingClean);
            Assert.Equal(0, op.Rounding.RemainingDegenerate);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result));
        }
    }
}
