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
        internal static DMesh3[] FanCylZ(int n) => FanCylZ(n, 0);

        // cluster > 0: that share of the rim vertices sits in an arc of 0.02 rad, the rest is spread evenly (a circle refined along one
        // arc, a common CAD cap): the median wedge is then tiny, and most of the others are wide against it
        internal static DMesh3[] FanCylZ(int n, double cluster) => FanCylZ(n, cluster, 0.02);

        // arc: the arc of the cluster in rad
        internal static DMesh3[] FanCylZ(int n, double cluster, double arc)
        {
            var a = new DMesh3();
            double h = 0.8f;
            int bc = a.AppendVertex(new Vector3d(0, 0, 0)), tc = a.AppendVertex(new Vector3d(0, 0, h));
            var lo = new int[n];
            var hi = new int[n];
            for (int i = 0; i < n; ++i) {
                int nc = (int)(cluster * n);
                double ang = cluster <= 0 ? 2 * Math.PI * i / n : i < nc ? arc * i / nc : arc + (2 * Math.PI - arc) * (i - nc) / (n - nc);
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

        // a fan whose rim is clustered: 60 % of its vertices in 0.02 rad, so that most wedges are wide against the median. The
        // listing of a star's neighbours is output-sensitive (width classes): the triangles visited grow with n, not with n^2 (the
        // listing scanned every wedge wider than 8 median widths at each query: 51 s at n = 20000, master 11.7 s). The run at n = 2000
        // is master's run (hash, evaluations, exact tests of master at 7a64699)
        [Fact]
        public void AClusteredFan_VisitsOnlyTheWedgesNearTheQuery_AndIsMastersRun()
        {
            long[] visits = new long[2];
            int k = 0;
            foreach (int n in new[] { 500, 2000 }) {
                DMesh3[] m = FanCylZ(n, 0.6);
                var b = new ExactMeshBoolean(m[0], m[1], ExactMeshBoolean.Operations.Union);
                Assert.True(b.Compute(), b.Error);
                Assert.False(b.Rounding.EvaluationLimitReached);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(b.Result));
                Assert.Equal(0, b.Rounding.HubIndexFallbacks);
                visits[k++] = b.Rounding.StarVisits;
                if (n == 2000) {
                    Assert.Equal("4624742B694F78868C88A02CA2E6D7E2", MeshRoundingRepairPartnerListsTests.Hash(b.Result));
                    Assert.Equal(4000L, b.Rounding.Evaluations);
                    // (#2764: the pairs that are proven apart get no exact test)
                    Assert.Equal(107902L, b.Rounding.ExactPairTests + b.Rounding.FarPairs);
                }
            }
            // (4 times the size: about 4 times the visits; the scan of the wide ones is 16 times)
            Assert.True(visits[1] < 8 * visits[0], $"{visits[0]} visits at n = 500, {visits[1]} at n = 2000");
        }

        // the cluster below the median (45 % of the rim in 0.01 rad): the median wedge is one of the evenly spread ones, and the classes
        // must still start at the narrowest wedges, or every query near the cluster scans all of it (class 0 up to 8 median widths held the
        // whole cluster: 3.4 times the visits for twice the size, 33.6 s against master's 22.2 s at n = 30000)
        [Fact]
        public void AFanWithTheClusterBelowTheMedian_VisitsOnlyTheWedgesNearTheQuery()
        {
            long[] visits = new long[2];
            int k = 0;
            foreach (int n in new[] { 1000, 2000 }) {
                DMesh3[] m = FanCylZ(n, 0.45, 0.01);
                var b = new ExactMeshBoolean(m[0], m[1], ExactMeshBoolean.Operations.Union);
                Assert.True(b.Compute(), b.Error);
                Assert.False(b.Rounding.EvaluationLimitReached);
                Assert.Equal(0, b.Rounding.HubIndexFallbacks);
                visits[k++] = b.Rounding.StarVisits;
            }
            // (twice the size: about twice the visits; a scan of the cluster per query is four times)
            Assert.True(visits[1] < 3 * visits[0], $"{visits[0]} visits at n = 1000, {visits[1]} at n = 2000");
        }

        // the identity claim against master (class 15 of REVIEW_CHECKLIST), not against this change's own switch-off path: the result hash,
        // the evaluations and the exact tests were recorded on master (7a64699, with the early exit of #2500 on and off) for these inputs, none of which reaches the budget
        [Theory]
        [InlineData(300, "Union", "CC1DFD3FCEA9320C2891D7C89B42C7FA", 600L, 14422L, false)]
        [InlineData(300, "Difference", "E3B0C44298FC1C149AFBF4C8996FB924", 0L, 0L, false)]
        [InlineData(300, "Difference", "E3B0C44298FC1C149AFBF4C8996FB924", 300L, 183094L, true)]
        [InlineData(700, "Union", "DA21B3B203462D4F2175D5FAAC8DE127", 1400L, 33195L, false)]
        [InlineData(700, "Union", "DA21B3B203462D4F2175D5FAAC8DE127", 1400L, 33195L, true)]
        [InlineData(1000, "Union", "79FACB4786C9E629E996480D0802E48D", 2000L, 47241L, false)]
        [InlineData(700, "Intersection", "B1CBB6FE86F6B6571E25172589190BB7", 0L, 0L, false)]
        public void WhereTheBudgetIsNotReached_TheRunIsMastersRun(int n, string op, string hash, long evaluations, long exactTests, bool noEarlyExit)
        {
            DMesh3[] m = FanCylZ(n);
            var b = new ExactMeshBoolean(m[0], m[1], (ExactMeshBoolean.Operations)Enum.Parse(typeof(ExactMeshBoolean.Operations), op));
            MeshRoundingRepair.NoEarlyDoomedExitOnThisThread = noEarlyExit;
            MeshRoundingRepair.NoFarPairsOnThisThread = true; // (#2764: master's exact tests; without it the same edits with fewer, below)
            try { Assert.True(b.Compute(), b.Error); } finally { MeshRoundingRepair.NoEarlyDoomedExitOnThisThread = MeshRoundingRepair.NoFarPairsOnThisThread = false; }
            Assert.False(b.Rounding.EvaluationLimitReached);
            Assert.Equal(hash, MeshRoundingRepairPartnerListsTests.Hash(b.Result));
            Assert.Equal(evaluations, b.Rounding.Evaluations);
            Assert.Equal(exactTests, b.Rounding.ExactPairTests);
            MeshRoundingRepair.NoEarlyDoomedExitOnThisThread = noEarlyExit;
            try { Assert.True(b.Compute(), b.Error); } finally { MeshRoundingRepair.NoEarlyDoomedExitOnThisThread = false; }
            Assert.Equal(hash, MeshRoundingRepairPartnerListsTests.Hash(b.Result));
            Assert.Equal(evaluations, b.Rounding.Evaluations);
            Assert.Equal(exactTests, b.Rounding.ExactPairTests + b.Rounding.FarPairs);
        }
    }
}
