using System;
using System.Linq;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    // The diagnostic counters of the evaluations that MeshRoundingRepair.improves rejects on the count (newI > oldI: the added
    // triangles' intersections pass the removed ones'): CountRejections, the exact tests of their new side, the fewest tests that can
    // reach that exit (oldI + 1) and the ratio histogram. They bound lever 4a of docs/internal/research/ROUNDING_BUDGET_LEVERS_2026-12.md
    // (the old partners first) and change nothing: the result, the evaluations and the effort are the counters' own business only
    public class MeshRoundingRepairCountRejectionTests
    {
        // a bumpy blob (as BooleanComparison's RoundingAB) and its copy shifted by 2 ulps of |x| + 1 in x: the union leaves
        // intersections and slivers that the rounding repairs, some evaluations rejected on the count
        internal static DMesh3[] ShiftedBlob(int edgeVertices)
        {
            DMesh3 a = new Sphere3Generator_NormalizedCube() { EdgeVertices = edgeVertices, Radius = 1 }.Generate().MakeDMesh();
            foreach (int v in a.VertexIndices()) {
                Vector3d p = a.GetVertex(v).Normalized;
                double s = 1 + 0.2 * Math.Sin(5 * p.x + 0.3) * Math.Sin(6 * p.y + 0.7) * Math.Sin(7 * p.z + 1.1);
                a.SetVertex(v, p * s);
            }
            DMesh3 b = new DMesh3(a);
            foreach (int v in b.VertexIndices()) {
                Vector3d p = b.GetVertex(v);
                double x = Math.Abs(p.x) + 1;
                p.x += 2 * (BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(x) + 1) - x);
                b.SetVertex(v, p);
            }
            return new[] { a, b };
        }

        [Fact]
        public void TheCountersOfTheShiftedBlobUnionArePinnedAndConsistent()
        {
            DMesh3[] m = ShiftedBlob(16);
            var op = new ExactMeshBoolean(m[0], m[1], Ops.Union);
            Assert.True(op.Compute(), op.Error);
            Assert.True(op.RoundingClean);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result));
            MeshRoundingRepair r = op.Rounding;
            // (pinned: the repair is deterministic; a change of these numbers is a change of the evaluations or of the counters. Re-pinned
            // after #2373 (zip_strip, #2355), which changed this run by one evaluation; and for the tie exit with the old partners first:
            // the same evaluations and result, 2 ties now rejected at the tie exit count as rejections on the count (35, not 33), and 31
            // exact tests fewer; and for the last blockers first, #3384: the same evaluations, rejections and result, 133 exact tests fewer;
            // and for the pairs proven apart, #2764: the same evaluations, rejections and result, 1616 exact tests fewer)
            Assert.Equal(876, r.Evaluations);
            Assert.Equal(26038, r.ExactPairTests);
            Assert.Equal(1617, r.FarPairs);      // (one of them after an early exit before)
            Assert.Equal(35, r.CountRejections);
            Assert.Equal(512, r.CountRejectionTests);
            Assert.Equal(39, r.CountRejectionFewestTests);
            Assert.Equal(new long[] { 9, 2, 6, 5, 12, 1 }, r.CountRejectionRatios);
            // (every rejection in one bin; at least oldI + 1 tests each; the tests are new-side tests of the run)
            Assert.Equal(r.CountRejections, r.CountRejectionRatios.Sum());
            Assert.True(r.CountRejectionTests >= r.CountRejectionFewestTests);
            Assert.True(r.CountRejectionTests <= r.ExactPairTests - r.ExactPairTestsOld);
        }

        // Compute twice on one instance: the counters are reset per Apply, so the second run gives the same numbers, not the sum
        [Fact]
        public void TheCountersAreResetPerApply()
        {
            DMesh3[] m = ShiftedBlob(16);
            var op = new ExactMeshBoolean(m[0], m[1], Ops.Union);
            Assert.True(op.Compute(), op.Error);
            long rej = op.Rounding.CountRejections, tests = op.Rounding.CountRejectionTests;
            long[] ratios = op.Rounding.CountRejectionRatios.ToArray();
            string hash = MeshRoundingRepairPartnerListsTests.Hash(op.Result);
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(hash, MeshRoundingRepairPartnerListsTests.Hash(op.Result));
            Assert.Equal(rej, op.Rounding.CountRejections);
            Assert.Equal(tests, op.Rounding.CountRejectionTests);
            Assert.Equal(ratios, op.Rounding.CountRejectionRatios);
        }

        // Apply twice on one MeshRoundingRepair (the union rounded without the repair, then repaired): the counters are reset per Apply,
        // so the second run on a fresh copy gives the same numbers, not their sum
        [Fact]
        public void TheCountersAreResetPerApplyOfOneInstance()
        {
            DMesh3[] m = ShiftedBlob(16);
            var op = new ExactMeshBoolean(m[0], m[1], Ops.Union) { SafeRounding = false };
            Assert.True(op.Compute(), op.Error);
            var r = new MeshRoundingRepair(new DMesh3(op.Result));
            r.Apply();
            long rej = r.CountRejections, tests = r.CountRejectionTests, fewest = r.CountRejectionFewestTests;
            long[] ratios = r.CountRejectionRatios.ToArray();
            Assert.True(rej > 0);
            r.Mesh = new DMesh3(op.Result);
            r.Apply();
            Assert.Equal(rej, r.CountRejections);
            Assert.Equal(tests, r.CountRejectionTests);
            Assert.Equal(fewest, r.CountRejectionFewestTests);
            Assert.Equal(ratios, r.CountRejectionRatios);
        }

        // the #1630 fans: their rejections are the degenerate and orientation checks, none on the count (lever 4a cannot help there)
        [Fact]
        public void TheFansHaveNoRejectionOnTheCount()
        {
            DMesh3[] m = MeshRoundingRepairPartnerListsTests.ShiftedCylinder(240);
            var op = new ExactMeshBoolean(m[0], m[1], Ops.Union);
            Assert.True(op.Compute(), op.Error);
            Assert.True(op.RoundingClean);
            Assert.True(op.Rounding.Evaluations > 0);
            Assert.Equal(0, op.Rounding.CountRejections);
            Assert.Equal(0, op.Rounding.CountRejectionTests);
        }
    }
}
