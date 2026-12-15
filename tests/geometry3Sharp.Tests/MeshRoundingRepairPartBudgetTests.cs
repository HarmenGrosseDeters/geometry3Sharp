using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2763: the pair-test budget of MeshRoundingRepair counts per part. Two disjoint copies of one defective mesh, each of which
    /// needs most of the budget alone, ran out of the shared budget together (PairTestsMaxParts 1 is the old behaviour).
    /// </summary>
    public class MeshRoundingRepairPartBudgetTests
    {
        // the unrepaired union of the fan cylinders (SafeRounding off: the result keeps the defects of the rounding)
        static DMesh3 Defective()
        {
            DMesh3[] m = MeshRoundingRepairFanCylinderTests.FanCylZ(240);
            var op = new ExactMeshBoolean(m[0], m[1], Ops.Union) { SafeRounding = false };
            Assert.True(op.Compute(), op.Error);
            return new DMesh3(op.Result);
        }

        // k copies, each moved by 4 along x (a power of two: the copies keep their bits)
        static DMesh3 Copies(DMesh3 one, int k)
        {
            var all = new DMesh3();
            for (int c = 0; c < k; ++c) {
                var map = new int[one.MaxVertexID];
                foreach (int v in one.VertexIndices())
                    map[v] = all.AppendVertex(one.GetVertex(v) + new Vector3d(4.0 * c, 0, 0));
                foreach (int t in one.TriangleIndices()) {
                    Index3i tri = one.GetTriangle(t);
                    all.AppendTriangle(map[tri.a], map[tri.b], map[tri.c]);
                }
            }
            return all;
        }

        static MeshRoundingRepair Repair(DMesh3 m, long budget, int parts)
        {
            var r = new MeshRoundingRepair(new DMesh3(m)) { MaxPairTests = budget, PairTestsDefectScale = 0, PairTestsMaxParts = parts };
            r.Apply();
            return r;
        }

        [Fact]
        public void TwoParts_EachNeedingMostOfTheBudget_FinishWithPerPartBudget()
        {
            DMesh3 one = Defective();
            long need = Repair(one, 5000000, 8).PairTests;
            Assert.True(need > 1000);
            long budget = need + need / 4;      // one part fits with 25 % to spare, two do not
            Assert.False(Repair(one, budget, 8).EvaluationLimitReached);
            DMesh3 two = Copies(one, 2);
            MeshRoundingRepair shared = Repair(two, budget, 1);
            Assert.True(shared.StoppedByPairTests, "the shared budget is expected to run out");
            MeshRoundingRepair perPart = Repair(two, budget, 8);
            Assert.False(perPart.StoppedByPairTests);
            Assert.False(perPart.EvaluationLimitReached);
            Assert.Equal(0, perPart.RemainingIntersections + perPart.RemainingDegenerate);
            Assert.Equal(2 * budget, perPart.PairBudget);
        }

        // one part holding all defects, or one group: the budget and the result are as before, bit for bit
        [Fact]
        public void OneGroup_IsUnchanged()
        {
            DMesh3 one = Defective();
            MeshRoundingRepair a = Repair(one, 5000000, 1), b = Repair(one, 5000000, 8);
            Assert.Equal(a.PairBudget, b.PairBudget);
            Assert.Equal(a.PairTests, b.PairTests);
            Assert.Equal(MeshRoundingRepairPartnerListsTests.Hash(a.Mesh), MeshRoundingRepairPartnerListsTests.Hash(b.Mesh));
            // a second, clean part adds no group
            DMesh3 withClean = Copies(one, 1);
            var box = new TrivialBox3Generator { Box = new Box3d(new Vector3d(100, 0, 0), new Vector3d(0.5, 0.5, 0.5)) };
            box.Generate();
            DMesh3 bm = box.MakeDMesh();
            var map = new int[bm.MaxVertexID];
            foreach (int v in bm.VertexIndices()) map[v] = withClean.AppendVertex(bm.GetVertex(v));
            foreach (int t in bm.TriangleIndices()) { Index3i tr = bm.GetTriangle(t); withClean.AppendTriangle(map[tr.a], map[tr.b], map[tr.c]); }
            Assert.Equal(a.PairBudget, Repair(withClean, 5000000, 8).PairBudget);
        }

        // the groups beyond PairTestsMaxParts add nothing
        [Fact]
        public void TheNumberOfParts_IsCapped()
        {
            DMesh3 one = Defective();
            DMesh3 three = Copies(one, 3);
            Assert.Equal(3 * 5000000L, Repair(three, 5000000, 8).PairBudget);
            Assert.Equal(2 * 5000000L, Repair(three, 5000000, 2).PairBudget);
        }
    }
}
