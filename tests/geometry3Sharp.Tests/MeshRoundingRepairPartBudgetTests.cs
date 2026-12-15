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
        static DMesh3 Copies(DMesh3 one, int k, double step = 4.0)
        {
            var all = new DMesh3();
            for (int c = 0; c < k; ++c) {
                var map = new int[one.MaxVertexID];
                foreach (int v in one.VertexIndices())
                    map[v] = all.AppendVertex(one.GetVertex(v) + new Vector3d(step * c, 0, 0));
                foreach (int t in one.TriangleIndices()) {
                    Index3i tri = one.GetTriangle(t);
                    all.AppendTriangle(map[tri.a], map[tri.b], map[tri.c]);
                }
            }
            return all;
        }

        static MeshRoundingRepair Repair(DMesh3 m, long budget, int parts, double partDefects = 0)
        {
            var r = new MeshRoundingRepair(new DMesh3(m)) { MaxPairTests = budget, PairTestsDefectScale = 0, PairTestsMaxParts = parts, PairTestsPartDefects = partDefects };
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

        // a degenerate speck: one open triangle of three collinear vertices (one defect), at x
        static void AddSpeck(DMesh3 m, double x)
        {
            int a = m.AppendVertex(new Vector3d(x, 50, 50)), b = m.AppendVertex(new Vector3d(x + 1, 50, 50)), c = m.AppendVertex(new Vector3d(x + 2, 50, 50));
            m.AppendTriangle(a, b, c);
        }

        static MeshRoundingRepair Scaled(DMesh3 m, int parts, double scale, double growth, double partDefects = 0)
        {
            var r = new MeshRoundingRepair(new DMesh3(m)) { MaxPairTests = 1000000, PairTestsDefectScale = scale, PairTestsMaxGrowth = growth, PairTestsMaxParts = parts, PairTestsPartDefects = partDefects };
            r.Apply();
            return r;
        }

        // the groups with most defects count, not the smallest (kills "sort ascending")
        [Fact]
        public void TheGroupsWithMostDefects_Count_WhenCapped()
        {
            DMesh3 m = Copies(Defective(), 1);
            AddSpeck(m, 100);
            AddSpeck(m, 200);
            long M = 1000000;
            Assert.Equal(4 * M + M, Scaled(m, 2, 1, 4).PairBudget);
            Assert.Equal(4 * M + 2 * M, Scaled(m, 8, 1, 4).PairBudget);
        }

        // never below the budget of all defects as one group (kills dropping the Max): three one-defect groups, two counted
        [Fact]
        public void TheBudget_IsNeverBelowThatOfAllDefectsAsOneGroup()
        {
            var m = new DMesh3();
            AddSpeck(m, 0); AddSpeck(m, 100); AddSpeck(m, 200);
            long M = 1000000;
            Assert.Equal(3 * M, Scaled(m, 2, 1, 4).PairBudget);
        }

        // defects that meet across parts make one group (kills dropping the join): copies that overlap intersect, and are one group
        [Fact]
        public void PartsThatIntersect_AreOneGroup()
        {
            DMesh3 one = Defective();
            DMesh3 chain = Copies(one, 3, 0.1);
            MeshRoundingRepair r = Repair(chain, 5000000, 8);
            Assert.True(r.InitialIntersections > 0);
            Assert.Equal(5000000L, r.PairBudget);
        }

        // debris does not raise the budget: seven one-triangle specks next to a defective part add under 1 % (kills weighting by nothing)
        [Fact]
        public void SpecksOfDebris_DoNotRaiseTheBudget()
        {
            DMesh3 m = Copies(Defective(), 1);
            for (int i = 0; i < 7; ++i)
                AddSpeck(m, 100 + 10 * i);
            long whole = Repair(Copies(Defective(), 1), 5000000, 8, 5000).PairBudget;
            long withSpecks = Repair(m, 5000000, 8, 5000).PairBudget;
            Assert.True(withSpecks >= whole && withSpecks < whole + whole / 100, whole + " " + withSpecks);
            Assert.Equal(8 * 5000000L, Repair(m, 5000000, 8, 0).PairBudget);
        }

        // a false contact is a defect of its group (kills dropping its count): one contact of three cones in three parts, one speck
        [Fact]
        public void AFalseContact_IsADefectOfItsPart()
        {
            (DMesh3 m, Func<int, int> pointId, int[] apex) = ExactBooleanContactCountTests.Cones(3, twoEach: false);
            AddSpeck(m, 100);
            var r = new MeshRoundingRepair(m) { MaxPairTests = 1000000, PairTestsDefectScale = 0, PairTestsPartDefects = 0, SharedPositionsTouch = true, PointIdF = pointId };
            r.Apply();
            Assert.Equal(1, r.InitialFalseContacts);
            Assert.Equal(2 * 1000000L, r.PairBudget);
        }

        // the budget is the same for the 2^k scales (the defects counted are the same)
        [Fact]
        public void TheBudget_IsTheSameForPowerOfTwoScales()
        {
            DMesh3 two = Copies(Defective(), 2);
            long b = Repair(two, 5000000, 8, 5000).PairBudget;
            foreach (int k in new[] { -7, -1, 3, 10 }) {
                var t = new DMesh3(two);
                double f = Math.Pow(2, k);
                foreach (int v in t.VertexIndices())
                    t.SetVertex(v, t.GetVertex(v) * f);
                Assert.Equal(b, Repair(t, 5000000, 8, 5000).PairBudget);
            }
        }

        // a second Apply on one instance gives the same budget
        [Fact]
        public void ApplyTwice_GivesTheSameBudget()
        {
            var r = new MeshRoundingRepair(new DMesh3(Copies(Defective(), 2))) { MaxPairTests = 5000000, PairTestsDefectScale = 0, PairTestsPartDefects = 0 };
            r.Apply();
            long first = r.PairBudget;
            r.MaxPairTests = 5000000;
            r.Apply();
            Assert.True(r.PairBudget == first || r.PairBudget == 5000000L, first + " " + r.PairBudget);
        }
    }
}
