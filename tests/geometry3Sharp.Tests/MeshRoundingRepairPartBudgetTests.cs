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

        static MeshRoundingRepair Repair(DMesh3 m, long budget, int parts, double partTris = 0)
        {
            var r = new MeshRoundingRepair(new DMesh3(m)) { MaxPairTests = budget, PairTestsDefectScale = 1e9, PairTestsMaxParts = parts, PairTestsPartTriangles = partTris };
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

        static MeshRoundingRepair Scaled(DMesh3 m, int parts, double scale, double growth, double partTris = 0)
        {
            var r = new MeshRoundingRepair(new DMesh3(m)) { MaxPairTests = 1000000, PairTestsDefectScale = scale, PairTestsMaxGrowth = growth, PairTestsMaxParts = parts, PairTestsPartTriangles = partTris };
            r.Apply();
            return r;
        }

        // the groups that add most count, not the smallest (kills "sort ascending"): big group 2 M (scale half its defects), specks M each
        [Fact]
        public void TheGroupsThatAddMost_Count_WhenCapped()
        {
            DMesh3 m = Copies(Defective(), 1);
            AddSpeck(m, 100);
            AddSpeck(m, 200);
            long M = 1000000;
            MeshRoundingRepair one = Scaled(Copies(Defective(), 1), 8, 1e9, 4);
            double scale = (one.InitialDegenerate + one.InitialIntersections) / 2.0;        // the big group gets 2 M
            long big = Scaled(Copies(Defective(), 1), 8, scale, 4).PairBudget;
            Assert.InRange(big, 2 * M - 1, 2 * M + 1);
            Assert.Equal(big + M, Scaled(m, 2, scale, 4).PairBudget);
            Assert.Equal(big + 2 * M, Scaled(m, 8, scale, 4).PairBudget);
        }

        // the ceiling of one group is the ceiling of the sum (MaxPairTests times PairTestsMaxGrowth): five defective parts do not get 5 M
        [Fact]
        public void TheSum_IsCappedAtTheOldCeiling()
        {
            DMesh3 five = Copies(Defective(), 5);
            Assert.Equal(4 * 1000000L, Scaled(five, 8, 1e9, 4).PairBudget);
            // (growth off: the budget cannot grow, with the parts neither)
            Assert.Equal(1 * 1000000L, Scaled(five, 8, 1e9, 1).PairBudget);
            Assert.Equal(1 * 1000000L, Scaled(five, 8, 0, 4).PairBudget);
            // (a ceiling that is not a number or cannot be held: no exception)
            Assert.Equal(1 * 1000000L, Scaled(five, 8, 1e9, double.NaN).PairBudget);
            Assert.Equal(5 * 1000000L, Scaled(five, 8, 1e9, double.PositiveInfinity).PairBudget);
            Assert.Equal(5 * 1000000L, Scaled(five, 8, 1e9, 1e30).PairBudget);
            // (a scale that cannot be reached turns the growth off as well; a budget that is not positive is returned as it is)
            Assert.Equal(1 * 1000000L, Scaled(five, 8, double.PositiveInfinity, 4).PairBudget);
            Assert.Equal(1 * 1000000L, Scaled(five, 8, 1e30, 4).PairBudget);
            foreach (long bad in new[] { 0L, -1L, long.MinValue }) {
                var rr = new MeshRoundingRepair(new DMesh3(five)) { MaxPairTests = bad, PairTestsDefectScale = 1e9, PairTestsMaxGrowth = double.PositiveInfinity, PairTestsPartTriangles = 0 };
                rr.Apply();
                Assert.Equal(bad, rr.PairBudget);
            }
        }

        // a part counts in proportion to its triangles, not its defects (kills weighting by defects): a strip of 1200 triangles with one degenerate one
        [Fact]
        public void APartCounts_ByItsTriangles()
        {
            DMesh3 m = Copies(Defective(), 1);
            int w = 600;
            var strip = new int[2 * (w + 1)];
            for (int i = 0; i <= w; ++i) {
                strip[2 * i] = m.AppendVertex(new Vector3d(100 + i, 0, 0));
                strip[2 * i + 1] = m.AppendVertex(new Vector3d(100 + i, 1, 0));
            }
            for (int i = 0; i < w; ++i) {
                m.AppendTriangle(strip[2 * i], strip[2 * i + 2], strip[2 * i + 3]);
                m.AppendTriangle(strip[2 * i], strip[2 * i + 3], strip[2 * i + 1]);
            }
            int c = m.AppendVertex(new Vector3d(98, 0, 0));
            m.AppendTriangle(strip[0], c, strip[2]);        // collinear: one degenerate triangle on the bottom edge
            long M = 1000000;
            // (1000 triangles and more: full share, so both parts add their M)
            Assert.Equal(2 * M, Scaled(m, 8, 1e9, 4, 1000).PairBudget);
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
            // the budget is set before the repair runs: a small one stops it early and shows the same groups
            MeshRoundingRepair r = Repair(chain, 1000, 8);
            Assert.True(r.InitialIntersections > 0);
            Assert.Equal(1000L, r.PairBudget);
        }

        // debris does not raise the budget: seven one-triangle specks next to a defective part add under 1 % (kills weighting by nothing)
        [Fact]
        public void SpecksOfDebris_DoNotRaiseTheBudget()
        {
            DMesh3 m = Copies(Defective(), 1);
            for (int i = 0; i < 7; ++i)
                AddSpeck(m, 100 + 10 * i);
            long whole = Repair(Copies(Defective(), 1), 5000000, 8, 1000).PairBudget;
            long withSpecks = Repair(m, 5000000, 8, 1000).PairBudget;
            Assert.True(withSpecks >= whole && withSpecks < whole + whole / 100, whole + " " + withSpecks);
            Assert.Equal(4 * 5000000L, Repair(m, 5000000, 8, 0).PairBudget);
        }

        // a false contact is a defect of every part it touches (kills dropping its count): one contact of three cones in three parts, one speck
        [Fact]
        public void AFalseContact_IsADefectOfItsPart()
        {
            (DMesh3 m, Func<int, int> pointId, int[] apex) = ExactBooleanContactCountTests.Cones(3, twoEach: false);
            AddSpeck(m, 100);
            var r = new MeshRoundingRepair(m) { MaxPairTests = 1000000, PairTestsDefectScale = 1e9, PairTestsPartTriangles = 0, SharedPositionsTouch = true, PointIdF = pointId };
            r.Apply();
            Assert.Equal(1, r.InitialFalseContacts);
            Assert.Equal(4 * 1000000L, r.PairBudget);   // three parts touch the contact, plus the speck
        }

        // the budget is the same for the 2^k scales (the defects counted are the same)
        [Fact]
        public void TheBudget_IsTheSameForPowerOfTwoScales()
        {
            DMesh3 two = Copies(Defective(), 2);
            long b = Repair(two, 5000000, 8, 1000).PairBudget;
            foreach (int k in new[] { -7, -1, 3, 10 }) {
                var t = new DMesh3(two);
                double f = Math.Pow(2, k);
                foreach (int v in t.VertexIndices())
                    t.SetVertex(v, t.GetVertex(v) * f);
                Assert.Equal(b, Repair(t, 5000000, 8, 1000).PairBudget);
            }
        }

        // a second Apply on one instance gives the budget of a fresh instance on the same mesh
        [Fact]
        public void ApplyTwice_GivesTheBudgetOfAFreshInstance()
        {
            DMesh3 start = Copies(Defective(), 2);
            var r = new MeshRoundingRepair(new DMesh3(start)) { MaxPairTests = 5000000, PairTestsDefectScale = 0, PairTestsPartTriangles = 0 };
            r.Apply();
            var mid = new DMesh3(r.Mesh);
            r.Apply();
            var fresh = new MeshRoundingRepair(mid) { MaxPairTests = 5000000, PairTestsDefectScale = 0, PairTestsPartTriangles = 0 };
            fresh.Apply();
            Assert.Equal(fresh.PairBudget, r.PairBudget);
        }

        static DMesh3 BoxPair(double x)
        {
            var all = new DMesh3();
            foreach (var (c, e) in new[] { (new Vector3d(x, 0, 0), 0.5), (new Vector3d(x + 0.3, 0.2, 0.1), 0.5) }) {
                var g = new TrivialBox3Generator { Box = new Box3d(c, new Vector3d(e, e, e)) };
                g.Generate();
                DMesh3 b = g.MakeDMesh();
                var map = new int[b.MaxVertexID];
                foreach (int v in b.VertexIndices()) map[v] = all.AppendVertex(b.GetVertex(v));
                foreach (int t in b.TriangleIndices()) { Index3i tr = b.GetTriangle(t); all.AppendTriangle(map[tr.a], map[tr.b], map[tr.c]); }
            }
            return all;
        }

        // parts whose only defects are intersecting pairs count (kills "pairs not counted"), and a group is as large as its parts together (kills "size of the
        // root part only"): two groups of two overlapping boxes (12 triangles each), a share of 20 triangles is reached by a pair of boxes, not by one
        [Fact]
        public void PartsWithOnlyIntersections_Count_AndAGroupHasTheSizeOfItsParts()
        {
            DMesh3 m = BoxPair(0);
            DMesh3 far = BoxPair(100);
            var map = new int[far.MaxVertexID];
            foreach (int v in far.VertexIndices()) map[v] = m.AppendVertex(far.GetVertex(v));
            foreach (int t in far.TriangleIndices()) { Index3i tr = far.GetTriangle(t); m.AppendTriangle(map[tr.a], map[tr.b], map[tr.c]); }
            MeshRoundingRepair r = Scaled(m, 8, 1e9, 4, 20);
            Assert.Equal(0, r.InitialDegenerate);
            Assert.True(r.InitialIntersections > 0);
            Assert.Equal(2 * 1000000L, r.PairBudget);
        }

        // the budget does not depend on how vertices and triangles are numbered
        [Fact]
        public void TheBudget_DoesNotDependOnTheNumbering()
        {
            DMesh3 m = Copies(Defective(), 2);
            AddSpeck(m, 100);
            long b = Repair(m, 5000000, 8, 1000).PairBudget;
            foreach (int seed in new[] { 1, 2, 3 }) {
                var rnd = new Random(seed);
                var vs = new List<int>(m.VertexIndices());
                var order = new List<int>(vs);
                for (int i = order.Count - 1; i > 0; --i) { int j = rnd.Next(i + 1); (order[i], order[j]) = (order[j], order[i]); }
                var map = new int[m.MaxVertexID];
                var p = new DMesh3();
                foreach (int v in order) map[v] = p.AppendVertex(m.GetVertex(v));
                var ts = new List<int>(m.TriangleIndices());
                for (int i = ts.Count - 1; i > 0; --i) { int j = rnd.Next(i + 1); (ts[i], ts[j]) = (ts[j], ts[i]); }
                foreach (int t in ts) { Index3i tr = m.GetTriangle(t); p.AppendTriangle(map[tr.c], map[tr.a], map[tr.b]); }
                Assert.Equal(b, Repair(p, 5000000, 8, 1000).PairBudget);
            }
        }

        // the cap takes the groups that add most, whatever their numbers (kills "rank by index"): a speck that comes first in the mesh must not take a place
        [Fact]
        public void TheCap_DoesNotTakeTheFirstNumberedGroup()
        {
            var withSpeck = new DMesh3();
            AddSpeck(withSpeck, 100);
            DMesh3 parts = Copies(Defective(), 2);
            var map = new int[parts.MaxVertexID];
            foreach (int v in parts.VertexIndices()) map[v] = withSpeck.AppendVertex(parts.GetVertex(v));
            foreach (int t in parts.TriangleIndices()) { Index3i tr = parts.GetTriangle(t); withSpeck.AppendTriangle(map[tr.a], map[tr.b], map[tr.c]); }
            Assert.Equal(Repair(parts, 5000000, 2, 1000).PairBudget, Repair(withSpeck, 5000000, 2, 1000).PairBudget);
        }
    }
}
