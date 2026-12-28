using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3379 (docs/internal/design/SAFE_ROUNDING.md section 9.3): sheets crossed in an edge where the solid touches itself that no move of one position puts right. Several
    /// points around it are moved at once, small moves first; where that is not enough, the exact result is repaired again without the edits that cross sheets. The cases are
    /// steps of chains of Booleans of small solids (RoundingCrossedContactRefusalTests.Chain), found by a search
    /// </summary>
    public class RoundingCrossedContactCureTests
    {
        static ExactMeshBoolean Run(int seed, int step, Action<ExactMeshBoolean> set = null, double f = 1)
        {
            (DMesh3 a, DMesh3 b, Ops op) = RoundingCrossedContactRefusalTests.Chain(seed, step);
            var x = new ExactMeshBoolean(BooleanFuzzShapes.Map(a, p => p * f), BooleanFuzzShapes.Map(b, p => p * f), op);
            set?.Invoke(x);
            Assert.True(x.Compute(), x.Error);
            return x;
        }

        static long Retry(ExactMeshBoolean x) { return x.Counts.TryGetValue("rounding_crossed_retries", out long run) ? run : 0; }

        // nothing crosses, also not in an edge, judged without the repair's own tests: the order around the edges in rational numbers, and the exact union of the result with itself is the result
        static void AssertRight(ExactMeshBoolean x)
        {
            Assert.True(x.RoundingClean);
            Assert.Equal(0, x.Rounding.RemainingCrossedContacts);
            Assert.Equal(0, ContactEdgeOrder.WrongEdges(x.Result));
            Assert.Equal("", BooleanOracle.CleanReason(x.Result));
            Assert.True(x.Rounding.MaxDrift <= x.Rounding.MaxLength);
            var self = new ExactMeshBoolean(new[] { new DMesh3(x.Result) }, w => w[0] > 0) { SafeRounding = false, ComputeExactVertices = true };
            Assert.True(self.Compute(), self.Error);
            Assert.Equal("", SurfaceFingerprint.Difference(SurfaceFingerprint.Of(self.Result, self.ResultExactVertices), SurfaceFingerprint.Of(x.Result)));
        }

        /// <summary>
        /// run: 0 the first repair cures it, 1 to 4 a repair that crosses no sheets, by its edit order, 5 the longer walk. drift: the largest part of the bound that it may use, where the cure is a small one
        /// </summary>
        [Theory]
        [InlineData(20612, 2, 0, 1e-3)]     // the first known case
        [InlineData(190814, 4, 0, 0.05)]    // four crossed edges
        [InlineData(190679, 2, 0, 1e-3)]    // three that share corners
        [InlineData(144916, 5, 0, 0.05)]    // a degenerate triangle beside them
        [InlineData(465628, 5, 1, 1e-2)]    // crossed by an edit of the repair
        [InlineData(1186334, 4, 1, 1e-2)]   // the same with every edit order
        [InlineData(105078, 5, 2, 1)]       // after a first repair that leaves a degenerate triangle
        [InlineData(1007356, 7, 5, 1e-2)]
        public void AResultLeftCrossed_IsCured(int seed, int step, int run, double drift)
        {
            ExactMeshBoolean without = Run(seed, step, x => x.RoundingConflictSearch = false);
            Assert.False(without.RoundingClean);
            Assert.True(ContactEdgeOrder.WrongEdges(without.Result) > 0);

            ExactMeshBoolean x = Run(seed, step);
            AssertRight(x);
            Assert.Equal(run, Retry(x));
            Assert.True(x.Rounding.MaxDrift <= drift * x.Rounding.MaxLength, "drift " + x.Rounding.MaxDrift / x.Rounding.MaxLength);
            double volume = BooleanOracle.Volume(Run(seed, step, y => y.SafeRounding = false).Result);
            Assert.InRange(BooleanOracle.Volume(x.Result), volume * (1 - 1e-4), volume * (1 + 1e-4));

            // the same again on one instance, and at 2^k scales, bit for bit
            DMesh3 first = x.Result;
            Assert.True(x.Compute());
            Assert.Equal("", BooleanFuzzCheck.SameBits(first, x.Result, 1));
            foreach (double f in new[] { 1024.0, 1.0 / 4096 })
                Assert.Equal("", BooleanFuzzCheck.SameBits(first, Run(seed, step, null, f).Result, f));
            AssertRight(Run(seed, step, y => y.StrictRounding = true));
        }

        /// <summary> with the caller's own retries the cure comes last, also after a first repair that left a degenerate triangle </summary>
        [Theory]
        [InlineData(20612, 2)]
        [InlineData(144916, 5)]
        [InlineData(465628, 5)]
        public void WithRetriesOfTheCaller_ItIsCuredToo(int seed, int step)
        {
            AssertRight(Run(seed, step, x => { x.StrictRounding = true; x.RoundingRetryOrders = 3; }));
            AssertRight(Run(seed, step, x => { x.StrictRounding = true; x.RoundingLastOrders = 3; }));
        }

        /// <summary> solids that touch themselves and need no cure: the same with and without it, bit for bit </summary>
        [Fact]
        public void ACleanResult_IsTheSame()
        {
            int touching = 0;
            foreach (int seed in Enumerable.Range(0, 200)) {
                (DMesh3 a, DMesh3 b, Ops op) = RoundingCrossedContactRefusalTests.Chain(seed, 2);
                ExactMeshBoolean[] x = new bool?[] { false, null }.Select(s => new ExactMeshBoolean(new DMesh3(a), new DMesh3(b), op) { RoundingConflictSearch = s }).ToArray();
                Assert.True(x[0].Compute() && x[1].Compute());
                if (x[0].RoundingClean == false) continue;
                if (x[0].NonManifoldEdges > 0) ++touching;
                Assert.Equal("", BooleanFuzzCheck.SameBits(x[0].Result, x[1].Result, 1));
                Assert.Equal(0, Retry(x[1]) + x[1].Rounding.OpenEdgePairTests);
            }
            Assert.InRange(touching, 10, 200);
        }

        /// <summary> no work left for the search: the edges are still counted, and the result is not clean </summary>
        [Fact]
        public void AtItsWorkLimit_WhatIsLeftIsReported()
        {
            ExactMeshBoolean x = Run(20612, 2, y => y.RoundingConflictSearch = false), exact = Run(20612, 2, y => y.SafeRounding = false);
            foreach ((long limit, bool cured) in new[] { (0L, false), (100L, false), (2000000L, true) }) {
                MeshRoundingRepair r = Repair(x, new DMesh3(exact.Result));
                r.CrossedContactMaxPairTests = limit;
                Assert.Equal(cured, r.Apply());
                Assert.Equal(cured ? 0 : 2, r.RemainingCrossedContacts);
                Assert.Equal(cured ? 0 : 2, ContactEdgeOrder.WrongEdges(r.Mesh));
                Assert.InRange(r.OpenEdgePairTests, 0, limit + 1000);
            }
        }

        // the repair of the exact result m with the settings of the one in x, and the cure
        static MeshRoundingRepair Repair(ExactMeshBoolean x, DMesh3 m)
        {
            MeshRoundingRepair r = ExactMeshBoolean.retry_repair(m, x.Rounding, 0, false);
            r.CureCrossedContacts = true;
            return r;
        }

        /// <summary> rounded without an edit these results are not crossed: an edit does it, in each of the edit orders, and none does with RefuseCrossingEdits </summary>
        [Fact]
        public void ARepairThatRefusesCrossingEdits_CrossesNothing()
        {
            ExactMeshBoolean x = Run(1186334, 4, y => y.RoundingConflictSearch = false), exact = Run(1186334, 4, y => y.SafeRounding = false);
            Assert.Equal(0, ContactEdgeOrder.WrongEdges(exact.Result));
            for (int order = 0; order < 4; ++order)
                foreach (bool refuse in new[] { false, true }) {
                    MeshRoundingRepair r = ExactMeshBoolean.retry_repair(new DMesh3(exact.Result), x.Rounding, order, false);
                    r.RefuseCrossingEdits = refuse;
                    Assert.Equal(refuse, r.Apply());
                    Assert.Equal(refuse, r.InitialCrossedContacts == 0);
                    Assert.Equal(refuse, ContactEdgeOrder.WrongEdges(r.Mesh) == 0);
                }
        }

        /// <summary> a point at an open edge stays where it is, as in every repair without RoundingLeftoverCure </summary>
        [Fact]
        public void PointsAtOpenEdges_Stay()
        {
            ExactMeshBoolean x = Run(20612, 2, y => y.RoundingConflictSearch = false), exact = Run(20612, 2, y => y.SafeRounding = false);
            Func<int, int> ids = x.Rounding.PointIdF;
            MeshRoundingRepair free = Repair(x, new DMesh3(exact.Result));
            Assert.True(free.Apply());
            int moved = 0;
            foreach (int v in exact.Result.VertexIndices().Where(v => free.Mesh.IsVertex(v) && free.Mesh.GetVertex(v) != exact.Result.GetVertex(v))) {
                // (a loose triangle that has this point as a corner and leaves the solid there)
                var with = new DMesh3(exact.Result);
                Vector3d p = with.GetVertex(v), away = (p - with.CachedBounds.Center).Normalized;
                int c = with.AppendVertex(p);
                with.AppendTriangle(c, with.AppendVertex(p + 3 * away), with.AppendVertex(p + 3 * away + away.UnitCross(Vector3d.AxisZ)));
                MeshRoundingRepair r = Repair(x, with);
                r.PointIdF = w => w == c ? ids(v) : w > c ? -1 : ids(w);
                r.Apply();
                ++moved;
                Assert.Equal(p, r.Mesh.GetVertex(c));
            }
            Assert.True(moved > 0);
        }

        /// <summary>
        /// SolidBooleanPipeline: a call that one of its steps answers keeps its route and its result; without those steps the cure is the last one
        /// </summary>
        [Theory]
        [InlineData(20612, 2)]
        [InlineData(465628, 5)]
        public void ThePipeline_UsesItLast(int seed, int step)
        {
            (DMesh3 a, DMesh3 b, Ops op) = RoundingCrossedContactRefusalTests.Chain(seed, step);
            var full = new SolidBooleanPipeline(new DMesh3(a), new DMesh3(b), op) { RepairOnRefusal = false };
            Assert.True(full.Compute(), full.Error);
            Assert.Contains(full.Report.Route, s => s.Name == "Grid");
            Assert.DoesNotContain(full.Report.Route, s => s.Name == "CrossedContacts");

            var bare = new SolidBooleanPipeline(new DMesh3(a), new DMesh3(b), op) { RepairOnRefusal = false, AutomaticSteps = SolidBooleanPipeline.AutomaticStepModes.None };
            DMesh3 first = null;
            for (int again = 0; again < 2; ++again) {
                Assert.True(bare.Compute(), bare.Error);
                Assert.Equal("CrossedContacts", bare.Report.Route.Last().Name);
                Assert.DoesNotContain(bare.Report.Route, s => s.Name == "ConflictSearch");
                Assert.Equal(0, ContactEdgeOrder.WrongEdges(bare.Result));
                Assert.Equal("", BooleanOracle.CleanReason(bare.Result));
                Assert.Equal("", BooleanFuzzCheck.SameBits(first ??= bare.Result, bare.Result, 1));
            }
        }
    }
}
