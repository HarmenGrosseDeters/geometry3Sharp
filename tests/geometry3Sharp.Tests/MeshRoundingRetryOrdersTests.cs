using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #2641: RoundingRetryOrders / MeshRoundingRepair.OrderVariant. The option is off by default and then changes nothing; every order variant is a correct repair
    public class MeshRoundingRetryOrdersTests
    {
        static DMesh3 Cube(double h, double x0 = 0)
        {
            var m = new DMesh3();
            for (int i = 0; i < 8; ++i) m.AppendVertex(new Vector3d(x0 + ((i & 1) == 0 ? -h : h), (i & 2) == 0 ? -h : h, (i & 4) == 0 ? -h : h));
            int[][] f = { new[]{0,2,1}, new[]{1,2,3}, new[]{4,5,6}, new[]{5,7,6}, new[]{0,1,4}, new[]{1,5,4}, new[]{2,6,3}, new[]{3,6,7}, new[]{0,4,2}, new[]{2,4,6}, new[]{1,3,5}, new[]{3,7,5} };
            foreach (var t in f) m.AppendTriangle(t[0], t[1], t[2]);
            return m;
        }

        [Fact]
        public void Defaults_AreOff()
        {
            Assert.Equal(0, new ExactMeshBoolean(new DMesh3(), new DMesh3(), ExactMeshBoolean.Operations.Union).RoundingRetryOrders);
            Assert.Equal(0, new MeshMiteredOffset().RepairRetryOrders);
            Assert.Equal(0, new MeshRoundingRepair(new DMesh3()).OrderVariant);
        }

        [Fact]
        public void RetryOption_DoesNotChangeASuccess()
        {
            // two overlapping cubes: the union is clean at once, so a retry never runs and the result is the same bit for bit
            var a = Cube(1.0); var b = Cube(1.0, 0.7);
            var off = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) { SafeRounding = true };
            var on = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) { SafeRounding = true, RoundingRetryOrders = 3 };
            Assert.True(off.Compute()); Assert.True(on.Compute());
            Assert.Equal(off.Result.TriangleCount, on.Result.TriangleCount);
            foreach (int v in off.Result.VertexIndices()) Assert.Equal(off.Result.GetVertex(v), on.Result.GetVertex(v));
            Assert.False(on.Counts.ContainsKey("rounding_retries"));
        }

        [Theory]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        public void EveryVariant_IsACleanRepairOfASimpleDefect(int variant)
        {
            // a cube with one vertex pulled onto an edge neighbour (a degenerate triangle): every edit order removes it and leaves a closed clean solid
            var m = Cube(1.0);
            m.SetVertex(1, m.GetVertex(0) + new Vector3d(1e-14, 0, 0));
            var r = new MeshRoundingRepair(m) { OrderVariant = variant };
            r.Apply();
            Assert.True(r.IsClean);
            Assert.True(m.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, checkSelfIntersections: true));
        }

        [Fact]
        public void Variants_AreDeterministic()
        {
            for (int variant = 1; variant <= 3; ++variant) {
                var results = new DMesh3[2];
                for (int k = 0; k < 2; ++k) {
                    var m = Cube(1.0);
                    m.SetVertex(1, m.GetVertex(0) + new Vector3d(1e-14, 0, 0));
                    new MeshRoundingRepair(m) { OrderVariant = variant }.Apply();
                    results[k] = m;
                }
                Assert.Equal(results[0].TriangleCount, results[1].TriangleCount);
                foreach (int v in results[0].VertexIndices()) Assert.Equal(results[0].GetVertex(v), results[1].GetVertex(v));
            }
        }

        // a cube and a slightly rotated smaller cube inside it: the exact union rounds into a few degenerate triangles; with the first repair handicapped
        // (MaxPasses 0) they are left, and StrictRounding makes that a RoundingNotClean refusal. k = 1 leaves 5, k = 6 leaves 6 (above the retry's limit of 5)
        static void Inputs(int k, out DMesh3 a, out DMesh3 b)
        {
            a = Cube(1.0); b = Cube(0.9);
            var rot = Quaterniond.AxisAngleR(new Vector3d(0.3, 0.5, 0.8).Normalized, 1e-7 * (k + 1));
            foreach (int v in b.VertexIndices()) b.SetVertex(v, rot * b.GetVertex(v) + new Vector3d(0.1 + 1e-9 * k, 0.0, 0.1));
        }

        static ExactMeshBoolean Union(int k, int retries, double scale = 1.0, int firstPasses = 0, int retryPasses = -1, long maxPairTests = 5000000)
        {
            Inputs(k, out var a, out var b);
            if (scale != 1.0) { foreach (int v in a.VertexIndices()) a.SetVertex(v, a.GetVertex(v) * scale); foreach (int v in b.VertexIndices()) b.SetVertex(v, b.GetVertex(v) * scale); }
            return UnionOf(a, b, retries, firstPasses, retryPasses, maxPairTests);
        }

        static ExactMeshBoolean UnionOf(DMesh3 a, DMesh3 b, int retries, int firstPasses = 0, int retryPasses = -1, long maxPairTests = 5000000)
        {
            return new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) {
                SafeRounding = true, StrictRounding = true, RoundingRetryOrders = retries, FirstRepairMaxPassesForTests = firstPasses,
                RetryMaxPassesForTests = retryPasses, RoundingMaxPairTests = maxPairTests,
                RoundingLeftoverCure = false
            };
        }

        [Fact]
        public void Retry_CleansARefusal_AndClaimsNoVertexNormals()
        {
            var off = Union(1, 0);
            Assert.False(off.Compute());
            Assert.Equal(ExactMeshBoolean.BooleanStatus.RoundingNotClean, off.Status);
            Assert.Equal(5, off.Rounding.RemainingDegenerate);
            var on = Union(1, 3);
            Assert.True(on.Compute());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(on.Result, checkSelfIntersections: true));
            Assert.True(on.Counts.ContainsKey("rounding_retries"));
            Assert.True(on.Counts["rounding_retries"] >= 1);
            Assert.False(on.Result.HasVertexNormals);      // (#4360: a boolean result claims none)
        }

        [Fact]
        public void Retry_ThatDoesNotClean_RestoresTheFirstRun()
        {
            var off = Union(1, 0);
            Assert.False(off.Compute());
            var on = Union(1, 3, retryPasses: 0);                  // every retry is handicapped too: all runs end with defects
            Assert.False(on.Compute());
            Assert.Equal(off.Status, on.Status);
            Assert.Equal(off.Error, on.Error);
            Assert.Equal(off.Rounding.RemainingDegenerate, on.Rounding.RemainingDegenerate);
            Assert.Equal(off.Rounding.InitialDegenerate, on.Rounding.InitialDegenerate);
            Assert.False(on.Counts.ContainsKey("rounding_retries"));
            Assert.Equal(3, on.RetryRunsForTests);                 // all three orders were tried
            Assert.Equal(0, on.Rounding.OrderVariant);             // and the first run's repair is the one kept
        }

        // #2978: an order that is clean without the conflict search is the result, also after an order that left a crossing (order 1 here, by the test's word); the search answers
        // only a call that every order fails, and only in the orders that it can change
        [Fact]
        public void Retry_WithTheConflictSearch_OnlyAfterEveryOrderFailedWithoutIt()
        {
            var on = Union(1, 3);
            on.RetryCrossingLeftForTests = 1 << 1;
            Assert.True(on.Compute(), on.Error);
            Assert.Equal(new[] { 1, 2 }, on.RetryOrdersForTests);
            Assert.False(on.Rounding.ConflictSearch);
            var off = Union(1, 3);
            off.RoundingConflictSearch = false;
            off.RetryCrossingLeftForTests = 1 << 1;
            Assert.True(off.Compute(), off.Error);
            Assert.Equal("", Invariance.Difference(off.Result, on.Result));
            // every order fails: the ones that left a crossing run again, with the search
            on = Union(1, 3, retryPasses: 0);
            on.RetryCrossingLeftForTests = (1 << 2) | (1 << 3);
            Assert.False(on.Compute());
            Assert.Equal(new[] { 1, 2, 3, -2, -3 }, on.RetryOrdersForTests);
            Assert.Equal(0, on.Rounding.OrderVariant);
            on = Union(1, 3);
            on.RetryCrossingLeftForTests = (1 << 1) | (1 << 2) | (1 << 3);
            Assert.True(on.Compute(), on.Error);
            Assert.Equal(new[] { 1, 2, 3, -1 }, on.RetryOrdersForTests);
            Assert.True(on.Rounding.ConflictSearch);
            Assert.Equal(1, on.Counts["rounding_retries"]);
            // not where the search is off
            off = Union(1, 3);
            off.RoundingConflictSearch = false;
            off.RetryCrossingLeftForTests = (1 << 1) | (1 << 2) | (1 << 3);
            Assert.False(off.Compute());
            Assert.Equal(new[] { 1, 2, 3 }, off.RetryOrdersForTests);
        }

        // #2978: the condition itself, without the test's word: every order of this input leaves a crossing or a contact, and only that lets one run again with the search
        [Fact]
        public void Retry_WithTheConflictSearch_ByTheDefectsThatAreLeft()
        {
            DMesh3 input = SafeRoundingDegenerateInputTests.Make(SafeRoundingDegenerateInputTests.Family.Cluster, 36, 3, 8);
            var off = new ExactMeshBoolean(input, new DMesh3(), ExactMeshBoolean.Operations.Union) { StrictRounding = true, RoundingRetryOrders = 3, RoundingConflictSearch = false };
            Assert.False(off.Compute());
            Assert.Equal(ExactMeshBoolean.BooleanStatus.RoundingNotClean, off.Status);
            Assert.Equal(new[] { 1, 2, 3 }, off.RetryOrdersForTests);
            var on = new ExactMeshBoolean(input, new DMesh3(), ExactMeshBoolean.Operations.Union) { StrictRounding = true, RoundingRetryOrders = 3 };
            Assert.True(on.Compute(), on.Error);
            Assert.Equal(1, on.Counts["rounding_retries"]);
            Assert.Equal(1, on.RetryOrdersForTests.Count(o => o < 0));
            Assert.True(on.RoundingClean);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(on.Result));
        }

        [Fact]
        public void NoRetry_AboveFiveDegenerateTriangles()
        {
            var off = Union(6, 0);
            Assert.False(off.Compute());
            Assert.Equal(6, off.Rounding.RemainingDegenerate);
            var on = Union(6, 3);
            Assert.False(on.Compute());
            Assert.False(on.Counts.ContainsKey("rounding_retries"));
            Assert.Equal(0, on.RetryRunsForTests);
            Assert.Equal(off.Error, on.Error);
        }

        [Fact]
        public void NoRetry_AfterTheEffortLimit()
        {
            var on = Union(1, 3, firstPasses: -1, maxPairTests: 1);
            Assert.False(on.Compute());
            Assert.True(on.Rounding.EvaluationLimitReached);
            Assert.InRange(on.Rounding.RemainingDegenerate, 1, 5);          // eligible by the count: only the limit stops the retry
            Assert.False(on.Counts.ContainsKey("rounding_retries"));
            Assert.Equal(0, on.RetryRunsForTests);
        }

        [Fact]
        public void Retry_IsScaleInvariant()
        {
            var one = Union(1, 3); Assert.True(one.Compute());
            foreach (double scale in new[] { 0.0009765625, 1024.0 }) {
                var other = Union(1, 3, scale: scale); Assert.True(other.Compute());
                Assert.Equal(one.Result.TriangleCount, other.Result.TriangleCount);
                Assert.Equal(one.Counts["rounding_retries"], other.Counts["rounding_retries"]);
                var a = one.Result; var b = other.Result;
                foreach (int v in a.VertexIndices()) Assert.Equal(a.GetVertex(v) * scale, b.GetVertex(v));
            }
        }

        [Fact]
        public void Retry_IsInvariantUnderSimilarities()
        {
            Inputs(1, out var a0, out var b0);
            var o0 = UnionOf(a0, b0, 3); Assert.True(o0.Compute());
            foreach (Similarity s in Similarity.All()) {
                var other = UnionOf(Invariance.Transformed(a0, s), Invariance.Transformed(b0, s), 3);
                var off = UnionOf(Invariance.Transformed(a0, s), Invariance.Transformed(b0, s), 0);
                bool ok = other.Compute(); off.Compute();
                if (s.IsExact) {
                    Assert.True(ok, s.ToString());
                    Assert.Equal("", Invariance.Difference(Invariance.Transformed(o0.Result, s), other.Result));
                    Assert.Equal(o0.Counts["rounding_retries"], other.Counts["rounding_retries"]);
                } else {
                    // other frames: the contract, not the bits. A success is clean and closed; the retry never turns a success of the plain run into a refusal
                    Assert.True(ok || !off.Status.Equals(ExactMeshBoolean.BooleanStatus.Success), s.ToString());
                    if (ok) {
                        Assert.Equal("", MeshRobustRepair.NotCleanReason(other.Result, checkSelfIntersections: true));
                        Assert.True(other.Result.IsClosed());
                    }
                    Assert.Equal(ok && other.Counts.ContainsKey("rounding_retries"), ok && other.Counts.ContainsKey("rounding_retries") && other.Counts["rounding_retries"] >= 1);
                }
            }
        }

        // a first repair that edits (MaxDisplacement 1e-9 moves 2 of 5 defects of k = 1) and still ends with 3 degenerate triangles; the retry has the ordinary displacement
        static ExactMeshBoolean PartlyRepaired(int retries, double retryDisplacement)
        {
            var op = Union(1, retries, firstPasses: -1);
            op.FirstRepairMaxDisplacementForTests = 1e-9; op.RetryMaxDisplacementForTests = retryDisplacement;
            return op;
        }

        [Fact]
        public void Retry_StartsFromTheSavedExactState_NotFromTheFirstRepairsResult()
        {
            var first = PartlyRepaired(0, -1); Assert.False(first.Compute());
            Assert.Equal(5, first.Rounding.InitialDegenerate);
            Assert.Equal(3, first.Rounding.RemainingDegenerate);
            Assert.True(first.Rounding.Collapses + first.Rounding.Flips + first.Rounding.Moves + first.Rounding.Zips > 0);   // it did edit
            var on = PartlyRepaired(3, 1e-5); Assert.True(on.Compute());
            Assert.True(on.Counts["rounding_retries"] >= 1);
            Assert.Equal(first.Rounding.InitialDegenerate, on.Rounding.InitialDegenerate);       // the retry saw the 5 defects of the exact result, not the 3 left by the first run
            Assert.Equal(first.Rounding.InitialIntersections, on.Rounding.InitialIntersections);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(on.Result, checkSelfIntersections: true));
        }

        [Fact]
        public void Retry_ThatIsBetterButNotClean_IsNotAccepted()
        {
            // the retries are limited to 1e-9 too (they remove more defects than the first run's 1e-10 limit, but do not finish): the first run stays
            var off = Union(1, 0, firstPasses: -1); off.FirstRepairMaxDisplacementForTests = 1e-10; Assert.False(off.Compute());
            var on = Union(1, 3, firstPasses: -1); on.FirstRepairMaxDisplacementForTests = 1e-10; on.RetryMaxDisplacementForTests = 1e-9;
            Assert.False(on.Compute());
            Assert.Equal(3, on.RetryRunsForTests);
            Assert.Equal(0, on.Rounding.OrderVariant);
            Assert.Equal(off.Rounding.RemainingDegenerate, on.Rounding.RemainingDegenerate);
            Assert.Equal(off.Error, on.Error);
            Assert.False(on.Counts.ContainsKey("rounding_retries"));
        }

        [Fact]
        public void AtMostThreeRetries_WhateverTheOption()
        {
            var on = Union(1, 10, retryPasses: 0);
            Assert.False(on.Compute());
            Assert.Equal(3, on.RetryRunsForTests);
        }

        [Fact]
        public void RetryRepair_CopiesEverySettingTheBooleanSets_AndOnlyTheOrderDiffers()
        {
            // the 14 settings ExactMeshBoolean gives its own repair (see the initializer in Compute()): each is set to a value that is not its default, and the retry must carry it
            var like = new MeshRoundingRepair(Cube(1.0)) {
                SharedPositionsTouch = true, FixedVertexF = v => false, FixedWhereCoarse = true, PointIdF = v => 5, ExactVertexF = v => true,
                UlpFactor = 3.5, AbsoluteTolerance = 1e-13, MaxDisplacement = 3e-7, DegenerateArea = 5e-17, DegenerateAreaDiagonal = 7.5, MaxPairTests = 1234567, PairTestsDefectScale = 777, PairTestsMaxGrowth = 3.25,
                KeepWhenEmptied = true, MaxPasses = 9
            };
            var retry = ExactMeshBoolean.retry_repair(new DMesh3(Cube(1.0)), like, 2, true);
            Assert.True(retry.ConflictSearch);
            Assert.False(ExactMeshBoolean.retry_repair(new DMesh3(Cube(1.0)), retry, 2, false).ConflictSearch);
            Assert.Equal(2, retry.OrderVariant);
            Assert.Equal(like.SharedPositionsTouch, retry.SharedPositionsTouch);
            Assert.Same(like.FixedVertexF, retry.FixedVertexF);
            Assert.Equal(like.FixedWhereCoarse, retry.FixedWhereCoarse);
            Assert.Same(like.PointIdF, retry.PointIdF);
            Assert.Same(like.ExactVertexF, retry.ExactVertexF);
            Assert.Equal(like.UlpFactor, retry.UlpFactor);
            Assert.Equal(like.AbsoluteTolerance, retry.AbsoluteTolerance);
            Assert.Equal(like.MaxDisplacement, retry.MaxDisplacement);          // not doubled, not reset (O9)
            Assert.Equal(like.DegenerateArea, retry.DegenerateArea);
            Assert.Equal(like.DegenerateAreaDiagonal, retry.DegenerateAreaDiagonal);
            Assert.Equal(like.MaxPairTests, retry.MaxPairTests);
            Assert.Equal(like.PairTestsDefectScale, retry.PairTestsDefectScale);
            Assert.Equal(like.PairTestsMaxGrowth, retry.PairTestsMaxGrowth);
            Assert.Equal(like.KeepWhenEmptied, retry.KeepWhenEmptied);          // (O8)
            Assert.Equal(new MeshRoundingRepair(Cube(1.0)).MaxPasses, retry.MaxPasses);   // the pass limit is the repair's own default, not the first run's
        }

        [Fact]
        public void AcceptedRetry_ChangesTheVolumeByAtMostItsDriftBound()
        {
            int checkedCases = 0;
            for (int k = 0; k < 8; ++k) {
                var raw = Union(k, 0, firstPasses: 0); raw.StrictRounding = false; Assert.True(raw.Compute());   // the exact union, rounded but not repaired
                var on = Union(k, 3); if (!on.Compute()) continue;
                if (!on.Counts.ContainsKey("rounding_retries")) continue;
                var va0 = MeshMeasurements.VolumeArea(raw.Result, raw.Result.TriangleIndices(), raw.Result.GetVertex);
                var va1 = MeshMeasurements.VolumeArea(on.Result, on.Result.TriangleIndices(), on.Result.GetVertex);
                Assert.True(Math.Abs(va1.x - va0.x) <= on.Rounding.MaxLength * va0.y * 1.01 + 1e-15, "k=" + k + " dV=" + (va1.x - va0.x));
                ++checkedCases;
            }
            Assert.True(checkedCases >= 1, "no accepted retry in the family");
        }

        [Fact]
        public void RetriedUnion_ReuseAndSerialEqualParallel()
        {
            var first = Union(1, 3); Assert.True(first.Compute());
            int runs = first.RetryRunsForTests; long retries = first.Counts["rounding_retries"];
            Assert.True(runs >= 1);
            DMesh3 ref0 = new DMesh3(first.Result);
            Assert.True(first.Compute());                                  // reuse: the same instance again
            Assert.Equal("", Invariance.Difference(ref0, first.Result));
            Assert.Equal(runs, first.RetryRunsForTests);
            Assert.Equal(retries, first.Counts["rounding_retries"]);
            var serial = Union(1, 3);
            bool prev = gParallel.SerialOnThisThread; gParallel.SerialOnThisThread = true;
            try { Assert.True(serial.Compute()); } finally { gParallel.SerialOnThisThread = prev; }
            Assert.Equal("", Invariance.Difference(ref0, serial.Result));
            Assert.Equal(retries, serial.Counts["rounding_retries"]);
        }

        [Fact]
        public void Eligibility_NeedsOnlyFewDegenerateTrianglesLeft()
        {
            MeshRoundingRepair Ok() { return new MeshRoundingRepair(new DMesh3()) { RemainingDegenerate = 3 }; }
            Assert.True(ExactMeshBoolean.retry_eligible(Ok()));
            var r = Ok(); r.RemainingIntersections = 1; Assert.False(ExactMeshBoolean.retry_eligible(r));
            r = Ok(); r.RemainingFalseContacts = 1; Assert.False(ExactMeshBoolean.retry_eligible(r));
            r = Ok(); r.RemainingDegenerate = 0; Assert.False(ExactMeshBoolean.retry_eligible(r));
            r = Ok(); r.RemainingDegenerate = 6; Assert.False(ExactMeshBoolean.retry_eligible(r));
            r = Ok(); r.EvaluationLimitReached = true; Assert.False(ExactMeshBoolean.retry_eligible(r));
            r = Ok(); r.ScaleDisparity = 1; Assert.False(ExactMeshBoolean.retry_eligible(r));
            r = Ok(); r.ScaleNotFinite = true; Assert.False(ExactMeshBoolean.retry_eligible(r));
            r = Ok(); r.OutsideRange = true; Assert.False(ExactMeshBoolean.retry_eligible(r));
        }

        [Fact]
        public void OrderVariant2_IsADifferentCollapseDirection()
        {
            int different = 0;
            for (int k = 0; k < 20; ++k) {
                var r = new DMesh3[2];
                for (int w = 0; w < 2; ++w) {
                    var pre = Union(k, 0, firstPasses: 0); pre.StrictRounding = false; pre.Compute();
                    var m = new DMesh3(pre.Result, false, MeshComponents.None);
                    new MeshRoundingRepair(m) { OrderVariant = w * 2 }.Apply();
                    r[w] = m;
                }
                if (r[0].TriangleCount != r[1].TriangleCount) ++different;
                else foreach (int v in r[0].VertexIndices()) if (!r[1].IsVertex(v) || r[0].GetVertex(v) != r[1].GetVertex(v)) { ++different; break; }
            }
            Assert.True(different >= 1, "variant 2 behaved like variant 0 everywhere");
        }

        [Fact]
        public void Variants_AreDifferentPaths()
        {
            // the refused first run is retried: variants 1 (largest first) and 2 (other collapse direction) give different clean results somewhere on the family;
            // a variant that behaved like 0 would give the same result as the first run everywhere
            int different = 0;
            for (int k = 0; k < 20; ++k) {
                var m0 = Union(k, 0, firstPasses: -1); m0.Compute();            // the ordinary repair (not handicapped)
                var m1 = Union(k, 1, firstPasses: 0, retryPasses: -1); m1.Compute();
                if (m0.Result != null && m1.Result != null && (m0.Result.TriangleCount != m1.Result.TriangleCount)) ++different;
            }
            Assert.True(different >= 1, "variant 1 gave the ordinary repair's result everywhere");
        }

        // the exposed-sliver input of MeshMiteredOffsetOracleTests (copied): the offset takes the two-mesh fallback
        static DMesh3 Folded()
        {
            double ulp = 5.5511151231257827e-17;
            var sa = new Vector3d(0.30, 0.35, 0.35); var sb = new Vector3d(0.30 + 1e-6, 0.35 + 3 * ulp, 0.35 - 3 * ulp); var sc = new Vector3d(0.30 + 5e-7, 0.35 + 2 * ulp, 0.35 - 2 * ulp);
            var m = new DMesh3();
            int p0 = m.AppendVertex(new Vector3d(0.25, 0.25, 0.25)), p1 = m.AppendVertex(new Vector3d(0.25, 0.45, 0.25)), p2 = m.AppendVertex(new Vector3d(0.25, 0.25, 0.45));
            int q0 = m.AppendVertex(new Vector3d(0.45, 0.25, 0.25)), q1 = m.AppendVertex(new Vector3d(0.45, 0.45, 0.25)), q2 = m.AppendVertex(new Vector3d(0.45, 0.25, 0.45));
            int isa = m.AppendVertex(sa), isb = m.AppendVertex(sb), isc = m.AppendVertex(sc);
            m.AppendTriangle(p0, p2, p1); m.AppendTriangle(q0, q1, q2); m.AppendTriangle(p0, p1, q1); m.AppendTriangle(p0, q1, q0); m.AppendTriangle(p0, q0, q2); m.AppendTriangle(p0, q2, p2);
            m.AppendTriangle(isa, isb, isc); m.AppendTriangle(p2, q2, isb); m.AppendTriangle(p2, isb, isa); m.AppendTriangle(q2, q1, isb); m.AppendTriangle(q1, isc, isb);
            m.AppendTriangle(q1, p1, isc); m.AppendTriangle(p1, isa, isc); m.AppendTriangle(p1, p2, isa);
            MeshEditor.Append(m, QuadBooleanScenarioShapes.Box(new Vector3d(-0.5, -0.5, -0.5), new Vector3d(-0.45, -0.45, -0.45), 1));
            MeshEditor.Append(m, QuadBooleanScenarioShapes.Box(new Vector3d(0.45, -0.5, 0.45), new Vector3d(0.5, -0.45, 0.5), 1));
            MeshEditor.Append(m, QuadBooleanScenarioShapes.Box(new Vector3d(-0.5, 0.45, -0.5), new Vector3d(-0.45, 0.5, -0.45), 1));
            return m;
        }

        [Fact]
        public void MeshMiteredOffset_PassesTheOptionToEveryBoolean()
        {
            // a concave L (two cubes, unioned) offset outward and inward, its open version (one face removed) double-sided, a closed input that overlaps itself (the self-union
            // site), an inside-out one, the exposed-sliver input (non-positive-polyhedron fallback) and a piece budget the pre-check cannot meet (the other Outward fallback)
            var l = new ExactMeshBoolean(Cube(1.0), Cube(1.0, 1.5), ExactMeshBoolean.Operations.Union) { SafeRounding = true };
            Assert.True(l.Compute());
            var open = new DMesh3(l.Result); open.RemoveTriangle(open.TriangleIndices().First());
            var overlap = Cube(1.0); new MeshEditor(overlap).AppendMesh(Cube(0.8, 0.7));
            var inside = Cube(1.0); inside.ReverseOrientation();
            int total = 0;
            foreach (var input in new[] { new DMesh3(l.Result), overlap, Cube(1.0), inside })
                foreach (var mode in new[] { MeshMiteredOffset.OffsetModes.Outward, MeshMiteredOffset.OffsetModes.Inward, MeshMiteredOffset.OffsetModes.DoubleSided })
                    foreach (double d in new[] { 0.05, 0.3, 0.45 }) {
                        var seen = new System.Collections.Generic.List<ExactMeshBoolean>();
                        var o = new MeshMiteredOffset { RepairRetryOrders = 2, Mode = mode, Distance = d, Mesh = mode == MeshMiteredOffset.OffsetModes.DoubleSided ? new DMesh3(open) : new DMesh3(input), BooleanCreatedHook = seen.Add };
                        o.Compute();
                        foreach (var b in seen) { if (b.SafeRounding) Assert.True(b.RoundingRetryOrders == 2, mode + " d" + d + " tri" + input.TriangleCount + " retry" + b.RoundingRetryOrders); ++total; }
                    }
            {
                var seen = new System.Collections.Generic.List<ExactMeshBoolean>();
                var o = new MeshMiteredOffset { RepairRetryOrders = 2, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.25, MiterLimit = 1.5, Mesh = Folded(), BooleanCreatedHook = seen.Add };
                o.Compute();
                Assert.True(o.NonPositivePolyhedronFallback);
                Assert.Contains(seen, b => b.SafeRounding && b.RoundingRetryOrders == 2);
                Assert.DoesNotContain(seen, b => b.SafeRounding && b.RoundingRetryOrders != 2);
                seen = new System.Collections.Generic.List<ExactMeshBoolean>();
                o = new MeshMiteredOffset { RepairRetryOrders = 2, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.1, MiterLimit = 1.5, MaxPieces = 3, Mesh = Cube(1.0), BooleanCreatedHook = seen.Add };
                o.Compute();
                // (#2363: an input that is above MaxPieces alone is refused by its own check, which has no rounding; the offset's boolean is not built)
                Assert.Equal(MeshMiteredOffset.OffsetStatus.BudgetExceeded, o.Status);
                Assert.Empty(seen);
            }
            Assert.True(total >= 8, "too few booleans ran to check the pass-through: " + total);
        }
    }

}
