using System;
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
                RetryMaxPassesForTests = retryPasses, RoundingMaxPairTests = maxPairTests
            };
        }

        [Fact]
        public void Retry_CleansARefusal_AndKeepsTheVertexNormals()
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
            Assert.True(on.Result.HasVertexNormals);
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
    }
}
