using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshRobustRepair.ExactResolveMaxPieces (#3248): above ExactResolveMaxPairs the exact resolve runs if the arrangement has few enough
    /// pieces, which its time follows; the result is the one without a limit
    /// </summary>
    public class MeshRobustRepairPieceBudgetTests
    {
        static MeshRobustRepair Repair(DMesh3 m, int maxPairs, long maxPieces)
        {
            return new MeshRobustRepair(new DMesh3(m)) {
                ExactResolveMaxPairs = maxPairs, ExactResolveMaxPieces = maxPieces, SkipSolidifyForTests = true, AlphaWrapFallback = false
            };
        }

        // the pairs that the limit counts and the pieces of the arrangement
        static (int pairs, long pieces) Size(DMesh3 m)
        {
            var union = new ExactMeshBoolean(m, new DMesh3(), ExactMeshBoolean.Operations.Union) { AllowOpenMeshes = true };
            Assert.True(union.Compute());
            return (MeshRepairMetrics.SelfIntersections(m), union.Counts["predicted_pieces"]);
        }

        static void AssertSameBits(DMesh3 a, DMesh3 b)
        {
            Assert.Equal(new List<Index3i>(a.Triangles()), new List<Index3i>(b.Triangles()));
            Assert.Equal(new List<Vector3d>(a.Vertices()), new List<Vector3d>(b.Vertices()));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AtTheBudgetItRuns_OnePieceLessItDoesNot(string name)
        {
            DMesh3 m = Invariance.Transformed(MeshRobustRepairTests.OverlappingSpheres(), Similarity.ByName(name));
            (int pairs, long pieces) = Size(m);
            Assert.True(pairs > 50 && pieces > pairs, $"{pairs} {pieces}");

            MeshRobustRepair free = Repair(m, 0, 0), at = Repair(m, 10, pieces), below = Repair(m, 10, pieces - 1);
            Assert.True(free.Apply() && free.UsedExactResolve, free.ExactResolveReason);
            // (computed twice on one instance)
            for (int k = 0; k < 2; ++k) {
                at.Mesh = new DMesh3(m);
                Assert.True(at.Apply() && at.UsedExactResolve, at.ExactResolveReason);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(at.Mesh, true));
                AssertSameBits(free.Mesh, at.Mesh);
                // (the pairs that were counted are the ones the resolve takes)
                Assert.Equal(1, at.ExactResolvePrecomputedSelfPairsUsed);
            }
            Assert.False(below.Apply());
            Assert.False(below.UsedExactResolve);
            Assert.Equal("too many self-intersections", below.ExactResolveReason);
        }

        [Fact]
        public void MorePairsThanTheBudget_StopsBeforeTheResolve()
        {
            DMesh3 m = MeshRobustRepairTests.OverlappingSpheres();
            (int pairs, _) = Size(m);
            MeshRobustRepair r = Repair(m, 10, pairs - 1);
            Assert.False(r.Apply());
            Assert.Equal("too many self-intersections", r.ExactResolveReason);
            Assert.False(r.PhaseMilliseconds.ContainsKey("exact.resolve"));
            // (as many as the budget: the pieces decide)
            r = Repair(m, 10, pairs);
            Assert.False(r.Apply());
            Assert.True(r.ExactResolveRoundsUsed > 0);
        }

        [Fact]
        public void AStoppedRun_LeavesTheWholeRepairAsWithoutTheOption()
        {
            DMesh3 m = MeshRobustRepairTests.OverlappingSpheres();
            (int pairs, long pieces) = Size(m);
            MeshRobustRepair without = Repair(m, 10, 0), stopped = Repair(m, 10, pieces - 1);
            without.SkipSolidifyForTests = stopped.SkipSolidifyForTests = false;
            Assert.True(without.Apply(), without.FallbackReason);
            Assert.True(stopped.Apply(), stopped.FallbackReason);
            Assert.False(stopped.UsedExactResolve);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(stopped.Mesh, true));
            AssertSameBits(without.Mesh, stopped.Mesh);
            Assert.Equal(without.ExactResolveReason, stopped.ExactResolveReason);
            Assert.Equal(without.ResultLosses, stopped.ResultLosses);
            // (the resolve was started: the only difference)
            Assert.Equal(0, without.ExactResolveRoundsUsed);
            Assert.True(stopped.ExactResolveRoundsUsed > 0);
        }

        [Fact]
        public void WithinTheLimitOfThePairs_TheBudgetIsNotAsked()
        {
            DMesh3 m = MeshRobustRepairTests.OverlappingSpheres();
            (int pairs, long pieces) = Size(m);
            Assert.True(pieces > pairs + 1);
            MeshRobustRepair r = Repair(m, pairs, pairs + 1);
            Assert.True(r.Apply() && r.UsedExactResolve, r.ExactResolveReason);
        }

        [Fact]
        public void WithoutABudget_AsBefore()
        {
            Assert.Equal(0, new MeshRobustRepair(new DMesh3()).ExactResolveMaxPieces);
            MeshRobustRepair r = Repair(MeshRobustRepairTests.OverlappingSpheres(), 10, 0);
            Assert.False(r.Apply());
            Assert.Equal("too many self-intersections", r.ExactResolveReason);
            Assert.Equal(0, r.ExactResolveRoundsUsed);
        }
    }
}
