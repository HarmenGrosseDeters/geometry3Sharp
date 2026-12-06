// Copyright (c) geometry3Sharp contributors. Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1.0.txt
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2203, decision (b): the fallback to the clean result when the rounding pass after the absorption of a touching cavity is not clean.
    /// It uses the internal test hook ExactMeshPartition.ForceNotCleanAfterTouchingAbsorptionForTest, so it is in a file of its own: the
    /// other tests of ExactMeshPartitionCavityGateTests compile against the library before #2203 (new-tests-on-base).
    /// </summary>
    public class ExactMeshPartitionCavityGateFallbackTests
    {
        // the fallback of decision (b): if the rounding pass after the absorption of a touching cavity is not clean (forced by a test hook),
        // the clean result from before the absorption is returned: the result without absorption, bit for bit
        [Fact]
        public void TouchingCavityAbsorption_WhoseNextPassIsNotClean_FallsBackToTheCleanResult()
        {
            DMesh3[] inputs = ExactMeshPartitionCavityGateTests.GrazingTetScene(1001382);
            ExactMeshPartition without = ExactMeshPartitionCavityGateTests.Run(inputs, absorb: false, strict: true);
            Assert.True(without.RoundingClean);
            var p = new ExactMeshPartition(inputs.Select(m => new DMesh3(m)).ToArray()) {
                Rule = PartitionMaterialRule.HighestIndexWins, SafeRounding = true, AbsorbThinCells = true, StrictRounding = true,
                ForceNotCleanAfterTouchingAbsorptionForTest = true
            };
            Assert.True(p.Compute(), p.Error);
            Assert.Equal(1, p.Counts["partition_touching_absorption_fallbacks"]);
            ExactMeshPartitionCavityGateTests.AssertBitIdentical(without, p, "fallback");
            Assert.Empty(p.AbsorbedCells);
            Assert.Equal(without.ExactMaterialVolumes.Keys.OrderBy(k => k), p.ExactMaterialVolumes.Keys.OrderBy(k => k));
            foreach (var kv in without.ExactMaterialVolumes) {
                Assert.Equal(kv.Value.Lo, p.ExactMaterialVolumes[kv.Key].Lo);
                Assert.Equal(kv.Value.Hi, p.ExactMaterialVolumes[kv.Key].Hi);
            }
            Assert.Equal(without.UnroundedPieceBackMat, p.UnroundedPieceBackMat);
            Assert.Equal(without.UnroundedPieceFrontMat, p.UnroundedPieceFrontMat);
            // without the hook the same scene absorbs the void (GrazingTet_WithAbsorption_FillsTheVoid_AndEveryMaterialIsClean)
        }
    }
}
