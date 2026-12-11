using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Place 4 (#2359 Stage 1): MeshRoundingRepair.intersecting_pairs_all with OutlierBoxPartition + BVH node-slab
    /// culling (both skip == false and skip == true, plus ESC out-out for O &gt; 512). Verifies bit-identical output
    /// against DisableOnThisThread, CheckOnThisThread audit of BoxApart-pruned pairs, determinism (serial vs parallel
    /// vs reverse serial), and unchanged near() / effort budgeting on budget-capped runs.
    /// </summary>
    public class MeshRoundingRepairTestsTighterBV : IDisposable
    {
        // (these tests drive the full pair search of the boolean path's rounding: the local first search, which takes such small
        // meshes now, is off, so that they keep covering the hub, partition and axes paths; RoundingLocalFirstSearchTests covers the local one)
        public MeshRoundingRepairTestsTighterBV() { MeshRoundingRepair.NoLocalFirstSearchOnThisThread = true; }
        public void Dispose() { MeshRoundingRepair.NoLocalFirstSearchOnThisThread = false; }

        static string Print(DMesh3 m) => RoundingDirtyTreeTests.Print(m);

        [Fact]
        public void IntersectingPairsAll_NoSkipAndWithSkip_BitIdenticalAndCheckModePasses()
        {
            DMesh3 m = ExactBooleanPairSearchTests.MakeRotatedStripLithophane(20, addIntersections: true);

            // 1) skip == false (direct MeshRoundingRepair without ExactVertexF, like exact.check)
            MeshRoundingRepair refR, gotR, chkR;
            OutlierBoxPartition.DisableOnThisThread = true;
            try {
                refR = new MeshRoundingRepair(new DMesh3(m)) { MaxPasses = 1, MaxPairTests = 20000, PairTestsDefectScale = 0 };
                refR.Apply();
            } finally {
                OutlierBoxPartition.DisableOnThisThread = false;
            }

            long actBefore = OutlierBoxPartition.LastActivations;
            gotR = new MeshRoundingRepair(new DMesh3(m)) { MaxPasses = 1, MaxPairTests = 20000, PairTestsDefectScale = 0 };
            gotR.Apply();
            Assert.True(OutlierBoxPartition.LastActivations > actBefore, "MeshRoundingRepair (skip=false) did not activate OutlierBoxPartition");
            Assert.True(refR.InitialIntersections >= 10);
            Assert.Equal(refR.InitialIntersections, gotR.InitialIntersections);
            Assert.Equal(refR.RemainingIntersections, gotR.RemainingIntersections);
            Assert.Equal(refR.Collapses, gotR.Collapses);
            Assert.Equal(refR.Flips, gotR.Flips);
            Assert.Equal(refR.Moves, gotR.Moves);
            Assert.Equal(Print(refR.Mesh), Print(gotR.Mesh));

            // CheckOnThisThread: audits every BoxApart and Apart dropped pair against exact intersects
            MeshRoundingRepair.CheckOnThisThread = true;
            try {
                chkR = new MeshRoundingRepair(new DMesh3(m)) { MaxPasses = 0, RemoveTinyComponents = false };
                chkR.Apply();
            } finally {
                MeshRoundingRepair.CheckOnThisThread = false;
            }
            Assert.Equal(refR.InitialIntersections, chkR.InitialIntersections);

            // 2) skip == true (ExactVertexF set, like exact.resolve): mark top-grid vertices as exact (not intersecting strips)
            int maxV = m.MaxVertexID;
            Func<int, bool> exactF = (v) => v < maxV - 20;
            MeshRoundingRepair refSkip, gotSkip, chkSkip;
            OutlierBoxPartition.DisableOnThisThread = true;
            try {
                refSkip = new MeshRoundingRepair(new DMesh3(m)) { MaxPasses = 1, MaxPairTests = 20000, PairTestsDefectScale = 0, SharedPositionsTouch = true, ExactVertexF = exactF };
                refSkip.Apply();
            } finally {
                OutlierBoxPartition.DisableOnThisThread = false;
            }

            long actSkip = OutlierBoxPartition.LastActivations;
            gotSkip = new MeshRoundingRepair(new DMesh3(m)) { MaxPasses = 1, MaxPairTests = 20000, PairTestsDefectScale = 0, SharedPositionsTouch = true, ExactVertexF = exactF };
            gotSkip.Apply();
            Assert.True(OutlierBoxPartition.LastActivations > actSkip, "MeshRoundingRepair (skip=true) did not activate OutlierBoxPartition");
            Assert.Equal(refSkip.InitialIntersections, gotSkip.InitialIntersections);
            Assert.Equal(refSkip.RemainingIntersections, gotSkip.RemainingIntersections);
            Assert.Equal(refSkip.SkippedExactQueries, gotSkip.SkippedExactQueries);
            Assert.Equal(Print(refSkip.Mesh), Print(gotSkip.Mesh));

            MeshRoundingRepair.CheckOnThisThread = true;
            try {
                chkSkip = new MeshRoundingRepair(new DMesh3(m)) { MaxPasses = 0, RemoveTinyComponents = false, SharedPositionsTouch = true, ExactVertexF = exactF };
                chkSkip.Apply();
            } finally {
                MeshRoundingRepair.CheckOnThisThread = false;
            }
            Assert.Equal(refSkip.InitialIntersections, chkSkip.InitialIntersections);
        }

        [Fact]
        public void IntersectingPairsAll_BudgetCappedRun_BitIdenticalBecauseNearIsUnchanged()
        {
            // Confirm that even when MaxPairTests stops the repair mid-pass, the output is bit-identical because
            // near() and enumeratedNeighbours are completely untouched by Stage 1!
            DMesh3 m = ExactBooleanPairSearchTests.MakeRotatedStripLithophane(28, addIntersections: true);
            MeshRoundingRepair refR, gotR;
            OutlierBoxPartition.DisableOnThisThread = true;
            try {
                refR = new MeshRoundingRepair(new DMesh3(m)) { MaxPairTests = 500, PairTestsDefectScale = 0 };
                refR.Apply();
            } finally {
                OutlierBoxPartition.DisableOnThisThread = false;
            }

            gotR = new MeshRoundingRepair(new DMesh3(m)) { MaxPairTests = 500, PairTestsDefectScale = 0 };
            gotR.Apply();

            Assert.True(refR.EvaluationLimitReached, "test case must hit the pair-test budget");
            Assert.True(gotR.EvaluationLimitReached);
            Assert.Equal(refR.InitialIntersections, gotR.InitialIntersections);
            Assert.Equal(refR.RemainingIntersections, gotR.RemainingIntersections);
            Assert.Equal(Print(refR.Mesh), Print(gotR.Mesh));
        }

        [Fact]
        public void IntersectingPairsAll_LargeOutlierSetEsc_AndSerialEqualsParallel()
        {
            DMesh3 cyl = ExactBooleanPairSearchTests.MakeRotatedThinCylinder(320, addCrossStrip: true);
            MeshRoundingRepair refR, parR, serR, revR;

            OutlierBoxPartition.DisableOnThisThread = true;
            try {
                refR = new MeshRoundingRepair(new DMesh3(cyl)) { MaxPasses = 0, RemoveTinyComponents = false };
                refR.Apply();
            } finally {
                OutlierBoxPartition.DisableOnThisThread = false;
            }

            gParallel.SmallLoopBudgetTicksOnThisThread = 1;
            try {
                parR = new MeshRoundingRepair(new DMesh3(cyl)) { MaxPasses = 0, RemoveTinyComponents = false };
                parR.Apply();
            } finally {
                gParallel.SmallLoopBudgetTicksOnThisThread = 0;
            }

            gParallel.SerialOnThisThread = true;
            try {
                serR = new MeshRoundingRepair(new DMesh3(cyl)) { MaxPasses = 0, RemoveTinyComponents = false };
                serR.Apply();
            } finally {
                gParallel.SerialOnThisThread = false;
            }

            gParallel.SerialOnThisThread = true;
            gParallel.SerialOrderOnThisThread = -1;
            try {
                revR = new MeshRoundingRepair(new DMesh3(cyl)) { MaxPasses = 0, RemoveTinyComponents = false };
                revR.Apply();
            } finally {
                gParallel.SerialOrderOnThisThread = 0;
                gParallel.SerialOnThisThread = false;
            }

            Assert.True(OutlierBoxPartition.LastOutlierCount > OutlierBoxPartition.EscSplitFrom);
            Assert.True(refR.InitialIntersections >= 20, $"got {refR.InitialIntersections}");
            Assert.Equal(refR.InitialIntersections, parR.InitialIntersections);
            Assert.Equal(refR.InitialIntersections, serR.InitialIntersections);
            Assert.Equal(refR.InitialIntersections, revR.InitialIntersections);
        }

        [Fact]
        public void QueryOutliers_EscMultiSubBoxHit_ExactVertexF_MatchesReferenceAndNoDuplicates()
        {
            // O > 512 rotated cylinder side strips (ESC OutBoxOwner != null) marked exact via ExactVertexF, while the
            // 8 cross-cutting strips (last 24 vertices) are non-exact and slice across multiple ESC sub-boxes of each
            // intersected side strip. Exercises OutlierBoxPartition.QueryOutliers seenStamp deduplication (kills M10).
            DMesh3 cyl = ExactBooleanPairSearchTests.MakeRotatedThinCylinder(320, addCrossStrip: true);
            int exactCutoff = cyl.MaxVertexID - 24;
            Func<int, bool> exactF = (v) => v < exactCutoff;

            MeshRoundingRepair refSkip, gotSkip;
            OutlierBoxPartition.DisableOnThisThread = true;
            try {
                refSkip = new MeshRoundingRepair(new DMesh3(cyl)) {
                    MaxPasses = 1, MaxPairTests = 20000, PairTestsDefectScale = 0,
                    SharedPositionsTouch = true, ExactVertexF = exactF
                };
                refSkip.Apply();
            } finally {
                OutlierBoxPartition.DisableOnThisThread = false;
            }

            long actBefore = OutlierBoxPartition.LastActivations;
            gotSkip = new MeshRoundingRepair(new DMesh3(cyl)) {
                MaxPasses = 1, MaxPairTests = 20000, PairTestsDefectScale = 0,
                SharedPositionsTouch = true, ExactVertexF = exactF
            };
            gotSkip.Apply();

            Assert.True(OutlierBoxPartition.LastActivations > actBefore);
            Assert.True(OutlierBoxPartition.LastOutlierCount > OutlierBoxPartition.EscSplitFrom,
                $"expected ESC outliers > {OutlierBoxPartition.EscSplitFrom}, got {OutlierBoxPartition.LastOutlierCount}");
            Assert.True(refSkip.InitialIntersections >= 20, $"expected cross-strip intersections, got {refSkip.InitialIntersections}");
            Assert.Equal(refSkip.InitialIntersections, gotSkip.InitialIntersections);
            Assert.Equal(refSkip.RemainingIntersections, gotSkip.RemainingIntersections);
            Assert.Equal(refSkip.SkippedExactQueries, gotSkip.SkippedExactQueries);
            Assert.Equal(Print(refSkip.Mesh), Print(gotSkip.Mesh));
        }
    }
}
