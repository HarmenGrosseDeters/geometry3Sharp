using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The statuses of an inset that may leave a part thinner than the grid (#1597): NotResolved, SuggestedCellSize, MaxCellRefinements.
    /// (New members: the regressions that compile against the library before the change are in MeshOffsetThinPartRegressionTests.)
    /// </summary>
    public class MeshOffsetNotResolvedTests : IDisposable
    {
        // (tests of what the grids decide switch off the proof on cubes, which would give Empty before them: MeshOffsetEmptyProofTests)
        static void GridsAlone() { MeshOffset.SkipCubeProofForTests = true; }
        public void Dispose() { MeshOffset.SkipCubeProofForTests = false; }

        static DMesh3 Box() => new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(0.5, 0.35, 0.25)) }.Generate().MakeDMesh();
        static double Volume(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;

        // no refinement: the part may be left between the nodes: NotResolved with a cell to try (a quarter of the used one), not Empty
        // Guide claim: contouring-and-offsets#mesh-offset
        [Theory]
        [InlineData(-0.235)]
        [InlineData(-0.245)]
        public void NoRefinements_ThinPart_IsNotResolved_WithASuggestedCell(double d)
        {
            var op = new MeshOffset(Box(), d) { RetryAtSuggestedCell = false, MaxCellRefinements = 0 };
            Assert.False(op.Compute());
            Assert.Equal(MeshOffset.Status.NotResolved, op.ResultStatus);
            Assert.Null(op.Result);
            Assert.Equal(0.25 * 0.25 * Math.Abs(d), op.SuggestedCellSize, 12);
            Assert.Equal(0.25 * Math.Abs(d), op.UsedCellSize, 12);
            // the suggested cell finds it (at -0.245: the part is 0.01 thick, the suggestion 0.0153)
            var again = new MeshOffset(Box(), d) { RetryAtSuggestedCell = false, CellSize = op.SuggestedCellSize, MaxCellRefinements = 0 };
            Assert.True(again.Compute(), again.ResultStatus.ToString());
            Assert.Equal(0.0, again.SuggestedCellSize);
            Assert.InRange(Volume(again.Result), (1 + 2 * d) * (0.7 + 2 * d) * (0.5 + 2 * d) * 0.99, (1 + 2 * d) * (0.7 + 2 * d) * (0.5 + 2 * d) * 1.01);
        }

        // the provably empty inset stays Empty whatever MaxCellRefinements is: no refinement is run, no suggestion
        // Guide claim: contouring-and-offsets#mesh-offset
        [Theory]
        [InlineData(0)]
        [InlineData(2)]
        [InlineData(5)]
        public void ProvablyEmpty_IsEmpty_WithoutRefinement(int refinements)
        {
            var op = new MeshOffset(Box(), -0.5) { RetryAtSuggestedCell = false, MaxCellRefinements = refinements };
            Assert.False(op.Compute());
            Assert.Equal(MeshOffset.Status.Empty, op.ResultStatus);
            Assert.Equal(0.0, op.SuggestedCellSize);
            Assert.Equal(0.125, op.UsedCellSize, 12);       // the first cell
        }

        // the refinements are counted: UsedCellSize is the final cell; a part 0.01 thick is found with two halvings, not with one
        // Guide claim: contouring-and-offsets#mesh-offset
        [Fact]
        public void Refinements_AreCounted_AndUsedCellSizeIsTheFinalCell()
        {
            double d = -0.245, first = 0.25 * Math.Abs(d);
            var one = new MeshOffset(Box(), d) { RetryAtSuggestedCell = false, MaxCellRefinements = 1 };
            Assert.False(one.Compute());
            Assert.Equal(MeshOffset.Status.NotResolved, one.ResultStatus);
            Assert.Equal(first / 2, one.UsedCellSize, 12);
            Assert.Equal(first / 8, one.SuggestedCellSize, 12);
            var two = new MeshOffset(Box(), d) { RetryAtSuggestedCell = false, MaxCellRefinements = 2 };
            Assert.True(two.Compute());
            Assert.Equal(first / 4, two.UsedCellSize, 12);
            Assert.True(two.Result.IsClosed());
            Assert.Equal(0, two.NonManifoldTriangles);
        }

        // the node budget: a refinement needs 8 times the nodes within MaxGridNodes; without room the status is NotResolved at the first cell
        [Fact]
        public void NodeBudget_StopsTheRefinement()
        {
            var op = new MeshOffset(Box(), -0.24) { MaxStoredNodes = 1, RetryAtSuggestedCell = false, MaxGridNodes = 20000 };       // the first grid has 5236 nodes: 8 times it is above
            Assert.False(op.Compute());
            Assert.Equal(MeshOffset.Status.NotResolved, op.ResultStatus);
            Assert.Equal(0.06, op.UsedCellSize, 12);
            Assert.Equal(0.015, op.SuggestedCellSize, 12);
            Assert.True(op.RefinementLimited);
        }

        // the work budget (#1597 review): a refinement whose grid has more than MaxRefinementNodes nodes is not run, and RefinementLimited says that it
        // was the budget, not MaxCellRefinements, that stopped (the part of -0.245 needs two halvings: 5.8k, 46k, 370k nodes)
        [Fact]
        public void RefinementNodeBudget_StopsTheRefinement_AndIsReported()
        {
            double d = -0.245, first = 0.25 * Math.Abs(d);
            var op = new MeshOffset(Box(), d) { MaxStoredNodes = 1, RetryAtSuggestedCell = false, MaxRefinementNodes = 100000 };
            Assert.False(op.Compute());
            Assert.Equal(MeshOffset.Status.NotResolved, op.ResultStatus);
            Assert.True(op.RefinementLimited);
            Assert.Equal(first / 2, op.UsedCellSize, 12);                 // one halving ran (46k nodes), the second (370k) did not
            Assert.Equal(first / 8, op.SuggestedCellSize, 12);
            var plain = new MeshOffset(Box(), d) { RetryAtSuggestedCell = false, MaxCellRefinements = 1 };
            Assert.False(plain.Compute());
            Assert.False(plain.RefinementLimited);                         // stopped by MaxCellRefinements
            var fine = new MeshOffset(Box(), d);                           // the default budget (4 million) runs it
            Assert.True(fine.Compute());
            Assert.False(fine.RefinementLimited);
        }

        // The near-limit empty inset still needs one refinement, then the node budget refuses the next one. A coarser initial
        // grid and a smaller budget preserve that boundary with less work.
        [Theory]
        [InlineData(0.10, 400000)]
        [InlineData(0.12, 200000)]
        public void NearLimitEmpty_CostsAtMostOneRefinement(double relativeCellSize, long maxRefinementNodes)
        {
            GridsAlone();
            var op = new MeshOffset(Box(), -0.252) { MaxStoredNodes = 1, RetryAtSuggestedCell = false, RelativeCellSize = relativeCellSize, MaxRefinementNodes = maxRefinementNodes };
            Assert.False(op.Compute());
            Assert.Equal(MeshOffset.Status.NotResolved, op.ResultStatus);
            Assert.True(op.RefinementLimited);
            Assert.Equal(0.5 * relativeCellSize * 0.252, op.UsedCellSize, 9);
        }

        // a refined success is certified like any other: the band bound holds at the final cell (the tolerance is half of it)
        [Theory]
        [InlineData(-0.235)]
        [InlineData(-0.245)]
        public void RefinedSuccess_IsBandCertified_AtTheFinalCell(double d)
        {
            var op = new MeshOffset(Box(), d) { RetryAtSuggestedCell = false };
            Assert.True(op.Compute(), op.ResultStatus.ToString());
            Assert.True(op.UsedCellSize < 0.25 * Math.Abs(d));             // it was refined
            Assert.True(op.BandCertified);
            Assert.True(op.BandDeviation <= 0.5 * op.UsedCellSize, "deviation " + op.BandDeviation + " cell " + op.UsedCellSize);
        }

        // nodes whose side is not known (no node farther than 1.5 cells from the input floods the part) count in the bound: a ball left at the middle of
        // a cell of a polyhedral sphere (the cell is half of the inset, the farthest a node can be from it) is not Empty (every node is within 1.5 cells
        // of the input here, so a bound over the nodes known to be inside would be 0)
        [Theory]
        [InlineData(0.0)]
        [InlineData(0.05)]
        [InlineData(0.1)]
        [InlineData(0.15)]
        [InlineData(0.2)]
        public void BallBetweenTheNodes_UnknownSideNodes_AreNotEmpty(double shift)
        {
            var g = new Sphere3Generator_NormalizedCube { Radius = 0.5, EdgeVertices = 8 };
            g.Generate();
            DMesh3 m = g.MakeDMesh();
            MeshTransforms.Translate(m, new Vector3d(shift, 0.7 * shift, 0.4 * shift));
            var op = new MeshOffset(m, -0.48) { RetryAtSuggestedCell = false, RelativeCellSize = 0.5, MaxCellRefinements = 0 };
            Assert.False(op.Compute());
            Assert.Equal(MeshOffset.Status.NotResolved, op.ResultStatus);
        }

        // near the limit (the inset 0.01 beyond the part) the nodes cannot exclude a part: refined twice, still not decided; with four halvings it is
        // proven empty (the bound narrows with the cell): the cost of the case is the refinements, and Empty is never wrong
        [Fact]
        public void BeyondThePart_ByLessThanTheBound_IsNotResolved_ThenEmptyWhenRefinedFurther()
        {
            GridsAlone();
            var two = new MeshOffset(Box(), -0.26) { RetryAtSuggestedCell = false };
            Assert.False(two.Compute());
            Assert.Equal(MeshOffset.Status.NotResolved, two.ResultStatus);
            var four = new MeshOffset(Box(), -0.26) { RetryAtSuggestedCell = false, MaxCellRefinements = 4 };
            Assert.False(four.Compute());
            Assert.Equal(MeshOffset.Status.Empty, four.ResultStatus);
        }

        // a cancel request during the refinement is honoured
        [Fact]
        public void Cancel_DuringTheRefinement_IsHonoured()
        {
            int calls = 0;
            var probe = new MeshOffset(Box(), -0.245) { RetryAtSuggestedCell = false, MaxCellRefinements = 0, CancelF = () => { calls++; return false; } };
            probe.Compute();
            int firstRound = calls;
            int n = 0;
            var op = new MeshOffset(Box(), -0.245) { RetryAtSuggestedCell = false, CancelF = () => ++n > firstRound };
            Assert.False(op.Compute());
            Assert.Equal(MeshOffset.Status.Cancelled, op.ResultStatus);
        }

        // reuse: the suggestion and the reports are those of the last call
        [Fact]
        public void Reuse_SuggestedCellSizeFollowsTheLastCall()
        {
            var op = new MeshOffset(Box(), -0.245) { RetryAtSuggestedCell = false, MaxCellRefinements = 0 };
            Assert.False(op.Compute());
            double suggestion = op.SuggestedCellSize;
            Assert.True(suggestion > 0);
            op.MaxCellRefinements = 2;
            Assert.True(op.Compute());
            Assert.Equal(0.0, op.SuggestedCellSize);
            op.MaxCellRefinements = 0;
            Assert.False(op.Compute());
            Assert.Equal(suggestion, op.SuggestedCellSize);
        }

        // invariance over Similarity.All(): the decision (NotResolved, the suggestion) of the 2^k frames is the unit frame's, scaled
        [Fact]
        public void Invariance_OfTheDecision()
        {
            var unit = new MeshOffset(Box(), -0.245) { RetryAtSuggestedCell = false, MaxCellRefinements = 0 };
            Assert.False(unit.Compute());
            foreach (Similarity s in Similarity.All()) {
                if (!s.IsExact) continue;
                var op = new MeshOffset(Invariance.Transformed(Box(), s), -0.245 * s.Scale) { RetryAtSuggestedCell = false, MaxCellRefinements = 0 };
                Assert.False(op.Compute());
                Assert.Equal(MeshOffset.Status.NotResolved, op.ResultStatus);
                Assert.Equal(unit.SuggestedCellSize * s.Scale, op.SuggestedCellSize);
                Assert.Equal(unit.UsedCellSize * s.Scale, op.UsedCellSize);
            }
        }

        // the retry at the suggested cell: when the halvings end without a decision (here: stopped by MaxRefinementNodes), one grid at the suggested cell runs if it fits
        // MaxGridNodes. It is the run the caller would do by hand with CellSize = SuggestedCellSize, and gives that run's mesh.
        [Theory]
        [InlineData(-0.245)]     // a thin part is left: Success
        [InlineData(-0.26)]      // nothing is left: Empty
        public void RetryAtSuggestedCell_GivesTheRunAtTheSuggestedCell(double d)
        {
            GridsAlone();
            var off = new MeshOffset(Box(), d) { MaxStoredNodes = 1, RetryAtSuggestedCell = false, MaxRefinementNodes = 100000 };
            Assert.False(off.Compute());
            Assert.Equal(MeshOffset.Status.NotResolved, off.ResultStatus);
            Assert.False(off.RetriedAtSuggestedCell);
            var hand = new MeshOffset(Box(), d) { CellSize = off.SuggestedCellSize };
            bool handOk = hand.Compute();

            var op = new MeshOffset(Box(), d) { MaxStoredNodes = 1, MaxRefinementNodes = 100000 };
            bool ok = op.Compute();
            Assert.True(op.RetriedAtSuggestedCell);
            Assert.NotEqual(MeshOffset.Status.NotResolved, op.ResultStatus);
            Assert.Equal(hand.ResultStatus, op.ResultStatus);
            Assert.Equal(handOk, ok);
            Assert.Equal(off.SuggestedCellSize, op.UsedCellSize, 12);
            Assert.False(op.RefinementLimited);
            if (ok) {
                Assert.True(op.Result.IsClosed());
                Assert.True(op.SelfIntersectionFree && op.BandCertified);
                Assert.Equal(hand.Result.TriangleCount, op.Result.TriangleCount);
                Assert.Equal(Volume(hand.Result), Volume(op.Result));
            }
        }

        // the retry is bounded by MaxGridNodes (the grid at the suggested cell has 64 times the nodes of the last one)
        [Fact]
        public void RetryAtSuggestedCell_NeedsRoomInMaxGridNodes()
        {
            var op = new MeshOffset(Box(), -0.245) { MaxStoredNodes = 1, MaxCellRefinements = 0, MaxGridNodes = 100000 };   // the first grid has 5.8k nodes, 64 times it is above
            Assert.False(op.Compute());
            Assert.Equal(MeshOffset.Status.NotResolved, op.ResultStatus);
            Assert.False(op.RetriedAtSuggestedCell);
            Assert.True(op.SuggestedCellSize > 0);
        }

        // the boundary of the room: the retry runs exactly where the run at CellSize = SuggestedCellSize fits the dense grid (one node more or less decides)
        [Fact]
        public void RetryAtSuggestedCell_RoomBoundary_IsTheNodeCountOfTheGrid()
        {
            double d = -0.245;
            var off = new MeshOffset(Box(), d) { RetryAtSuggestedCell = false, MaxCellRefinements = 0 };
            Assert.False(off.Compute());
            Func<long, bool> fitsByHand = n => { var o = new MeshOffset(Box(), d) { MaxStoredNodes = 1, CellSize = off.SuggestedCellSize, MaxGridNodes = n }; o.Compute(); return !o.UsedSparseGrid; };   // (a dense grid over the limit runs on the sparse grid now, MeshOffsetSparseTests)
            Func<long, bool> retries = n => { var o = new MeshOffset(Box(), d) { MaxStoredNodes = 1, MaxCellRefinements = 0, MaxGridNodes = n }; o.Compute(); return o.RetriedAtSuggestedCell; };
            long lo = 1000, hi = 100000000;                                   // the smallest limit at which the grid at the suggested cell is allowed
            while (lo < hi) { long mid = (lo + hi) / 2; if (fitsByHand(mid)) hi = mid; else lo = mid + 1; }
            Assert.True(lo > 100000 && lo < 100000000, lo.ToString());
            Assert.True(retries(lo));
            Assert.False(retries(lo - 1));
        }

        // the retry grid runs on the sparse grid where the dense one fits too (#3113: most of its nodes are far from the offset); where the
        // sparse band is over MaxStoredNodes it stays dense; the mesh is the same bit for bit, in every 2^k frame
        [Fact]
        public void RetryAtSuggestedCell_RunsSparse_SameMeshAsDense()
        {
            foreach (Similarity s in Similarity.All()) {
                if (!s.IsExact) continue;
                var sparse = new MeshOffset(Invariance.Transformed(Box(), s), -0.245 * s.Scale) { MaxCellRefinements = 0 };
                var dense = new MeshOffset(Invariance.Transformed(Box(), s), -0.245 * s.Scale) { MaxCellRefinements = 0, MaxStoredNodes = 1 };
                Assert.True(sparse.Compute(), s.Name);
                Assert.True(dense.Compute(), s.Name);
                Assert.True(sparse.RetriedAtSuggestedCell && dense.RetriedAtSuggestedCell, s.Name);
                Assert.True(sparse.UsedSparseGrid, s.Name);
                Assert.False(dense.UsedSparseGrid, s.Name);
                Assert.Equal(dense.BandCertified, sparse.BandCertified);
                Assert.Equal(dense.Result.VertexCount, sparse.Result.VertexCount);
                Assert.Equal(dense.Result.TriangleCount, sparse.Result.TriangleCount);
                foreach (int v in dense.Result.VertexIndices())
                    Assert.Equal(dense.Result.GetVertex(v), sparse.Result.GetVertex(v));
                foreach (int t in dense.Result.TriangleIndices())
                    Assert.Equal(dense.Result.GetTriangle(t), sparse.Result.GetTriangle(t));
            }
        }

        // one retry only: a retry grid that cannot decide either is NotResolved, with the suggestion a quarter of the retry's cell (-0.26 is Empty one halving later)
        [Fact]
        public void RetryAtSuggestedCell_RunsOnce()
        {
            GridsAlone();
            double d = -0.26, first = 0.25 * Math.Abs(d);
            var op = new MeshOffset(Box(), d) { MaxCellRefinements = 0 };
            Assert.False(op.Compute());
            Assert.Equal(MeshOffset.Status.NotResolved, op.ResultStatus);
            Assert.True(op.RetriedAtSuggestedCell);
            Assert.Equal(first / 4, op.UsedCellSize, 12);
            Assert.Equal(first / 16, op.SuggestedCellSize, 12);
            Assert.False(op.RefinementLimited);
        }

        // a retry after a limited halving: the verdict of the retry grid is not "limited" (the halvings are over for it)
        [Fact]
        public void RetryAtSuggestedCell_AfterALimitedHalving_IsNotReportedAsLimited()
        {
            GridsAlone();
            double d = -0.2525, first = 0.25 * Math.Abs(d);
            var op = new MeshOffset(Box(), d) { MaxStoredNodes = 1, MaxRefinementNodes = 100000 };      // one halving runs (46k nodes), the second does not
            Assert.False(op.Compute());
            Assert.Equal(MeshOffset.Status.NotResolved, op.ResultStatus);
            Assert.True(op.RetriedAtSuggestedCell);
            Assert.Equal(first / 8, op.UsedCellSize, 12);                       // first / 2 (halved) / 4 (the retry)
            Assert.Equal(first / 32, op.SuggestedCellSize, 12);
            Assert.False(op.RefinementLimited);
        }

        // reuse: the report is that of the last call; parallel equals serial
        [Fact]
        public void RetryAtSuggestedCell_Reuse_AndParallelEqualsSerial()
        {
            var op = new MeshOffset(Box(), -0.245) { MaxCellRefinements = 0 };
            Assert.True(op.Compute());
            Assert.True(op.RetriedAtSuggestedCell);
            int tris = op.Result.TriangleCount;
            op.RetryAtSuggestedCell = false;
            Assert.False(op.Compute());
            Assert.False(op.RetriedAtSuggestedCell);
            Assert.Null(op.Result);
            op.RetryAtSuggestedCell = true;
            Assert.True(op.Compute());
            Assert.Equal(tris, op.Result.TriangleCount);
            var serial = new MeshOffset(Box(), -0.245) { MaxCellRefinements = 0, UseParallel = false };
            Assert.True(serial.Compute());
            Assert.Equal(op.Result.TriangleCount, serial.Result.TriangleCount);
            Assert.Equal(Volume(op.Result), Volume(serial.Result));
            op.Mesh = null;                                                       // a call that stops early reports nothing of the call before
            Assert.False(op.Compute());
            Assert.False(op.RetriedAtSuggestedCell);
        }

        // invariance over Similarity.All(): the 2^k frames take the same path (retry, status, cell, size of the result)
        [Fact]
        public void RetryAtSuggestedCell_Invariance()
        {
            var unit = new MeshOffset(Box(), -0.245) { MaxCellRefinements = 0 };
            Assert.True(unit.Compute());
            foreach (Similarity s in Similarity.All()) {
                if (!s.IsExact) continue;
                var op = new MeshOffset(Invariance.Transformed(Box(), s), -0.245 * s.Scale) { MaxCellRefinements = 0 };
                Assert.True(op.Compute(), s.Name);
                Assert.True(op.RetriedAtSuggestedCell, s.Name);
                Assert.Equal(unit.UsedCellSize * s.Scale, op.UsedCellSize);
                Assert.Equal(unit.Result.TriangleCount, op.Result.TriangleCount);
                Assert.Equal(unit.Result.VertexCount, op.Result.VertexCount);
                foreach (int v in unit.Result.VertexIndices())                    // bit for bit: the vertices of the 2^k frame are the unit frame's, scaled
                    Assert.Equal(s.Apply(unit.Result.GetVertex(v)), op.Result.GetVertex(v));
                foreach (int t in unit.Result.TriangleIndices())
                    Assert.Equal(unit.Result.GetTriangle(t), op.Result.GetTriangle(t));
            }
        }

        // #2625 Group B: a closed wedge (ridge line along x, height 0.1 over a 2L x 2W base; the vertical thickness at the ridge is 2|d|). The inradius of its
        // cross-section is 0.1 / (1 + sqrt(1.0625)) = 0.04924 < |d| = 0.05, so the exact inset is empty. The grid cannot prove it: the gap |d| - r = 0.00076 is below
        // the node bound sqrt(3) / 2 h = 0.00135 at h = |d| / 32, so one halving (MaxCellRefinements 1) and then the retry at the suggested cell (a quarter of the last
        // cell) end in NotResolved, with the cell sizes pinned. A hair deeper (d * 1.0029) is proven Empty from the nodes.
        // Two computes only (about 2 s each: the grid of the retry has 64 times the nodes of the last); a plate or a longer ridge only adds grid nodes.
        [Fact]
        public void GroupB_SharpRidge_AtTwiceDistance_PinsNotResolvedVsEmptyWithRetry()
        {
            GridsAlone();
            const double L = 0.15, W = 0.4;
            var ridge = new DMesh3();
            int v0 = ridge.AppendVertex(new Vector3d(-L, -W, 0.0));
            int v1 = ridge.AppendVertex(new Vector3d(L, -W, 0.0));
            int v2 = ridge.AppendVertex(new Vector3d(L, W, 0.0));
            int v3 = ridge.AppendVertex(new Vector3d(-L, W, 0.0));
            int v4 = ridge.AppendVertex(new Vector3d(-L, 0.0, 0.1));
            int v5 = ridge.AppendVertex(new Vector3d(L, 0.0, 0.1));
            // bottom (z = 0, outward -Z)
            ridge.AppendTriangle(v0, v2, v1);
            ridge.AppendTriangle(v0, v3, v2);
            // front slope (-Y/+Z)
            ridge.AppendTriangle(v0, v1, v5);
            ridge.AppendTriangle(v0, v5, v4);
            // back slope (+Y/+Z)
            ridge.AppendTriangle(v2, v3, v4);
            ridge.AppendTriangle(v2, v4, v5);
            // end caps (-X and +X)
            ridge.AppendTriangle(v0, v4, v3);
            ridge.AppendTriangle(v1, v2, v5);

            double d = 0.05;
            // the decision flips between d * 1.0028 and d * 1.0029 (bisected: 1.00285842): the node test "maxU >= |d| - sqrt(3) / 2 h" pinned from both sides
            double dNot = d * 1.0028, dEmpty = d * 1.0029;
            var notResolved = new MeshOffset(new DMesh3(ridge), -dNot) { MaxCellRefinements = 1 };
            Assert.False(notResolved.Compute());
            Assert.Equal(MeshOffset.Status.NotResolved, notResolved.ResultStatus);
            Assert.True(notResolved.RetriedAtSuggestedCell);
            Assert.False(notResolved.RefinementLimited);
            // UsedCellSize is the cell of the retry grid (|d| / 32: the first cell, halved once, then a quarter), SuggestedCellSize a quarter of it
            Assert.Equal(dNot / 32, notResolved.UsedCellSize, 15);
            Assert.Equal(dNot / 128, notResolved.SuggestedCellSize, 15);

            var empty = new MeshOffset(new DMesh3(ridge), -dEmpty) { MaxCellRefinements = 1 };
            Assert.False(empty.Compute());
            Assert.Equal(MeshOffset.Status.Empty, empty.ResultStatus);
            Assert.Equal(0.0, empty.SuggestedCellSize);
        }
    }
}
