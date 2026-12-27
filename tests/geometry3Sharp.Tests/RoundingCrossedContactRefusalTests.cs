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
    /// #3379: sheets that cross in an edge where the solid touches itself and that the rounding cannot repair. The result overlaps itself, so
    /// it is not clean: RoundingClean is false, StrictRounding refuses it with its place, and SolidBooleanPipeline does not return it.
    /// </summary>
    public class RoundingCrossedContactRefusalTests
    {
        // the two operands of the last step of a chain of Booleans of lattice solids (the generator of the hunt that found the cases)
        static (DMesh3 a, DMesh3 b, Ops op) Chain(int seed, int last)
        {
            var r = new Random(unchecked(seed * 7919 + 99));
            int steps = r.Next(3, 11), reach = r.Next(3) == 0 ? r.Next(1, 5) : 0;
            DMesh3[] solids = Enumerable.Range(0, steps + 1).Select(_ => BooleanManySolidsCases.Lattice(r, 4)).ToArray();
            if (r.Next(3) == 0) solids = BooleanManySolidsCases.Moved(r, solids);
            if (reach > 0) solids = solids.Select(m => r.Next(2) == 0 ? BooleanManySolidsCases.Nudged(r, m, reach) : m).ToArray();
            DMesh3 x = solids[0];
            for (int k = 1; ; ++k) {
                Ops op = new[] { Ops.Union, Ops.Union, Ops.Union, Ops.Difference, Ops.Difference, Ops.Intersection }[r.Next(6)];
                if (r.Next(6) == 0) solids[k] = solids[r.Next(k)];
                if (k == last) return (x, solids[k], op);
                var b = new ExactMeshBoolean(new DMesh3(x), new DMesh3(solids[k]), op);
                Assert.True(b.Compute() && b.RoundingClean, "step " + k);
                x = b.Result;
            }
        }

        static bool IsAtACrossedEdge(DMesh3 m, Vector3d p)
        {
            // (the middle of an edge with more than two triangles)
            return m.EdgeIndices().Count(e => { Index2i v = m.GetEdgeV(e); return (0.5 * (m.GetVertex(v.a) + m.GetVertex(v.b))).EpsilonEqual(p, 1e-9 * (1 + p.Length)); }) > 1;
        }

        /// <summary> a turned solid where none of the 26 directions leaves room for a move, but the one across the two sheets does </summary>
        [Fact]
        public void AMoveAcrossTheSheets_RepairsATurnedSolid()
        {
            (DMesh3 a, DMesh3 b, Ops op) = Chain(22043, 7);
            DMesh3 first = null;
            foreach (double f in new[] { 1, 1, 1024.0, 1.0 / 4096 }) {
                var strict = new ExactMeshBoolean(BooleanFuzzShapes.Map(a, p => p * f), BooleanFuzzShapes.Map(b, p => p * f), op) { StrictRounding = true };
                Assert.True(strict.Compute(), strict.Error);
                Assert.True(strict.RoundingClean);
                Assert.Equal((2, 0), (strict.Rounding.InitialCrossedContacts, strict.Rounding.RemainingCrossedContacts));
                Assert.Equal(0, ContactEdgeOrder.WrongEdges(strict.Result));
                Assert.Equal("", BooleanOracle.CleanReason(strict.Result));
                Assert.True(strict.Rounding.MaxDrift <= strict.Rounding.MaxLength);
                Assert.Equal("", BooleanFuzzCheck.SameBits(first ??= strict.Result, strict.Result, f));
            }
            // (where the 26 directions use up their evaluations, the others still have their own)
            MeshRoundingRepair.ContactOrderEvaluationsOnThisThread = 50;
            try {
                var limited = new ExactMeshBoolean(new DMesh3(a), new DMesh3(b), op) { StrictRounding = true };
                Assert.True(limited.Compute(), limited.Error);
            } finally {
                MeshRoundingRepair.ContactOrderEvaluationsOnThisThread = 0;
            }
        }

        /// <summary>
        /// the only one of 56,124 generated results that stays crossed (the whole contact edge, three vertices, would have to move at once): not clean,
        /// refused in the strict mode, and right in the pipeline
        /// </summary>
        [Fact]
        public void WhatTheRoundingCannotRepair_IsNotClean()
        {
            (DMesh3 a, DMesh3 b, Ops op) = Chain(20612, 2);
            foreach (double f in new[] { 1, 1024.0, 1.0 / 4096 }) {
                DMesh3 fa = BooleanFuzzShapes.Map(a, p => p * f), fb = BooleanFuzzShapes.Map(b, p => p * f);
                var free = new ExactMeshBoolean(new DMesh3(fa), new DMesh3(fb), op);
                for (int again = 0; again < 2; ++again) {
                    Assert.True(free.Compute());
                    Assert.Equal(2, free.Rounding.RemainingCrossedContacts);
                    Assert.Equal(2, ContactEdgeOrder.WrongEdges(free.Result));
                    Assert.False(free.RoundingClean);
                    Assert.True(free.Rounding.RemainingDefectLocated && IsAtACrossedEdge(free.Result, free.Rounding.RemainingDefectAt));
                }

                var strict = new ExactMeshBoolean(new DMesh3(fa), new DMesh3(fb), op) { StrictRounding = true, RoundingRetryOrders = 3 };
                Assert.False(strict.Compute());
                Assert.Equal(ExactMeshBoolean.BooleanStatus.RoundingNotClean, strict.Status);
                Assert.Null(strict.Result);
                Assert.Contains("2 edges where the solid touches itself with the sheets crossed, eg at ", strict.Error);
            }

            // (an open box far away: the crossed parts are closed, so this is as wrong as before)
            var with = new DMesh3(a);
            DMesh3 box = BooleanFuzzShapes.Box(new Vector3d(50, 0, 0), new Vector3d(51, 1, 1));
            box.RemoveTriangle(0);
            MeshEditor.Append(with, box);
            var far = new ExactMeshBoolean(with, new DMesh3(b), op) { AllowOpenMeshes = true, StrictRounding = true };
            Assert.False(far.Compute());
            Assert.Equal(ExactMeshBoolean.BooleanStatus.RoundingNotClean, far.Status);
            far.StrictRounding = false;
            Assert.True(far.Compute());
            Assert.Equal(2, far.Rounding.RemainingCrossedContacts);
            Assert.False(far.RoundingClean);

            // (its Grid step answers; without its steps it refuses, and says why)
            var pipeline = new SolidBooleanPipeline(new DMesh3(a), new DMesh3(b), op) { RepairOnRefusal = false };
            Assert.True(pipeline.Compute(), pipeline.Error);
            Assert.Equal(0, ContactEdgeOrder.WrongEdges(pipeline.Result));
            var exact = new ExactMeshBoolean(new DMesh3(a), new DMesh3(b), op) { SafeRounding = false };
            Assert.True(exact.Compute());
            double volume = BooleanOracle.Volume(exact.Result);
            Assert.InRange(BooleanOracle.Volume(pipeline.Result), volume * (1 - 1e-4), volume * (1 + 1e-4));
            var bare = new SolidBooleanPipeline(new DMesh3(a), new DMesh3(b), op) { RepairOnRefusal = false, AutomaticSteps = SolidBooleanPipeline.AutomaticStepModes.None };
            Assert.False(bare.Compute());
            Assert.Equal(ExactMeshBoolean.BooleanStatus.RoundingNotClean, bare.BooleanStatus);
        }

        /// <summary> no other acceptance of a result that is not clean lets a crossed edge through </summary>
        [Fact]
        public void NoAcceptance_LetsACrossedEdgeThrough()
        {
            foreach (int crossed in new[] { 0, 1 }) {
                var r = new MeshRoundingRepair(new DMesh3()) { RemovedResolvable = 1, RemainingCrossedContacts = crossed };
                Assert.Equal(crossed == 0, r.OnlyThinRemovedBlocks(1, out _));
                r = new MeshRoundingRepair(new DMesh3()) { RemainingDegenerate = 2, RemainingCrossedContacts = crossed };
                Assert.Equal(crossed == 0, r.OnlyResiduesBlock(1, 2, out _));
                r = new MeshRoundingRepair(new DMesh3()) { ScaleDisparity = 1, RemainingCrossedContacts = crossed };
                Assert.Equal(crossed == 0, SolidBooleanPipeline.OnlyThinComponents(r));
                r = new MeshRoundingRepair(new DMesh3()) { RemainingCrossedContacts = crossed };
                Assert.Equal(crossed == 0, r.IsClean);
            }
        }
    }
}
