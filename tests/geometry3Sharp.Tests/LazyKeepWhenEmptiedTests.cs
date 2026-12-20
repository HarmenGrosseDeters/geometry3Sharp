using System;
using System.Collections.Generic;
using BoolCmp;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Issue 2751 (lazy KeepWhenEmptied): ExactMeshBoolean no longer scans its inputs with IsThinOrTiny before every rounding repair; it hands them to the
    /// repair (KeepThinInputs), which decides KeepWhenEmptied on first need: only where it has defects and reaches the removal rule or the empty-mesh veto.
    /// The result must be that of setting the flag before the repair. These tests pin the two halves: the flag is decided from the inputs when needed (same
    /// outcome as the eager flag), and a repair that never needs it never scans.
    /// </summary>
    public class LazyKeepWhenEmptiedTests
    {
        static DMesh3 Flattened(IntTet t, int e) => MetamorphicRelations.Stretch(t.Mesh(Vector3d.Zero), 0, e);

        static double Displacement => new ExactMeshBoolean(new DMesh3(), new DMesh3(), ExactMeshBoolean.Operations.Union).RoundingMaxDisplacement;

        /// <summary> a thin input whose result the removal would empty: lazy and eager flag keep the same components and count them the same </summary>
        [Theory]
        [InlineData(-46)]
        [InlineData(46)]
        public void ThinInput_LazyFlagEqualsEagerFlag(int e)
        {
            var (ta, _) = ExactBooleanMetamorphicTests.TetFamilies["nested"];
            double d = Displacement;
            DMesh3 input = Flattened(ta, e);
            bool eager = MeshRoundingRepair.IsThinOrTiny(input, d, 1e-12);
            Assert.True(eager);
            DMesh3 m1 = Flattened(ta, e), m2 = Flattened(ta, e);
            var eagerRepair = new MeshRoundingRepair(m1) { KeepWhenEmptied = eager };
            eagerRepair.Apply();
            var lazy = new MeshRoundingRepair(m2) { KeepThinInputs = new List<DMesh3> { input }, KeepThinInputsMaxDisplacement = d };
            lazy.Apply();
            Assert.Null(lazy.KeepThinInputs);       // evaluated: the removal rule was reached
            Assert.Equal(m1.TriangleCount, m2.TriangleCount);
            Assert.Equal(eagerRepair.RemovedComponents, lazy.RemovedComponents);
            Assert.Equal(eagerRepair.KeptWhenEmptied, lazy.KeptWhenEmptied);
            Assert.Equal(eagerRepair.ScaleDisparity, lazy.ScaleDisparity);
            Assert.Equal(eagerRepair.IsClean, lazy.IsClean);
            Assert.Equal(4, m2.TriangleCount);
            Assert.Equal(1, lazy.KeptWhenEmptied);
        }

        /// <summary> a fat input does not set the flag: the thin result is removed as before, lazy or eager </summary>
        [Fact]
        public void FatInput_LazyFlagIsFalse_ThinResultIsRemoved()
        {
            var (ta, _) = ExactBooleanMetamorphicTests.TetFamilies["nested"];
            DMesh3 fat = ta.Mesh(Vector3d.Zero);
            Assert.False(MeshRoundingRepair.IsThinOrTiny(fat, Displacement, 1e-12));
            DMesh3 m = Flattened(ta, -46);
            var lazy = new MeshRoundingRepair(m) { KeepThinInputs = new List<DMesh3> { fat }, KeepThinInputsMaxDisplacement = Displacement };
            lazy.Apply();
            Assert.Null(lazy.KeepThinInputs);
            Assert.False(lazy.KeepWhenEmptied);
            Assert.Equal(0, m.TriangleCount);
            Assert.Equal(1, lazy.RemovedComponents);
        }

        /// <summary> a repair without defects never needs the flag and never scans the inputs </summary>
        [Fact]
        public void CleanMesh_NeverScansTheInputs()
        {
            var (ta, _) = ExactBooleanMetamorphicTests.TetFamilies["nested"];
            DMesh3 m = ta.Mesh(Vector3d.Zero);
            var inputs = new List<DMesh3> { new DMesh3(m) };
            var lazy = new MeshRoundingRepair(m) { KeepThinInputs = inputs, KeepThinInputsMaxDisplacement = Displacement };
            lazy.Apply();
            Assert.Same(inputs, lazy.KeepThinInputs);
            Assert.True(lazy.IsClean);
        }

        /// <summary> through the boolean: a flattened nested difference keeps both shells, as with the eager flag </summary>
        [Fact]
        public void Boolean_ThinNestedDifference_KeepsBothShells()
        {
            var (ta, tb) = ExactBooleanMetamorphicTests.TetFamilies["nested"];
            var b = new ExactMeshBoolean(Flattened(ta, -46), Flattened(tb, -46), ExactMeshBoolean.Operations.Difference) { SafeRounding = true };
            Assert.True(b.Compute(), b.Error);
            Assert.Equal(8, b.Result.TriangleCount);
            Assert.Equal(2, b.Rounding.KeptWhenEmptied);
        }

        static MeshRoundingRepair Repaired(DMesh3 m, DMesh3 input, bool lazy, Action<MeshRoundingRepair> set = null)
        {
            var r = new MeshRoundingRepair(m);
            if (lazy) { r.KeepThinInputs = new List<DMesh3> { input }; r.KeepThinInputsMaxDisplacement = Displacement; }
            else r.KeepWhenEmptied = MeshRoundingRepair.IsThinOrTiny(input, Displacement, 1e-12);
            set?.Invoke(r);
            r.Apply();
            return r;
        }

        static void AssertSameOutcome(MeshRoundingRepair e, DMesh3 me, MeshRoundingRepair l, DMesh3 ml)
        {
            Assert.Equal(me.TriangleCount, ml.TriangleCount);
            Assert.Equal(me.VertexCount, ml.VertexCount);
            Assert.Equal(e.KeptWhenEmptied, l.KeptWhenEmptied);
            Assert.Equal(e.RemovedComponents, l.RemovedComponents);
            Assert.Equal(e.EarlyRemovedAllDoomed, l.EarlyRemovedAllDoomed);
            Assert.Equal(e.IsClean, l.IsClean);
        }

        /// <summary> the all-doomed early exit (first read site) takes the lazy flag too: a thin slab is kept as with the eager flag </summary>
        [Fact]
        public void ThinSlab_EarlyDoomedSite_LazyEqualsEager()
        {
            double ulp = ContactTransforms.NextUp(1.5) - 1.5;
            DMesh3 slab = MeshRoundingRepairEarlyDoomedTests.ThinSlabWithNeedle(new Vector3d(1, 0, 0), 0.5, 0.5, 2 * ulp);
            Assert.True(MeshRoundingRepair.IsThinOrTiny(slab, Displacement, 1e-12));
            DMesh3 m1 = new DMesh3(slab), m2 = new DMesh3(slab);
            var eager = Repaired(m1, slab, false);
            var lazy = Repaired(m2, slab, true);
            Assert.False(lazy.EarlyRemovedAllDoomed);
            Assert.True(eager.KeptWhenEmptied > 0);
            AssertSameOutcome(eager, m1, lazy, m2);
        }

        /// <summary> the removal veto (second read site) takes the lazy flag where the early exit and the passes are skipped </summary>
        [Theory]
        [InlineData(0, -46)]
        [InlineData(1, -46)]
        [InlineData(0, 46)]
        [InlineData(1, 46)]
        public void ThinInput_RemovalSite_LazyEqualsEager(int mode, int e)
        {
            var (ta, _) = ExactBooleanMetamorphicTests.TetFamilies["nested"];
            DMesh3 input = Flattened(ta, e);
            bool saved = MeshRoundingRepair.NoEarlyDoomedExitOnThisThread;
            try {
                MeshRoundingRepair.NoEarlyDoomedExitOnThisThread = mode == 0;
                DMesh3 m1 = Flattened(ta, e), m2 = Flattened(ta, e);
                Action<MeshRoundingRepair> set = mode == 1 ? (r => r.MaxPasses = 0) : null;
                var eager = Repaired(m1, input, false, set);
                var lazy = Repaired(m2, input, true, set);
                Assert.True(eager.KeptWhenEmptied > 0);
                AssertSameOutcome(eager, m1, lazy, m2);
            } finally { MeshRoundingRepair.NoEarlyDoomedExitOnThisThread = saved; }
        }

        /// <summary> a fat first input and a thin second one: the flag is the or over all inputs, in either argument order </summary>
        [Fact]
        public void Boolean_FatAndThinInput_KeepsTheThinResult_BothOrders()
        {
            var (ta, tb) = ExactBooleanMetamorphicTests.TetFamilies["nested"];
            DMesh3 fat = ScenarioParts.Translated(ta.Mesh(Vector3d.Zero), new Vector3d(-1, 0, 0)), thin = Flattened(tb, -46);
            foreach (bool fatFirst in new[] { true, false }) {
                var b = new ExactMeshBoolean(fatFirst ? fat : thin, fatFirst ? thin : fat, ExactMeshBoolean.Operations.Intersection) { SafeRounding = true };
                Assert.True(b.Compute(), b.Error);
                Assert.Equal(4, b.Result.TriangleCount);
                Assert.Equal(1, b.Rounding.KeptWhenEmptied);
            }
        }

        /// <summary> Similarity.All(): the lazy path keeps the same shells at every exact 2^k frame, bit for bit after mapping back </summary>
        [Fact]
        public void Boolean_ThinNestedDifference_InvariantUnderSimilarities()
        {
            var (ta, tb) = ExactBooleanMetamorphicTests.TetFamilies["nested"];
            DMesh3 a = Flattened(ta, -46), b = Flattened(tb, -46);
            var b0 = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Difference) { SafeRounding = true };
            Assert.True(b0.Compute(), b0.Error);
            int exact = 0;
            foreach (Similarity sim in Similarity.All()) {
                if (!sim.IsExact) continue;
                var r = new ExactMeshBoolean(Invariance.Transformed(a, sim), Invariance.Transformed(b, sim), ExactMeshBoolean.Operations.Difference) { SafeRounding = true };
                Assert.True(r.Compute(), sim + " " + r.Error);
                Assert.Equal("", Invariance.Difference(b0.Result, Invariance.MappedBack(r.Result, sim)));
                Assert.Equal(b0.Rounding.KeptWhenEmptied, r.Rounding.KeptWhenEmptied);
                ++exact;
            }
            Assert.True(exact >= 3);
        }
    }
}
