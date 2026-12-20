using System;
using System.Collections.Generic;
using g3;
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
    }
}
