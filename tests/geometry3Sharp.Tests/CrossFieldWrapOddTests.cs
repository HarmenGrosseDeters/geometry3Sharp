using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>The internals of the half-turn tie rule (CrossField.WrapOdd, HalfTurnTies), which the base library does not have; the
    /// behaviour tests are in CrossFieldHalfTurnTieTests.</summary>
    public class CrossFieldWrapOddTests
    {
        [Fact]
        public void BoxWithHole_AlignCreases_ExercisesTheTieRule()
        {
            var cf = CrossFieldHalfTurnTieTests.Run(CrossFieldShapes.BoxWithHole());
            // 16 tied face edges (8 edges) on this mesh; the two faces of an edge count it together
            Assert.True(cf.HalfTurnTies > 0 && cf.HalfTurnTies % 2 == 0, "ties " + cf.HalfTurnTies);
        }

        // only the frames that scale by a power of two (and keep the angles bit for bit) have an equal tie count to compare
        public static IEnumerable<object[]> ExactFrames() { foreach (Similarity s in Similarity.All()) if (s.IsExact) yield return new object[] { s.Name }; }

        [Theory, MemberData(nameof(ExactFrames))]
        public void BoxWithHole_TieCount_IsInvariantUnderExactSimilarities(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 m = CrossFieldShapes.BoxWithHole();
            Assert.Equal(CrossFieldHalfTurnTieTests.Run(m).HalfTurnTies, CrossFieldHalfTurnTieTests.Run(Invariance.Transformed(m, s)).HalfTurnTies);
        }

        [Fact]
        public void BoxWithHole_TieCount_IsTheSameInSerialAndParallelRuns()
        {
            DMesh3 m = CrossFieldShapes.BoxWithHole();
            int parallel = CrossFieldHalfTurnTieTests.Run(m).HalfTurnTies;
            Assert.Equal(parallel, CrossFieldHalfTurnTieTests.Run(m).HalfTurnTies);
            foreach (int order in new[] { 0, -1, 7 }) {
                gParallel.SerialOnThisThread = true; gParallel.SerialOrderOnThisThread = order;
                try { Assert.Equal(parallel, CrossFieldHalfTurnTieTests.Run(m).HalfTurnTies); }
                finally { gParallel.SerialOnThisThread = false; gParallel.SerialOrderOnThisThread = 0; }
            }
        }

        [Fact]
        public void BoxWithHole_TieCount_IsResetByASecondCompute()
        {
            var cf = CrossFieldHalfTurnTieTests.Run(CrossFieldShapes.BoxWithHole());
            int first = cf.HalfTurnTies;
            Assert.True(first > 0);
            Assert.Equal(CrossFieldStatus.Success, cf.Compute());
            Assert.Equal(first, cf.HalfTurnTies);   // not accumulated across Compute() calls
        }

        [Fact]
        public void WrapOdd_IsOdd_AndEqualsTheOldWrapAwayFromTies()
        {
            Assert.Equal(Math.PI, CrossField.WrapOdd(Math.PI));
            Assert.Equal(-Math.PI, CrossField.WrapOdd(-Math.PI));
            Assert.Equal(Math.PI, CrossField.WrapOdd(3 * Math.PI));
            Assert.Equal(-Math.PI, CrossField.WrapOdd(-3 * Math.PI));
            var rnd = new Random(7);
            for (int k = 0; k < 2000; ++k) {
                double a = (rnd.NextDouble() - 0.5) * 40;
                double w = CrossField.WrapOdd(a);
                Assert.Equal(BitConverter.DoubleToInt64Bits(-w), BitConverter.DoubleToInt64Bits(CrossField.WrapOdd(-a)));
                Assert.True(w > -Math.PI && w < Math.PI);
                // the old rule (-pi, pi]: the same bits wherever no step lands on -pi
                double o = a;
                while (o > Math.PI) o -= 2 * Math.PI;
                while (o <= -Math.PI) o += 2 * Math.PI;
                Assert.Equal(BitConverter.DoubleToInt64Bits(o), BitConverter.DoubleToInt64Bits(w));
            }
        }
    }
}
