using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> #3609, public members only: a hollow plate too thin for the rounding left the wall of its hollow space in the result, inside out and called clean </summary>
    public class RoundingEnclosedPartResultTests
    {
        [Theory]
        [InlineData(4, 34, 2)] [InlineData(4, 26, 2)] [InlineData(10, 34, 2)] [InlineData(16, 30, 2)] [InlineData(4, 34, 3)] [InlineData(4, 34, 4)]
        public void AHollowPlate_LeavesNoInsideOutPart(int side, int thickness, int levels)
        {
            DMesh3[] m = HollowPlates.Scene(side, thickness, levels);
            foreach (bool strict in new[] { false, true }) {
                var b = new ExactMeshBoolean(new DMesh3(m[0]), new DMesh3(m[1]), ExactMeshBoolean.Operations.Union) { StrictRounding = strict };
                Assert.True(b.Compute(), b.Status + " " + b.Error);
                Assert.True(b.RoundingClean);
                Assert.Equal("", ExactPlaces.Wrong(b.Result));
                Assert.Equal("", BooleanOracle.CleanReason(b.Result));
            }
        }

        [Fact]
        public void AHollowSpaceThatGoes_LeavesNoSolidInsideTheSolid()
        {
            DMesh3[] m = HollowPlates.RemovedHollow();
            var b = new ExactMeshBoolean(m[0], m[1], ExactMeshBoolean.Operations.Union);
            Assert.True(b.Compute(), b.Status + " " + b.Error);
            Assert.True(b.RoundingClean);
            Assert.Equal("", ExactPlaces.Wrong(b.Result));
            Assert.Equal("", BooleanOracle.CleanReason(b.Result));
            Assert.Equal(28, b.Result.TriangleCount);
        }

        [Fact]
        public void RandomHollowPlates_WhatIsCalledCleanIsRight()
        {
            int clean = 0;
            for (int seed = 0; seed < 60; ++seed) {
                DMesh3[] m = HollowPlates.Random(seed);
                foreach (var op in new[] { ExactMeshBoolean.Operations.Union, ExactMeshBoolean.Operations.Intersection, ExactMeshBoolean.Operations.Difference }) {
                    var b = new ExactMeshBoolean(new DMesh3(m[0]), new DMesh3(m[1]), op);
                    Assert.True(b.Compute(), b.Status + " " + b.Error);
                    if (b.RoundingClean == false)
                        continue;
                    ++clean;
                    string wrong = ExactPlaces.Wrong(b.Result);
                    Assert.True(wrong == "", $"seed {seed} {op}:{wrong}");
                }
            }
            Assert.InRange(clean, 120, 180);
        }
    }
}
