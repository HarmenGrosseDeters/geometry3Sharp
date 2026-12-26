using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> A sum beyond the range of an int (issue 3916, wave 3 package 3: N19) </summary>
    public class DenseGrid2iTests
    {
        [Fact]
        public void Sum_BeyondInt_Throws()
        {
            var grid = new DenseGrid2i(100, 100, 300000);
            Assert.Throws<OverflowException>(() => grid.sum());
        }

        [Fact]
        public void Sum_ThatFits_EvenWithPartialSumsBeyondInt()
        {
            var grid = new DenseGrid2i(2, 2, 0);
            grid.Buffer[0] = int.MaxValue; grid.Buffer[1] = 5; grid.Buffer[2] = -10;
            Assert.Equal(int.MaxValue - 5, grid.sum());
        }
    }
}
