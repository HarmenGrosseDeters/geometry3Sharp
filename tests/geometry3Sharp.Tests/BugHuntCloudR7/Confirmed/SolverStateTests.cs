using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace BugHuntCloudR7
{
    // Red tests of bug hunt wave R7 (issue #3930): solvers/SparseCholesky.cs. Not for master before a fix.
    public class SolverStateTests
    {
        // MaxFactorValues (internal): "Factorize() returns false, before allocating the factor, when it would hold more values than
        // this". The full 2 x 2 matrix is one block of 4 values: too many for the limit 3, not for the limit 4.
        [Fact]
        public void MaxFactorValues_ChangedBetweenTwoCalls_HoldsForTheSecondCall()
        {
            var c = new SparseCholesky(2) { MaxFactorValues = 3 };
            c.Add(0, 0, 4); c.Add(1, 1, 4); c.Add(1, 0, 1);
            Assert.False(c.Factorize());
            Assert.True(c.FactorTooLarge);
            c.MaxFactorValues = 4;
            Assert.True(c.Factorize(), c.Error);
            c.MaxFactorValues = 3;
            Assert.False(c.Factorize());
        }
    }
}
