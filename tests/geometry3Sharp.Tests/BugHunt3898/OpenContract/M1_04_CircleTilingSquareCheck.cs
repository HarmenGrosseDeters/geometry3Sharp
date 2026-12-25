using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    // Open contract (#3898): the documentation does not settle this case; the expected value is a proposal.
    public class M1_04_CircleTilingSquareCheck
    {
        // BoundedCircleTiling2 refuses an element box that is not square ("input box is not square").
        // Whether a box is square does not depend on the unit of length: a 1 : 2 box is refused at every scale (here 2^0 and 2^-24).
        [Fact]
        public void NonSquareElement_IsRefusedAtEveryScale()
        {
            foreach (double s in new[] { 1.0, Math.Pow(2, -24) })
                Assert.ThrowsAny<Exception>(() => TilingUtil.BoundedCircleTiling2(
                    new AxisAlignedBox2d(0, 0, s, 2 * s), new AxisAlignedBox2d(0, 0, 10 * s, 10 * s), 0));
        }
    }
}
