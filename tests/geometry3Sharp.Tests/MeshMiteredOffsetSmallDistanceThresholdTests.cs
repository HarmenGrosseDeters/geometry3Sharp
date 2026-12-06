// Copyright (c) geometry3Sharp contributors. Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1.0.txt
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The rounding threshold of MeshMiteredOffset's booleans at small distances (#2145), on its own. The behaviour is tested in
    /// MeshMiteredOffsetSmallDistanceTests, which compiles against the library before #2145.
    /// </summary>
    public class MeshMiteredOffsetSmallDistanceThresholdTests
    {
        // the threshold itself: the default 1e-12 from d = 1e-4 diag up (so those results are what they were), c (d/diag)^2 below, the default for a zero diagonal
        [Fact]
        public void RoundingDegenerateArea_IsTheDefaultAboveATenThousandthOfTheDiagonal()
        {
            double c = MeshMiteredOffset.SmallOffsetDegenerateAreaFactor;
            Assert.Equal(1e-12, MeshMiteredOffset.rounding_degenerate_area(1.0, 10.0));
            Assert.Equal(1e-12, MeshMiteredOffset.rounding_degenerate_area(0.1, 1.0));
            Assert.Equal(1e-12, MeshMiteredOffset.rounding_degenerate_area(1e-4, 1.0));
            Assert.Equal(c * 1e-5 * 1e-5, MeshMiteredOffset.rounding_degenerate_area(1e-5, 1.0));
            Assert.Equal(c * 1e-5 * 1e-5, MeshMiteredOffset.rounding_degenerate_area(1e-5 * 1024, 1024));
            Assert.Equal(1e-12, MeshMiteredOffset.rounding_degenerate_area(1e-6, 0.0));
        }
    }
}
