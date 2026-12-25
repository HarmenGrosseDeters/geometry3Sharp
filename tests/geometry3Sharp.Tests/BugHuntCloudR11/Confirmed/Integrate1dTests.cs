using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Threading;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR11.Confirmed
{
    public class WindA_03_RombergHighOrder
    {
        // Promise: name "RombergIntegral", "order", "Richardson extrapolation": order 20 halves the step 4 more times than order 16.
        // Input: sqrt(x) on [0,1], order 20 (2^19 + 1 evaluations). Exact: 2/3.
        // The error falls by 2^1.5 per order: with p2 = 4^k not overflowing it is -1.8e-10 at order 20, and -1.16e-8 at order 16 (python).
        // The code: int p2 = 4^16 wraps to 0, so column 16 copies the order-16 result: error 1.16e-8.
        [Fact]
        public void OrderAbove16ImprovesTheResult()
        {
            double r = Integrate1d.RombergIntegral(20, 0.0, 1.0, (x, d) => Math.Sqrt(x), null);
            double error = Math.Abs(r - 2.0 / 3.0);
            Assert.True(error < 1e-9, "expected 2/3 within 1e-9 (1.8e-10 by hand), actual " + r.ToString("R") + ", error " + error.ToString("R"));
        }
    }

    public class WindA_04_GaussianQuadratureDigits
    {
        // Promise: name "GaussianQuadrature", "Roots of the Legendre polynomial" of degree 5: exact for polynomials up to degree 9.
        // Input: f(x) = 1 on [0,2]. Exact: 2 (the weights must add up to 2).
        // The code: weights rounded to 10 digits, 2*(0.2369268850 + 0.4786286705) + 0.5688888889 = 1.9999999999 (error 1e-10, about 2e5 ulp).
        [Fact]
        public void ConstantFunction()
        {
            double r = Integrate1d.GaussianQuadrature(0.0, 2.0, (x, d) => 1.0, null);
            Assert.True(Math.Abs(r - 2.0) < 1e-13, "expected 2, actual " + r.ToString("R"));
        }
    }
}
