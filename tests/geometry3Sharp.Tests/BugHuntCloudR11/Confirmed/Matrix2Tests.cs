using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Threading;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR11.Confirmed
{
    // Promise (comment in Orthonormalize): "then orthonormal output matrix is Q = [q0|q1]".
    // Input: columns (3,4) and (3.01,4), 0.09 degrees apart.
    // Exact: q0 = (0.6,0.8). det = 3*4 - 3.01*4 = -0.04 < 0, so q1 = (0.8,-0.6), whatever the last digits of the input are; q0.q1 = 0.
    // Expected from the code (float): q1 = (0.799975,-0.600033), q0.q1 = -4.2e-5. Limit: 100 float rounding steps, 6e-6.
    public class XformA_03_OrthonormalizeNotOrthogonal
    {
        [Fact]
        public void Float()
        {
            Matrix2f m = new Matrix2f(3f, 3.01f, 4f, 4f);
            m.Orthonormalize();
            double dot = (double)m.m00 * m.m01 + (double)m.m10 * m.m11;
            Assert.True(Math.Abs(dot) < 6e-6, "expected q0.q1 = 0 (float rounding 6e-8), got " + dot + ", q1 = (" + m.m01 + "," + m.m11 + "), exact (0.8,-0.6)");
        }

        // Double sibling: columns (1,3) and (2.001,6), angle 3e-4. Exact q0.q1 = 0; expected from the code 7.4e-13. Limit 2.2e-14.
        [Fact]
        public void Double()
        {
            Matrix2d m = new Matrix2d(1.0, 2.001, 3.0, 6.0);
            m.Orthonormalize();
            double dot = m.m00 * m.m01 + m.m10 * m.m11;
            Assert.True(Math.Abs(dot) < 2.2e-14, "expected q0.q1 = 0 (double rounding 1e-16), got " + dot);
        }
    }
}
