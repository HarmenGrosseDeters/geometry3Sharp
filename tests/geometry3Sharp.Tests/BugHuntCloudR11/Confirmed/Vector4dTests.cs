using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Threading;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR11.Confirmed
{
    // Promise: AngleR is the angle between two (unit) vectors; the angle of a vector with itself is 0.
    // v = (0,0,1,1).Normalized: both components are 0.7071067811865475, the dot product rounds to 1 - 2.2e-16, and acos of that is sqrt(2 * 2.2e-16) = 2.1e-8.
    // One ulp on a component turns the vector by about 1e-16. Expected from the code: 2.107e-8. (Double sibling of the known acos fault of the float vectors;
    // Vector3d and Vector2d have the same code.)
    public class VecA_04_Vector4dAngleNearZero
    {
        [Fact]
        public void AngleWithItself()
        {
            Vector4d v = new Vector4d(0, 0, 1, 1).Normalized;
            double a = v.AngleR(v);
            Assert.True(a <= 1e-13, "the angle of a vector with itself should be 0, got " + a.ToString("R"));
        }
    }
}
