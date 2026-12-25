using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Threading;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR11.Confirmed
{
    // Promise (comment of the constructor): "Frame at origin with the Z axis along setZ".
    // Input: setZ almost straight down, (t,0,-1) with 32 tilts t from s*33/32 to 2*s.
    // Exact: Z = setZ / |setZ|, computed here directly (error 1 to 2 rounding steps, 2e-16).
    // Expected from the code: off by up to 2.5e-13 for s = 1e-3 and 1.5e-10 for s = 2e-6. Limit: 2.2e-14 (100 rounding steps).
    // Cause: Quaterniond.SetFromTo takes the direction of from + to, which cancels; the branch without cancellation
    // starts only at |from + to| < 1e-6.
    public class XformA_05_FrameZNearlyDown
    {
        [Theory]
        [InlineData(1e-3)]
        [InlineData(1e-4)]
        [InlineData(2e-6)]
        public void ZIsAlongSetZ(double s)
        {
            double worst = 0, worst_t = 0;
            for (int k = 1; k <= 32; ++k) {
                double t = s * k / 32 + s;
                Vector3d setZ = new Vector3d(t, 0, -1);
                double len = Math.Sqrt(t * t + 1);
                Vector3d z = new Frame3d(Vector3d.Zero, setZ).Z;
                double err = Math.Max(Math.Abs(z.x - t / len), Math.Max(Math.Abs(z.y), Math.Abs(z.z + 1 / len)));
                if (err > worst) { worst = err; worst_t = t; }
            }
            Assert.True(worst < 2.2e-14, "setZ = (" + worst_t + ",0,-1): expected Z = setZ/|setZ| up to 2e-16, off by " + worst);
        }
    }
}
