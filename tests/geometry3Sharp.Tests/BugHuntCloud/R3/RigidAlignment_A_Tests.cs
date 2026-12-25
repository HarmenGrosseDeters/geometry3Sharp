using System;
using g3;
using Xunit;

namespace g3.Tests.BugHuntCloud
{
    public class RigidAlignment_A_Tests
    {
        [Fact]
        public void Solve_LongThinPoints_RecoversTheTurnAboutTheAxis()
        {
            Vector3d a = 3e6 * new Vector3d(1, 2, 2);
            Vector3d b = 0.0625 * new Vector3d(2, 1, -2);
            Vector3d c = 0.0625 * new Vector3d(2, -2, 1);
            Vector3d[] x = { a, -a, b, -b, 2 * c, -2 * c };
            Vector3d[] y = { a, -a, -c, c, 2 * b, -2 * b };
            double[] w = { 1, 1, 1, 1, 1, 1 };

            double h = Math.Sqrt(0.5);
            var exact = new Quaterniond(h / 3, 2 * h / 3, 2 * h / 3, h);
            double worstExact = 0;
            for (int i = 0; i < x.Length; ++i)
                worstExact = Math.Max(worstExact, (exact * x[i] - y[i]).Length);
            Assert.True(worstExact < 1e-7, "the exact turn misses by " + worstExact);

            Assert.True(RigidAlignment.Solve(x, y, w, x.Length, out Quaterniond q, out Vector3d t));
            double worst = 0;
            for (int i = 0; i < x.Length; ++i)
                worst = Math.Max(worst, (q * x[i] + t - y[i]).Length);
            Assert.True(worst < 1e-6, "a point is off by " + worst + ", exact turn " + worstExact);
        }
    }
}
