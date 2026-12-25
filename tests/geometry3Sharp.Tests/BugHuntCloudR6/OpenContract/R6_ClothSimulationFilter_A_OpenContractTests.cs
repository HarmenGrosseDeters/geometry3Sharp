using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    public class R6_ClothSimulationFilter_A_OpenContractTests
    {
        // 61 x 61 points, spacing 0.2, exactly on the plane z = gx * x + gy * y (12 x 12 m)
        static List<Vector3d> Plane(double gx, double gy)
        {
            var pts = new List<Vector3d>();
            for (int j = 0; j < 61; ++j)
                for (int i = 0; i < 61; ++i) {
                    double x = 0.2 * i, y = 0.2 * j;
                    pts.Add(new Vector3d(x, y, gx * x + gy * y));
                }
            return pts;
        }

        // interior points (3 m from the border of the cloud): how many there are, how many are ground
        static int Interior(ClothSimulationFilter f, out int ground)
        {
            int count = 0; ground = 0;
            for (int k = 0; k < f.Points.Count; ++k) {
                Vector3d p = f.Points[k];
                if (p.x < 3 || p.x > 9 || p.y < 3 || p.y > 9) continue;
                count++;
                if (f.IsGround[k]) ground++;
            }
            return count;
        }

        // Promise (SlopeStep): unsettled particles next to settled ones are settled "if it rises there by less than SlopeStep above the
        // settled neighbour ..., or falls by less than SlopeStepDown"; SlopeStepDown is the "largest drop per ClothResolution that is
        // still followed". A flat neighbour (rise 0 < 1.5, no drop) must be settled whatever SlopeStepDown is; the code asks for
        // rise < SlopeStep AND -rise < SlopeStepDown, and 0 < 0 is false.
        // Flat ground at z = 0 with a pit of 7 x 7 points at z = -8: every point is terrain. The stiff cloth bridges the ground around
        // the pit, the slope pass has to settle it from the flat ground outside.
        [Fact]
        public void SlopeStepDownZero_FlatNeighboursAreNotSettled_FlatGroundMissed()
        {
            var pts = new List<Vector3d>();
            for (int j = 0; j < 31; ++j)
                for (int i = 0; i < 31; ++i)
                    pts.Add(new Vector3d(i, j, Math.Abs(i - 15) <= 3 && Math.Abs(j - 15) <= 3 ? -8 : 0));
            var tiny = new ClothSimulationFilter(pts) { SlopeStepDown = 1e-6 };      // follows no drop of this cloud either
            Assert.True(tiny.Compute(), "premise: " + tiny.Error);
            Assert.True(CountGround(tiny) == 961, "premise: SlopeStepDown 1e-6, ground " + CountGround(tiny));

            var zero = new ClothSimulationFilter(pts) { SlopeStepDown = 0 };
            Assert.True(zero.Compute(), "premise: " + zero.Error);
            Assert.True(CountGround(zero) == 961, "SlopeStepDown 0: " + CountGround(zero) + " of 961 points are ground, expected all (flat ground)");
        }

        static int CountGround(ClothSimulationFilter f)
        {
            int n = 0;
            foreach (bool g in f.IsGround) if (g) n++;
            return n;
        }
    }
}
