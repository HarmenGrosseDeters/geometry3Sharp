using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    public class R6_ClothSimulationFilter_BTests
    {
        // 11 x 11 terrain points at the integers 0..10 (they are the cloth nodes for ClothResolution 1), z = gx x + gy y
        static List<Vector3d> Plane(double gx, double gy)
        {
            var points = new List<Vector3d>();
            for (int j = 0; j <= 10; ++j)
                for (int i = 0; i <= 10; ++i)
                    points.Add(new Vector3d(i, j, gx * i + gy * j));
            return points;
        }

        // the plane and one more point 0.8 vertically above it at (5.25, 5.25); true if that point is ground
        static bool PointAbovePlaneIsGround(double gx, double gy, string name)
        {
            List<Vector3d> points = Plane(gx, gy);
            points.Add(new Vector3d(5.25, 5.25, gx * 5.25 + gy * 5.25 + 0.8));
            var csf = new ClothSimulationFilter(points) { ClothResolution = 1.0, ClassThreshold = 0.5 };
            Assert.True(csf.Compute(), "premise (" + name + "): Compute failed: " + csf.Error);
            // premises: the cloth lies on the plane at every node of the cloud, and all terrain points are ground
            for (int j = 0; j <= 10; ++j)
                for (int i = 0; i <= 10; ++i) {
                    double x = csf.ClothOrigin.x + (i + 2), y = csf.ClothOrigin.y + (j + 2);
                    Assert.True(Math.Abs(x - i) < 1e-9 && Math.Abs(y - j) < 1e-9, "premise (" + name + "): node (" + x + ", " + y + ") is not (" + i + ", " + j + ")");
                    double z = csf.ClothHeight[i + 2, j + 2];
                    Assert.True(Math.Abs(z - (gx * i + gy * j)) < 1e-9, "premise (" + name + "): cloth height " + z + " at (" + i + ", " + j + ") is not on the plane");
                }
            for (int k = 0; k < 121; ++k)
                Assert.True(csf.IsGround[k], "premise (" + name + "): terrain point " + k + " is not ground");
            return csf.IsGround[121];
        }

        // Promise (comment in Compute): "where the cloth lies on the terrain at all four nodes, the slope is the terrain's:
        // measure perpendicular to it". The distance of a point dz above the plane z = gx x + gy y is dz / sqrt(1 + gx^2 + gy^2).
        // Two planes with the same slope sqrt(2) (54.7 degrees), one turned by 45 degrees about z, dz = 0.8, threshold 0.5:
        //   z = sqrt(2) x : 0.8 / sqrt(1 + 2)     = 0.4619 -> ground
        //   z = x + y     : 0.8 / sqrt(1 + 1 + 1) = 0.4619 -> ground
        // The code divides by sqrt(1 + max(gx^2, gy^2)): 0.8 / sqrt(2) = 0.5657 > 0.5 for the second one.
        [Fact]
        public void PerpendicularDistance_OnADiagonalSlope_UsesOnlyTheLargerGradientComponent()
        {
            Assert.True(PointAbovePlaneIsGround(Math.Sqrt(2), 0, "slope along x"), "premise: 0.4619 from the slope along x is ground");
            Assert.True(PointAbovePlaneIsGround(1, 1, "diagonal slope"),
                "a point 0.8 / sqrt(3) = 0.4619 from the plane z = x + y (threshold 0.5) is not ground, on the same slope turned by 45 degrees it is");
        }

        // Promise: TimeStep is refused only when zero or not finite, because such a step "stops the cloth (it never falls)" and gives
        // "a meaningless classification instead of a refusal"; true = Points are classified, "points within this vertical distance
        // (0.5) of the cloth are ground", and the cloth "settles on the terrain". A flat terrain has all 121 points on it: all ground.
        // The loop stops after 12 steps when no particle moves more than 0.005 per step: with TimeStep 0.04 the step of gravity is
        // 0.2 * 0.04^2 = 0.00032 and the speed after 12 steps 0.00032 * (1 - 0.99^12) / 0.01 = 0.00363 < 0.005, so the cloth, still
        // speeding up, stops at 0.976 of the 1.0 it has to fall: no point is ground, with success.
        [Fact]
        public void SmallTimeStep_StopsTheClothInTheAirAsConverged_NothingIsGround()
        {
            int[] ground = new int[2];
            double[] height = new double[2];
            double[] steps = { 0.05, 0.04 };
            for (int s = 0; s < 2; ++s) {
                var csf = new ClothSimulationFilter(Plane(0, 0)) { TimeStep = steps[s] };
                Assert.True(csf.Compute(), "premise: Compute failed for TimeStep " + steps[s] + ": " + csf.Error);
                Assert.Equal(121, csf.IsGround.Length);
                Assert.True(csf.Iterations < 400, "premise: the iterations did not run out (" + csf.Iterations + ")");
                foreach (bool g in csf.IsGround) if (g) ground[s]++;
                height[s] = csf.ClothHeight[7, 7];
            }
            Assert.True(ground[0] == 121 && Math.Abs(height[0]) < 1e-9, "premise: with TimeStep 0.05 the cloth lies on the terrain (" + ground[0] + " ground, cloth at " + height[0] + ")");
            Assert.True(ground[1] == 121, "TimeStep 0.04: " + ground[1] + " of 121 points of a flat terrain are ground, the cloth stopped at height " + height[1] + " (terrain 0)");
        }
    }
}
