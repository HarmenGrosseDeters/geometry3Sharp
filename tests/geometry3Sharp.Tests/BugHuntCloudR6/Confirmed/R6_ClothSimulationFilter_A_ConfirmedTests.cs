using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    public class R6_ClothSimulationFilter_A_ConfirmedTests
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

        // Promise: Compute returns false for a time step that gives a meaningless classification ("a NaN or zero time step stops the
        // cloth (it never falls)"), every other one is valid; the cloth "settles on the terrain" and "points close to the cloth are ground".
        // By hand: the gravity step is 0.2 * 0.04^2 = 0.00032 m, after 12 steps the cloth moves at most 12 * 0.00032 = 0.0038 m per
        // step, less than the stop value 0.005: the loop stops at Iterations = 11 with the cloth still accelerating, 78 * 0.00032 =
        // 0.025 m below its start 1 m from the ground, so it is 0.975 m away and no point is ground. Without that stop it lands.
        [Fact]
        public void SmallTimeStep_StopsWhileTheClothIsStillFalling_FlatGroundIsNotGround()
        {
            var pts = new List<Vector3d>();
            for (int j = 0; j < 11; ++j)
                for (int i = 0; i < 11; ++i)
                    pts.Add(new Vector3d(i, j, 0));
            var reference = new ClothSimulationFilter(pts);
            Assert.True(reference.Compute(), "premise: " + reference.Error);
            Assert.True(CountGround(reference) == 121, "premise: default time step, ground " + CountGround(reference));

            var f = new ClothSimulationFilter(pts) { TimeStep = 0.04 };
            Assert.True(f.Compute(), "premise: " + f.Error);
            Assert.True(CountGround(f) == 121, "flat ground, TimeStep 0.04: " + CountGround(f) + " of 121 points are ground, cloth height "
                + f.ClothHeight[7, 7] + " (expected 0) after " + f.Iterations + " of " + f.MaxIterations + " iterations");
        }

        static int CountGround(ClothSimulationFilter f)
        {
            int n = 0;
            foreach (bool g in f.IsGround) if (g) n++;
            return n;
        }
    }
}
