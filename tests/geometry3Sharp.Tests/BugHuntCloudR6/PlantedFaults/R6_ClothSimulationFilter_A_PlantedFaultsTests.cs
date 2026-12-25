using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    public class R6_ClothSimulationFilter_A_PlantedFaultsTests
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

        // Promise (comment in Compute): where the cloth lies on the terrain at all four nodes, "the slope is the terrain's: measure
        // perpendicular to it". The distance perpendicular to a plane with gradient (gx, gy) is dz / sqrt(1 + gx^2 + gy^2); the code
        // divides by sqrt(1 + max(gx^2, gy^2)), which is right only for a face that looks along x or y.
        // By hand: gx = gy = 0.9 (51.8 degrees). The lowest point of a cell is at (-0.4, -0.4) from its node, so the cloth is the plane
        // lowered by 2 * 0.4 * 0.9 = 0.72. Perpendicular: 0.72 / sqrt(1 + 0.81 + 0.81) = 0.445 <= 0.5: ground.
        // The code: 0.72 / sqrt(1.81) = 0.535 > 0.5: not ground.
        [Fact]
        public void DiagonalSteepFace_DistanceIsNotPerpendicularToTheSlope_AllFacePointsMissed()
        {
            const double a = 0.9;
            // the same slope, looking along x: all ground
            var axis = new ClothSimulationFilter(Plane(a * Math.Sqrt(2), 0));
            Assert.True(axis.Compute(), "premise: " + axis.Error);
            int axisGround, count = Interior(axis, out axisGround);
            Assert.True(count > 800, "premise: interior points " + count);
            Assert.True(axisGround == count, "premise: the face along x has " + axisGround + " of " + count + " ground points");

            var diagonal = new ClothSimulationFilter(Plane(a, a));
            Assert.True(diagonal.Compute(), "premise: " + diagonal.Error);
            // premise: the cloth is the plane lowered by 0.72 at the interior nodes (node (i, j) is at (i - 2, j - 2))
            for (int j = 4; j <= 12; ++j)
                for (int i = 4; i <= 12; ++i) {
                    double expected = a * (i - 2) + a * (j - 2) - 0.72;
                    Assert.True(Math.Abs(diagonal.ClothHeight[i, j] - expected) < 1e-9,
                        "premise: cloth height " + diagonal.ClothHeight[i, j] + " at node " + i + "," + j + ", expected " + expected);
                }
            int ground;
            count = Interior(diagonal, out ground);
            Assert.True(ground == count, "diagonal face of the same slope: " + ground + " of " + count
                + " points are ground, expected all (perpendicular distance 0.445 <= ClassThreshold 0.5)");
        }

        static int CountGround(ClothSimulationFilter f)
        {
            int n = 0;
            foreach (bool g in f.IsGround) if (g) n++;
            return n;
        }
    }
}
