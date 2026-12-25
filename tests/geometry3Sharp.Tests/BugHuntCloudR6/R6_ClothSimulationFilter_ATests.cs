using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    public class R6_ClothSimulationFilter_ATests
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
