using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // ClothSimulationFilter with small time steps (#3930, package 5): the cloth used to stop while it was starting to fall, and Compute gave true
    public class ClothSimulationTimeStepTests
    {
        // 25 x 25 points of a hill with a box of 5 x 5 points, 4 high, on it (not ground)
        static List<Vector3d> HillWithBox(Similarity s)
        {
            var pts = new List<Vector3d>();
            for (int j = 0; j < 25; ++j)
                for (int i = 0; i < 25; ++i) {
                    double z = 0.004 * i * j;
                    if (i >= 10 && i < 15 && j >= 10 && j < 15) z += 4;
                    pts.Add(s.Apply(new Vector3d(i, j, z)));
                }
            return pts;
        }

        static ClothSimulationFilter Filter(List<Vector3d> pts, double timeStep, double scale = 1)
        {
            return new ClothSimulationFilter(pts) {
                TimeStep = timeStep, ClothResolution = scale, ClassThreshold = 0.5 * scale, SlopeStep = 1.5 * scale, SlopeStepDown = 20 * scale
            };
        }

        [Theory]
        [InlineData(0.65)]
        [InlineData(0.1)]
        [InlineData(0.046)]
        [InlineData(0.04)]
        [InlineData(0.02)]
        public void SmallTimeStep_FindsTheSameGround(double timeStep)
        {
            foreach (Similarity s in new[] { Similarity.Identity, Similarity.Utm, Similarity.Pow2Small, Similarity.Pow2Large, Similarity.Kilometre }) {
                ClothSimulationFilter f = Filter(HillWithBox(s), timeStep, s.Scale);
                for (int run = 0; run < 2; ++run) {
                    Assert.True(f.Compute(), f.Error);
                    for (int k = 0; k < f.Points.Count; ++k) {
                        int i = k % 25, j = k / 25;
                        Assert.True(f.IsGround[k] == !(i >= 10 && i < 15 && j >= 10 && j < 15), s + ", time step " + timeStep + ", point " + i + ", " + j);
                    }
                }
            }
        }

        [Fact]
        public void SmallTimeStep_ScaledByAPowerOfTwo_GivesTheSameBits()
        {
            ClothSimulationFilter a = Filter(HillWithBox(Similarity.Identity), 0.04), b = Filter(HillWithBox(Similarity.Pow2Large), 0.04, 1024);
            Assert.True(a.Compute() && b.Compute());
            Assert.Equal(a.Iterations, b.Iterations);
            Assert.Equal(a.ClothHeight.Cast<double>().Select(h => 1024 * h), b.ClothHeight.Cast<double>());
        }

        // so slow that the iterations end above the points: no classification
        [Theory]
        [InlineData(0.004)]
        [InlineData(1e-9)]
        [InlineData(1e-200)]
        public void ClothThatNeverArrives_IsRefused(double timeStep)
        {
            ClothSimulationFilter f = Filter(HillWithBox(Similarity.Identity), timeStep);
            Assert.False(f.Compute());
            Assert.Contains("TimeStep", f.Error);
            Assert.True(f.IsGround == null && f.ClothHeight == null && f.Iterations == 0 && f.ClothOrigin == Vector2d.Zero);
            f.TimeStep = 0.65;
            Assert.True(f.Compute() && f.Error == null, f.Error);
        }

        [Fact]
        public void MoreIterations_LetASlowClothArrive()
        {
            ClothSimulationFilter f = Filter(HillWithBox(Similarity.Identity), 0.004);
            f.MaxIterations = 20000;
            Assert.True(f.Compute(), f.Error);
            Assert.Equal(600, f.IsGround.Count(g => g));
        }
    }
}
