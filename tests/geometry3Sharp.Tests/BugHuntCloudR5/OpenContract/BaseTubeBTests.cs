using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR5.OpenContract.BaseTubeB
{
    [Trait("BugHunt", "OpenContract")]
    public class BaseTubeBTests
    {
        // signed volume of the generated triangles, from the arrays (positive: counter-clockwise from outside)
        static double SignedVolume(MeshGenerator gen)
        {
            double sum = 0;
            for (int t = 0; t < gen.triangles.Count; ++t) {
                Index3i tri = gen.triangles[t];
                Vector3d a = gen.vertices[tri.a], b = gen.vertices[tri.b], c = gen.vertices[tri.c];
                sum += a.Dot(b.Cross(c)) / 6;
            }
            return sum;
        }

        static List<Vector3d> Path(params Vector3d[] points) { return new List<Vector3d>(points); }

        // cap center indices of an earlier capped run survive an uncapped run
        [Fact]
        public void Tube_UncappedSecondRun_ResetsCapCenterIndices()
        {
            var gen = new TubeGenerator() {
                Vertices = Path(Vector3d.Zero, new Vector3d(0, 0, 5)), Polygon = Polygon2d.MakeRectangle(Vector2d.Zero, 4, 2) };
            gen.Generate();
            Assert.Equal(10, gen.startCapCenterIndex);
            Assert.Equal(11, gen.endCapCenterIndex);
            gen.Capped = false;
            gen.Generate();
            Assert.Equal(10, gen.vertices.Count);       // 2 rings of 5, no cap
            Assert.Equal(-1, gen.startCapCenterIndex);
            Assert.Equal(-1, gen.endCapCenterIndex);
        }

        // a seam rotation below 0.057 degrees is taken as 0, the last ring misses the first one
        [Fact]
        public void Tube_ClosedLoop_SmallTwist_SeamRingCoincidesWithFirstRing()
        {
            int n = 60;
            var path = new List<Vector3d>(n);
            for (int i = 0; i < n; ++i) {
                double t = 2 * Math.PI * i / n;
                path.Add(new Vector3d(10 * Math.Cos(t), 6 * Math.Sin(t), 1.2e-3 * (Math.Sin(2 * t) + 0.5 * Math.Cos(3 * t))));
            }
            var gen = new TubeGenerator() {
                Vertices = path, Polygon = Polygon2d.MakeCircle(1.0, 6), ClosedLoop = true, Capped = false, NoSharedVertices = true };
            gen.Generate();
            for (int j = 0; j < 7; ++j) {
                double gap = gen.vertices[n * 7 + j].Distance(gen.vertices[j]);
                Assert.True(gap < 1e-4, "seam ring vertex " + j + " is " + gap + " away from the first ring");
            }
        }
    }
}
