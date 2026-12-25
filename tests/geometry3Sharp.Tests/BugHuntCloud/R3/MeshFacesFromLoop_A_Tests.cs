using System;
using System.Collections.Generic;
using System.Linq;
using Xunit;

namespace g3.Tests.BugHuntCloud
{
    public class MeshFacesFromLoop_A_Tests
    {
        static DMesh3 Grid(int nx, int ny)
        {
            var m = new DMesh3();
            for (int j = 0; j <= ny; ++j)
                for (int i = 0; i <= nx; ++i)
                    m.AppendVertex(new Vector3d(i, j, 0));
            int w = nx + 1;
            for (int j = 0; j < ny; ++j) {
                for (int i = 0; i < nx; ++i) {
                    int a = j * w + i;
                    m.AppendTriangle(a, a + 1, a + w + 1);
                    m.AppendTriangle(a, a + w + 1, a + w);
                }
            }
            return m;
        }

        static DCurve3 Polygon(int samplesPerSide, params double[] xy)
        {
            var c = new DCurve3() { Closed = true };
            int n = xy.Length / 2;
            for (int i = 0; i < n; ++i) {
                int k = (i + 1) % n;
                for (int s = 0; s < samplesPerSide; ++s) {
                    double t = (double)s / samplesPerSide;
                    c.AppendVertex(new Vector3d((1 - t) * xy[2 * i] + t * xy[2 * k], (1 - t) * xy[2 * i + 1] + t * xy[2 * k + 1], 0));
                }
            }
            return c;
        }

        static List<int> InSquare(DMesh3 m, double lo, double hi)
        {
            return m.TriangleIndices().Where(t => {
                Vector3d c = m.GetTriCentroid(t);
                return c.x > lo && c.x < hi && c.y > lo && c.y < hi;
            }).ToList();
        }

        [Fact]
        public void CurveBetweenTwoHoles_ReturnsTheSmallerRegion()
        {
            DMesh3 m = Grid(21, 15);
            foreach (int t in m.TriangleIndices().ToArray()) {
                Vector3d c = m.GetTriCentroid(t);
                if (c.y > 7 && c.y < 8 && ((c.x > 4 && c.x < 8) || (c.x > 13 && c.x < 17)))
                    m.RemoveTriangle(t);
            }
            DCurve3 curve = Polygon(40, 8.6, 5.4, 12.6, 5.4, 12.6, 9.4, 8.6, 9.4);
            var found = new HashSet<int>(new MeshFacesFromLoop(m, curve, new DMeshAABBTree3(m, true)).InteriorTriangles);
            int center = m.TriangleIndices().First(t => m.GetTriCentroid(t).Distance(new Vector3d(10.5, 7.5, 0)) < 0.5);
            int corner = m.TriangleIndices().First(t => m.GetTriCentroid(t).Distance(Vector3d.Zero) < 1);
            Assert.True(found.Contains(center) && !found.Contains(corner),
                "found " + found.Count + " of " + m.TriangleCount + ", center " + found.Contains(center) + ", mesh corner " + found.Contains(corner));
        }

        [Fact]
        public void LongCurveSegments_NoTriangleOutsideTheCurveIsReturned()
        {
            DMesh3 m = Grid(24, 24);
            DCurve3 diamond = Polygon(1, 20.3, 12.4, 12.3, 20.4, 4.3, 12.4, 12.3, 4.4);
            var found = new MeshFacesFromLoop(m, diamond, new DMeshAABBTree3(m, true)).InteriorTriangles;
            int outside = 0;
            double farthest = 0;
            foreach (int t in found) {
                Index3i tri = m.GetTriangle(t);
                double min = double.MaxValue;
                for (int j = 0; j < 3; ++j) {
                    Vector3d v = m.GetVertex(tri[j]);
                    min = Math.Min(min, Math.Abs(v.x - 12.3) + Math.Abs(v.y - 12.4) - 8);
                }
                if (min > 0) {
                    outside++;
                    farthest = Math.Max(farthest, min / Math.Sqrt(2));
                }
            }
            Assert.True(outside == 0, outside + " of " + found.Count + " returned triangles lie outside the curve, up to " + farthest);
        }

        [Fact]
        public void EverySeedPointInsideTheCurve_GivesTheEnclosedRegion()
        {
            DMesh3 m = Grid(8, 8);
            var spatial = new DMeshAABBTree3(m, true);
            DCurve3 curve = Polygon(40, 2.001, 2.001, 5.999, 2.001, 5.999, 5.999, 2.001, 5.999);
            List<int> inside = InSquare(m, 2.3, 5.7);
            Assert.Equal(32, inside.Count);
            int corner = m.TriangleIndices().First(t => m.GetTriCentroid(t).Distance(Vector3d.Zero) < 1);
            var wrong = new List<string>();
            foreach (int k in inside) {
                Vector3d seedPoint = m.GetTriCentroid(k);
                int seed = spatial.FindNearestTriangle(seedPoint);
                var found = new HashSet<int>(new MeshFacesFromLoop(m, curve, spatial, seed).InteriorTriangles);
                if (found.Contains(corner) || !inside.All(found.Contains))
                    wrong.Add(seedPoint.ToString() + " gives " + found.Count);
            }
            Assert.True(wrong.Count == 0, wrong.Count + " of 32 seeds wrong: " + string.Join("; ", wrong));
        }

        [Fact]
        public void SameCurve_WithAndWithoutSeed_GiveTheSameTriangles()
        {
            DMesh3 m = Grid(8, 8);
            var spatial = new DMeshAABBTree3(m, true);
            DCurve3 curve = Polygon(40, 2.001, 2.001, 5.999, 2.001, 5.999, 5.999, 2.001, 5.999);
            int seed = spatial.FindNearestTriangle(new Vector3d(4.2, 4.4, 0));
            var seeded = new MeshFacesFromLoop(m, curve, spatial, seed).InteriorTriangles;
            Assert.Equal(InSquare(m, 2, 6), seeded.OrderBy(t => t).ToList());
            var unseeded = new MeshFacesFromLoop(m, curve, spatial).InteriorTriangles;
            Assert.Equal(32, unseeded.Count);
        }
    }
}
